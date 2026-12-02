// Host test: drives the Zumo to several waypoints on a simulated gradient board.
// Build and run on the PC:
//   gcc -O2 -I.. test_polar.c ../polar.c -lm -o test_polar && ./test_polar
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "polar.h"

#define DT          0.01     // control step, s (STEP_MS in main.c)
#define CAM_PERIOD  0.2      // the camera sends about 5 poses per second
#define CAM_DELAY   0.15     // pose age when it reaches the Zumo
#define HIST        ((int)(CAM_DELAY / DT) + 1)
#define R_NOISE     0.02     // line sensor radius noise, m
#define SLIP        0.05     // the left track slips 5 %
#define CX          (-0.70)  // white corner in the camera frame
#define CY          (-0.65)

static const double D2R = 3.14159265358979 / 180.0;

static double noise(double amp) { return amp * (2.0 * rand() / RAND_MAX - 1.0); }

// Start pose of S3 and the waypoint, in polar coordinates around the corner (m, deg).
typedef struct { double r0, th0, h0, rw, thw; } trip_t;

static double radius_err;   // radius part of the last error, m

static double run(const trip_t *c, int drop_camera, int last) {
    // Turning center from the S3 start position.
    double h = c->h0 * D2R;
    double x = CX + c->r0 * cos(c->th0 * D2R) - SENSOR_AHEAD_M * cos(h);
    double y = CY + c->r0 * sin(c->th0 * D2R) - SENSOR_AHEAD_M * sin(h);
    double wx = CX + c->rw * cos(c->thw * D2R), wy = CY + c->rw * sin(c->thw * D2R);
    double hx[HIST], hy[HIST], hh[HIST];
    for (int i = 0; i < HIST; i++) hx[i] = x, hy[i] = y, hh[i] = h;

    float px = 0, py = 0, ph = 0, rx_t = -1;
    polar_t s;
    double sx = x + SENSOR_AHEAD_M * cos(h), sy = y + SENSOR_AHEAD_M * sin(h);
    if (last) polar_start_goto(&s, (float)wx, (float)wy);
    else polar_start(&s, CX, CY, wx, wy, hypot(sx - CX, sy - CY));

    double t = 0, next_cam = 0;
    for (int k = 0; t < 60.0 && s.phase != POLAR_DONE && s.phase != POLAR_LOST; k++, t += DT) {
        hx[k % HIST] = x, hy[k % HIST] = y, hh[k % HIST] = h;
        bool silent = drop_camera && t > 3.0 && t < 5.0;   // marker out of view for 2 s
        if (t >= next_cam && !silent) {   // a frame taken CAM_DELAY ago arrives now
            next_cam += CAM_PERIOD;
            int j = (k + 1) % HIST;
            ph = (float)(hh[j] + noise(2 * D2R));
            px = (float)(hx[j] + SENSOR_AHEAD_M * cos(hh[j]) + noise(0.003));
            py = (float)(hy[j] + SENSOR_AHEAD_M * sin(hh[j]) + noise(0.003));
            rx_t = (float)t;
        } else if (t >= next_cam) {
            next_cam += CAM_PERIOD;
        }
        float age = (float)(t - rx_t);
        bool ok = rx_t >= 0 && age < 0.5f;

        sx = x + SENSOR_AHEAD_M * cos(h), sy = y + SENSOR_AHEAD_M * sin(h);
        int32_t l, r;
        polar_step(&s, (float)(hypot(sx - CX, sy - CY) + noise(R_NOISE)), ok, px, py, ph, age, DT, &l, &r);

        double vl = l * M_PER_UNIT * (1.0 - SLIP), vr = r * M_PER_UNIT;
        double v = (vl + vr) / 2.0, w = (vr - vl) / (2.0 * HALF_TRACK_M);
        x += v * cos(h) * DT, y += v * sin(h) * DT, h += w * DT;
    }
    sx = x + SENSOR_AHEAD_M * cos(h), sy = y + SENSOR_AHEAD_M * sin(h);
    double err = hypot(sx - wx, sy - wy);
    radius_err = hypot(sx - CX, sy - CY) - c->rw;
    printf("r %.2f->%.2f  th %5.1f->%5.1f deg%s%s: %s in %4.1f s, S3 %3.0f mm from the waypoint (radius %+.0f mm)\n",
           c->r0, c->rw, c->th0, c->thw, drop_camera ? " (camera off 2 s)" : "", last ? " (go-to-point)" : "",
           polar_phase_name(s.phase), t, err * 1000.0, radius_err * 1000.0);
    assert(s.phase == POLAR_DONE);
    return err;
}

int main(void) {
    srand(1);
    const trip_t trips[] = {
        { 0.50, 20, 180, 1.20, 70 },   // outward, counterclockwise, starts facing the wrong way
        { 1.30, 80,   0, 0.40, 10 },   // inward, clockwise
        { 0.80, 45,  90, 0.81, 60 },   // same radius: arc only
        { 1.00, 30, -90, 1.40, 31 },   // radial only
        { 0.30, 60, 225, 1.00, 15 },
    };
    double worst = 0;
    for (unsigned i = 0; i < sizeof trips / sizeof trips[0]; i++) worst = fmax(worst, run(&trips[i], 0, 0));
    worst = fmax(worst, run(&trips[0], 1, 0));
    // Go-to-point with the camera only, from several start headings.
    const trip_t go[] = { { 0.90, 40, 0, 1.00, 45 }, { 1.00, 45, 200, 1.02, 47 }, { 0.50, 20, 90, 1.10, 60 }, { 1.10, 70, -90, 0.95, 30 } };
    double worst_go = 0;
    for (unsigned i = 0; i < sizeof go / sizeof go[0]; i++) worst_go = fmax(worst_go, run(&go[i], 0, 1));
    printf("Worst go-to-point error %.0f mm\n", worst_go * 1000.0);
    assert(worst_go < 0.02);
    printf("Worst error %.0f mm\n", worst * 1000.0);
    assert(worst < 0.05);
    return 0;
}
