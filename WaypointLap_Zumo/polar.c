#include <math.h>
#include "polar.h"

static const float PI = 3.14159265f;

static float wrap(float a) { return atan2f(sinf(a), cosf(a)); }
static float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }

const char *polar_phase_name(polar_phase_t p) {
    static const char *names[] = { "ALIGN", "RADIAL", "TURN", "ARC", "FACE", "GOTO", "DONE", "LOST" };
    return names[p];
}

void polar_start(polar_t *s, float cx, float cy, float wx, float wy, float r_meas) {
    *s = (polar_t){ .phase = POLAR_ALIGN, .cx = cx, .cy = cy,
                    .r_w = hypotf(wx - cx, wy - cy), .th_w = atan2f(wy - cy, wx - cx), .r_f = r_meas };
    s->out = r_meas < s->r_w ? 1 : -1;
    // After the 90-degree pivot, S3 must sit on r_w. The turning center is then on
    // rc = sqrt(r_w^2 - d^2), and before the pivot S3 is d ahead of it, along the radius.
    float rc = sqrtf(fmaxf(s->r_w * s->r_w - SENSOR_AHEAD_M * SENSOR_AHEAD_M, 0.0f));
    s->r_stop = rc + s->out * SENSOR_AHEAD_M;
    if (fabsf(r_meas - s->r_w) < R_TOL_M) s->phase = POLAR_TURN;
}

void polar_start_goto(polar_t *s, float wx, float wy) {
    *s = (polar_t){ .phase = POLAR_FACE, .wx = wx, .wy = wy };
}

// Spins toward a heading error (rad). Returns true when the error is small.
static bool pivot(polar_t *s, float err) {
    s->v = 0.0f;
    if (fabsf(err) < ALIGN_RAD) {
        s->w = 0.0f;
        return true;
    }
    s->w = clampf(2.0f * err, -W_PIVOT, W_PIVOT);
    if (fabsf(s->w) < W_PIVOT_MIN) s->w = copysignf(W_PIVOT_MIN, err);
    return false;
}

static void stop(polar_t *s, polar_phase_t next) {
    s->v = s->w = 0.0f;
    s->phase = next;
}

void polar_step(polar_t *s, float r_meas, bool pose_ok, float x, float y, float heading,
                float age_s, float dt, int32_t *left, int32_t *right) {
    float r_prev = s->r_f;
    s->r_f += R_FILTER * (r_meas - s->r_f);
    float dr_dt = (s->r_f - r_prev) / dt;

    // Move the old camera pose forward with the last command, like follow.c does.
    float th = 0.0f, hd = heading, px = x, py = y;
    if (pose_ok) {
        float t = age_s + LATENCY_S;
        float hm = heading + s->w * t / 2.0f;
        hd = heading + s->w * t;
        px = x + s->v * t * cosf(hm);
        py = y + s->v * t * sinf(hm);
        th = atan2f(py - s->cy, px - s->cx);
        s->lost_s = 0.0f;
    } else if (s->phase != POLAR_DONE && (s->lost_s += dt) > LOST_STOP_S) {
        stop(s, POLAR_LOST);
    }

    // Stall boost for the spins: if the camera heading does not move, push harder, step by step.
    // The board decides how much force a spin needs, so there is no fixed value to tune.
    if ((s->phase == POLAR_ALIGN || s->phase == POLAR_TURN || s->phase == POLAR_FACE) && pose_ok) {
        if (fabsf(wrap(heading - s->ref_h)) > STALL_RAD) {   // it turns: lower the boost one step
            s->ref_h = heading;
            s->stall_s = 0.0f;
            s->boost = fmaxf(s->boost - BOOST_STEP, 0.0f);
        } else if ((s->stall_s += dt) > STALL_S) {
            s->boost = fminf(s->boost + BOOST_STEP, BOOST_MAX);
            s->stall_s = 0.0f;
        }
    } else {
        s->boost = s->stall_s = 0.0f;
        s->ref_h = heading;
    }

    switch (s->phase) {
    // The spins use the camera heading itself, not the prediction: on a board with high friction the
    // Zumo spins slower than its command, and the prediction ended the spins too early.
    case POLAR_ALIGN:
        if (!pose_ok) { s->v = s->w = 0.0f; break; }
        if (pivot(s, wrap(th + (s->out > 0 ? 0.0f : PI) - heading))) s->phase = POLAR_RADIAL;
        break;

    case POLAR_RADIAL: {
        float left_m = s->out * (s->r_stop - s->r_f);
        if (left_m <= 0.0f) { stop(s, POLAR_TURN); break; }
        s->v = clampf(K_SLOW * left_m, V_MIN, V_RADIAL);
        float err = pose_ok ? wrap(th + (s->out > 0 ? 0.0f : PI) - hd) : 0.0f;   // no pose: straight
        if (fabsf(err) > REALIGN_RAD) { stop(s, POLAR_ALIGN); break; }   // too far off: spin in place again
        // Both tracks forward: with one track backward at low speed the Zumo neither turns nor drives.
        s->w = clampf(K_HEADING * err, -s->v / HALF_TRACK_M, s->v / HALF_TRACK_M);
        break;
    }

    case POLAR_TURN: {
        if (!pose_ok) { s->v = s->w = 0.0f; break; }
        float dth = wrap(s->th_w - th);
        if (fabsf(dth) * s->r_w < ARC_TOL_M) { stop(s, POLAR_DONE); break; }
        s->dir = dth > 0.0f ? 1 : -1;
        if (pivot(s, wrap(th + s->dir * PI / 2.0f - heading))) s->phase = POLAR_ARC;
        break;
    }

    case POLAR_ARC: {
        float left_m = 1.0f;   // no pose: keep the top speed and hold the circle
        if (pose_ok) {
            left_m = s->dir * wrap(s->th_w - th) * s->r_w;
            if (left_m <= 0.0f) { stop(s, POLAR_DONE); break; }
        }
        // Too far off the circle: back to the radial leg. Only once, because the floor reading varies
        // a few cm with the direction, and a second restart can end in a loop of spins.
        if (s->restarts == 0 && fabsf(s->r_f - s->r_w) > ARC_RESTART_M) {
            s->restarts++;
            s->out = s->r_f < s->r_w ? 1 : -1;
            float rc0 = sqrtf(fmaxf(s->r_w * s->r_w - SENSOR_AHEAD_M * SENSOR_AHEAD_M, 0.0f));
            s->r_stop = rc0 + s->out * SENSOR_AHEAD_M;
            stop(s, POLAR_ALIGN);
            break;
        }
        s->v = clampf(K_SLOW * left_m, V_MIN, V_ARC);
        // Feed forward the circle of the turning center, then steer on the radius error.
        // Counterclockwise, the corner is on the left: too far out means turn left (w > 0).
        float rc = s->r_w > SENSOR_AHEAD_M ? sqrtf(s->r_w * s->r_w - SENSOR_AHEAD_M * SENSOR_AHEAD_M) : s->r_w;
        s->w = s->dir * (s->v / rc + KP_ARC * (s->r_f - s->r_w) + KD_ARC * dr_dt);
        s->w = clampf(s->w, -s->v / HALF_TRACK_M, s->v / HALF_TRACK_M);   // both tracks forward, as on the radial leg
        break;
    }

    case POLAR_FACE: {   // raw camera heading, like the other spins
        if (!pose_ok) { s->v = s->w = 0.0f; break; }
        float dist = hypotf(s->wx - x, s->wy - y);
        if (dist < GOTO_TOL_M) { stop(s, POLAR_DONE); break; }
        if (dist < FACE_DIST_M || pivot(s, wrap(atan2f(s->wy - y, s->wx - x) - heading))) stop(s, POLAR_GOTO);
        break;
    }

    case POLAR_GOTO: {
        if (!pose_ok) { s->v = s->w = 0.0f; break; }   // wait for the camera
        float dx = s->wx - px, dy = s->wy - py, dist = hypotf(dx, dy);
        if (dist < GOTO_TOL_M) { stop(s, POLAR_DONE); break; }
        if (dist > FACE_DIST_M && fabsf(wrap(atan2f(dy, dx) - hd)) > FACE_RAD) { stop(s, POLAR_FACE); break; }
        float k = fminf(K_GOTO, V_GOTO / dist);   // S3 speed toward the target, at most V_GOTO
        float ux = k * dx, uy = k * dy;
        s->v = ux * cosf(hd) + uy * sinf(hd);
        s->w = clampf((uy * cosf(hd) - ux * sinf(hd)) / SENSOR_AHEAD_M, -W_PIVOT, W_PIVOT);
        break;
    }

    default:
        s->v = s->w = 0.0f;
    }

    // Below MOTOR_MIN_CMD the motors do not move the Zumo on the board, so scale v and w up to it.
    // The ratio stays, so the path keeps its shape, and the latency prediction uses the real motion.
    float m = fmaxf(fabsf(s->v - s->w * HALF_TRACK_M), fabsf(s->v + s->w * HALF_TRACK_M)) / M_PER_UNIT;
    float min_cmd = MOTOR_MIN_CMD + s->boost;
    if (m > 1.0f && m < min_cmd) {
        s->v *= min_cmd / m;
        s->w *= min_cmd / m;
    }
    *left = (int32_t)((s->v - s->w * HALF_TRACK_M) / M_PER_UNIT);
    *right = (int32_t)((s->v + s->w * HALF_TRACK_M) / M_PER_UNIT);
}
