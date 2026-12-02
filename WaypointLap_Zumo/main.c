#include <stdio.h>
#include <math.h>
#include "pico/stdlib.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "mcp2515.h"
#include "motors.h"
#include "follow.h"
#include "waypoints.h"
#include "line_sensors.h"
#include "alpha.h"
#include "polar.h"

// Three ways to start, all in one program:
//   button A          one lap of the 14 track waypoints (camera only)
//   tone command      mission to crop field A or B: the lap route from the barn (P14), with a work stop
//                     at each waypoint of that field, and back to the barn (tone from the Pico 2 W microphone)
//   clicked waypoint  drive S3 to the waypoint on the gradient board (line sensors, tools/waypoint_click.py)
//
// FreeRTOS SMP, three tasks on the two RP2040 cores:
//   core 0  SensorTask  (prio 3)  reads the line sensors every 10 ms (busy wait, up to 2.7 ms)
//           CanTask     (prio 2)  polls the MCP2515 every 1 ms, decodes the pose and the waypoint
//   core 1  ControlTask (prio 2)  waits for A or a click, runs the lap or the trip, motors, prints
// The sensor wait and the SPI traffic on core 0 run at the same time as the control math and the
// USB prints on core 1. The tasks share data only through queues of length 1: the writer uses
// xQueueOverwrite, so the reader always gets the latest value.

// CAN-ID database (int16 and uint16 values are big-endian)
//   0x100 LPdata,   DLC 7: D0-D1 x in mm, D2-D3 y in mm, D4-D5 angle in degrees, D6 sequence number
//                   (DLC 6 without the sequence number is also accepted, from the older Pico firmware)
//   0x101 Waypoint, DLC 8: waypoint x, y in mm, white corner x, y in mm, camera frame
//   0x102 Tone,     DLC 4: D0 crop field (1 = A, 2 = B), D1-D2 tone amplitude, D3 sequence number
#define CAN_ID_LPDATA    0x100
#define CAN_ID_WAYPOINT  0x101
#define CAN_DLC_WAYPOINT 8
#define CAN_ID_TONE      0x102
#define CAN_DLC_TONE     4

#define BUTTON_A_PIN    25     // shared with the yellow LED, reads low when pressed
#define LP_TIMEOUT_MS   500    // stop if no LPdata arrives for this long (marker lost or Pico off)
#define STEP_MS         10     // line sensor period = control period of the waypoint mode
#define CAN_POLL_MS     1
#define STATS_IDLE_MS   5000   // timing printout while the Zumo waits
#define WORK_DWELL_MS   1500   // REQ-CAM-04: a work stop lasts this long ...
#define WORK_TOL_M      0.05f  // ... and counts only if every pose in it is this close to the waypoint
#define START_TOL_M     0.15f  // a tone mission starts only this close to the barn (P14)

// Crop fields: the waypoints (P numbers of the track drawing) where a mission stops to work.
// PLACEHOLDER: set them to the crop fields of the farm drawing.
static const int FIELD_A[] = { 3, 4 };
static const int FIELD_B[] = { 9, 10 };
typedef struct { char name; const int *p; int n; } field_t;
static const field_t FIELDS[2] = {
    { 'A', FIELD_A, (int)(sizeof FIELD_A / sizeof FIELD_A[0]) },
    { 'B', FIELD_B, (int)(sizeof FIELD_B / sizeof FIELD_B[0]) },
};

static const float DEG = 3.14159265f / 180.0f;

// Floor reading (us) -> distance from the white corner (m), sorted by reading.
// PLACEHOLDER values. To calibrate: click a waypoint (so the Zumo knows the corner), put the
// Zumo on the board at several radii, and copy the "floor raw" and "r_cam" values that this
// program prints while it waits.
#define GRAY_CAL_PLACEHOLDER 1
static const gray_cal_t GRAY_CAL[] = {
    {  40, 0.15f },
    {  60, 0.75f },
    {  80, 1.50f },
};
#define N_CAL ((int)(sizeof GRAY_CAL / sizeof GRAY_CAL[0]))

typedef struct { float x, y, heading; int16_t x_mm, y_mm, angle; uint64_t t_us; bool valid; } pose_t;
typedef struct { float wx, wy, cx, cy; } wp_t;            // waypoint and white corner, camera frame (m)
// REQ-LOC-09: the floor reading is the mean of S2, S3 and S4. They are 10 mm apart, so their
// radii differ by less than 10 mm, and the mean has less noise than S3 alone.
typedef struct { uint16_t floor; uint64_t t_us; } sample_t;  // floor reading (us) and when it ended
typedef struct { uint8_t field; uint16_t ampl; } tone_t;    // field 1 = A, 2 = B
typedef struct { uint32_t n, sum_us, max_us; } stat_t;    // execution time of one task

static QueueHandle_t pose_q, wp_q, sensor_q, tone_q;      // all of length 1
static stat_t st_sensor, st_can, st_control;
static volatile uint32_t can_lost;   // LPdata frames missing from the sequence numbers (written by CanTask)

// Owned by ControlTask: its latest copies of the queue data.
static pose_t pose;   // x and y at the turning center
static sample_t sample;
static wp_t wp;
static bool wp_valid;

// ---------------------------------------------------------------- execution time

static void stat_add(stat_t *s, uint32_t us) {
    taskENTER_CRITICAL();   // the reader runs on the other core
    s->n++;
    s->sum_us += us;
    if (us > s->max_us) s->max_us = us;
    taskEXIT_CRITICAL();
}

static stat_t stat_take(stat_t *s) {
    taskENTER_CRITICAL();
    stat_t out = *s;
    *s = (stat_t){ 0 };
    taskEXIT_CRITICAL();
    return out;
}

static unsigned long avg_us(stat_t s) { return s.n ? s.sum_us / s.n : 0; }

// Prints the execution time of each task since the last printout, and the busy time of each core.
// Control counts only follow_step or polar_step, not the prints.
static void print_stats(void) {
    static uint64_t last_us;
    uint64_t now = time_us_64();
    float pct = 100.0f / (float)(now - last_us);   // percent per us of the window
    float win_s = (now - last_us) / 1e6f;
    last_us = now;
    stat_t s = stat_take(&st_sensor), c = stat_take(&st_can), k = stat_take(&st_control);
    float core0 = (s.sum_us + c.sum_us) * pct, core1 = k.sum_us * pct;
    printf("Timing over %.1f s | core 0: sensor %lu reads avg %lu max %lu us, CAN %lu polls avg %lu max %lu us, "
           "busy %.1f %% | core 1: control %lu steps avg %lu max %lu us, busy %.2f %% | one core: %.1f %% "
           "| LPdata lost since start: %lu\n",
           win_s, (unsigned long)s.n, avg_us(s), (unsigned long)s.max_us,
           (unsigned long)c.n, avg_us(c), (unsigned long)c.max_us, core0,
           (unsigned long)k.n, avg_us(k), (unsigned long)k.max_us, core1, core0 + core1,
           (unsigned long)can_lost);
}

// ---------------------------------------------------------------- core 0 tasks

// Highest priority on core 0, so the CAN task cannot interrupt the timing of the sensor discharge.
static void SensorTask(void *arg) {
    (void)arg;
    TickType_t wake = xTaskGetTickCount();
    while (true) {
        uint16_t raw[5];
        uint64_t t0 = time_us_64();
        line_sensors_read(raw);
        sample_t smp = { (uint16_t)((raw[1] + raw[2] + raw[3]) / 3), time_us_64() };
        stat_add(&st_sensor, (uint32_t)(smp.t_us - t0));
        xQueueOverwrite(sensor_q, &smp);
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(STEP_MS));
    }
}

static int16_t get_int16(const uint8_t *src) {
    return (int16_t)(((uint16_t)src[0] << 8) | src[1]);
}

static void decode_pose(const can_frame_t *rx, pose_t *p) {
    p->x_mm = get_int16(&rx->data[0]);
    p->y_mm = get_int16(&rx->data[2]);
    p->angle = get_int16(&rx->data[4]);
    p->heading = (ANGLE_SIGN * p->angle + ANGLE_OFFSET_DEG) * DEG;
    // The waypoints hold turning-center positions, so move the marker position to the center.
    p->x = p->x_mm / 1000.0f + MARKER_OFFSET_M * cosf(p->heading);
    p->y = p->y_mm / 1000.0f + MARKER_OFFSET_M * sinf(p->heading);
    p->t_us = time_us_64();
    p->valid = true;
}

static void CanTask(void *arg) {
    (void)arg;
    uint64_t last_wp_us = 0;
    int last_pose_seq = -1, last_tone_seq = -1;
    while (true) {
        uint64_t t0 = time_us_64();
        can_frame_t rx;
        while (mcp2515_read_message(&rx)) {
            if (rx.id == CAN_ID_LPDATA && (rx.dlc == 6 || rx.dlc == 7)) {
                pose_t p;
                decode_pose(&rx, &p);
                xQueueOverwrite(pose_q, &p);
                if (rx.dlc == 7) {   // the Pico sends only fresh poses, so a gap in the sequence is a lost frame
                    int gap = last_pose_seq < 0 ? 0 : (rx.data[6] - last_pose_seq - 1) & 0xFF;
                    if (gap < 128) can_lost += gap;   // a larger gap is a Pico restart, not a loss
                    last_pose_seq = rx.data[6];
                }
            } else if (rx.id == CAN_ID_TONE && rx.dlc == CAN_DLC_TONE) {
                // The Pico repeats each command 5 times with the same sequence number.
                if (rx.data[3] != last_tone_seq && (rx.data[0] == 1 || rx.data[0] == 2)) {
                    tone_t t = { rx.data[0], (uint16_t)((rx.data[1] << 8) | rx.data[2]) };
                    xQueueOverwrite(tone_q, &t);
                }
                last_tone_seq = rx.data[3];
            } else if (rx.id == CAN_ID_WAYPOINT && rx.dlc == CAN_DLC_WAYPOINT) {
                wp_t w = { get_int16(&rx.data[0]) / 1000.0f, get_int16(&rx.data[2]) / 1000.0f,
                           get_int16(&rx.data[4]) / 1000.0f, get_int16(&rx.data[6]) / 1000.0f };
                // The Pico 2 W repeats each click 5 times, 100 ms apart. Only a pause starts a new trip.
                uint64_t now = time_us_64();
                if (last_wp_us == 0 || now - last_wp_us > 1000000) xQueueOverwrite(wp_q, &w);
                last_wp_us = now;
            }
        }
        stat_add(&st_can, (uint32_t)(time_us_64() - t0));
        vTaskDelay(pdMS_TO_TICKS(CAN_POLL_MS));
    }
}

// ---------------------------------------------------------------- core 1: control

// Takes a new pose from CanTask if one arrives within `wait`.
static bool update_pose(TickType_t wait) {
    return xQueueReceive(pose_q, &pose, wait) == pdTRUE;
}

static float pose_age_s(void) {
    return (time_us_64() - pose.t_us) / 1e6f;
}

static bool pose_fresh(void) {
    return pose.valid && pose_age_s() < LP_TIMEOUT_MS / 1000.0f;
}

// S3 position from the turning center.
static float s3_x(void) { return pose.x + SENSOR_AHEAD_M * cosf(pose.heading); }
static float s3_y(void) { return pose.y + SENSOR_AHEAD_M * sinf(pose.heading); }

static bool button_a_pressed(void) {
    return !gpio_get(BUTTON_A_PIN);
}

static void wait_button_release(void) {
    while (button_a_pressed()) vTaskDelay(pdMS_TO_TICKS(1));
    vTaskDelay(pdMS_TO_TICKS(300));   // let the hand leave the robot
}

static float seconds_since(uint64_t t0_us) {
    return (time_us_64() - t0_us) / 1e6f;
}

static bool in_field(const field_t *f, int p_number) {
    for (int i = 0; i < f->n; i++)
        if (f->p[i] == p_number) return true;
    return false;
}

// REQ-CAM-04: stop at a work waypoint for WORK_DWELL_MS. It counts as done only if every pose
// in that time is within WORK_TOL_M of the waypoint. Returns true when done.
static bool work_stop(int p_number) {
    motors_set_speeds(0, 0);
    follow_stopped();
    const waypoint_t *w = &WAYPOINTS[p_number - 1];
    uint64_t t0 = time_us_64();
    float worst = 0.0f;
    int n = 0;
    while (time_us_64() - t0 < WORK_DWELL_MS * 1000ull) {
        if (update_pose(pdMS_TO_TICKS(50))) {
            float d = hypotf(pose.x - w->x, pose.y - w->y);
            if (d > worst) worst = d;
            n++;
        }
    }
    bool ok = n >= 3 && worst <= WORK_TOL_M;   // at least 3 poses, so a lost marker does not count
    printf("Work at P%d: %s (%d poses, farthest %.0f mm, tolerance %.0f mm)\n", p_number,
           ok ? "done" : "NOT counted", n, worst * 1000.0f, WORK_TOL_M * 1000.0f);
    return ok;
}

// Follows the route once. With a crop field, stops to work at its waypoints (a mission).
// Returns the lap time in s, or -1 if the route was lost.
static float run_lap(const field_t *field) {
    xQueueReset(pose_q);   // drop a frame that is older than the start
    uint64_t t0 = time_us_64();
    bool waiting = false;
    int done_wp[ROUTE_MAX], n_done = 0;   // REQ-CAM-06: record of the completed work waypoints
    while (true) {
        if (!update_pose(pdMS_TO_TICKS(LP_TIMEOUT_MS))) {
            // Safety stop: without fresh LPdata the Zumo cannot know where it is.
            if (!waiting) {
                motors_set_speeds(0, 0);
                printf("No LPdata for %d ms. Motors stopped, waiting for data...\n", LP_TIMEOUT_MS);
                waiting = true;
            }
            continue;
        }
        waiting = false;
        uint64_t c0 = time_us_64();
        follow_out_t o;
        follow_step(pose.x, pose.y, pose.heading, &o);
        stat_add(&st_control, (uint32_t)(time_us_64() - c0));
        float t = seconds_since(t0);
        if (o.reached >= 0) {
            int p_number = ROUTE[o.reached] + 1;
            printf("Reached waypoint P%d at %.2f s\n", p_number, t);
            if (field && !o.done && in_field(field, p_number) && work_stop(p_number))
                done_wp[n_done++] = p_number;
            if (field && !o.done && in_field(field, p_number)) continue;   // the pose is old after the stop
        }
        if (o.lost) {
            motors_set_speeds(0, 0);
            printf("Lost the route: %.0f mm from the path at %.2f s. Lap stopped.\n",
                   o.cross_track_m * 1000.0f, t);
            return -1.0f;
        }
        if (o.done) {
            motors_set_speeds(0, 0);
            printf("Final waypoint P%d reached. LAP TIME %.2f s\n", ROUTE[ROUTE_LEN - 1] + 1, t);
            if (field) {
                printf("Mission to field %c done, back at the barn. Work waypoints completed: %d of %d (",
                       field->name, n_done, field->n);
                for (int i = 0; i < n_done; i++) printf(i ? ", P%d" : "P%d", done_wp[i]);
                printf(")\n");
            }
            return t;
        }
        motors_set_speeds(o.left, o.right);
        printf("t=%.2f x=%d y=%d a=%d | P%d->P%d err=%.0f mm | L=%ld R=%ld\n", t,
               pose.x_mm, pose.y_mm, pose.angle, ROUTE[o.section] + 1, ROUTE[o.section + 1] + 1,
               o.cross_track_m * 1000.0f, (long)o.left, (long)o.right);
    }
}

// Drives S3 to the clicked waypoint with the line sensors. Button A stops it.
// Each new S3 sample from SensorTask (every 10 ms) starts one control step.
static void go_to_waypoint(void) {
    const TickType_t sample_wait = pdMS_TO_TICKS(5 * STEP_MS);
    if (xQueueReceive(sensor_q, &sample, sample_wait) != pdTRUE) {
        printf("No line sensor sample. Trip not started.\n");
        return;
    }
    if (!gray_in_range(sample.floor, GRAY_CAL, N_CAL)) {
        printf("Floor reading %u is outside the calibrated range. Trip not started.\n", sample.floor);
        return;
    }
    polar_t s;
    polar_start(&s, wp.cx, wp.cy, wp.wx, wp.wy, gray_to_radius(sample.floor, GRAY_CAL, N_CAL));
    printf("Go: waypoint r=%.3f m theta=%.1f deg, radial leg ends at r=%.3f m\n",
           s.r_w, s.th_w / DEG, s.r_stop);

    uint64_t t0 = time_us_64();
    int n = 0;
    while (s.phase != POLAR_DONE && s.phase != POLAR_LOST) {
        if (button_a_pressed()) {
            motors_set_speeds(0, 0);
            printf("Stopped with button A.\n");
            wait_button_release();
            return;
        }
        if (xQueueReceive(sensor_q, &sample, sample_wait) != pdTRUE) {
            motors_set_speeds(0, 0);
            printf("No line sensor sample for %d ms. Stopped.\n", 5 * STEP_MS);
            return;
        }
        update_pose(0);
        bool ok = pose_fresh();
        int32_t l, r;
        uint64_t c0 = time_us_64();
        // REQ-LOC-12: an uncertain reading does not move the radius; the filtered value is kept.
        bool in_range = gray_in_range(sample.floor, GRAY_CAL, N_CAL);
        float r_meas = in_range ? gray_to_radius(sample.floor, GRAY_CAL, N_CAL) : s.r_f;
        polar_step(&s, r_meas, ok, s3_x(), s3_y(), pose.heading,
                   pose_age_s(), STEP_MS / 1000.0f, &l, &r);
        stat_add(&st_control, (uint32_t)(time_us_64() - c0));
        motors_set_speeds(l, r);
        if (++n % 10 == 0)   // 10 lines per second
            printf("t=%.2f %-6s floor=%u%s r=%.3f/%.3f theta=%.1f/%.1f%s L=%ld R=%ld\n",
                   seconds_since(t0), polar_phase_name(s.phase), sample.floor, in_range ? "" : " (out of range)",
                   s.r_f, s.r_w, atan2f(s3_y() - wp.cy, s3_x() - wp.cx) / DEG, s.th_w / DEG,
                   ok ? "" : " (no camera)", (long)l, (long)r);
    }
    motors_set_speeds(0, 0);
    if (s.phase == POLAR_LOST)
        printf("No camera pose for %.0f s. Stopped.\n", LOST_STOP_S);
    else
        printf("Waypoint reached in %.2f s. Camera: S3 is %.0f mm from the waypoint.\n",
               seconds_since(t0), hypotf(s3_x() - wp.wx, s3_y() - wp.wy) * 1000.0f);
}

static void ControlTask(void *arg) {
    (void)arg;
    float last_lap = 0.0f;
    while (true) {
        int n = follow_init(WAYPOINTS, ROUTE, ROUTE_LEN);
        if (n < 0) {
            printf("Waypoint table is not valid (first section must be straight, max %d points)\n",
                   PATH_MAX_PTS);
            vTaskDelay(pdMS_TO_TICKS(2000));
            continue;
        }

        // Wait for button A, a tone command or a clicked waypoint. Print the pose so you can place
        // the Zumo on the start waypoint, and the floor reading to fill GRAY_CAL.
        const waypoint_t *start = &WAYPOINTS[ROUTE[0]];
        uint64_t next_print = time_us_64(), next_stats = time_us_64() + STATS_IDLE_MS * 1000ull;
        bool lap = false;
        const field_t *field = NULL;
        while (true) {
            update_pose(pdMS_TO_TICKS(10));   // also paces this loop
            if (button_a_pressed()) { lap = true; break; }
            tone_t tone;
            if (xQueueReceive(tone_q, &tone, 0) == pdTRUE) {
                const field_t *f = &FIELDS[tone.field - 1];
                printf("Tone command: crop field %c (amplitude %u)\n", f->name, tone.ampl);
                float d = hypotf(pose.x - start->x, pose.y - start->y);
                if (!pose_fresh()) {
                    printf("No camera pose. Is the marker in view?\n");
                } else if (d > START_TOL_M) {
                    printf("The Zumo is %.0f mm from the barn (P%d). Put it there and play the tone again.\n",
                           d * 1000.0f, ROUTE[0] + 1);
                } else {
                    field = f;
                    lap = true;
                    break;
                }
            }
            if (xQueueReceive(wp_q, &wp, 0) == pdTRUE) {
                wp_valid = true;
                printf("New waypoint: r=%.3f m theta=%.1f deg (camera frame)\n",
                       hypotf(wp.wx - wp.cx, wp.wy - wp.cy), atan2f(wp.wy - wp.cy, wp.wx - wp.cx) / DEG);
                if (pose_fresh()) break;
                printf("Waypoint received, but no camera pose. Is the marker in view?\n");
            }
            uint64_t now = time_us_64();
            if (pose_fresh() && now >= next_print) {
                next_print = now + 500000;
                xQueuePeek(sensor_q, &sample, 0);
                printf("Ready (%d path points). Pose x=%d y=%d a=%d, %.0f mm from start P%d. "
                       "Last lap %.2f s. | floor raw=%u r_sensor=%.3f%s", n, pose.x_mm, pose.y_mm, pose.angle,
                       hypotf(pose.x - start->x, pose.y - start->y) * 1000.0f, ROUTE[0] + 1, last_lap,
                       sample.floor, gray_to_radius(sample.floor, GRAY_CAL, N_CAL),
                       gray_in_range(sample.floor, GRAY_CAL, N_CAL) ? "" : " (out of range)");
                if (wp_valid)
                    printf(" r_cam=%.3f", hypotf(s3_x() - wp.cx, s3_y() - wp.cy));
                printf(GRAY_CAL_PLACEHOLDER ? " (GRAY_CAL placeholder)\n" : "\n");
            }
            if (now >= next_stats) {
                next_stats = now + STATS_IDLE_MS * 1000ull;
                print_stats();
            }
        }

        print_stats();   // closes the idle window, so the next printout covers only the run
        if (lap) {
            wait_button_release();
            if (field) printf("Mission to crop field %c: barn -> work stops at the field -> barn\n", field->name);
            last_lap = run_lap(field);
        } else {
            go_to_waypoint();
        }
        print_stats();   // timing of the run
        xQueueReset(wp_q);     // a click or a tone during the run does not start a run right after it
        xQueueReset(tone_q);
    }
}

// ---------------------------------------------------------------- start

int main(void) {
    stdio_init_all();
    sleep_ms(3000);   // give the USB serial connection time to enumerate

    printf("\n--- Zumo (FreeRTOS SMP): button A = waypoint lap, clicked waypoint = gradient board ---\n");
    motors_init();
    motors_set_speeds(0, 0);
    line_sensors_init();
    gpio_init(BUTTON_A_PIN);
    gpio_set_dir(BUTTON_A_PIN, GPIO_IN);
    gpio_pull_up(BUTTON_A_PIN);

    mcp2515_init();
    while (!mcp2515_set_bitrate_500kbps_8mhz() || !mcp2515_set_mode(MCP2515_MODE_NORMAL)) {
        printf("MCP2515 not responding. Check: Pico powered (J5.8 in, switch ON), "
               "SPI wiring on GP0-GP3 and GP28. Retrying...\n");
        sleep_ms(1000);
        mcp2515_reset();
    }

    pose_q = xQueueCreate(1, sizeof(pose_t));
    wp_q = xQueueCreate(1, sizeof(wp_t));
    sensor_q = xQueueCreate(1, sizeof(sample_t));
    tone_q = xQueueCreate(1, sizeof(tone_t));

    TaskHandle_t sensor_h, can_h, control_h;
    xTaskCreate(SensorTask, "Sensor", 512, NULL, tskIDLE_PRIORITY + 3, &sensor_h);
    xTaskCreate(CanTask, "CAN", 512, NULL, tskIDLE_PRIORITY + 2, &can_h);
    xTaskCreate(ControlTask, "Control", 2048, NULL, tskIDLE_PRIORITY + 2, &control_h);
    vTaskCoreAffinitySet(sensor_h, 1 << 0);
    vTaskCoreAffinitySet(can_h, 1 << 0);
    vTaskCoreAffinitySet(control_h, 1 << 1);

    printf("Starting scheduler: Sensor and CAN on core 0, Control on core 1\n");
    vTaskStartScheduler();
    while (true) {}
}

// A stack overflow or a full heap stops the motors and halts the program.
void vApplicationStackOverflowHook(TaskHandle_t task, char *name) {
    (void)task;
    (void)name;
    motors_set_speeds(0, 0);
    while (true) {}
}

void vApplicationMallocFailedHook(void) {
    motors_set_speeds(0, 0);
    while (true) {}
}
