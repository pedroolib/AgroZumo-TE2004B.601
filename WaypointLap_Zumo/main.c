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

// Two modes in one program:
//   button A          one lap of the 14 track waypoints (camera only)
//   clicked waypoint  drive S3 to the waypoint on the gradient board (line sensors, tools/waypoint_click.py)
//
// FreeRTOS SMP, three tasks on the two RP2040 cores:
//   core 0  SensorTask  (prio 3)  reads the line sensors every 10 ms (busy wait, up to 2.7 ms)
//           CanTask     (prio 2)  polls the MCP2515 every 1 ms, decodes the pose and the waypoint
//   core 1  ControlTask (prio 2)  waits for A or a click, runs the lap or the trip, motors, prints
// The sensor wait and the SPI traffic on core 0 run at the same time as the control math and the
// USB prints on core 1. The tasks share data only through queues of length 1: the writer uses
// xQueueOverwrite, so the reader always gets the latest value.

// CAN-ID database
//   0x100 LPdata,   DLC 6: D0-D1 = x in mm, D2-D3 = y in mm, D4-D5 = angle in degrees (int16, big-endian)
//   0x101 Waypoint, DLC 8: waypoint x, y in mm, white corner x, y in mm (int16, big-endian), camera frame
#define CAN_ID_LPDATA    0x100
#define CAN_DLC_LPDATA   6
#define CAN_ID_WAYPOINT  0x101
#define CAN_DLC_WAYPOINT 8

#define BUTTON_A_PIN    25     // shared with the yellow LED, reads low when pressed
#define LP_TIMEOUT_MS   500    // stop if no LPdata arrives for this long (marker lost or Pico off)
#define STEP_MS         10     // line sensor period = control period of the waypoint mode
#define CAN_POLL_MS     1
#define STATS_IDLE_MS   5000   // timing printout while the Zumo waits

static const float DEG = 3.14159265f / 180.0f;

// S3 reading (us) -> distance from the white corner (m), sorted by reading.
// PLACEHOLDER values. To calibrate: click a waypoint (so the Zumo knows the corner), put the
// Zumo on the board at several radii, and copy the "S3 raw" and "r_cam" values that this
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
typedef struct { uint16_t s3; uint64_t t_us; } sample_t;  // S3 reading (us) and when it ended
typedef struct { uint32_t n, sum_us, max_us; } stat_t;    // execution time of one task

static QueueHandle_t pose_q, wp_q, sensor_q;              // all of length 1
static stat_t st_sensor, st_can, st_control;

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
           "busy %.1f %% | core 1: control %lu steps avg %lu max %lu us, busy %.2f %% | one core: %.1f %%\n",
           win_s, (unsigned long)s.n, avg_us(s), (unsigned long)s.max_us,
           (unsigned long)c.n, avg_us(c), (unsigned long)c.max_us, core0,
           (unsigned long)k.n, avg_us(k), (unsigned long)k.max_us, core1, core0 + core1);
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
        sample_t smp = { raw[2], time_us_64() };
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
    while (true) {
        uint64_t t0 = time_us_64();
        can_frame_t rx;
        while (mcp2515_read_message(&rx)) {
            if (rx.id == CAN_ID_LPDATA && rx.dlc == CAN_DLC_LPDATA) {
                pose_t p;
                decode_pose(&rx, &p);
                xQueueOverwrite(pose_q, &p);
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

// Follows the route once. Returns the lap time in s.
static float run_lap(void) {
    xQueueReset(pose_q);   // drop a frame that is older than the start
    uint64_t t0 = time_us_64();
    bool waiting = false;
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
        if (o.reached >= 0)
            printf("Reached waypoint P%d at %.2f s\n", ROUTE[o.reached] + 1, t);
        if (o.lost) {
            motors_set_speeds(0, 0);
            printf("Lost the route: %.0f mm from the path at %.2f s. Lap stopped.\n",
                   o.cross_track_m * 1000.0f, t);
            return -1.0f;
        }
        if (o.done) {
            motors_set_speeds(0, 0);
            printf("Final waypoint P%d reached. LAP TIME %.2f s\n", ROUTE[ROUTE_LEN - 1] + 1, t);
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
    polar_t s;
    polar_start(&s, wp.cx, wp.cy, wp.wx, wp.wy, gray_to_radius(sample.s3, GRAY_CAL, N_CAL));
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
        polar_step(&s, gray_to_radius(sample.s3, GRAY_CAL, N_CAL), ok, s3_x(), s3_y(), pose.heading,
                   pose_age_s(), STEP_MS / 1000.0f, &l, &r);
        stat_add(&st_control, (uint32_t)(time_us_64() - c0));
        motors_set_speeds(l, r);
        if (++n % 10 == 0)   // 10 lines per second
            printf("t=%.2f %-6s S3=%u r=%.3f/%.3f theta=%.1f/%.1f%s L=%ld R=%ld\n",
                   seconds_since(t0), polar_phase_name(s.phase), sample.s3, s.r_f, s.r_w,
                   atan2f(s3_y() - wp.cy, s3_x() - wp.cx) / DEG, s.th_w / DEG,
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

        // Wait for button A or a clicked waypoint. Print the pose so you can place the Zumo
        // on the start waypoint, and the S3 reading to fill GRAY_CAL.
        const waypoint_t *start = &WAYPOINTS[ROUTE[0]];
        uint64_t next_print = time_us_64(), next_stats = time_us_64() + STATS_IDLE_MS * 1000ull;
        bool lap = false;
        while (true) {
            update_pose(pdMS_TO_TICKS(10));   // also paces this loop
            if (button_a_pressed()) { lap = true; break; }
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
                       "Last lap %.2f s. | S3 raw=%u r_sensor=%.3f", n, pose.x_mm, pose.y_mm, pose.angle,
                       hypotf(pose.x - start->x, pose.y - start->y) * 1000.0f, ROUTE[0] + 1, last_lap,
                       sample.s3, gray_to_radius(sample.s3, GRAY_CAL, N_CAL));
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
            last_lap = run_lap();
        } else {
            go_to_waypoint();
        }
        print_stats();   // timing of the run
        xQueueReset(wp_q);   // a click during the run does not start a trip right after it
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
