#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "follow.h"   // HALF_TRACK_M, M_PER_UNIT, LATENCY_S

// Drives S3 (center line sensor) to a waypoint in polar coordinates around the white corner.
//   1. ALIGN   pivot to face away from the corner (or toward it), with the camera heading
//   2. RADIAL  drive straight until the line sensor reads the waypoint radius
//   3. TURN    pivot 90 degrees, to the tangent of the circle
//   4. ARC     follow the circle: the line sensor holds the radius, the camera says when to stop
// The line sensor controls the motion. The camera only gives the heading for the pivots and
// the angle where the arc ends. Without the camera, the radial leg and the arc keep going.

// Geometry and tuning. Speeds in m/s, angles in rad.
#define SENSOR_AHEAD_M   0.050f   // S3 in front of the turning center (measured 5 cm on 2026-12-02)
#define R_FILTER         0.2f     // low-pass gain for the sensor radius, per control step
#define V_RADIAL         0.15f    // top speed on the radial leg
#define V_ARC            0.12f    // top speed on the arc
#define V_MIN            0.04f    // speed near the end of a leg
#define K_SLOW           1.5f     // speed = K_SLOW * distance left, between V_MIN and the top speed
#define K_HEADING        3.0f     // radial leg: rad/s per rad of heading error
#define KP_ARC           12.0f    // arc: rad/s per m of radius error
#define KD_ARC           1.5f     // arc: rad/s per m/s of radius change
#define W_PIVOT          1.5f     // top spin speed, rad/s
#define W_PIVOT_MIN      0.4f     // lowest spin speed, rad/s
#define ALIGN_RAD        0.17f    // a pivot ends below this heading error (10 degrees)
#define REALIGN_RAD      0.44f    // on the radial leg, a heading error above this (25 degrees) goes back to the pivot
#define R_TOL_M          0.02f    // skip the radial leg below this radius error
#define ARC_TOL_M        0.02f    // skip the arc below this arc length
#define ARC_RESTART_M    0.06f    // on the arc, a radius error above this goes back to the radial leg (once per trip)
#define LOST_STOP_S      3.0f     // stop when the camera is silent for this long
#define MOTOR_MIN_CMD    1300.0f  // smallest motor command that moves the Zumo on the board (810 did not turn it, 2026-12-02)
#define STALL_RAD        0.05f    // a spin counts as stalled if the camera heading moves less than this (3 degrees) ...
#define STALL_S          0.4f     // ... in this time. Then the spin command grows by BOOST_STEP
#define BOOST_STEP       300.0f   // spinning in place needs more force than driving: 1300 drove but did not spin
#define BOOST_MAX        3700.0f  // the spin command stops growing at MOTOR_MIN_CMD + BOOST_MAX
#define V_GOTO           0.10f    // go-to-point: top speed (slow, so the tracks do not slip)
#define K_GOTO           1.5f     // go-to-point: S3 speed (m/s) per m of distance
#define GOTO_TOL_M       0.010f   // go-to-point: done when the camera puts S3 this close
#define FACE_RAD         1.0f     // go-to-point: farther than FACE_DIST_M and more off than this, spin first
#define FACE_DIST_M      0.10f

typedef enum { POLAR_ALIGN, POLAR_RADIAL, POLAR_TURN, POLAR_ARC, POLAR_FACE, POLAR_GOTO, POLAR_DONE, POLAR_LOST } polar_phase_t;

typedef struct {
    polar_phase_t phase;
    float cx, cy;         // white corner, camera frame (m)
    float r_w, th_w;      // waypoint: radius (m) and angle (rad) around the corner
    float r_stop;         // radial leg ends when S3 reads this radius
    float r_f;            // filtered sensor radius
    int out;              // radial leg: +1 away from the corner, -1 toward it
    int dir;              // arc: +1 counterclockwise, -1 clockwise
    float v, w;           // last command (m/s, rad/s), for the camera latency
    float lost_s;         // time without a camera pose
    float boost, ref_h, stall_s;   // extra spin command, heading at the last check, time without turning
    int restarts;                  // arc restarts in this trip
    float wx, wy;                  // go-to-point target, camera frame (m)
} polar_t;

// Waypoint and corner in the camera frame. r_meas = first sensor radius (m).
void polar_start(polar_t *s, float cx, float cy, float wx, float wy, float r_meas);

// Go-to-point with the camera only: spin to face the target if it is far and to the side, then drive
// S3 straight to it. S3 is SENSOR_AHEAD_M in front of the turning center, so v and w can move it in any
// direction: v = u . heading, w = (u x heading) / d, for the wanted S3 velocity u.
void polar_start_goto(polar_t *s, float wx, float wy);

// One control step.
//   r_meas   radius from the line sensor (m)
//   pose_ok  false when the camera pose is missing or too old
//   x, y     S3 position from the camera (m), heading in rad counterclockwise from +x
//   age_s    time since that pose arrived
void polar_step(polar_t *s, float r_meas, bool pose_ok, float x, float y, float heading,
                float age_s, float dt, int32_t *left, int32_t *right);

const char *polar_phase_name(polar_phase_t p);
