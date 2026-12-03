#pragma once

#include <stdbool.h>
#include <stdint.h>

// One waypoint measured with the local positioning camera.
typedef struct {
    float x, y;        // position in m, camera frame
    float angle_deg;   // raw camera angle recorded at the waypoint (kept for the report)
    bool turn;         // true: the section from this waypoint to the next one is a turn (arc)
} waypoint_t;

// Path and controller tuning. Speeds are motor units (-6000..6000).
#define PATH_STEP_M     0.01f   // distance between two path points
#define PATH_MAX_PTS    2000    // 20 m of path
#define ROUTE_MAX       32
// Speed steps for the track (host test, real delay 150 to 250 ms). The turns stay at V_TURN = 1700,
// because 2000 made the Zumo weave after the first U-turn on the track.
//   before: 3500, accel 60, brake 35   -> 36.9 s, max error 15 mm (best track lap 36.3 s)
//   step 1: 4500, accel 100, brake 60  -> 32.5 to 33.0 s, 15 to 17 mm
//   step 2: 5000, accel 150, brake 80  -> 29.7 to 30.2 s, 16 to 20 mm
//   step 3: 6000, accel 200, brake 100 -> 27.7 to 28.4 s, 18 to 29 mm
#define V_STRAIGHT      5000    // speed on the straights (step 2, worked on the track on 2026-12-02, like step 1)
#define V_TURN          1700    // speed on the turns. On the track 1850 froze at times in the turns, and 2000 weaved after a U-turn
#define V_START         900     // speed at the first path point
#define ACCEL_PER_PT    150     // speed gain per cm of path
#define DECEL_PER_PT    80      // speed loss per cm of path before a turn
#define V_PIVOT         1300    // spin speed when the target is far to one side. 900 left the Zumo stopped
                                // mid-turn: spinning in place needs more force (polar.h, MOTOR_MIN_CMD)
#define PIVOT_DEG       70.0f   // spin in place above this heading error
#define PIVOT_STALL_RAD 0.05f   // a spin counts as stalled if the camera heading moves less than this (3 degrees) ...
#define PIVOT_STALL_POSES 4     // ... in this many poses (0.4 s). Then the spin command grows by PIVOT_BOOST_STEP
#define PIVOT_BOOST_STEP 300
#define PIVOT_BOOST_MAX 3700    // the spin command stops growing at V_PIVOT + PIVOT_BOOST_MAX
#define LOOKAHEAD_PTS   9       // pure pursuit look-ahead at V_TURN, in path points (cm)
#define LOOKAHEAD_MAX_PTS 16    // look-ahead at V_STRAIGHT. A short look-ahead at high speed makes the Zumo weave
#define SEARCH_PTS      25      // how far ahead to look for the closest path point
#define FINISH_PTS      2       // stop this many points before the final waypoint
#define LOST_M          0.10f   // stop the lap if the tractor is this far from the path
#define HALF_TRACK_M    0.045f  // half the distance between the Zumo tracks
#define K_TURN          1.15f   // > 1 turns harder, to make up for track slip
#define LATENCY_S       0.15f   // camera pose age when it reaches the Zumo (frame_age_ms + CAN)
#define POSE_AVG_N      1       // camera poses in the moving average of the control (1 = off). The average
                                // adds delay: in the host test 2 poses raised the max error from 15 to 26 mm,
                                // 3 poses to 48 mm, and on the track 2 poses made the Zumo weave (2026-12-02).
#define CAMERA_PERIOD_S 0.1f    // time between two poses (the Pico sent 10 per second on 2026-12-02)
#define M_PER_UNIT      (0.5f / 6000.0f)   // track speed per motor unit, measure it (README)

typedef struct {
    int32_t left, right;   // motor commands
    int section;           // route index where the current section starts
    int reached;           // route index of the waypoint reached at this check, or -1
    bool done;             // true when the tractor is at the final waypoint
    bool lost;             // true when the tractor is more than LOST_M from the path
     float cross_track_m;   // distance from the tractor to the path
} follow_out_t;

// Builds the path through wp[route[0]], wp[route[1]], ... and resets the progress.
// Straight sections are lines. Turn sections are circle arcs that start tangent to
// the previous section, so the tractor stays on the track. The first section must be straight.
// Returns the number of path points, or -1 if the table is not valid.
int follow_init(const waypoint_t *wp, const int *route, int route_len);

// One check: camera pose in, motor commands out. heading is in rad, counterclockwise from +x.
void follow_step(float x, float y, float heading, follow_out_t *out);

// Call after the motors stop outside follow_step (a work stop), so the delay compensation
// and the pose average do not assume the old motion.
void follow_stopped(void);

// Path points, for the host test.
int follow_path(const float **x, const float **y);
