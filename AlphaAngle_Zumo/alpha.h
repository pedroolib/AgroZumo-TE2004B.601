#pragma once

#include <stdbool.h>
#include <stdint.h>

#define ALPHA_N_SENSORS   5

// Position of S1..S5 along the sensor line (m), S3 at 0. Measured in Stage 1 (ZumoReflectanceStage1):
// the outer sensors are farther apart than the inner ones.
static const float SENSOR_POS_M[ALPHA_N_SENSORS] = { -0.045f, -0.010f, 0.0f, 0.010f, 0.045f };

// Calibration point: raw reading of one line sensor at a known distance from the white corner.
typedef struct { uint16_t reading; float radius_m; } gray_cal_t;

// Converts a raw reading to the distance from the white corner (m).
// cal[] must be sorted by reading. Interpolates linearly and clamps at both ends.
float gray_to_radius(uint16_t reading, const gray_cal_t *cal, int n_cal);

// REQ-LOC-11 and 12: true when the reading is inside the calibrated range of the table.
// A reading outside it (or a sensor timeout) is uncertain, because gray_to_radius clamps it.
bool gray_in_range(uint16_t reading, const gray_cal_t *cal, int n_cal);

// Angle alpha (deg) between the sensor line S1..S5 and the tangent to the terrain arc at S3.
// r[i] = distance from the white corner to sensor S(i+1), and s_m[i] its position on the line, in m.
// Positive when S5 is farther from the corner than S1.
float alpha_from_radii(const float r[ALPHA_N_SENSORS], const float s_m[ALPHA_N_SENSORS]);
