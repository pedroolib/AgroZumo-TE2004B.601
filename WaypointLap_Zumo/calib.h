#pragma once

#include <stdint.h>
#include "alpha.h"   // gray_cal_t

// Automatic gray calibration (REQ-LOC-07, REQ-LOC-08): pairs of floor reading and camera radius,
// collected all over the board, are averaged in radius bins and turned into a GRAY_CAL table.
#define CAL_R0_M    0.70f   // first bin
#define CAL_BIN_M   0.02f   // bin width
#define CAL_BINS    40      // 0.70 to 1.50 m
#define CAL_MIN_N   5       // a bin needs this many samples to count
#define CAL_OUTLIER_M 0.15f // a sample this far from the table in use is dropped (sensor off the board)

typedef struct { float sum[CAL_BINS]; uint32_t n[CAL_BINS]; uint32_t total; } cal_acc_t;

void cal_add(cal_acc_t *a, float r_m, uint16_t floor);

// Writes the table, sorted by reading, into out (at most CAL_BINS points) and returns its length.
// Only the part where the reading grows with the radius is kept: closer to the white corner the
// board gives the same reading, and a table must be monotonic to invert it.
int cal_fit(const cal_acc_t *a, gray_cal_t *out);
