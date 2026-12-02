// Host test of the automatic gray calibration fit.
//   gcc -I. -I../AlphaAngle_Zumo test/test_calib.c calib.c ../AlphaAngle_Zumo/alpha.c -lm -o /tmp/test_calib && /tmp/test_calib
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "calib.h"

// Board model like the one measured on 2026-12-02: flat (about 177) up to 0.75 m, then growing.
static float model(float r) { return r < 0.75f ? 177.0f : 177.0f + 160.0f * (r - 0.75f) * (r - 0.75f) + 20.0f * (r - 0.75f); }

int main(void) {
    static cal_acc_t acc;
    srand(1);
    for (int i = 0; i < 20000; i++) {
        float r = 0.70f + 0.62f * rand() / (float)RAND_MAX;               // 0.70 to 1.32 m
        float noise = 3.0f * (rand() / (float)RAND_MAX - 0.5f);
        cal_add(&acc, r, (uint16_t)(model(r) + noise + 0.5f));
    }
    gray_cal_t cal[CAL_BINS];
    int n = cal_fit(&acc, cal);
    printf("%d points, %u samples\n", n, (unsigned)acc.total);
    assert(n >= 8);
    for (int i = 1; i < n; i++) {   // monotonic in both columns
        assert(cal[i].reading > cal[i - 1].reading);
        assert(cal[i].radius_m > cal[i - 1].radius_m);
    }
    assert(cal[0].radius_m > 0.74f);   // the flat zone is not in the table
    float worst = 0.0f;                // inverting the table gives the radius back
    for (float r = 0.95f; r <= 1.30f; r += 0.01f) {
        float e = fabsf(gray_to_radius((uint16_t)(model(r) + 0.5f), cal, n) - r);
        if (e > worst) worst = e;
    }
    printf("worst radius error from 0.95 to 1.30 m: %.1f mm\n", worst * 1000.0f);
    assert(worst < 0.02f);
    printf("all calibration checks passed\n");
    return 0;
}
