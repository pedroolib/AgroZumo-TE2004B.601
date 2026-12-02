#include "calib.h"

void cal_add(cal_acc_t *a, float r_m, uint16_t floor) {
    int b = (int)((r_m - CAL_R0_M) / CAL_BIN_M);
    if (b < 0 || b >= CAL_BINS) return;
    a->sum[b] += floor;
    a->n[b]++;
    a->total++;
}

int cal_fit(const cal_acc_t *a, gray_cal_t *out) {
    // Isotonic regression (pool adjacent violators): walk the bins from the white corner outward,
    // and while the last block does not read higher than the one before, merge the two into
    // their weighted mean. Blocks less than one count apart also merge, so noise in the flat zone
    // does not split it. The result grows with the radius and uses every bin.
    float val[CAL_BINS], w[CAL_BINS], rw[CAL_BINS];   // block mean reading, samples, sum of radius * samples
    int m = 0;
    for (int b = 0; b < CAL_BINS; b++) {
        if (a->n[b] < CAL_MIN_N) continue;
        val[m] = a->sum[b] / (float)a->n[b];
        w[m] = (float)a->n[b];
        rw[m] = (CAL_R0_M + (b + 0.5f) * CAL_BIN_M) * w[m];
        m++;
        while (m >= 2 && val[m - 1] - val[m - 2] < 1.0f) {
            val[m - 2] = (val[m - 2] * w[m - 2] + val[m - 1] * w[m - 1]) / (w[m - 2] + w[m - 1]);
            w[m - 2] += w[m - 1];
            rw[m - 2] += rw[m - 1];
            m--;
        }
    }
    // The first block holds the lowest reading, which is the flat zone near the white corner: its
    // radius is not known from the reading, so it stays out of the table.
    int n = 0;
    for (int i = (m > 1) ? 1 : 0; i < m; i++) {
        uint16_t reading = (uint16_t)(val[i] + 0.5f);
        if (n > 0 && reading <= out[n - 1].reading) continue;   // rounding made two blocks equal
        out[n].reading = reading;
        out[n].radius_m = rw[i] / w[i];
        n++;
    }
    return n;
}
