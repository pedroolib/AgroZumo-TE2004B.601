#include "noise.h"
#include "noise_data.h"
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

void noise_init(noise_gen_t *g, float ref_ampl, float snr_db) {
    g->seed = 0x12345678u;
    g->pos = 0;
    g->ref_ampl = ref_ampl;
    g->snr_db = snr_db;
}

/* xorshift32: uniforme en (0, 1] */
static float uniforme(noise_gen_t *g) {
    uint32_t s = g->seed;
    s ^= s << 13;
    s ^= s >> 17;
    s ^= s << 5;
    g->seed = s;
    return ((float)(s >> 8) + 1.0f) / 16777216.0f;
}

/* Box-Muller: dos uniformes -> una gaussiana N(0, 1) */
float noise_gaussian(noise_gen_t *g) {
    float u1 = uniforme(g), u2 = uniforme(g);
    return sqrtf(-2.0f * logf(u1)) * cosf(2.0f * (float)M_PI * u2);
}

float noise_power(const noise_gen_t *g) {
    return 0.5f * g->ref_ampl * g->ref_ampl / powf(10.0f, g->snr_db / 10.0f);
}

void noise_add(noise_gen_t *g, float *x, int n) {
    float sigma = sqrtf(noise_power(g) / 3.0f);       /* un tercio para cada ruido */
    float k = sigma / NOISE_RMS;
    for (int i = 0; i < n; i++) {
        x[i] += sigma * noise_gaussian(g) + k * ((float)NOISE_1[g->pos] + (float)NOISE_2[g->pos]);
        if (++g->pos == NOISE_LEN) g->pos = 0;
    }
}
