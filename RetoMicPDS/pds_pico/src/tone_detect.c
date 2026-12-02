#include "tone_detect.h"
#include <math.h>

const float TONE_FREQS[NUM_TONES] = { TONE_A_HZ, TONE_B_HZ };
const char *const TONE_NAMES[NUM_TONES] = { "CAMPO_A", "CAMPO_B" };

void tone_detector_init(tone_detector_t *d, float fs_hz) {
    for (int i = 0; i < NUM_TONES; i++) {
        goertzel_init(&d->bank[i], TONE_FREQS[i], fs_hz);
        d->ampl[i] = 0.0f;
    }
    d->rms = 0.0f;
    d->min_ampl = DET_MIN_AMPL;
    d->snr_db = -99.0f;
    d->snr_out_db = -99.0f;
    d->cal_left = 0;
    d->cal_max = 0.0f;
    d->candidate = CMD_NONE;
    d->run = 0;
    d->current = CMD_NONE;
}

static float snr_estimate_db(const float *x, int n, float p_tone) {
    float total = 0.0f;
    for (int i = 0; i < n; i++) total += x[i] * x[i];
    total /= (float)n;
    float p_noise = total - p_tone;
    if (p_noise < 1e-6f) p_noise = 1e-6f;
    return 10.0f * log10f(p_tone / p_noise + 1e-12f);
}

void tone_detector_calibrate(tone_detector_t *d, int blocks) {
    d->cal_left = blocks;
    d->cal_max = 0.0f;
    d->candidate = CMD_NONE;
    d->run = 0;
    d->current = CMD_NONE;
}

command_t tone_detector_process(tone_detector_t *d, const float *x, const float *raw, int n) {
    /* 1) Goertzel: un MAC por muestra por tono */
    for (int k = 0; k < NUM_TONES; k++) goertzel_reset(&d->bank[k]);
    float energy = 0.0f;
    for (int i = 0; i < n; i++) {
        float s = x[i];
        energy += s * s;
        for (int k = 0; k < NUM_TONES; k++) goertzel_step(&d->bank[k], s);
    }
    d->rms = sqrtf(energy / (float)n);

    /* 2) Tono con mayor amplitud */
    int best = 0;
    for (int k = 0; k < NUM_TONES; k++) {
        d->ampl[k] = goertzel_amplitude(&d->bank[k], n);
        if (d->ampl[k] > d->ampl[best]) best = k;
    }
    float second = 0.0f;
    for (int k = 0; k < NUM_TONES; k++)
        if (k != best && d->ampl[k] > second) second = d->ampl[k];

    /* SNR estimada: potencia del tono A^2/2 contra el resto de la potencia,
     * antes del filtro (raw) y despues (x). Su diferencia es la ganancia en SNR. */
    float p_tone = 0.5f * d->ampl[best] * d->ampl[best];
    d->snr_db     = snr_estimate_db(raw, n, p_tone);
    d->snr_out_db = snr_estimate_db(x, n, p_tone);

    /* Calibracion del umbral: no se decide nada mientras dura */
    if (d->cal_left > 0) {
        if (d->ampl[best] > d->cal_max) d->cal_max = d->ampl[best];
        if (--d->cal_left == 0) {
            d->min_ampl = DET_CAL_FACTOR * d->cal_max;
            if (d->min_ampl < DET_MIN_AMPL) d->min_ampl = DET_MIN_AMPL;
        }
        return CMD_NONE;
    }

    /* 3) Decision: umbral + SNR minima + dominancia sobre el otro tono */
    int winner = CMD_NONE;
    if (d->ampl[best] >= d->min_ampl && d->snr_db >= DET_MIN_SNR_DB &&
        d->ampl[best] >= DET_DOMINANCE * second)
        winner = best;

    /* 4) Duración mínima: DET_MIN_BLOCKS bloques consecutivos iguales */
    if (winner == d->candidate) {
        if (d->run < 1000) d->run++;
    } else {
        d->candidate = winner;
        d->run = 1;
    }
    if (d->run >= DET_MIN_BLOCKS) d->current = (command_t)d->candidate;

    return d->current;
}
