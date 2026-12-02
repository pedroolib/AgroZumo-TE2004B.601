/*
 * snr_curve.c — Curva de estres SNR (entregable 3): tasa de deteccion sin filtro,
 * con FIR y con IIR, usando el mismo codigo y el mismo ruido que el firmware.
 *   gcc -O2 -Isrc test/snr_curve.c src/goertzel.c src/tone_detect.c src/filters.c src/noise.c -lm -o snr_curve
 *   ./snr_curve > curva_snr.csv
 * El tono es sintetico: no incluye microfono ni bocina.
 */
#include <stdio.h>
#include <math.h>
#include "config.h"
#include "tone_detect.h"
#include "filters.h"
#include "noise.h"

#define ENSAYOS 400

int main(void) {
    static tone_detector_t d;
    static filter_bank_t fb;
    static float x[BLOCK_N], y[BLOCK_N];
    printf("snr_db,sin_filtro,fir,iir\n");
    for (int snr = 10; snr >= -15; snr -= 5) {
        printf("%d", snr);
        for (int mode = 0; mode < FILTER_MODES; mode++) {
            noise_gen_t ng;
            noise_init(&ng, 200.0f, (float)snr);
            tone_detector_init(&d, FS_HZ);
            filter_bank_init(&fb, FS_HZ, (filter_mode_t)mode);
            /* calibracion con puro ruido */
            tone_detector_calibrate(&d, DET_CAL_BLOCKS);
            for (int b = 0; b < DET_CAL_BLOCKS; b++) {
                for (int i = 0; i < BLOCK_N; i++) x[i] = 0.0f;
                noise_add(&ng, x, BLOCK_N);
                filter_bank_process(&fb, x, y, BLOCK_N);
                tone_detector_process(&d, y, x, BLOCK_N);
            }
            int ok = 0;
            for (int e = 0; e < ENSAYOS; e++) {
                int t = e % 2;
                float f0 = t ? TONE_B_HZ : TONE_A_HZ;
                filter_bank_set_mode(&fb, (filter_mode_t)mode);
                d.run = 0; d.candidate = CMD_NONE; d.current = CMD_NONE;
                command_t c = CMD_NONE;
                for (int b = 0; b <= DET_MIN_BLOCKS; b++) {
                    for (int i = 0; i < BLOCK_N; i++)
                        x[i] = 200.0f * sinf(6.2831853f * f0 * (float)(b * BLOCK_N + i) / FS_HZ);
                    noise_add(&ng, x, BLOCK_N);
                    filter_bank_process(&fb, x, y, BLOCK_N);
                    c = tone_detector_process(&d, y, x, BLOCK_N);
                }
                ok += (int)c == t;
            }
            printf(",%.1f", 100.0 * ok / ENSAYOS);
        }
        printf("\n");
    }
    return 0;
}
