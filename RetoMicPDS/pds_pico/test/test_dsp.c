/*
 * test_dsp.c — Verificación en PC (sin hardware) de Goertzel, FFT y detector.
 * Compilar:  gcc -O2 -Isrc test/test_dsp.c src/goertzel.c src/fft.c src/tone_detect.c src/filters.c src/noise.c -lm -o test_dsp
 */
#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include "config.h"
#include "goertzel.h"
#include "fft.h"
#include "tone_detect.h"
#include "filters.h"
#include "noise.h"

#define PI 3.14159265358979323846
static int fails = 0;
#define CHECK(cond, ...) do { if (cond) printf("  OK   "); else { printf("  FALLA "); fails++; } printf(__VA_ARGS__); printf("\n"); } while (0)

static void tone(float *x, int n, float f, float a, int off) {
    for (int i = 0; i < n; i++) x[i] = a * (float)sin(2 * PI * f * (i + off) / FS_HZ);
}

int main(void) {
    float x[FFT_N];

    printf("[1] Goertzel: amplitud en la frecuencia del tono\n");
    goertzel_t g;
    tone(x, BLOCK_N, TONE_A_HZ, 100.0f, 0);
    goertzel_init(&g, TONE_A_HZ, FS_HZ);
    goertzel_block(&g, x, BLOCK_N);
    float a = goertzel_amplitude(&g, BLOCK_N);
    CHECK(fabsf(a - 100.0f) < 1.0f, "A(1000 Hz) = %.2f (esperado 100)", a);
    goertzel_init(&g, TONE_B_HZ, FS_HZ);
    goertzel_block(&g, x, BLOCK_N);
    a = goertzel_amplitude(&g, BLOCK_N);
    CHECK(a < 1.0f, "A(%.0f Hz) con tono de 1000 Hz = %.3f (esperado ~0)", TONE_B_HZ, a);

    printf("[2] Goertzel vs DFT directa en el bin k = f*N/Fs\n");
    int k = (int)(TONE_B_HZ * BLOCK_N / FS_HZ);
    for (int i = 0; i < BLOCK_N; i++) x[i] = (float)(rand() % 2001 - 1000);
    double re = 0, im = 0;
    for (int i = 0; i < BLOCK_N; i++) { re += x[i] * cos(2 * PI * k * i / BLOCK_N); im -= x[i] * sin(2 * PI * k * i / BLOCK_N); }
    goertzel_init(&g, TONE_B_HZ, FS_HZ);
    float pg = goertzel_block(&g, x, BLOCK_N);
    double pd = re * re + im * im;
    CHECK(fabs(pg - pd) / pd < 1e-3, "|X(%d)|^2 Goertzel=%.4g DFT=%.4g", k, pg, pd);

    printf("[3] FFT: ventana de %d muestras (%.0f ms) con ceros hasta %d, pico y amplitud\n",
           BLOCK_N, 1000.0 * BLOCK_N / FS_HZ, FFT_N);
    static float tr[FFT_N / 2], ti[FFT_N / 2], w[BLOCK_N], re2[FFT_N], im2[FFT_N], db[FFT_N / 2];
    fft_t f;
    fft_init(&f, FFT_N, FFT_LOG2N, BLOCK_N, tr, ti, w);
    for (int i = 0; i < BLOCK_N; i++)
        x[i] = 2048.0f + 200.0f * (float)sin(2 * PI * TONE_B_HZ * i / FS_HZ);
    fft_spectrum_db(&f, x, re2, im2, db);
    int kmax = 1;
    for (int j = 1; j < FFT_N / 2; j++) if (db[j] > db[kmax]) kmax = j;
    float fpk = (float)kmax * FS_HZ / FFT_N;
    CHECK(fabsf(fpk - TONE_B_HZ) <= (float)FS_HZ / FFT_N, "pico en %.1f Hz (esperado %.0f)", fpk, TONE_B_HZ);
    CHECK(fabsf(db[kmax] - 20.0f * log10f(200.0f)) < 1.5f, "nivel pico %.1f dB (esperado %.1f, Hann scalloping < 1.5 dB)", db[kmax], 20 * log10f(200.0f));
    CHECK(db[0] < 0.0f, "DC removido: %.1f dB", db[0]);

    printf("[4] Detector: mapeo tono -> comando con duración mínima\n");
    tone_detector_t d;
    tone_detector_init(&d, FS_HZ);
    command_t c = CMD_NONE;
    int off = 0;
    for (int b = 0; b < DET_MIN_BLOCKS - 1; b++, off += BLOCK_N) { tone(x, BLOCK_N, TONE_B_HZ, 50, off); c = tone_detector_process(&d, x, x, BLOCK_N); }
    CHECK(c == CMD_NONE, "antes de %d bloques: sin comando", DET_MIN_BLOCKS);
    tone(x, BLOCK_N, TONE_B_HZ, 50, off); off += BLOCK_N;
    c = tone_detector_process(&d, x, x, BLOCK_N);
    CHECK(c == CMD_CAMPO_B, "%.0f Hz -> CAMPO_B (A=%.1f, B=%.1f)", TONE_B_HZ, d.ampl[0], d.ampl[1]);
    for (int b = 0; b < DET_MIN_BLOCKS; b++, off += BLOCK_N) { tone(x, BLOCK_N, TONE_A_HZ, 50, off); c = tone_detector_process(&d, x, x, BLOCK_N); }
    CHECK(c == CMD_CAMPO_A, "1000 Hz -> CAMPO_A");
    for (int b = 0; b < DET_MIN_BLOCKS; b++, off += BLOCK_N) {
        for (int i = 0; i < BLOCK_N; i++)
            x[i] = 50 * (float)(sin(2 * PI * TONE_A_HZ * (i + off) / FS_HZ) + sin(2 * PI * TONE_B_HZ * (i + off) / FS_HZ));
        c = tone_detector_process(&d, x, x, BLOCK_N);
    }
    CHECK(c == CMD_NONE, "ambos tonos iguales -> rechazado (ambiguo)");
    for (int b = 0; b < DET_MIN_BLOCKS; b++) { for (int i = 0; i < BLOCK_N; i++) x[i] = 0; c = tone_detector_process(&d, x, x, BLOCK_N); }
    CHECK(c == CMD_NONE, "silencio -> NINGUNO");
    const float f_mid = 0.5f * (TONE_A_HZ + TONE_B_HZ);
    for (int b = 0; b < DET_MIN_BLOCKS; b++, off += BLOCK_N) { tone(x, BLOCK_N, f_mid, 50, off); c = tone_detector_process(&d, x, x, BLOCK_N); }
    CHECK(c == CMD_NONE, "%.0f Hz (fuera de tonos) -> NINGUNO (A=%.2f, B=%.2f)", f_mid, d.ampl[0], d.ampl[1]);

    printf("[5] Filtros: ganancia medida en regimen permanente\n");
    static filter_bank_t fb;
    static float y[BLOCK_N];
    const float fr[] = { TONE_A_HZ, TONE_B_HZ, 300.0f, 1300.0f, 3000.0f };
    for (int mode = FILTER_FIR; mode <= FILTER_IIR; mode++) {
        for (int j = 0; j < 5; j++) {
            filter_bank_init(&fb, FS_HZ, (filter_mode_t)mode);
            for (int b = 0, o = 0; b < 5; b++, o += BLOCK_N) { tone(x, BLOCK_N, fr[j], 100, o); filter_bank_process(&fb, x, y, BLOCK_N); }
            double e = 0;
            for (int i = 0; i < BLOCK_N; i++) e += (double)y[i] * y[i];
            double gdb = 20 * log10(sqrt(2 * e / BLOCK_N) / 100.0 + 1e-12);
            if (j < 2) CHECK(fabs(gdb) < 0.5, "%s %.0f Hz: %.2f dB (paso)", FILTER_NAMES[mode], fr[j], gdb);
            else       CHECK(gdb < -20.0, "%s %.0f Hz: %.1f dB (rechazo)", FILTER_NAMES[mode], fr[j], gdb);
        }
    }
    int estables = 1;
    for (int k2 = 0; k2 < NUM_TONES; k2++)
        for (int i = 0; i < IIR_SECTIONS; i++) if (!(sqrtf(fb.sec[k2][i].a2) < 1.0f)) estables = 0;
    CHECK(estables, "IIR: todos los polos dentro del circulo unitario");

    printf("[6] Calibracion y SNR minima\n");
    tone_detector_init(&d, FS_HZ);
    tone_detector_calibrate(&d, DET_CAL_BLOCKS);
    for (int b = 0; b < DET_CAL_BLOCKS; b++) { for (int i = 0; i < BLOCK_N; i++) x[i] = (float)(rand() % 201 - 100); c = tone_detector_process(&d, x, x, BLOCK_N); }
    CHECK(d.cal_left == 0 && d.min_ampl > DET_MIN_AMPL, "umbral calibrado con ruido = %.1f", d.min_ampl);
    d.min_ampl = DET_MIN_AMPL;
    for (int b = 0; b < DET_MIN_BLOCKS; b++, off += BLOCK_N) {
        tone(x, BLOCK_N, TONE_A_HZ, 50, off);
        for (int i = 0; i < BLOCK_N; i++) y[i] = x[i] + (float)(rand() % 2001 - 1000);
        c = tone_detector_process(&d, x, y, BLOCK_N);
    }
    CHECK(c == CMD_NONE, "SNR %.1f dB < %.0f dB -> rechazado", d.snr_db, DET_MIN_SNR_DB);

    printf("[7] Ruido: AWGN y mezcla con NOISEX-92\n");
    noise_gen_t ng;
    noise_init(&ng, 200.0f, 0.0f);
    double sm = 0, sq = 0;
    for (int i = 0; i < 200000; i++) { double v = noise_gaussian(&ng); sm += v; sq += v * v; }
    CHECK(fabs(sm / 200000) < 0.02 && fabs(sq / 200000 - 1) < 0.02, "AWGN media %.4f, varianza %.4f", sm / 200000, sq / 200000);
    double pw = 0;
    for (int b = 0; b < 20; b++) {
        for (int i = 0; i < BLOCK_N; i++) x[i] = 0;
        noise_add(&ng, x, BLOCK_N);
        for (int i = 0; i < BLOCK_N; i++) pw += (double)x[i] * x[i];
    }
    double snr = 10 * log10(200.0 * 200.0 / 2 / (pw / (20.0 * BLOCK_N)));
    CHECK(fabs(snr) < 0.5, "SNR obtenida %.2f dB (pedida 0)", snr);

    printf("\n%s (%d fallas)\n", fails ? "HAY FALLAS" : "TODAS LAS PRUEBAS PASARON", fails);
    return fails != 0;
}
