/*
 * main.c — Reto TE2004B, módulo PDS. Fase 1: adquisición limpia + Goertzel + FFT.
 *
 * Flujo por ventana de 100 ms (1600 muestras):
 *   DMA (ADC @16 kHz) -> bloque uint16 -> quitar DC -> [ruido] -> filtro FIR/IIR -> Goertzel -> decisión
 *                                                   \-> FFT 2048 con ceros (diagnóstico)
 *
 * Protocolo por USB-serial (115200, el valor no importa en CDC):
 *   Comandos (1 carácter): h ayuda | g Goertzel on/off | f FFT on/off |
 *                          r volcado crudo | t tiempos | c calibrar sin tono
 *               m cambiar filtro | k coeficientes | n ruido | + - SNR | a referencia
 *   Salida (líneas CSV con prefijo):
 *     DET,<comando>                         cambio de comando detectado
 *     G,<bloque>,<A_1000>,<A_1600>,<rms>,<cmd>   amplitudes por bloque
 *     F,<fs>,<n>,<us>,<dB*10 x n/2>          espectro FFT de la senal filtrada
 *     FC,<fs>,<n>,<us>,<dB*10 x n/2>         espectro FFT de la senal sin filtrar
 *     R,<fs>,<n>,<muestras x n>              una ventana cruda de 12 bits (n = BLOCK_N)
 *     S,...                                 estadísticas de tiempo real y Fs medida
 */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "pico/stdlib.h"

#include "config.h"
#include "adc_capture.h"
#include "tone_detect.h"
#include "fft.h"
#include "filters.h"
#include "noise.h"

/* ---- Estado global ---- */
static tone_detector_t det;
static float xblk[BLOCK_N], yblk[BLOCK_N];
static filter_bank_t filt;
static noise_gen_t noise;
static bool noise_on = false;

static fft_t fft;
static float fft_tw_re[FFT_N / 2], fft_tw_im[FFT_N / 2], fft_win[BLOCK_N];
static float fft_re[FFT_N], fft_im[FFT_N], fft_db[FFT_N / 2];

static bool stream_goertzel = false;
static bool stream_fft = false;
static bool want_raw = false;
static uint32_t filt_us_max = 0, filt_us_sum = 0;

static uint32_t proc_us_max = 0, proc_us_sum = 0, proc_count = 0;
static uint32_t fft_us_last = 0;
static uint32_t last_fft_ms = 0;
#define FFT_PERIOD_MS 500   /* dos espectros por periodo: contaminada y filtrada */

static void print_help(void) {
    printf("\n=== PDS Pico 2W | Fs=%u Hz | N=%d (%.0f ms) | tonos: %.0f Hz (A), %.0f Hz (B) ===\n",
           FS_HZ, BLOCK_N, 1000.0f * BLOCK_N / FS_HZ, TONE_A_HZ, TONE_B_HZ);
    printf("h ayuda | g Goertzel on/off | f FFT on/off | r volcado crudo | t tiempos | c calibrar sin tono | m cambiar filtro | k coeficientes\n");
    printf("n ruido on/off | + - SNR del ruido | a usar el tono actual como referencia\n");
    printf("filtro=%s\n", FILTER_NAMES[filt.mode]);
}

static void reset_proc_stats(void) {
    filt_us_max = filt_us_sum = 0;
    proc_us_max = proc_us_sum = proc_count = 0;
}

static void print_stats(void) {
    adc_stats_t s;
    adc_capture_get_stats(&s);
    float avg = proc_count ? (float)proc_us_sum / proc_count : 0.0f;
    printf("S,fs_medida=%.3f,fs_nominal=%u,error_ppm=%.1f,"
           "bloques=%lu,overruns=%lu,periodo_us=[%lu..%lu] (ideal %u),"
           "goertzel_us_prom=%.1f,max=%lu,us_por_muestra=%.3f,presupuesto_us=%u,"
           "carga_cpu=%.2f%%,fft_us=%lu,umbral=%.1f\n",
           s.fs_measured_hz, FS_HZ, 1e6f * (s.fs_measured_hz - FS_HZ) / FS_HZ,
           (unsigned long)s.blocks, (unsigned long)s.overruns,
           (unsigned long)s.period_min_us, (unsigned long)s.period_max_us,
           (unsigned)(1000000u * BLOCK_N / FS_HZ),
           avg, (unsigned long)proc_us_max, avg / BLOCK_N,
           (unsigned)(1000000u * BLOCK_N / FS_HZ),
           100.0f * avg / (1000000.0f * BLOCK_N / FS_HZ),
           (unsigned long)fft_us_last, det.min_ampl);
    printf("S2,filtro=%s,filtro_us_prom=%.1f,max=%lu,us_por_muestra=%.3f,mac_por_muestra=%d,carga_cpu=%.2f%%,ram_bytes=%u,snr_antes=%.1f,snr_despues=%.1f\n",
           FILTER_NAMES[filt.mode], proc_count ? (float)filt_us_sum / proc_count : 0.0f,
           (unsigned long)filt_us_max,
           proc_count ? (float)filt_us_sum / proc_count / BLOCK_N : 0.0f,
           filt.mode == FILTER_FIR ? FIR_ORDER / 2 + 1 :
           filt.mode == FILTER_IIR ? NUM_TONES * IIR_SECTIONS * 5 : 0,
           proc_count ? 100.0f * filt_us_sum / proc_count / (1000000.0f * BLOCK_N / FS_HZ) : 0.0f,
           (unsigned)(filt.mode == FILTER_FIR ? sizeof filt.h + sizeof filt.buf :
                      filt.mode == FILTER_IIR ? sizeof filt.sec : 0),
           det.snr_db, det.snr_out_db);
    adc_capture_reset_stats();
    reset_proc_stats();
}

static void print_coefficients(void) {
    printf("FIR,M=%d", FIR_ORDER);
    for (int i = 0; i < FIR_TAPS; i++) printf(",%.9g", filt.h[i]);
    printf("\n");
    for (int k = 0; k < NUM_TONES; k++)
        for (int i = 0; i < IIR_SECTIONS; i++) {
            const biquad_t *s = &filt.sec[k][i];
            printf("IIR,%s,sec%d,b=[%.9g %.9g %.9g],a=[1 %.9g %.9g],|polo|=%.6f\n",
                   TONE_NAMES[k], i + 1, s->b0, s->b1, s->b2, s->a1, s->a2, sqrtf(s->a2));
        }
}

static void print_noise(void) {
    printf("RUIDO,%s,snr_pedida=%.0f dB,amplitud_ref=%.1f,rms_ruido=%.1f\n",
           noise_on ? "ON (AWGN + 2 NOISEX-92)" : "OFF", noise.snr_db, noise.ref_ampl,
           sqrtf(noise_power(&noise)));
}

static void handle_input(void) {
    int c = getchar_timeout_us(0);
    if (c == PICO_ERROR_TIMEOUT) return;
    switch (c) {
        case 'h': print_help(); break;
        case 'g': stream_goertzel = !stream_goertzel; break;
        case 'f': stream_fft = !stream_fft; break;
        case 'r': want_raw = true; break;
        case 't': print_stats(); break;
        case 'c':
            tone_detector_calibrate(&det, DET_CAL_BLOCKS);
            printf("CAL,inicio (1 s sin tono)\n");
            break;
        case 'm':
            filter_bank_set_mode(&filt, (filter_mode_t)((filt.mode + 1) % FILTER_MODES));
            tone_detector_calibrate(&det, DET_CAL_BLOCKS);   /* el piso de ruido cambia */
            reset_proc_stats();   /* los tiempos del filtro anterior no cuentan para el nuevo */
            printf("FILTRO,%s (recalibrando, 1 s sin tono)\n", FILTER_NAMES[filt.mode]);
            break;
        case 'k': print_coefficients(); break;
        case 'n':
            noise_on = !noise_on;
            print_noise();
            break;
        case '+':
        case '-':
            noise.snr_db += c == '+' ? NOISE_SNR_STEP_DB : -NOISE_SNR_STEP_DB;
            if (noise.snr_db > NOISE_SNR_MAX_DB) noise.snr_db = NOISE_SNR_MAX_DB;
            if (noise.snr_db < NOISE_SNR_MIN_DB) noise.snr_db = NOISE_SNR_MIN_DB;
            print_noise();
            break;
        case 'a': {   /* tono limpio sonando: su amplitud define la SNR */
            float a = det.ampl[0] > det.ampl[1] ? det.ampl[0] : det.ampl[1];
            if (!noise_on && a >= DET_MIN_AMPL) noise.ref_ampl = a;
            else printf("RUIDO,referencia sin cambio: apaga el ruido y reproduce un tono limpio\n");
            print_noise();
            break;
        }
        default: break;
    }
}

/* tag "F": senal que entra a Goertzel (filtrada). tag "FC": senal contaminada sin filtrar. */
static void emit_fft(const char *tag, const float *x) {
    uint32_t t0 = time_us_32();
    fft_spectrum_db(&fft, x, fft_re, fft_im, fft_db);
    fft_us_last = time_us_32() - t0;

    printf("%s,%u,%d,%lu", tag, FS_HZ, FFT_N, (unsigned long)fft_us_last);
    for (int k = 0; k < FFT_N / 2; k++) printf(",%d", (int)(fft_db[k] * 10.0f));
    printf("\n");
}

static void emit_raw(const uint16_t *b) {
    printf("R,%u,%d", FS_HZ, BLOCK_N);
    for (int i = 0; i < BLOCK_N; i++) printf(",%u", b[i]);
    printf("\n");
}

static void process_block(const uint16_t *b) {
    /* Quitar DC (el MAX4466 está polarizado a VCC/2 ~ 2048 cuentas) */
    float mean = 0.0f;
    for (int i = 0; i < BLOCK_N; i++) mean += b[i];
    mean /= BLOCK_N;
    for (int i = 0; i < BLOCK_N; i++) xblk[i] = (float)b[i] - mean;

    /* Ruido sobre la senal capturada, antes del filtro */
    if (noise_on) noise_add(&noise, xblk, BLOCK_N);

    /* Filtro FIR / IIR / ninguno, cronometrado aparte */
    uint32_t f0 = time_us_32();
    filter_bank_process(&filt, xblk, yblk, BLOCK_N);
    uint32_t fdt = time_us_32() - f0;
    if (fdt > filt_us_max) filt_us_max = fdt;
    filt_us_sum += fdt;

    /* Goertzel + decisión, cronometrado */
    bool calibrando = det.cal_left > 0;
    uint32_t t0 = time_us_32();
    command_t prev = det.current;
    command_t cmd = tone_detector_process(&det, yblk, xblk, BLOCK_N);
    uint32_t dt = time_us_32() - t0;
    if (dt > proc_us_max) proc_us_max = dt;
    proc_us_sum += dt;
    proc_count++;

    if (cmd != prev)
        printf("DET,%s\n", cmd == CMD_NONE ? "NINGUNO" : TONE_NAMES[cmd]);

    if (stream_goertzel)
        printf("G,%lu,%.2f,%.2f,%.2f,%d,%.1f,%.1f\n", (unsigned long)proc_count,
               det.ampl[0], det.ampl[1], det.rms, (int)cmd, det.snr_db, det.snr_out_db);

    if (calibrando && det.cal_left == 0)
        printf("CAL,ruido_max=%.2f,umbral=%.2f\n", det.cal_max, det.min_ampl);

    /* FFT / volcado crudo sobre la misma ventana de 100 ms */
    if (want_raw) { emit_raw(b); want_raw = false; }
    if (stream_fft && to_ms_since_boot(get_absolute_time()) - last_fft_ms >= FFT_PERIOD_MS) {
        emit_fft("FC", xblk);
        emit_fft("F", yblk);
        last_fft_ms = to_ms_since_boot(get_absolute_time());
    }
}

int main(void) {
    stdio_init_all();
    sleep_ms(1500);                    /* tiempo para que el host abra el puerto */

    tone_detector_init(&det, (float)FS_HZ);
    filter_bank_init(&filt, (float)FS_HZ, (filter_mode_t)FILTER_DEFAULT);
    fft_init(&fft, FFT_N, FFT_LOG2N, BLOCK_N, fft_tw_re, fft_tw_im, fft_win);

    noise_init(&noise, NOISE_REF_AMPL, NOISE_SNR_DB);

    adc_capture_init();
    adc_capture_start();
    print_help();

    while (true) {
        handle_input();
        const uint16_t *b = adc_capture_get_block();
        if (b) process_block(b);
        else   tight_loop_contents();
    }
}
