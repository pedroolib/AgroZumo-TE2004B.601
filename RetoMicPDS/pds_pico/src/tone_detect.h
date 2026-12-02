/*
 * tone_detect.h — Banco de Goertzel + mapeo tono -> comando (REQ-AUD-01, 07)
 *
 * Por ahora la decisión es básica (umbral + dominancia + duración mínima).
 * La validación completa con SNR estimada y rechazo de ambigüedad es REQ-AUD-08.
 */
#ifndef TONE_DETECT_H
#define TONE_DETECT_H

#include "goertzel.h"
#include "config.h"

typedef enum {
    CMD_NONE    = -1,
    CMD_CAMPO_A = 0,   /* TONE_A_HZ */
    CMD_CAMPO_B = 1,   /* TONE_B_HZ */
} command_t;

typedef struct {
    goertzel_t bank[NUM_TONES];
    float ampl[NUM_TONES];   /* amplitud del último bloque (cuentas ADC) */
    float rms;               /* RMS del bloque sin DC (referencia de energía total) */
    float min_ampl;          /* umbral de amplitud */
    float snr_db;            /* SNR estimada del tono mas fuerte, antes del filtro */
    float snr_out_db;        /* la misma estimacion despues del filtro */
    int   cal_left;          /* bloques de calibracion que faltan (0 = no calibrando) */
    float cal_max;           /* mayor amplitud vista durante la calibracion */
    int   candidate;         /* tono ganador en bloques consecutivos */
    int   run;               /* cuántos bloques seguidos lleva */
    command_t current;       /* comando confirmado */
} tone_detector_t;

extern const float TONE_FREQS[NUM_TONES];
extern const char *const TONE_NAMES[NUM_TONES];

void tone_detector_init(tone_detector_t *d, float fs_hz);

/* Empieza a calibrar el umbral con los siguientes `blocks` bloques (sin tono).
 * Mientras calibra no hay comando. */
void tone_detector_calibrate(tone_detector_t *d, int blocks);

/* Procesa un bloque de n muestras. x: senal filtrada (Goertzel). raw: senal sin
 * filtrar y sin DC (estimacion de SNR); sin filtro, raw = x. Devuelve el comando
 * confirmado actual (CMD_NONE si no hay tono valido). */
command_t tone_detector_process(tone_detector_t *d, const float *x, const float *raw, int n);

#endif
