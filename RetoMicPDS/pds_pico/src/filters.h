/*
 * filters.h — Filtros de acondicionamiento (REQ-AUD-04 y 05 del modulo PDS)
 *
 * FIR multibanda de fase lineal (ventaneo, Hamming) y banco IIR paso-banda
 * (prototipo Butterworth + transformacion bilineal con pre-alabeo).
 * Los coeficientes se calculan aqui con las formulas explicitas, sin librerias de diseno.
 */
#ifndef FILTERS_H
#define FILTERS_H

#include "config.h"

typedef enum {
    FILTER_NONE = 0,
    FILTER_FIR  = 1,
    FILTER_IIR  = 2,
} filter_mode_t;

#define FILTER_MODES  3
#define FIR_TAPS      (FIR_ORDER + 1)

/* Una seccion de 2o orden, Forma Directa II:
 *   w[n] = x[n] - a1 w[n-1] - a2 w[n-2]
 *   y[n] = b0 w[n] + b1 w[n-1] + b2 w[n-2]                                  */
typedef struct {
    float b0, b1, b2, a1, a2;
    float w1, w2;
} biquad_t;

typedef struct {
    filter_mode_t mode;
    /* FIR */
    float h[FIR_TAPS];
    float buf[FIR_TAPS];                      /* bufer circular de entradas */
    int   pos;
    /* IIR: una rama por tono (en paralelo), cada rama con IIR_SECTIONS en cascada */
    biquad_t sec[NUM_TONES][IIR_SECTIONS];
} filter_bank_t;

extern const char *const FILTER_NAMES[FILTER_MODES];

/* Calcula los coeficientes y limpia los estados. */
void filter_bank_init(filter_bank_t *f, float fs_hz, filter_mode_t mode);
/* Cambia de filtro y limpia los estados. */
void filter_bank_set_mode(filter_bank_t *f, filter_mode_t mode);
/* Filtra n muestras de x y las escribe en y. El estado continua entre bloques. */
void filter_bank_process(filter_bank_t *f, const float *x, float *y, int n);

#endif
