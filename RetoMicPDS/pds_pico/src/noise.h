/*
 * noise.h — Inyeccion dual de ruido sobre la senal capturada (REQ-AUD-03)
 *
 * AWGN generado con Box-Muller y dos fragmentos de NOISEX-92 guardados en flash.
 * Los tres tienen la misma potencia y son independientes entre si.
 */
#ifndef NOISE_H
#define NOISE_H

#include <stdint.h>

typedef struct {
    uint32_t seed;           /* estado del generador pseudoaleatorio */
    int      pos;            /* posicion en los fragmentos de NOISEX-92 */
    float    ref_ampl;       /* amplitud del tono de referencia (cuentas ADC) */
    float    snr_db;         /* SNR pedida respecto a ese tono */
} noise_gen_t;

void  noise_init(noise_gen_t *g, float ref_ampl, float snr_db);
/* Muestra gaussiana de media 0 y varianza 1. */
float noise_gaussian(noise_gen_t *g);
/* Potencia total de ruido: (A^2 / 2) / 10^(SNR / 10) */
float noise_power(const noise_gen_t *g);
/* Suma AWGN + NOISEX-92 (x2) a las n muestras de x. */
void  noise_add(noise_gen_t *g, float *x, int n);

#endif
