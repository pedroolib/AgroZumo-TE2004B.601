#include "filters.h"
#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

const char *const FILTER_NAMES[FILTER_MODES] = { "SIN_FILTRO", "FIR", "IIR" };

static const double CENTROS[NUM_TONES] = { TONE_A_HZ, TONE_B_HZ };

/* ---------------- FIR multibanda por ventaneo ----------------
 * Con m = n - M/2, la respuesta ideal de un paso-banda de f1 a f2 es
 *     hd[m] = (sin(2 pi f2 m / Fs) - sin(2 pi f1 m / Fs)) / (pi m),   m != 0
 *     hd[0] = 2 (f2 - f1) / Fs
 * Se suma una por tono y se multiplica por Hamming: w[n] = 0.54 - 0.46 cos(2 pi n / M) */
static void fir_design(filter_bank_t *f, double fs) {
    for (int n = 0; n <= FIR_ORDER; n++) {
        int m = n - FIR_ORDER / 2;
        double hd = 0.0;
        for (int k = 0; k < NUM_TONES; k++) {
            double f1 = CENTROS[k] - FIR_HALF_BW_HZ;
            double f2 = CENTROS[k] + FIR_HALF_BW_HZ;
            if (m == 0)
                hd += 2.0 * (f2 - f1) / fs;
            else
                hd += (sin(2.0 * M_PI * f2 * m / fs) - sin(2.0 * M_PI * f1 * m / fs)) / (M_PI * m);
        }
        double w = 0.54 - 0.46 * cos(2.0 * M_PI * n / FIR_ORDER);
        f->h[n] = (float)(hd * w);
    }
}

/* Modulo de una seccion en z = e^(j w) */
static double biquad_gain(double b0, double b2, double a1, double a2, double w) {
    double nr = b0 + b2 * cos(2 * w), ni = -b2 * sin(2 * w);
    double dr = 1.0 + a1 * cos(w) + a2 * cos(2 * w), di = -a1 * sin(w) - a2 * sin(2 * w);
    return sqrt((nr * nr + ni * ni) / (dr * dr + di * di));
}

/* ---------------- Banco IIR desde el prototipo Butterworth ----------------
 * Prototipo pasa-bajas de orden 2, Wc = 1 rad/s: polos p = -0.7071 +- j0.7071.
 * Pre-alabeo:            W = 2 Fs tan(pi f / Fs)
 * Pasa-bajas a pasa-banda: s -> (s^2 + W0^2) / (B s)
 *   cada polo p da dos polos: s = (p B +- sqrt((p B)^2 - 4 W0^2)) / 2
 * Bilineal:              z = (1 + s / (2 Fs)) / (1 - s / (2 Fs))
 * Cada polo s con su conjugado forma una seccion: a1 = -2 Re(z), a2 = |z|^2.
 * Los ceros quedan en z = 1 y z = -1: numerador g (1 - z^-2).
 * g se elige para que cada seccion tenga ganancia 1 en la frecuencia del tono. */
static void iir_design(filter_bank_t *f, double fs) {
    const double pr = -sqrt(0.5), pi_ = sqrt(0.5);
    for (int k = 0; k < NUM_TONES; k++) {
        double f0 = CENTROS[k];
        double W0 = 2.0 * fs * tan(M_PI * f0 / fs);
        double B  = 2.0 * fs * tan(M_PI * (f0 + IIR_BW_HZ / 2.0) / fs)
                  - 2.0 * fs * tan(M_PI * (f0 - IIR_BW_HZ / 2.0) / fs);
        /* d = (p B)^2 - 4 W0^2, y su raiz compleja */
        double dr = (pr * pr - pi_ * pi_) * B * B - 4.0 * W0 * W0;
        double di = 2.0 * pr * pi_ * B * B;
        double mag = sqrt(dr * dr + di * di);
        double rr = sqrt((mag + dr) / 2.0);
        double ri = (di < 0 ? -1.0 : 1.0) * sqrt((mag - dr) / 2.0);

        for (int i = 0; i < IIR_SECTIONS; i++) {
            double sign = i == 0 ? 1.0 : -1.0;
            double sr = (pr * B + sign * rr) / 2.0;
            double si = (pi_ * B + sign * ri) / 2.0;
            /* z = (1 + s T/2) / (1 - s T/2) */
            double nr = 1.0 + sr / (2 * fs), ni = si / (2 * fs);
            double qr = 1.0 - sr / (2 * fs), qi = -si / (2 * fs);
            double den = qr * qr + qi * qi;
            double zr = (nr * qr + ni * qi) / den;
            double zi = (ni * qr - nr * qi) / den;

            double a1 = -2.0 * zr, a2 = zr * zr + zi * zi;
            double g = 1.0 / biquad_gain(1.0, -1.0, a1, a2, 2.0 * M_PI * f0 / fs);

            biquad_t *s = &f->sec[k][i];
            s->b0 = (float)g;
            s->b1 = 0.0f;
            s->b2 = (float)-g;
            s->a1 = (float)a1;
            s->a2 = (float)a2;
        }
    }
}

void filter_bank_set_mode(filter_bank_t *f, filter_mode_t mode) {
    f->mode = mode;
    memset(f->buf, 0, sizeof f->buf);
    f->pos = 0;
    for (int k = 0; k < NUM_TONES; k++)
        for (int i = 0; i < IIR_SECTIONS; i++)
            f->sec[k][i].w1 = f->sec[k][i].w2 = 0.0f;
}

void filter_bank_init(filter_bank_t *f, float fs_hz, filter_mode_t mode) {
    fir_design(f, fs_hz);
    iir_design(f, fs_hz);
    filter_bank_set_mode(f, mode);
}

/* FIR en Forma Directa con bufer circular. Como h[k] = h[M-k], se suman primero
 * las dos muestras que comparten coeficiente: M/2 + 1 multiplicaciones por muestra. */
static float fir_step(filter_bank_t *f, float x) {
    f->buf[f->pos] = x;
    int nuevo = f->pos;                                      /* x[n - k]     */
    int viejo = f->pos + 1 == FIR_TAPS ? 0 : f->pos + 1;     /* x[n - M + k] */
    f->pos = viejo;
    float y = 0.0f;
    for (int k = 0; k < FIR_ORDER / 2; k++) {
        y += f->h[k] * (f->buf[nuevo] + f->buf[viejo]);
        if (--nuevo < 0) nuevo = FIR_TAPS - 1;
        if (++viejo == FIR_TAPS) viejo = 0;
    }
    return y + f->h[FIR_ORDER / 2] * f->buf[nuevo];
}

static float iir_step(filter_bank_t *f, float x) {
    float y = 0.0f;
    for (int k = 0; k < NUM_TONES; k++) {
        float v = x;
        for (int i = 0; i < IIR_SECTIONS; i++) {
            biquad_t *s = &f->sec[k][i];
            float w = v - s->a1 * s->w1 - s->a2 * s->w2;
            v = s->b0 * w + s->b1 * s->w1 + s->b2 * s->w2;
            s->w2 = s->w1;
            s->w1 = w;
        }
        y += v;                                              /* ramas en paralelo */
    }
    return y;
}

void filter_bank_process(filter_bank_t *f, const float *x, float *y, int n) {
    switch (f->mode) {
        case FILTER_FIR: for (int i = 0; i < n; i++) y[i] = fir_step(f, x[i]); break;
        case FILTER_IIR: for (int i = 0; i < n; i++) y[i] = iir_step(f, x[i]); break;
        default:         for (int i = 0; i < n; i++) y[i] = x[i]; break;
    }
}
