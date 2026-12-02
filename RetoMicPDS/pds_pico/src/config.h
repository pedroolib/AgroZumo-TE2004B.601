/*
 * config.h — Parámetros globales del sistema PDS (Reto TE2004B)
 *
 * Hardware (PCBTractor):
 *   - Raspberry Pi Pico 2W (RP2350, Cortex-M33 @150 MHz con FPU simple precisión)
 *   - Micrófono MAX4466: J1.1 = 3V3, J1.2 = AGND, J1.3 = GPIO26 / ADC0
 *   - MCP2515 (CAN Pico): SPI0 -> MISO GP16, CS GP17, SCK GP18, MOSI GP19, INT GP20
 *     (reservado para REQ-AUD-10; no se usa en esta fase)
 *   - Zumo 2040 (RP2040) en el otro nodo CAN
 */
#ifndef CONFIG_H
#define CONFIG_H

/* ---------------- REQ-AUD-02: Adquisición y muestreo ---------------- */
#define MIC_GPIO            26          /* GPIO26 = ADC0 */
#define MIC_ADC_CH          0

#define ADC_CLK_HZ          48000000u   /* clk_adc = 48 MHz (USB PLL) */
#define FS_HZ               16000u      /* Frecuencia de muestreo */
/* El ADC toma una muestra cada (1 + DIV) ciclos de clk_adc:
 *   DIV = 48e6 / 16000 - 1 = 2999  ->  Fs = 16000.000 Hz exacto, Ts = 62.5 us */
#define ADC_CLKDIV          ((float)(ADC_CLK_HZ / FS_HZ) - 1.0f)

/* Ventana de análisis de 100 ms (pedido del profesor): N = 1600 muestras.
 * Resolución Goertzel Fs/N = 10 Hz, así los tonos caen exactamente en un bin
 * entero (k = f/10: 1000 Hz -> k = 100, 1600 Hz -> k = 160). */
#define BLOCK_N             1600

/* ---------------- REQ-AUD-01: Tonos de comando ----------------------- */
/* 1000 Hz y 1600 Hz (pedido del profesor). Separación 600 Hz (>= 150 Hz).
 * Con 1500 Hz el 3er armónico de A y el 2º de B coincidían en 3000 Hz; con
 * 1600 Hz no comparten armónicos (2/3 kHz contra 3.2/4.8 kHz, todos < Fs/2). */
#define NUM_TONES           2
#define TONE_A_HZ           1000.0f     /* Campo de cultivo A -> Zumo dirección 1 */
#define TONE_B_HZ           1600.0f     /* Campo de cultivo B -> Zumo dirección 2 */

/* ---------------- Decisión básica (se refina en REQ-AUD-08) ---------- */
#define DET_MIN_AMPL        8.0f        /* amplitud mínima (cuentas ADC) por defecto */
#define DET_DOMINANCE       4.0f        /* tono ganador >= 4x el otro (~12 dB) */
#define DET_MIN_BLOCKS      3           /* 3 ventanas seguidas = 300 ms */

/* ---------------- REQ-AUD-09: FFT de diagnóstico --------------------- */
/* La FFT usa la misma ventana de 100 ms (BLOCK_N muestras con Hann) y la
 * rellena con ceros hasta 2048 puntos: bins cada 7.8 Hz. */
#define FFT_N               2048
#define FFT_LOG2N           11

#endif
