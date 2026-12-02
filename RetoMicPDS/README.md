# Reto TE2004B — Módulo PDS (acondicionamiento, ruido y filtros)

Adquisición determinista del micrófono, mapeo de tonos + Goertzel y FFT de diagnóstico
en una **Raspberry Pi Pico 2W** (C, Pico SDK 2.3.1), montada en la PCBTractor sobre el Zumo 2040.

> Fase de ruido: ruido AWGN + NOISEX-92, filtros FIR/IIR, calibración y rechazo por SNR.
> Probado en la PC y compilado; **todavía no se ha probado en la Pico**. Los REQ-AUD de este archivo son los del PDF del módulo PDS.

## Correcciones del profesor (20/11/2026)

| Nota | Cambio |
|---|---|
| "1000hz 1600hz" | Los tonos de comando ahora son 1000 Hz (A) y 1600 Hz (B). Con 1500 Hz, el 3.er armónico de A y el 2.º de B caían los dos en 3000 Hz. Fs sigue en 16 000 Hz. |
| "Checar frecuencia de muestreo" | El comando `t` imprime `fs_medida`, `fs_nominal` y `error_ppm`. La Pico cuenta las muestras que entrega el DMA y las divide entre el tiempo medido con su timer de 64 bits. |
| "Resamplear Sounx X92" | `tools/resample_wav.py` pasa un WAV de NOISEX-92 (19 980 Hz) a 16 000 Hz para la fase de ruido. |
| "ventanas de 100ms" | Goertzel, la FFT y el volcado crudo usan ventanas de 100 ms: N = 1600 muestras. |

## Estructura

```
RetoMicPDS/
├── pds_pico/                 Firmware C para la Pico 2W
│   ├── CMakeLists.txt        (compatible con la extensión Raspberry Pi Pico de VS Code)
│   ├── src/config.h          Fs, N (ventana de 100 ms), tonos, umbrales, pines
│   ├── src/adc_capture.c     ADC + DMA ping-pong (REQ-AUD-02)
│   ├── src/goertzel.c        Goertzel (REQ-AUD-07)
│   ├── src/tone_detect.c     Mapeo tono → campo (REQ-AUD-01)
│   ├── src/fft.c             FFT radix-2 propia + Hann (REQ-AUD-09)
│   ├── src/main.c            Lazo principal y protocolo por USB-serial
│   └── test/test_dsp.c       Pruebas de los algoritmos en la PC (sin hardware)
└── tools/
    ├── visor_fft.py          Visor del espectro y de Goertzel en vivo (PC)
    ├── gen_tonos.py          Genera WAVs de prueba (1000 Hz, 1600 Hz, ambiguo, secuencia)
    └── resample_wav.py       Remuestrea un WAV (por ejemplo NOISEX-92) a 16 kHz
```

## Hardware (según el esquemático de la PCBTractor)

| Señal | Pin de la Pico 2W |
|---|---|
| MAX4466 OUT | GPIO26 / ADC0 (pin 31) |
| MAX4466 GND | AGND (pin 33) |
| MAX4466 VCC | 3V3 (pin 36) |
| MCP2515 (Pico) MISO / CS / SCK / MOSI / INT | GP16 / GP17 / GP18 / GP19 / GP20 (SPI0, para REQ-AUD-10, todavía sin usar) |

## Decisiones de diseño

### REQ-AUD-01 · Tonos de comando
| Campo | Tono | Bin Goertzel (k = f·N/Fs) |
|---|---|---|
| Campo A (dirección 1 del Zumo) | **1000 Hz** | k = 100 |
| Campo B (dirección 2 del Zumo) | **1600 Hz** | k = 160 |

- |F_A − F_B| = 600 Hz ≥ 150 Hz, y ambos son > 100 Hz.
- Están lejos de la zona de ruido grave de los motores (< 500 Hz) y dentro de lo que reproduce bien la bocina de un celular.
- Sus armónicos 2.º y 3.º (2000, 3000, 3200, 4800 Hz) quedan por debajo de Fs/2, así que no se doblan (no hay aliasing).
- Un tono no es armónico del otro, y no comparten armónicos. Con 1500 Hz sí compartían 3000 Hz.
- La separación de 600 Hz deja hueco para las bandas de transición de los filtros FIR/IIR de la siguiente fase.

### REQ-AUD-02 · Muestreo determinista
- **Fs = 16 000 Hz**, Ts = 62.5 µs. Nyquist = 8 kHz, más de 5 veces el tono más alto, y cubre los armónicos que importan.
- **Por qué es determinista:** el ADC corre en modo *free-running* con su divisor de reloj: `Fs = 48 MHz / (1 + 2999)`, que da 16 000.000 Hz exactos. Dos canales DMA encadenados en *ping-pong* pasan las muestras a dos buffers de N = 1600 (100 ms). La CPU nunca toca el instante de muestreo: el jitter de Ts lo fija el cristal, no el software. Como la Pico no tiene sistema operativo, no hay latencia de SO que controlar.
- **Antialiasing:** el MAX4466 tiene GBW = 600 kHz. Con ganancia de 25× a 125× su ancho de banda queda entre unos 24 kHz y 4.8 kHz, así que con el potenciómetro de ganancia alto funciona como un pasa-bajas analógico natural. Se puede mencionar en la revisión como limitación conocida.
- **Evidencia en vivo:** el comando `t` imprime el periodo medido entre bloques (debe ser 100 000 µs ± unos cuantos µs de latencia de interrupción) y `overruns = 0`.
- **Fs medida:** el mismo comando `t` imprime `fs_medida=<Hz>,fs_nominal=16000,error_ppm=<ppm>`. La Pico cuenta las muestras desde el `t` anterior y las divide entre el tiempo de `time_us_64()`. Espera unos segundos entre dos `t` para que la medida sea más precisa. El error esperado es de unas cuantas ppm, por la latencia de la interrupción en los dos extremos. El ADC (48 MHz) y el timer vienen del mismo cristal, así que esta medida comprueba el divisor y el DMA, no el cristal.

### REQ-AUD-07 · Goertzel
Para cada tono: `v[n] = 2cos(ω₀)·v[n−1] − v[n−2] + x[n]` y `|X(k)|² = v₁² + v₂² − 2cos(ω₀)·v₁·v₂`
(Tan & Jiang, sección del algoritmo de Goertzel).

- Amplitud estimada: `A = 2|X(k)|/N`.
- Con N = 1600 (ventana de 100 ms) la resolución es de 10 Hz, y los dos tonos caen **exactamente** en un bin, así que no hay fuga espectral.
- Costo: **1 MAC por muestra por tono**, contra N·log₂N de una FFT.
- La media del bloque se resta antes, porque el MAX4466 está polarizado a VCC/2.

**Decisión básica (se refina en REQ-AUD-08).** Un tono gana si cumple las tres condiciones:
1. Su amplitud es mayor o igual al umbral (que se calibra con `c`).
2. Es al menos 4 veces mayor que el otro tono (unos 12 dB). Si no, el comando se rechaza como ambiguo.
3. Se mantiene durante 3 ventanas seguidas (300 ms).

### REQ-AUD-09 · FFT de diagnóstico
- FFT radix-2 iterativa escrita desde cero en `fft.c`, sin CMSIS ni librerías.
- Usa la misma ventana de 100 ms que Goertzel: 1600 muestras con Hann, rellenas con ceros hasta N = 2048. Los bins quedan cada 7.8 Hz. La resolución real la fija la ventana de 100 ms (10 Hz). La amplitud en dB se corrige con la ganancia de la ventana.
- Se calcula **en la Pico**; la PC sólo la dibuja.
- `visor_fft.py` también puede pedir un volcado crudo (`r`) y comparar contra `numpy.fft` como verificación cruzada. Esto es sólo para validar en la PC; ningún filtro usa librerías.

## Compilar y cargar

Con la extensión **Raspberry Pi Pico** de VS Code: abrir la carpeta `pds_pico` y dar clic en *Compile* y luego en *Run*.

Si prefieres la terminal (PowerShell):

```powershell
$env:PATH = "$HOME\.pico-sdk\cmake\v4.3.4\bin;$HOME\.pico-sdk\ninja\v1.13.2;$HOME\.pico-sdk\toolchain\15_2_Rel1\bin;$env:PATH"
```
```powershell
cmake -G Ninja -S pds_pico -B pds_pico/build; ninja -C pds_pico/build
```

Después, conecta la Pico con BOOTSEL presionado y copia `pds_pico/build/pds_pico.uf2` a la unidad `RP2350`.

## Pruebas en la PC (sin hardware)

```powershell
gcc -O2 -Ipds_pico/src pds_pico/test/test_dsp.c pds_pico/src/goertzel.c pds_pico/src/fft.c pds_pico/src/tone_detect.c pds_pico/src/filters.c pds_pico/src/noise.c -lm -o test_dsp.exe; .\test_dsp.exe
```

Las pruebas verifican:
- la amplitud que da Goertzel;
- Goertzel contra la DFT directa;
- el pico de la FFT y su nivel en dB;
- que el DC se elimina;
- el mapeo 1000 Hz → A y 1600 Hz → B;
- el rechazo de los casos ambiguo, silencio y 1300 Hz;
- la FFT con ventana de 1600 muestras y relleno con ceros.

## Remuestreo de NOISEX-92

Los ruidos de NOISEX-92 vienen a 19 980 Hz. Pásalos a la Fs del sistema antes de mezclarlos con la señal:

```bash
uv run --no-project --with numpy python tools/resample_wav.py ruido_noisex.wav ruido_16k.wav
```

El script acepta WAV PCM de 16 bits, mono o estéreo, y escribe un WAV mono a 16 000 Hz. Usa `--fs` para otra Fs. Remuestrea por FFT: conserva el espectro hasta 8 kHz y quita lo de arriba, así no hay aliasing. Si el ruido viene en `.mat`, primero conviértelo a WAV.

Auto-prueba (1000 Hz se conserva y 9000 Hz no se dobla a 7000 Hz):

```bash
uv run --no-project --with numpy python tools/resample_wav.py --test
```

## Demo del viernes (guion sugerido)

1. `pip install pyserial numpy matplotlib` y luego `python tools/visor_fft.py`.
2. En silencio, presiona **c** para calibrar el umbral y después **t** para mostrar `fs_medida`, el periodo de 100 000 µs, `overruns = 0` y la carga de CPU.
3. Reproduce `tools/tonos/campo_A_1000Hz.wav`: el pico aparece en 1000 Hz, la barra de Goertzel A sube y la consola imprime `DET,CAMPO_A`.
4. Haz lo mismo con `campo_B_1600Hz.wav`, que debe dar `DET,CAMPO_B`.
5. Con `ambiguo_1000+1600Hz.wav` la salida es `DET,NINGUNO` (rechazado).
6. Presiona **r** para el volcado crudo: aparecen la señal en el tiempo y la comparación contra la FFT de numpy.
7. Presiona **s** para guardar el PNG y el CSV del espectro para el reporte.

Si prefieres no usar el visor, sirve cualquier monitor serie (el de VS Code o PuTTY) con los comandos `h g f r t c`.

## Fase de ruido

Cadena por ventana de 100 ms:
`ADC -> quitar DC -> [ruido] -> filtro FIR o IIR -> Goertzel -> umbral + SNR + dominancia + 300 ms`

| Requisito | Implementación |
|---|---|
| REQ-AUD-03 | `noise.c`: AWGN (Box-Muller) + 2 s de `factory1` y 2 s de `destroyerengine` en flash (`noise_data.h`), misma potencia cada uno. Solo en `pds_pico`. |
| REQ-AUD-04 | `filters.c`: FIR multibanda, Hamming, M = 400, cortes en tono ± 100 Hz, retardo 12.5 ms, búfer circular, 201 multiplicaciones por muestra. |
| REQ-AUD-05 | `filters.c`: Butterworth de orden 2, pre-alabeo, pasa-banda de 100 Hz, bilineal, 2 bicuadráticas (Forma Directa II) por tono, ramas en paralelo. |
| REQ-AUD-06 | Comando `t`: µs por muestra, MAC por muestra, carga de CPU y RAM del filtro. |
| REQ-AUD-08 | SNR estimada sin filtrar (mínimo -12 dB), umbral calibrado, dominancia 4x, 300 ms. |
| REQ-AUD-09 | El visor dibuja el espectro sin filtrar y el filtrado, y la SNR antes y después. |
| REQ-AUD-10 | `LocalPositioning` filtra, calibra y manda el comando por CAN. |

### Comandos de `pds_pico`

| Tecla | Acción |
|---|---|
| `m` | Cambia entre FIR, IIR y sin filtro (recalibra: sin tono 1 s) |
| `c` | Calibra el umbral (sin tono 1 s; con el ruido ya encendido si se va a probar con ruido) |
| `n` | Prende o apaga el ruido inyectado |
| `+` `-` | SNR del ruido en pasos de 5 dB |
| `a` | Usa la amplitud del tono limpio que suena como referencia de la SNR |
| `k` | Imprime h[n], b, a y el módulo de los polos |

`LocalPositioning` acepta `c` y `m`. Calibra solo al arrancar (sin tono).

### Herramientas

- `pds_pico/test/snr_curve.c`: curva de detección contra SNR (sin filtro, FIR, IIR) en la PC.
- `tools/gen_noise_header.py`: regenera `noise_data.h` con otros ruidos.
- `matlab/prueba_ruido.m` y `matlab/generar_wavs_set.m`: prueba de ruido y WAVs para reproducir. Los WAV de [NOISEX-92](https://github.com/speechdnn/Noises/tree/master/NoiseX-92) se copian a la misma carpeta; no están en este repo.

### Pendiente

- Probar en la Pico: tiempos, `overruns` (ahora se envían dos espectros cada 500 ms) y detección con audio real.
- Memoria de cálculo, diagrama de polos y ceros, gráficas y reporte.
