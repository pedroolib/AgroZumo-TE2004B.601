"""
resample_wav.py — Cambia la frecuencia de muestreo de un WAV a la Fs del sistema
(16 000 Hz). Sirve para los ruidos de NOISEX-92, que vienen a 19 980 Hz, antes de
mezclarlos con la señal del micrófono (REQ-AUD-03).

Remuestreo por FFT: se conserva el espectro hasta la nueva Nyquist (8 kHz) y se
descarta lo que queda arriba, así no hay aliasing.

    python resample_wav.py ruido_noisex.wav ruido_16k.wav          (Fs destino 16000)
    python resample_wav.py ruido_noisex.wav ruido_16k.wav --fs 16000
    python resample_wav.py --test                                   (auto-prueba)

Entrada: WAV PCM de 16 bits, mono o estéreo (se promedia a mono). Salida: mono, 16 bits.
"""
import argparse
import sys
import wave

import numpy as np

FS_SISTEMA = 16000          # FS_HZ en pds_pico/src/config.h


def resample(x, fs_in, fs_out):
    """Remuestreo limitado en banda por FFT. Devuelve round(len(x)*fs_out/fs_in) muestras."""
    n = len(x)
    m = int(round(n * fs_out / fs_in))
    X = np.fft.rfft(x)
    Y = np.zeros(m // 2 + 1, dtype=complex)
    k = min(len(X), len(Y))
    Y[:k] = X[:k]
    return np.fft.irfft(Y, m) * (m / n)


def leer_wav(ruta):
    with wave.open(ruta, "rb") as w:
        if w.getsampwidth() != 2:
            sys.exit(f"{ruta}: sólo se acepta PCM de 16 bits")
        fs, ch = w.getframerate(), w.getnchannels()
        x = np.frombuffer(w.readframes(w.getnframes()), dtype="<i2").astype(float)
    return x.reshape(-1, ch).mean(axis=1), fs


def guardar_wav(ruta, x, fs):
    with wave.open(ruta, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(fs)
        w.writeframes(np.clip(np.round(x), -32768, 32767).astype("<i2").tobytes())


def auto_prueba():
    fs_in = 19980                                 # Fs de NOISEX-92
    t = np.arange(fs_in) / fs_in                  # 1 s
    x = 1000 * np.sin(2 * np.pi * 1000 * t) + 1000 * np.sin(2 * np.pi * 9000 * t)
    y = resample(x, fs_in, FS_SISTEMA)
    assert len(y) == FS_SISTEMA, len(y)
    Y = np.abs(np.fft.rfft(y)) * 2 / len(y)       # 1 s -> bins de 1 Hz
    assert abs(Y[1000] - 1000) < 1, Y[1000]       # el tono de 1000 Hz se conserva
    assert Y[7000] < 1, Y[7000]                   # 9000 Hz no se dobla a 16000-9000 = 7000 Hz
    print(f"OK: {fs_in} Hz -> {FS_SISTEMA} Hz, A(1000 Hz) = {Y[1000]:.2f}, A(7000 Hz) = {Y[7000]:.4f}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("entrada", nargs="?")
    ap.add_argument("salida", nargs="?")
    ap.add_argument("--fs", type=int, default=FS_SISTEMA, help="Fs destino en Hz (por defecto 16000)")
    ap.add_argument("--test", action="store_true", help="corre la auto-prueba y sale")
    a = ap.parse_args()
    if a.test:
        return auto_prueba()
    if not (a.entrada and a.salida):
        ap.error("faltan entrada y salida")
    x, fs_in = leer_wav(a.entrada)
    y = resample(x, fs_in, a.fs)
    guardar_wav(a.salida, y, a.fs)
    print(f"{a.entrada}: {fs_in} Hz, {len(x)} muestras -> {a.salida}: {a.fs} Hz, {len(y)} muestras")


if __name__ == "__main__":
    main()
