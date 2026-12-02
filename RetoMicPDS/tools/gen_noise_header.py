"""
gen_noise_header.py — Genera pds_pico/src/noise_data.h con un fragmento de dos ruidos
de NOISEX-92, remuestreado a 16 kHz, para sumarlo dentro de la Pico (REQ-AUD-03).

    python gen_noise_header.py factory1.wav destroyerengine.wav

Cada fragmento se deja con media cero y RMS = NOISE_RMS cuentas.
"""
import os
import sys

import numpy as np

from resample_wav import FS_SISTEMA, leer_wav, resample

DUR_S = 2
NOISE_RMS = 4096
SALIDA = os.path.join(os.path.dirname(__file__), "..", "pds_pico", "src", "noise_data.h")


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    with open(SALIDA, "w", encoding="utf-8", newline="\n") as f:
        f.write("/* Generado por tools/gen_noise_header.py. Fragmentos de NOISEX-92\n")
        f.write(" * (uso academico) remuestreados a 16 kHz. No editar a mano. */\n")
        f.write("#ifndef NOISE_DATA_H\n#define NOISE_DATA_H\n\n#include <stdint.h>\n\n")
        f.write(f"#define NOISE_LEN  {DUR_S * FS_SISTEMA}\n#define NOISE_RMS  {NOISE_RMS}.0f\n")
        for i, ruta in enumerate(sys.argv[1:], 1):
            x, fs = leer_wav(ruta)
            y = resample(x[: DUR_S * fs], fs, FS_SISTEMA)
            y -= y.mean()
            y *= NOISE_RMS / np.sqrt(np.mean(y ** 2))
            y = np.clip(np.round(y), -32768, 32767).astype(int)
            f.write(f"\n/* {os.path.basename(ruta)} ({fs} Hz originales) */\n")
            f.write(f"static const int16_t NOISE_{i}[NOISE_LEN] = {{\n")
            for k in range(0, len(y), 16):
                f.write(",".join(map(str, y[k:k + 16])) + ",\n")
            f.write("};\n")
        f.write("\n#endif\n")
    print("creado", os.path.normpath(SALIDA))


if __name__ == "__main__":
    main()
