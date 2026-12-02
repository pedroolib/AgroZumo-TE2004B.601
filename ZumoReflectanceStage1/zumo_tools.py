#!/usr/bin/env python3
"""Herramientas de PC para la etapa 1 (sensores de reflectancia del Zumo 2040).

  capture   Lee N filas del puerto serie del Zumo, las agrega a un CSV con la
            posicion y alpha de la corrida, e imprime las medianas por sensor.
            Necesita pyserial:  uv run --with pyserial zumo_tools.py capture ...
  fit       Paso 1: ajusta t_i = f_i(r_i) por sensor (polinomio grado 1 o 2)
            con las filas del CSV que tienen radio y timeout=0x00.
  estimate  Pasos 3 y 4: invierte f_i para cada lectura y resuelve
            r_i^2 - s_i^2 = A + 2 s_i B por minimos cuadrados.
            r = sqrt(A), alpha = asin(B / r).
  selftest  Comprueba fit y estimate con datos sinteticos.

Ejemplos:
  uv run --with pyserial zumo_tools.py capture --port /dev/ttyACM0 --run 2 --x 0.60 --y 0.80
  uv run --with pyserial zumo_tools.py capture --port COM5 --run 9 --label claro
  python3 zumo_tools.py fit capturas.csv --deg 2
  python3 zumo_tools.py estimate calib.json 87 64 43 62 77
"""
import argparse
import csv
import json
import math
import re
import statistics
import sys
from pathlib import Path

# Posiciones medidas sobre la fila, S3 = 0 (m). Seccion 2.1 del reporte.
S_M = [-0.045, -0.010, 0.0, 0.010, 0.045]
TIMEOUT_US = 5000
ROW_RE = re.compile(r"S1=\s*(\d+) us \| S2=\s*(\d+) us \| S3=\s*(\d+) us \| "
                    r"S4=\s*(\d+) us \| S5=\s*(\d+) us \| timeout=0x([0-9A-Fa-f]+)")
FIELDS = ["run", "label", "x_m", "y_m", "r_m", "alpha_deg", "S1", "S2", "S3", "S4", "S5", "timeout"]


def parse_row(line):
    """Devuelve ([t1..t5], timeout) de una linea del Zumo, o None."""
    m = ROW_RE.search(line)
    if not m:
        return None
    return [int(v) for v in m.groups()[:5]], int(m.group(6), 16)


def lstsq(rows, ys):
    """Minimos cuadrados por ecuaciones normales (matrices pequenas)."""
    n = len(rows[0])
    a = [[sum(r[i] * r[j] for r in rows) for j in range(n)] for i in range(n)]
    b = [sum(r[i] * y for r, y in zip(rows, ys)) for i in range(n)]
    for c in range(n):  # eliminacion de Gauss con pivoteo
        p = max(range(c, n), key=lambda k: abs(a[k][c]))
        if abs(a[p][c]) < 1e-15:
            raise ValueError("sistema singular: faltan radios distintos")
        a[c], a[p], b[c], b[p] = a[p], a[c], b[p], b[c]
        for k in range(c + 1, n):
            f = a[k][c] / a[c][c]
            a[k] = [x - f * y for x, y in zip(a[k], a[c])]
            b[k] -= f * b[c]
    x = [0.0] * n
    for c in reversed(range(n)):
        x[c] = (b[c] - sum(a[c][k] * x[k] for k in range(c + 1, n))) / a[c][c]
    return x


def poly(coef, r):
    return sum(c * r ** k for k, c in enumerate(coef))


def sensor_radius(r, alpha_rad, s):
    """Distancia del sensor en s a la esquina, con S3 a radio r: r_i^2 = r^2 + 2 s r sin(alpha) + s^2."""
    return math.sqrt(r * r + 2 * s * r * math.sin(alpha_rad) + s * s)


# ---------------------------------------------------------------- capture
def cmd_capture(a):
    import serial  # pyserial

    r = math.hypot(a.x, a.y) if a.x is not None and a.y is not None else None
    rows = []
    with serial.Serial(a.port, 115200, timeout=2) as port:  # abrir activa DTR y el Zumo empieza a imprimir
        port.reset_input_buffer()
        port.readline()  # la primera linea puede llegar cortada
        while len(rows) < a.rows:
            line = port.readline().decode(errors="ignore")
            if not line:
                sys.exit("sin datos del Zumo: revisa el puerto")
            parsed = parse_row(line)
            if parsed:
                print(line.strip())
                rows.append(parsed)

    out = Path(a.out)
    new = not out.exists()
    with out.open("a", newline="") as f:
        w = csv.writer(f)
        if new:
            w.writerow(FIELDS)
        for t, to in rows:
            w.writerow([a.run, a.label, a.x if a.x is not None else "", a.y if a.y is not None else "",
                        f"{r:.4f}" if r is not None else "", a.alpha, *t, f"0x{to:02X}"])

    med = [statistics.median(t[i] for t, _ in rows) for i in range(5)]
    bad = sum(1 for _, to in rows if to)
    print(f"corrida {a.run}: medianas " + "  ".join(f"S{i + 1}={m:g}" for i, m in enumerate(med))
          + f"  | filas con timeout: {bad}/{len(rows)}  -> {out}")


# ---------------------------------------------------------------- fit
def cmd_fit(a):
    pts = [[] for _ in range(5)]  # (r_i, t_i) por sensor
    with open(a.csv, newline="") as f:
        for row in csv.DictReader(f):
            if not row["r_m"] or int(row["timeout"], 16) != 0:
                continue
            r, alpha = float(row["r_m"]), math.radians(float(row["alpha_deg"]))
            for i in range(5):
                pts[i].append((sensor_radius(r, alpha, S_M[i]), float(row[f"S{i + 1}"])))

    sensors = []
    for i, p in enumerate(pts):
        radii = sorted({round(r, 3) for r, _ in p})
        if len(radii) <= a.deg:
            sys.exit(f"S{i + 1}: se necesitan al menos {a.deg + 1} radios distintos, hay {len(radii)}")
        coef = lstsq([[r ** k for k in range(a.deg + 1)] for r, _ in p], [t for _, t in p])
        lo, hi = min(r for r, _ in p), max(r for r, _ in p)
        grid = [poly(coef, lo + (hi - lo) * k / 100) for k in range(101)]
        mono = all(b > c for b, c in zip(grid[1:], grid))
        rms = math.sqrt(sum((poly(coef, r) - t) ** 2 for r, t in p) / len(p))
        print(f"S{i + 1}: t = " + " + ".join(f"{c:.2f}*r^{k}" for k, c in enumerate(coef))
              + f"   rango {lo:.3f}-{hi:.3f} m  rms {rms:.1f} us  {'monotona' if mono else 'NO MONOTONA'}")
        sensors.append({"coef": coef, "r_min": lo, "r_max": hi, "monotonic": mono})

    Path(a.out).write_text(json.dumps({"deg": a.deg, "s_m": S_M, "sensors": sensors}, indent=2))
    print(f"-> {a.out}")


# ---------------------------------------------------------------- estimate
def invert(sensor, t):
    """r tal que f(r) = t, por biseccion dentro del rango calibrado. Devuelve (r, dentro_del_rango)."""
    lo, hi, coef = sensor["r_min"], sensor["r_max"], sensor["coef"]
    if t <= poly(coef, lo):
        return lo, False
    if t >= poly(coef, hi):
        return hi, False
    for _ in range(60):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if poly(coef, mid) < t else (lo, mid)
    return (lo + hi) / 2, True


def estimate(calib, t):
    s = calib["s_m"]
    ri, ok = zip(*(invert(sen, ti) for sen, ti in zip(calib["sensors"], t)))
    A, B = lstsq([[1.0, 2 * si] for si in s], [r * r - si * si for r, si in zip(ri, s)])
    r = math.sqrt(max(A, 0.0))
    alpha = math.degrees(math.asin(max(-1.0, min(1.0, B / r)))) if r > 0 else float("nan")
    return r, alpha, list(ri), list(ok)


def cmd_estimate(a):
    if any(t >= TIMEOUT_US for t in a.t):
        sys.exit("hay una lectura saturada (5000 us): descartala")
    calib = json.loads(Path(a.calib).read_text())
    r, alpha, ri, ok = estimate(calib, a.t)
    for i, (x, inside) in enumerate(zip(ri, ok)):
        print(f"S{i + 1}: t={a.t[i]:g} us -> r{i + 1}={x:.3f} m" + ("" if inside else "  (fuera del rango calibrado)"))
    print(f"r = {r:.3f} m   alpha = {alpha:.1f} deg")


# ---------------------------------------------------------------- selftest
def cmd_selftest(_):
    # curvas falsas t = 40 + 30 r + 20 r^2 con ganancia distinta por sensor
    gains = [1.8, 1.4, 1.0, 1.4, 1.6]
    truth = lambda i, r: gains[i] * (40 + 30 * r + 20 * r * r)
    radii = [0.2 + 0.1 * k for k in range(14)]
    calib = {"s_m": S_M, "sensors": []}
    for i in range(5):
        p = [(rr, truth(i, rr)) for rr in radii]
        coef = lstsq([[1, r, r * r] for r, _ in p], [t for _, t in p])
        assert all(abs(c - g) < 1e-6 for c, g in zip(coef, [gains[i] * 40, gains[i] * 30, gains[i] * 20])), coef
        calib["sensors"].append({"coef": coef, "r_min": 0.0, "r_max": 2.2})
    for r0, a0 in [(1.0, 0.0), (0.5, 30.0), (1.3, -60.0), (0.8, 90.0)]:
        t = [truth(i, sensor_radius(r0, math.radians(a0), S_M[i])) for i in range(5)]
        r, alpha, _, _ = estimate(calib, t)
        assert abs(r - r0) < 1e-6 and abs(alpha - a0) < 1e-3, (r0, a0, r, alpha)
    assert parse_row("S1=  87 us | S2=  64 us | S3=  43 us | S4=  62 us | S5=  77 us | timeout=0x04") \
        == ([87, 64, 43, 62, 77], 4)
    print("selftest OK")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("capture")
    c.add_argument("--port", required=True, help="/dev/ttyACM0 en Linux, COMx en Windows")
    c.add_argument("--rows", type=int, default=5)
    c.add_argument("--run", type=int, required=True)
    c.add_argument("--label", default="", help="por ejemplo claro, oscuro o radio")
    c.add_argument("--x", type=float, help="m desde la esquina blanca")
    c.add_argument("--y", type=float, help="m desde la esquina blanca")
    c.add_argument("--alpha", type=float, default=0.0, help="grados entre la tangente y la fila")
    c.add_argument("--out", default="capturas.csv")
    f = sub.add_parser("fit")
    f.add_argument("csv")
    f.add_argument("--deg", type=int, choices=[1, 2], default=2)
    f.add_argument("--out", default="calib.json")
    e = sub.add_parser("estimate")
    e.add_argument("calib")
    e.add_argument("t", type=float, nargs=5, metavar="S", help="tiempos S1..S5 en us")
    sub.add_parser("selftest")
    a = p.parse_args()
    {"capture": cmd_capture, "fit": cmd_fit, "estimate": cmd_estimate, "selftest": cmd_selftest}[a.cmd](a)


if __name__ == "__main__":
    main()
