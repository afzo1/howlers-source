#!/usr/bin/env python3
"""Gráficas de una ruta para el informe (P6a/P6c): trayectoria XY estimada
frente a la referencia y errores ex, ey y eθ en el tiempo, con RMS y máximo.

Lee dos formatos:
  - el CSV de una corrida de la estación web (logs/AAAAMMDD_HHMMSS_<ruta>.csv);
    errores como en el plan (6.6): ex = xr - x, ey = yr - y, eθ = θr - θ;
  - lo que imprime 'volcar_ruta' en la consola del robot (copiado del monitor a
    un archivo de texto; se ignoran las líneas que no son de la tabla). Si trae
    las columnas de las ruedas, hace además una figura con la consigna, la
    medida y la salida de cada rueda.

Uso:
    pip install matplotlib
    python graficar_ruta.py logs/20261201_101500_circulo_R0.40_v0.20.csv
    python graficar_ruta.py volcar.txt --salida figuras
Escribe un PNG por ruta (y otro con las ruedas) e imprime el resumen.
"""
import argparse
import csv
import math
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

CAB_WEB = ["t_s", "ms", "modo", "x_m", "y_m", "th_rad", "xr_m", "yr_m", "thr_rad"]
CAB_VOLCAR = ["ruta", "t_ms", "x_m", "y_m", "th_rad", "xr_m", "yr_m", "thr_rad"]


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def leer(ruta_archivo):
    """Devuelve una lista de rutas: (nombre, columnas como dict de listas)."""
    with open(ruta_archivo, encoding="utf-8", errors="replace") as f:
        lineas = [ln.strip() for ln in f]
    base = os.path.splitext(os.path.basename(ruta_archivo))[0]
    for i, ln in enumerate(lineas):
        if [c.strip() for c in ln.split(",")][:len(CAB_WEB)] == CAB_WEB:
            col = {k: [] for k in ("t", "x", "y", "th", "xr", "yr", "thr")}
            rumbos = {"thi": [], "tho": []}
            for r in csv.DictReader(lineas[i:]):
                try:
                    vals = [float(r[k]) for k in ("t_s", "x_m", "y_m", "th_rad", "xr_m", "yr_m", "thr_rad")]
                except (TypeError, ValueError, KeyError):
                    continue
                for k, v in zip(col, vals):
                    col[k].append(v)
                for k in rumbos:  # desde P6a: rumbo de la IMU y de las ruedas solas
                    try:
                        rumbos[k].append(float(r.get(k + "_rad") or "nan"))
                    except ValueError:
                        rumbos[k].append(float("nan"))
            if rumbos["thi"] and all(not math.isnan(v) for v in rumbos["thi"] + rumbos["tho"]):
                col.update(rumbos)
            return [(base, col)]
    rutas = leer_volcar(lineas)
    if not rutas:
        sys.exit("%s: no encuentro la tabla de la estacion web ni la de volcar_ruta" % ruta_archivo)
    if len(rutas) == 1:
        return [(base, rutas[0])]
    return [("%s_%d" % (base, i + 1), c) for i, c in enumerate(rutas)]


def leer_volcar(lineas):
    """Cada 'volcar_ruta' imprime su cabecera (ruta,t_ms,...) y una linea
    'ruta,...' por muestra (50 Hz). Puede haber varias en el mismo archivo y
    lineas del monitor en medio."""
    rutas = []
    cab = None
    crudo = None
    for ln in lineas:
        k = ln.find("ruta,")
        if k < 0:
            continue
        partes = [p.strip() for p in ln[k:].split(",")]
        if partes[:len(CAB_VOLCAR)] == CAB_VOLCAR:
            cab = partes
            crudo = {c: [] for c in cab[1:]}
            rutas.append(crudo)
            continue
        if cab is None or len(partes) != len(cab):
            continue
        try:
            vals = [float(p) for p in partes[1:]]
        except ValueError:
            continue
        for c, v in zip(cab[1:], vals):
            crudo[c].append(v)
    salida = []
    for c in rutas:
        if len(c["t_ms"]) < 2:
            continue
        t0 = c["t_ms"][0]
        col = {"t": [(v - t0) / 1000.0 for v in c["t_ms"]], "x": c["x_m"], "y": c["y_m"], "th": c["th_rad"],
               "xr": c["xr_m"], "yr": c["yr_m"], "thr": c["thr_rad"]}
        if all(("c" + r) in c and ("m" + r) in c and ("u" + r) in c for r in ("R", "L", "B")):
            col["ruedas"] = {r: (c["c" + r], c["m" + r], c["u" + r]) for r in ("R", "L", "B")}
        if "thi_rad" in c and "tho_rad" in c:
            col["thi"], col["tho"] = c["thi_rad"], c["tho_rad"]
        salida.append(col)
    return salida


def estadisticas(v):
    if not v:
        return 0.0, 0.0
    return math.sqrt(sum(a * a for a in v) / len(v)), max(abs(a) for a in v)


def graficar(nombre, col, carpeta):
    t = col["t"]
    # Como el plan (6.6): referencia menos estimado.
    ex = [100 * (b - a) for a, b in zip(col["x"], col["xr"])]
    ey = [100 * (b - a) for a, b in zip(col["y"], col["yr"])]
    eth = [math.degrees(wrap(b - a)) for a, b in zip(col["th"], col["thr"])]
    res = {k: estadisticas(v) for k, v in (("ex", ex), ("ey", ey), ("eth", eth))}

    fig = plt.figure(figsize=(11, 6.2), constrained_layout=True)
    rej = fig.add_gridspec(3, 2, width_ratios=[1.15, 1])
    ax = fig.add_subplot(rej[:, 0])
    ax.plot(col["xr"], col["yr"], "--", color="#d9822b", lw=1.8, label="referencia")
    ax.plot(col["x"], col["y"], "-", color="#1f6feb", lw=1.8, label="estimada (EKF)")
    ax.plot([0], [0], "ko", ms=4)
    ax.set_aspect("equal", adjustable="datalim")
    ax.grid(True, color="#e3e5e8")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title(nombre, fontsize=10)
    ax.legend(loc="best", fontsize=9)
    for i, (clave, serie, unidad, titulo) in enumerate((("ex", ex, "cm", "ex"), ("ey", ey, "cm", "ey"),
                                                        ("eth", eth, "grados", "eθ"))):
        a = fig.add_subplot(rej[i, 1])
        a.plot(t, serie, color="#1f6feb", lw=1.2)
        a.axhline(0, color="#9aa3ad", lw=0.8)
        a.grid(True, color="#e3e5e8")
        a.set_ylabel("%s (%s)" % (titulo, unidad))
        rms, mx = res[clave]
        a.set_title("%s: RMS %.1f %s, máx %.1f %s" % (titulo, rms, unidad, mx, unidad), fontsize=9.5)
        if i == 2:
            a.set_xlabel("t (s)")
    archivo = os.path.join(carpeta, nombre + ".png")
    fig.savefig(archivo, dpi=130)
    plt.close(fig)
    archivos = [archivo]

    if "thi" in col:
        fig, a = plt.subplots(figsize=(10, 4), constrained_layout=True)
        a.plot(t, [math.degrees(wrap(v)) for v in col["thr"]], "--", color="#d9822b", lw=1.4, label="referencia")
        a.plot(t, [math.degrees(wrap(v)) for v in col["th"]], color="#1f6feb", lw=1.6, label="estimado (EKF)")
        a.plot(t, [math.degrees(wrap(v)) for v in col["thi"]], color="#1a7f37", lw=1.0, label="IMU")
        a.plot(t, [math.degrees(wrap(v)) for v in col["tho"]], color="#7a7f87", lw=1.0, label="ruedas solas")
        a.set_xlabel("t (s)")
        a.set_ylabel("rumbo (grados)")
        a.grid(True, color="#e3e5e8")
        a.legend(loc="best", fontsize=8)
        a.set_title(nombre + ": rumbo (si giran la IMU y las ruedas, giró el robot; si solo la IMU, patinaron "
                    "las ruedas)", fontsize=9.5)
        archivo = os.path.join(carpeta, nombre + "_rumbo.png")
        fig.savefig(archivo, dpi=130)
        plt.close(fig)
        archivos.append(archivo)

    if "ruedas" in col:
        fig, ejes = plt.subplots(3, 1, figsize=(10, 7), sharex=True, constrained_layout=True)
        for a, (r, (c, m, u)) in zip(ejes, col["ruedas"].items()):
            a.plot(t, c, "--", color="#d9822b", lw=1.2, label="consigna (rad/s)")
            a.plot(t, m, color="#1f6feb", lw=1.2, label="medida (rad/s)")
            a.set_ylabel("rueda %s (rad/s)" % r)
            a.grid(True, color="#e3e5e8")
            a2 = a.twinx()
            a2.plot(t, u, color="#7a7f87", lw=0.8, alpha=0.7)
            a2.set_ylabel("salida (%)", color="#7a7f87")
        ejes[0].legend(loc="upper right", fontsize=8)
        ejes[-1].set_xlabel("t (s)")
        ejes[0].set_title(nombre + ": ruedas", fontsize=10)
        archivo = os.path.join(carpeta, nombre + "_ruedas.png")
        fig.savefig(archivo, dpi=130)
        plt.close(fig)
        archivos.append(archivo)
    return res, archivos


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("archivos", nargs="+")
    ap.add_argument("--salida", help="carpeta de las figuras (por defecto, la del archivo)")
    args = ap.parse_args()
    print("%-48s %6s %16s %16s %16s" % ("ruta", "s", "ex RMS/max cm", "ey RMS/max cm", "eth RMS/max gr"))
    for nombre_archivo in args.archivos:
        carpeta = args.salida or os.path.dirname(os.path.abspath(nombre_archivo))
        os.makedirs(carpeta, exist_ok=True)
        for nombre, col in leer(nombre_archivo):
            if len(col["t"]) < 2:
                print("%-48s sin datos" % nombre)
                continue
            res, archivos = graficar(nombre, col, carpeta)
            print("%-48s %6.1f %7.1f / %6.1f %7.1f / %6.1f %7.1f / %6.1f" % (
                nombre[:48], col["t"][-1], *res["ex"], *res["ey"], *res["eth"]))
            for a in archivos:
                print("    " + a)


if __name__ == "__main__":
    main()
