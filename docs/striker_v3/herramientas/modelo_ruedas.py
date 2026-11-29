#!/usr/bin/env python3
"""Modelo de las ruedas de Striker 1 y simulación del PID de rueda (P5a).

Ajusta un modelo de cada rueda con los escalones que escribe `volcar` y
simula el lazo de T_ctrl con otras ganancias, con las métricas de escalon.c.

Modelo, a 1 ms:
- El ESC toma la orden al empezar cada periodo de 20 ms, en pasos de 20 us:
  potencia aplicada = floor(0,85·u) / 0,85 % (EscPulseModel de Striker 1).
- La rueda arranca D0 ms después de la orden (arranque del ESC) y después
  tau·dw/dt = K·(p - u0) - w.
- La medida que ve el PID es la del firmware: v1 = 0,99·v1 + 0,01·w
  (EncoderVelocity) y v2 = 0,9391·v2 + 0,0609·v1 (filtro de 10 Hz).
- El encoder agrega un rizado ligado a su ángulo th:
  w·(1 + a1·cos(th + f1) + a2·cos(2·th + f2)).
- PID: forma discreta de pid_ext (striker_domain/pid_ext.hpp), beta 0,4 y
  Ts 1 ms, salida entre 0 y el límite en el sentido de la consigna.

Uso (necesita numpy y scipy):
  python3 modelo_ruedas.py ajustar <escalones.csv> <n:rueda:consigna>... [--salida modelo.json]
  python3 modelo_ruedas.py simular <modelo.json> <rueda> <consigna> <Kp> <Ki> <Kd> [--sin-rizado] [--paso-us 1]

Ejemplo con el registro del 2026-11-29 (docs/striker_v3/pruebas/):
  python3 modelo_ruedas.py ajustar 2026-11-29_p5a_escalones.csv 1:1:5 3:2:5 4:3:5 5:1:10 7:2:10 8:3:10
  python3 modelo_ruedas.py simular modelo.json 2 5 1.7 0.00132 0.00084
"""
import argparse
import csv
import json

import numpy as np
from scipy.optimize import least_squares

B1, B2 = 0.99, 0.93910146  # filtros de la medida (EncoderVelocity y 10 Hz)
BETA_PID = 0.4             # pid_ext del banco
PERIODO_ESC_MS = 20        # 50 Hz
LIMITE_PCT = 30.0


def cuantizar(u, paso_us):
    """Potencia que de verdad recibe el ESC (S1: 1700 us entre 0 y 100 %)."""
    niveles = 1700.0 / paso_us
    return np.floor(u * niveles / 100.0 + 1e-9) * 100.0 / niveles


def medir(w, th, rizado, v1, v2):
    a1, f1, a2, f2 = rizado
    m = w * (1 + a1 * np.cos(th + f1) + a2 * np.cos(2 * th + f2))
    v1 = B1 * v1 + (1 - B1) * m
    v2 = B2 * v2 + (1 - B2) * v1
    return v1, v2


def planta_abierta(u_ms, p, rizado=(0, 0, 0, 0), paso_us=20, fase_esc=10):
    """Medida simulada con la salida grabada del PID (lazo abierto)."""
    w = v1 = v2 = th = pot = 0.0
    out = np.empty(len(u_ms))
    for i, u in enumerate(u_ms):
        if i == 0 or (i - fase_esc) % PERIODO_ESC_MS == 0:
            pot = cuantizar(abs(u), paso_us)
        par = p['K'] * max(pot - p['u0'], 0.0) if i >= int(round(p['D0'])) else 0.0
        w += (par - w) / p['tau']
        th += w * 1e-3
        v1, v2 = medir(w, th, rizado, v1, v2)
        out[i] = v2
    return out


def escalon(p, ganancias, consigna, ms=3000, rizado=(0, 0, 0, 0), paso_us=20, fase_esc=10):
    """Lazo cerrado como en T_ctrl. Devuelve la medida y la salida de cada ms."""
    kp, ki, kd = ganancias
    ts = 1.0
    a0 = 1 + BETA_PID * ts
    c0 = (kp * (1 + BETA_PID * ts) + ki * ts * (1 + BETA_PID * ts) + kd * BETA_PID) / a0
    c1 = (-kp * (2 + BETA_PID * ts) + ki * ts + kd * 2 * BETA_PID) / a0
    c2 = (kp + kd * BETA_PID) / a0
    d1 = -(2 + BETA_PID * ts) / a0
    d2 = 1.0 / a0
    r = abs(consigna)
    e1 = e2 = u1 = u2 = 0.0
    w = v1 = v2 = th = pot = 0.0
    ys = np.empty(ms)
    us = np.empty(ms)
    for i in range(ms):
        v1, v2 = medir(w, th, rizado, v1, v2)
        e = r - v2
        u = c0 * e + c1 * e1 + c2 * e2 - d1 * u1 - d2 * u2
        u = min(max(u, 0.0), LIMITE_PCT)
        e2, e1, u2, u1 = e1, e, u1, u
        ys[i], us[i] = v2, u
        if (i - fase_esc) % PERIODO_ESC_MS == 0:
            pot = cuantizar(u, paso_us)
        par = p['K'] * max(pot - p['u0'], 0.0) if i >= int(round(p['D0'])) else 0.0
        w += (par - w) / p['tau']
        th += w * 1e-3
    return ys, us


def metricas(ys, us, r):
    """Las de escalon.c (en el sentido de la consigna)."""
    n = len(ys)
    cola = n - n // 5
    t10 = next((i for i in range(n) if ys[i] >= 0.1 * r), -1)
    t90 = next((i for i in range(n) if ys[i] >= 0.9 * r), -1)
    fuera = np.nonzero(np.abs(ys - r) > 0.05 * r)[0]
    return {
        'sobrepaso_pct': max(0.0, 100 * (ys.max() - r) / r),
        'subida_ms': (t90 - t10) if t10 >= 0 and t90 >= 0 else -1,
        'error_pct': 100 * (r - ys[cola:].mean()) / r,
        'establecimiento_ms': -1 if len(fuera) and fuera[-1] == n - 1 else (int(fuera[-1]) + 1 if len(fuera) else 0),
        'ruido_rad_s': float(ys[cola:].std()),
        'salida_max_pct': float(us.max()),
        'ms_en_el_limite': int(np.sum(us >= LIMITE_PCT - 0.005)),
    }


def leer_csv(ruta):
    por_escalon = {}
    with open(ruta, newline='') as f:
        for fila in csv.DictReader(f):
            por_escalon.setdefault(int(fila['escalon']), []).append(
                (int(fila['t_ms']), float(fila['medida_rad_s']), float(fila['salida_pct'])))
    return por_escalon


def a_ms(filas):
    t = np.array([f[0] for f in filas])
    u = np.interp(np.arange(t[-1] + 5), t, [f[2] for f in filas])
    return u, t, np.array([f[1] for f in filas])


def ajustar(args):
    datos = leer_csv(args.csv)
    por_rueda = {}
    for spec in args.escalones:
        n, rueda, consigna = spec.split(':')
        if float(consigna) > 0:  # en reversa el arranque del ESC es otro (~250 ms)
            por_rueda.setdefault(int(rueda), []).append((float(consigna), *a_ms(datos[int(n)])))
    modelo = {}
    for rueda, lista in sorted(por_rueda.items()):
        def resid(x):
            p = dict(K=x[0], u0=x[1], tau=x[2], D0=x[3])
            return np.concatenate([(planta_abierta(u, p)[t] - y) / c for c, u, t, y in lista])
        mejor = None
        for d0 in (80, 95, 110):
            for tau in (30, 80, 150):
                s = least_squares(resid, [0.42, 0.5, tau, d0], bounds=([0.1, -5, 5, 40], [1.0, 8, 600, 200]),
                                  diff_step=[1e-3, 1e-2, 1e-2, 5e-2])
                if mejor is None or s.cost < mejor.cost:
                    mejor = s
        p = dict(K=mejor.x[0], u0=mejor.x[1], tau=mejor.x[2], D0=mejor.x[3])
        # Rizado: amplitudes por escalón (la fase depende del ángulo inicial) y su media.
        a1s, a2s = [], []
        for c, u, t, y in lista:
            def resid_riz(x):
                return ((planta_abierta(u, p, tuple(x))[t] - y) / c)[t > 400]
            mejor_r = None
            for f1 in (0, 2, 4):
                for f2 in (0, 2, 4):
                    s = least_squares(resid_riz, [0.05, f1, 0.05, f2], bounds=([0, -10, 0, -10], [0.6, 10, 0.6, 10]))
                    if mejor_r is None or s.cost < mejor_r.cost:
                        mejor_r = s
            a1s.append(mejor_r.x[0])
            a2s.append(mejor_r.x[2])
        p['a1'] = float(np.mean(a1s))
        p['a2'] = float(np.mean(a2s))
        modelo[str(rueda)] = p
        print(f"rueda {rueda}: K {p['K']:.3f} rad/s por %, u0 {p['u0']:.2f} %, tau {p['tau']:.0f} ms, arranque {p['D0']:.0f} ms; "
              f"rizado {100 * p['a1']:.1f} % una vez por vuelta y {100 * p['a2']:.1f} % dos veces por vuelta del encoder")
    with open(args.salida, 'w') as f:
        json.dump(modelo, f, indent=1)
    print(f'modelo en {args.salida}')


def simular(args):
    with open(args.modelo) as f:
        p = json.load(f)[str(args.rueda)]
    res = []
    for k in range(8):  # el ángulo inicial no se conoce: 8 fases del rizado
        riz = (0, 0, 0, 0) if args.sin_rizado else (p['a1'], 2 * np.pi * k / 8, p['a2'], 2 * np.pi * ((3 * k) % 8) / 8)
        ys, us = escalon(p, (args.kp, args.ki, args.kd), args.consigna, rizado=riz, paso_us=args.paso_us)
        res.append(metricas(ys, us, abs(args.consigna)))
    for clave in res[0]:
        v = [m[clave] for m in res]
        print(f'{clave:20s} media {np.mean(v):8.2f}   de {np.min(v):8.2f} a {np.max(v):8.2f}')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='orden', required=True)
    a = sub.add_parser('ajustar', help='ajusta el modelo de cada rueda con los escalones grabados')
    a.add_argument('csv')
    a.add_argument('escalones', nargs='+', help='n:rueda:consigna, por ejemplo 1:1:5')
    a.add_argument('--salida', default='modelo.json')
    s = sub.add_parser('simular', help='simula un escalón con otras ganancias')
    s.add_argument('modelo')
    s.add_argument('rueda', type=int)
    s.add_argument('consigna', type=float)
    s.add_argument('kp', type=float)
    s.add_argument('ki', type=float)
    s.add_argument('kd', type=float)
    s.add_argument('--sin-rizado', action='store_true')
    s.add_argument('--paso-us', type=int, default=20, choices=(1, 20))
    args = ap.parse_args()
    (ajustar if args.orden == 'ajustar' else simular)(args)


if __name__ == '__main__':
    main()
