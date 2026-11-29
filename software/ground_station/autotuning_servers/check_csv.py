# Revisa un CSV de telemetria (dt entre muestras e historial de errores), paso 2
# de la seccion 11 del README de bench_pid_autotuning. Copiado tal cual del
# Apendice B de firmware/apps/bench_pid_autotuning/README.md.
# Uso: python3 check_csv.py telemetry_logs/<archivo>.csv
"""Sanidad de un CSV de telemetría (data_logger_server.py / python_server.py)."""
import sys
import numpy as np
import pandas as pd

df = pd.read_csv(sys.argv[1])
dt = np.diff(df.timestamp_ms.values.astype(float))
print(
    f"muestras={len(df)}  dt mediano={np.median(dt):.1f} ms  "
    f"p95={np.percentile(dt, 95):.1f} ms  max={dt.max():.0f} ms"
)

ok = True
for m in range(3):
    e  = df[f"motor_setpoint_{m}"] - df[f"motor_state_{m}"]
    d0 = np.abs(df[f"error_{m}_k"] - e).max()
    d1 = np.abs(df[f"error_{m}_k1"].values[1:] - df[f"error_{m}_k"].values[:-1]).max()
    d2 = np.abs(df[f"error_{m}_k2"].values[2:] - df[f"error_{m}_k"].values[:-2]).max()
    print(f"rueda {m}: |e(k)-(sp-st)|={d0:.1e}  hist k-1={d1:.1e}  hist k-2={d2:.1e}")
    ok &= max(d0, d1, d2) < 1e-3

st = [f"motor_state_{m}" for m in range(3)]
sp = [f"motor_setpoint_{m}" for m in range(3)]
print(
    "max |state|:", df[st].abs().max().round(2).tolist(),
    " max |setpoint|:", df[sp].abs().max().round(2).tolist()
)
print("OK" if ok else "REVISAR: historial de errores inconsistente")
