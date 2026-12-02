#!/usr/bin/env python3
"""Striker v3 - estación web (P6a).

Habla con el robot (o con robot_simulado.py) por UDP/JSON, según
docs/striker_v3/05_protocolo_udp.md:
  - late cada 100 ms mientras la página esté abierta (si la página se cierra o
    se congela, a los 3 s deja de latir y el robot se detiene por su cuenta);
  - manda las rutas, el autotuning, la teleoperación (cada 50 ms mientras se
    pulsan las teclas) y PARAR;
  - recibe la telemetría (50 Hz) y guarda cada corrida en
    logs/AAAAMMDD_HHMMSS_<ruta>.csv, con los errores ex, ey y eθ.

Uso:
    pip install flask
    python app.py --robot 192.168.1.50      # IP del robot (la escribe al conectarse al WiFi)
    python app.py --robot 127.0.0.1         # con robot_simulado.py en esta misma PC
y abrir http://localhost:5000
"""
import argparse
import collections
import csv
import json
import math
import os
import socket
import threading
import time
from datetime import datetime

from flask import Flask, jsonify, render_template, request

PUERTO_ROBOT = 12345
PUERTO_TEL = 12346
LATIDO_S = 0.1
VEL_S = 0.05
VEL_FRESCA_S = 0.3  # la página manda la teleoperación cada 100 ms; sin ella 300 ms, se deja de mandar
PAGINA_VIVA_S = 3.0  # sin consultas de la página por 3 s, se deja de latir
ESPERA_ACK_S = 0.6
MODOS_CORRIDA = ("ruta", "teleop", "autotune")


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def hora():
    return datetime.now().strftime("%H:%M:%S")


class Estacion:
    def __init__(self, ip_robot, carpeta_logs):
        self.ip_robot = ip_robot
        self.carpeta_logs = carpeta_logs
        os.makedirs(carpeta_logs, exist_ok=True)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("0.0.0.0", PUERTO_TEL))  # telemetría y respuestas llegan aquí
        self.sock.settimeout(0.2)
        self.lock = threading.Lock()
        self.seq_latido = 0
        self.seq_orden = 0
        self.esperas = {}  # seq -> [Event, respuesta]
        self.tel = None
        self.t_tel = 0.0
        self.marcas_tel = collections.deque(maxlen=100)
        self.latidos = 0
        self.t_pagina = 0.0
        self.vel = None  # (vx, vy, w, lim)
        self.t_vel = 0.0
        self.ack_vel = ""
        self.eventos = collections.deque(maxlen=40)
        self.corrida = None
        self.num_corrida = 0
        self.corridas = collections.deque(maxlen=12)
        self.nombre_ruta = None
        self.t_nombre_ruta = 0.0
        self.ip_local = self._ip_local()

    def _ip_local(self):
        """IP de esta PC en la red del robot (para el autotuning)."""
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.connect((self.ip_robot, PUERTO_ROBOT))
            ip = s.getsockname()[0]
            s.close()
            return ip
        except OSError:
            return ""

    def evento(self, texto):
        with self.lock:
            self.eventos.append([hora(), texto])

    # ------------------------------------------------------------------ envío
    def _enviar(self, msg):
        datos = json.dumps(msg, separators=(",", ":")).encode()
        self.sock.sendto(datos, (self.ip_robot, PUERTO_ROBOT))

    def orden(self, msg, esperar=ESPERA_ACK_S):
        """Manda una orden con seq y espera la respuesta. Devuelve (ok, err)."""
        with self.lock:
            self.seq_orden += 1
            seq = self.seq_orden
            espera = [threading.Event(), None]
            self.esperas[seq] = espera
        msg = dict(msg, seq=seq)
        try:
            self._enviar(msg)
        except OSError as e:
            with self.lock:
                self.esperas.pop(seq, None)
            return False, "no se pudo enviar (%s)" % e
        llego = espera[0].wait(esperar)
        with self.lock:
            self.esperas.pop(seq, None)
        if not llego:
            return False, "el robot no respondio en %.1f s" % esperar
        return bool(espera[1].get("ok")), str(espera[1].get("err", ""))

    def hilo_envio(self):
        prox_latido = prox_vel = time.monotonic()
        while True:
            ahora = time.monotonic()
            if ahora >= prox_latido:
                prox_latido = max(prox_latido + LATIDO_S, ahora)
                if ahora - self.t_pagina < PAGINA_VIVA_S:
                    self.seq_latido += 1
                    try:
                        self._enviar({"t": "hb", "seq": self.seq_latido})
                        self.latidos += 1
                    except OSError:
                        pass
            if ahora >= prox_vel:
                prox_vel = max(prox_vel + VEL_S, ahora)
                with self.lock:
                    v = self.vel if ahora - self.t_vel < VEL_FRESCA_S else None
                if v is not None:
                    try:  # sin seq: el robot responde sin seq y la respuesta se guarda en ack_vel
                        self._enviar({"t": "vel", "vx": v[0], "vy": v[1], "w": v[2], "lim": v[3]})
                    except OSError:
                        pass
            time.sleep(0.005)

    # ------------------------------------------------------------- recepción
    def hilo_recepcion(self):
        while True:
            try:
                datos, _ = self.sock.recvfrom(2048)
            except socket.timeout:
                self._revisar_corrida_sin_tel()
                continue
            except OSError:
                time.sleep(0.1)
                continue
            try:
                msg = json.loads(datos.decode())
            except (ValueError, UnicodeDecodeError):
                continue
            if not isinstance(msg, dict):
                continue
            if msg.get("t") == "tel":
                self._telemetria(msg)
            elif msg.get("t") == "ack":
                self._respuesta(msg)

    def _respuesta(self, msg):
        with self.lock:
            if "seq" in msg:
                espera = self.esperas.get(msg["seq"])
                if espera is not None:
                    espera[1] = msg
                    espera[0].set()
                return
            # sin seq: respuesta a un 'vel'
            err = "" if msg.get("ok") else str(msg.get("err", ""))
            if err and err != self.ack_vel:
                self.eventos.append([hora(), "teleoperacion rechazada: " + err])
            self.ack_vel = err

    def _telemetria(self, msg):
        ahora = time.monotonic()
        with self.lock:
            anterior = self.tel
            self.tel = msg
            self.t_tel = ahora
            self.marcas_tel.append(ahora)
            modo = msg.get("modo", "")
            if anterior is not None and anterior.get("modo") != modo:
                self.eventos.append([hora(), "modo: %s -> %s" % (anterior.get("modo"), modo)])
            c = self.corrida
            if c is not None and c["activa"] and modo != c["modo"]:
                self._cerrar_corrida(msg.get("fin", "") if c["modo"] == "ruta" else "")
                c = None
            if (c is None or not c["activa"]) and modo in MODOS_CORRIDA:
                self._abrir_corrida(modo, ahora)
            c = self.corrida
            if c is not None and c["activa"]:
                self._agregar(c, msg, ahora)

    def _abrir_corrida(self, modo, ahora):
        nombre = modo
        if modo == "ruta" and self.nombre_ruta and ahora - self.t_nombre_ruta < 5.0:
            nombre = self.nombre_ruta
        self.nombre_ruta = None
        archivo = "%s_%s.csv" % (datetime.now().strftime("%Y%m%d_%H%M%S"), nombre)
        f = open(os.path.join(self.carpeta_logs, archivo), "w", newline="")
        w = csv.writer(f)
        w.writerow(["t_s", "ms", "modo", "x_m", "y_m", "th_rad", "xr_m", "yr_m", "thr_rad",
                    "ex_m", "ey_m", "eth_rad", "thi_rad", "tho_rad", "falla", "fin"])
        self.num_corrida += 1
        self.corrida = {"id": self.num_corrida, "nombre": nombre, "modo": modo, "activa": True,
                        "archivo": archivo, "f": f, "w": w, "t0": ahora, "ms0": None, "puntos": [],
                        "fin": "", "resumen": None}
        self.eventos.append([hora(), "corrida %d (%s): guardando en logs/%s" % (self.num_corrida, nombre, archivo)])

    def _agregar(self, c, msg, ahora):
        try:
            ms = int(msg["ms"])
            x, y, th = float(msg["x"]), float(msg["y"]), float(msg["th"])
            xr, yr, thr = float(msg["xr"]), float(msg["yr"]), float(msg["thr"])
        except (KeyError, TypeError, ValueError):
            return
        if c["ms0"] is None:
            c["ms0"] = ms
        t = (ms - c["ms0"]) / 1000.0
        ex, ey, eth = xr - x, yr - y, wrap(thr - th)  # como el plan (6.6): referencia menos estimado
        c["puntos"].append([round(t, 3), x, y, th, xr, yr, thr])
        c["w"].writerow([("%.3f" % t), ms, msg.get("modo", ""), x, y, th, xr, yr, thr,
                         ("%.4f" % ex), ("%.4f" % ey), ("%.4f" % eth), msg.get("thi", ""), msg.get("tho", ""),
                         msg.get("falla", ""), msg.get("fin", "")])

    def _cerrar_corrida(self, fin):
        c = self.corrida
        c["activa"] = False
        c["fin"] = fin
        c["f"].close()
        pts = c["puntos"]
        r = {"id": c["id"], "nombre": c["nombre"], "archivo": c["archivo"], "fin": fin,
             "dur_s": round(pts[-1][0], 1) if pts else 0.0, "n": len(pts)}
        if pts:
            ex = [p[4] - p[1] for p in pts]
            ey = [p[5] - p[2] for p in pts]
            et = [wrap(p[6] - p[3]) for p in pts]
            rms = lambda v: math.sqrt(sum(a * a for a in v) / len(v))  # noqa: E731
            r.update(rms_ex_cm=round(100 * rms(ex), 1), rms_ey_cm=round(100 * rms(ey), 1),
                     rms_eth_gr=round(math.degrees(rms(et)), 1),
                     max_ex_cm=round(100 * max(abs(a) for a in ex), 1),
                     max_ey_cm=round(100 * max(abs(a) for a in ey), 1),
                     max_eth_gr=round(math.degrees(max(abs(a) for a in et)), 1))
        c["resumen"] = r
        self.corridas.appendleft(r)
        texto = "corrida %d (%s) terminada%s: %.1f s, %d muestras" % (
            c["id"], c["nombre"], (" (" + fin + ")") if fin else "", r["dur_s"], r["n"])
        if c["modo"] == "ruta" and pts:
            texto += "; RMS ex %.1f cm, ey %.1f cm, eth %.1f grados" % (r["rms_ex_cm"], r["rms_ey_cm"],
                                                                         r["rms_eth_gr"])
        self.eventos.append([hora(), texto])

    def _revisar_corrida_sin_tel(self):
        with self.lock:
            c = self.corrida
            if c is not None and c["activa"] and time.monotonic() - self.t_tel > 1.0:
                self._cerrar_corrida("sin telemetria")

    # ---------------------------------------------------------------- estado
    def estado(self, id_corrida, desde):
        ahora = time.monotonic()
        with self.lock:
            self.t_pagina = ahora
            while self.marcas_tel and ahora - self.marcas_tel[0] > 2.0:
                self.marcas_tel.popleft()
            c = self.corrida
            datos = {
                "robot": self.ip_robot,
                "ip_local": self.ip_local,
                "latidos": self.latidos,
                "tel": self.tel,
                "edad_tel_ms": int(1000 * (ahora - self.t_tel)) if self.tel else None,
                "tel_hz": round(len(self.marcas_tel) / 2.0, 1),
                "ack_vel": self.ack_vel,
                "eventos": list(self.eventos)[-15:],
                "corridas": list(self.corridas),
                "corrida": None,
            }
            if c is not None:
                if c["id"] != id_corrida:
                    desde = 0
                desde = max(0, min(desde, len(c["puntos"])))
                datos["corrida"] = {"id": c["id"], "nombre": c["nombre"], "modo": c["modo"],
                                    "activa": c["activa"], "archivo": c["archivo"], "fin": c["fin"],
                                    "desde": desde, "puntos": c["puntos"][desde:], "resumen": c["resumen"]}
            return datos

    def teleop(self, vx, vy, w, lim):
        with self.lock:
            self.vel = (vx, vy, w, lim)
            self.t_vel = time.monotonic()
            return self.ack_vel

    def soltar(self):
        with self.lock:
            self.vel = None


def crear_app(est):
    app = Flask(__name__)

    def numero(d, k, defecto=None):
        v = d.get(k, defecto)
        if v is None or isinstance(v, bool):
            raise ValueError("falta %s" % k)
        return float(v)

    @app.route("/")
    def index():
        return render_template("index.html")

    @app.route("/estado")
    def estado():
        try:
            id_corrida = int(request.args.get("corrida", -1))
            desde = int(request.args.get("desde", 0))
        except ValueError:
            id_corrida, desde = -1, 0
        return jsonify(est.estado(id_corrida, desde))

    @app.route("/parar", methods=["POST"])
    def parar():
        est.soltar()
        ok, err = est.orden({"t": "parar"}, esperar=0.3)
        if not ok and err.startswith("el robot no respondio"):
            ok, err = est.orden({"t": "parar"}, esperar=0.3)  # una vez mas
        est.evento("PARAR: " + ("ok" if ok else err))
        return jsonify(ok=ok, err=err)

    @app.route("/rearmar", methods=["POST"])
    def rearmar():
        ok, err = est.orden({"t": "rearmar"})
        est.evento("rearmar: " + ("ok" if ok else err))
        return jsonify(ok=ok, err=err)

    @app.route("/ruta", methods=["POST"])
    def ruta():
        d = request.get_json(silent=True) or {}
        tipo = d.get("tipo")
        try:
            lim = int(numero(d, "lim", 50))
            msg = {"t": "ruta", "tipo": tipo, "lim": lim}
            if tipo == "recta":
                msg.update(L=numero(d, "L"), rumbo=round(math.radians(numero(d, "rumbo_gr", 0)), 4),
                           v=numero(d, "v"))
                nombre = "recta_L%.2f_v%.2f" % (msg["L"], msg["v"])
            elif tipo in ("circulo", "ocho"):
                msg.update(R=numero(d, "R"), vueltas=int(numero(d, "vueltas", 1)), v=numero(d, "v"))
                if tipo == "circulo":
                    msg["horario"] = bool(d.get("horario", False))
                nombre = "%s%s_R%.2f_v%.2f" % (tipo, "_horario" if msg.get("horario") else "", msg["R"], msg["v"])
            elif tipo == "wp":
                pts = [[round(float(a), 3) for a in p] for p in d.get("pts", [])]
                if any(len(p) != 4 for p in pts):
                    raise ValueError("cada punto lleva x, y, theta y t")
                msg["pts"] = pts
                nombre = "puntos_%d" % len(pts)
            else:
                raise ValueError("tipo de ruta desconocido")
        except (TypeError, ValueError) as e:
            return jsonify(ok=False, err=str(e))
        if len(json.dumps(msg, separators=(",", ":"))) > 512:
            return jsonify(ok=False, err="la ruta no cabe en un datagrama (512 B): use menos puntos o decimales")
        est.soltar()
        if est.tel is not None and est.tel.get("modo") == "teleop":
            est.orden({"t": "parar"}, esperar=0.3)  # la ruta solo empieza desde idle
            time.sleep(0.3)
        with est.lock:
            est.nombre_ruta = nombre
            est.t_nombre_ruta = time.monotonic()
        ok, err = est.orden(msg)
        if not ok:
            with est.lock:
                est.nombre_ruta = None
        est.evento("ruta %s: %s" % (nombre, "aceptada" if ok else "rechazada (%s)" % err))
        return jsonify(ok=ok, err=err)

    @app.route("/autotune", methods=["POST"])
    def autotune():
        d = request.get_json(silent=True) or {}
        try:
            msg = {"t": "autotune", "ip": str(d.get("ip", "")).strip(), "puerto": int(numero(d, "puerto", 8888)),
                   "escala": numero(d, "escala", 1.0), "lim": int(numero(d, "lim", 0)),
                   "solo_datos": bool(d.get("solo_datos", False))}
        except (TypeError, ValueError) as e:
            return jsonify(ok=False, err=str(e))
        est.soltar()
        ok, err = est.orden(msg)
        est.evento("autotune con %s:%d: %s" % (msg["ip"], msg["puerto"], "aceptado" if ok else "rechazado (%s)" % err))
        return jsonify(ok=ok, err=err)

    @app.route("/vel", methods=["POST"])
    def vel():
        d = request.get_json(silent=True) or {}
        try:
            err = est.teleop(numero(d, "vx"), numero(d, "vy"), numero(d, "w"), int(numero(d, "lim", 50)))
        except (TypeError, ValueError) as e:
            return jsonify(ok=False, err=str(e))
        return jsonify(ok=not err, err=err)

    return app


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robot", required=True, help="IP del robot (127.0.0.1 con robot_simulado.py)")
    ap.add_argument("--puerto-web", type=int, default=5000)
    ap.add_argument("--logs", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs"))
    args = ap.parse_args()
    est = Estacion(args.robot, args.logs)
    threading.Thread(target=est.hilo_envio, daemon=True).start()
    threading.Thread(target=est.hilo_recepcion, daemon=True).start()
    print("Estacion web: http://localhost:%d (robot %s; telemetria en el puerto %d; CSV en %s)" %
          (args.puerto_web, args.robot, PUERTO_TEL, args.logs), flush=True)
    crear_app(est).run(host="127.0.0.1", port=args.puerto_web, debug=False, threaded=True)


if __name__ == "__main__":
    main()
