#!/usr/bin/env python3
"""Robot simulado de Striker v3 (P6a).

Habla el protocolo UDP/JSON del firmware (docs/striker_v3/05_protocolo_udp.md)
para probar la estación web sin el robot. Sigue las mismas reglas que
firmware/apps/striker_v3: modos, latido de 300 ms, límites de S1 (0,35 m/s,
2 rad/s, potencia de 10 al 75 %), rutas con perfil trapezoidal (0,5 m/s²),
teleoperación con 'vel' que vale 250 ms y orden de 1 s, y corte de la ruta con
más de 30 cm o 30° de error durante 0,5 s.

La pose "real" sigue la orden con un retardo y un poco de deriva del rumbo
(como el patinaje de la rueda B en las baldosas); la telemetría lleva la pose
estimada (la real con algo de ruido) y la referencia.

Uso:
    python robot_simulado.py                 # escucha en 12345
    python robot_simulado.py --deriva 0.05   # más deriva del rumbo (rad/s a 0,3 m/s)
    python robot_simulado.py --autotune-s 6  # sesión de autotuning más corta

No mueve nada: es solo un programa en la PC.
"""
import argparse
import json
import math
import random
import socket
import time

PUERTO_ORDENES = 12345
PUERTO_TEL = 12346

# Límites de Striker 1 (robot.cpp y RouteTrajectory::Limits).
V_MAX = 0.35
W_MAX = 2.0
ACEL = 0.5
LARGO_MAX = 3.0
RADIO_MIN, RADIO_MAX = 0.15, 1.2
VUELTAS_MAX = 3
DURACION_MAX = 90.0
TECHO_PCT = 75
PLAZO_LATIDO = 0.3
VEL_VIGENCIA = 0.25
VEL_ORDEN = 1.0
VEL_SOLTAR = 0.5
K_POS, K_TH = 1.5, 2.0
MAX_CORR_V, MAX_CORR_W = 0.15, 1.0


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class Ruta:
    """Misma geometría que RouteTrajectory (marco de la pose inicial en el origen)."""

    def __init__(self, msg):
        self.tipo = msg["tipo"]
        if self.tipo == "wp":
            self.pts = msg["pts"]
            self.total = self.pts[-1][3]
            return
        self.v = float(msg["v"])
        if self.tipo == "recta":
            self.largo = float(msg["L"])
            self.rumbo = float(msg.get("rumbo", 0.0))
        else:
            self.radio = float(msg["R"])
            self.horario = bool(msg.get("horario", False)) and self.tipo == "circulo"
            vueltas = int(msg.get("vueltas", 1))
            self.largo = vueltas * 2.0 * math.pi * self.radio * (1 if self.tipo == "circulo" else 2)
        s_acel = self.v * self.v / (2 * ACEL)
        if self.largo >= 2 * s_acel:
            self.v_pico, self.t_acel = self.v, self.v / ACEL
            self.t_crucero = (self.largo - 2 * s_acel) / self.v
        else:
            self.v_pico = math.sqrt(self.largo * ACEL)
            self.t_acel, self.t_crucero = self.v_pico / ACEL, 0.0
        self.total = 2 * self.t_acel + self.t_crucero

    @staticmethod
    def validar(msg):
        """Texto del error (como el firmware) o None."""
        tipo = msg.get("tipo")
        if tipo == "wp":
            pts = msg.get("pts")
            if not isinstance(pts, list) or not 2 <= len(pts) <= 20:
                return "campo no valido: pts"
            if any(not isinstance(p, list) or len(p) != 4 for p in pts):
                return "campo no valido: pts"
            p0 = pts[0]
            mal = abs(p0[3]) > 1e-6 or math.hypot(p0[0], p0[1]) >= 0.005 or abs(wrap(p0[2])) >= 0.01
            for q, p in zip(pts, pts[1:]):
                dt = p[3] - q[3]
                d = math.hypot(p[0] - q[0], p[1] - q[1])
                if math.hypot(p[0], p[1]) > LARGO_MAX or dt < 0.1 or d / dt > V_MAX or \
                        abs(wrap(p[2] - q[2])) / dt > W_MAX:
                    mal = True
            if mal or pts[-1][3] > DURACION_MAX:
                return ("puntos no validos (el primero (0, 0, 0) en t = 0; t creciente; v <= %.2f m/s; "
                        "giro <= %.1f rad/s; <= %.0f s)" % (V_MAX, W_MAX, DURACION_MAX))
            return None
        if tipo not in ("recta", "circulo", "ocho"):
            return "campo no valido: tipo"
        v = msg.get("v")
        fuera = ("fuera de los limites (v <= %.2f m/s; recta <= %.1f m; radio %.2f-%.2f m; <= %u vueltas; "
                 "<= %.0f s)" % (V_MAX, LARGO_MAX, RADIO_MIN, RADIO_MAX, VUELTAS_MAX, DURACION_MAX))
        if not isinstance(v, (int, float)) or not 0.02 <= v <= V_MAX:
            return fuera
        if tipo == "recta":
            if not 0.05 <= msg.get("L", 0) <= LARGO_MAX:
                return fuera
        elif not RADIO_MIN <= msg.get("R", 0) <= RADIO_MAX or not 1 <= msg.get("vueltas", 1) <= VUELTAS_MAX:
            return fuera
        if Ruta(msg).total > DURACION_MAX:
            return fuera
        return None

    def referencia(self, t):
        """(x, y, th, vx, vy, w) en el instante t."""
        t = min(self.total, max(0.0, t))
        if self.tipo == "wp":
            k = 0
            while k + 2 < len(self.pts) and t >= self.pts[k + 1][3]:
                k += 1
            a, b = self.pts[k], self.pts[k + 1]
            dt = b[3] - a[3]
            lam = min(1.0, max(0.0, (t - a[3]) / dt))
            dth = wrap(b[2] - a[2])
            fin = t >= self.total
            return (a[0] + lam * (b[0] - a[0]), a[1] + lam * (b[1] - a[1]), a[2] + lam * dth,
                    0.0 if fin else (b[0] - a[0]) / dt, 0.0 if fin else (b[1] - a[1]) / dt,
                    0.0 if fin else dth / dt)
        if t <= self.t_acel:
            s, v = 0.5 * ACEL * t * t, ACEL * t
        elif t <= self.t_acel + self.t_crucero:
            s, v = 0.5 * ACEL * self.t_acel ** 2 + self.v_pico * (t - self.t_acel), self.v_pico
        else:
            tau = max(0.0, self.total - t)
            s, v = self.largo - 0.5 * ACEL * tau * tau, ACEL * tau
        if self.tipo == "recta":
            tx, ty = math.cos(self.rumbo), math.sin(self.rumbo)
            return s * tx, s * ty, 0.0, v * tx, v * ty, 0.0
        vuelta = 2 * math.pi * self.radio
        horario, sl = self.horario, s
        if self.tipo == "ocho":
            sl = 0.0 if s >= self.largo else math.fmod(s, 2 * vuelta)
            horario = sl >= vuelta
            if horario:
                sl -= vuelta
        phi = sl / self.radio
        lado = -1.0 if horario else 1.0
        return (self.radio * math.sin(phi), lado * self.radio * (1 - math.cos(phi)), 0.0,
                v * math.cos(phi), v * lado * math.sin(phi), 0.0)


class Robot:
    def __init__(self, args):
        self.args = args
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("0.0.0.0", args.puerto))
        self.sock.settimeout(0.002)
        self.pc = None
        self.t0 = time.monotonic()
        self.modo = "idle"
        self.falla = ""
        self.fin = ""
        self.t_latido = None
        self.x = self.y = self.th = 0.0
        self.th_ruedas = 0.0  # lo que dirian las ruedas: sin la deriva (patinaje) que ellas no ven
        self.vx = self.vy = self.w = 0.0  # velocidad real (marco del mundo)
        self.ref = (0.0, 0.0, 0.0)
        self.ruta = None
        self.t_ruta = 0.0
        self.t_error = 0.0
        self.cmd = (0.0, 0.0, 0.0, 0.0)  # vx, vy, w del cuerpo y hora
        self.sesion = False
        self.fin_orden = 0.0
        self.bloqueada = False
        self.t_ultima_vel = -10.0
        self.fin_autotune = 0.0

    # ------------------------------------------------------------------
    def log(self, texto):
        print("[%8.3f] %s" % (time.monotonic() - self.t0, texto), flush=True)

    def responder(self, dst, msg, ok, err=""):
        r = {"t": "ack", "ok": ok, "err": err}
        if "seq" in msg:
            r = {"t": "ack", "seq": msg["seq"], "ok": ok, "err": err}
        self.sock.sendto(json.dumps(r, separators=(",", ":")).encode(), dst)

    def enlace(self, ahora):
        return self.t_latido is not None and ahora - self.t_latido < PLAZO_LATIDO

    def a_idle(self, ahora, porque):
        if self.modo != "idle":
            self.log("%s -> idle (%s)" % (self.modo, porque))
        if self.sesion and porque != "sin 'vel' por 1 s":
            self.bloqueada = True
        self.modo = "idle"
        self.sesion = False
        self.ruta = None
        self.cmd = (0.0, 0.0, 0.0, 0.0)

    # ------------------------------------------------------------------
    def orden(self, msg, dst, ahora):
        t = msg.get("t")
        if t == "hb":
            if not self.enlace(ahora):
                self.log("enlace con la PC establecido (seq %s)" % msg.get("seq"))
            self.t_latido = ahora
            return
        if t == "parar":
            self.a_idle(ahora, "parar")
            self.responder(dst, msg, True)
            return
        if t == "rearmar":
            if self.modo == "falla":
                self.modo, self.falla = "idle", ""
            self.responder(dst, msg, True)
            return
        if t == "modo":
            m = msg.get("m")
            if m == "idle":
                self.a_idle(ahora, "modo idle")
                self.responder(dst, msg, True)
            elif m in ("teleop", "calibracion") and self.modo == "idle" and self.enlace(ahora):
                self.modo = m
                self.responder(dst, msg, True)
            else:
                self.responder(dst, msg, False, "no permitido")
            return
        if t == "vel":
            self.vel(msg, dst, ahora)
            return
        if t == "ruta":
            err = self.revisar_lim(msg.get("lim", 50)) or Ruta.validar(msg)
            if err is None and self.modo != "idle":
                err = "solo desde idle"
            if err is None and not self.enlace(ahora):
                err = "sin latido de la PC"
            if err:
                self.log("PC pide ruta %s: rechazado (%s)" % (msg.get("tipo"), err))
                self.responder(dst, msg, False, err)
                return
            self.ruta = Ruta(msg)
            self.t_ruta = ahora
            self.t_error = 0.0
            self.x = self.y = self.th = self.th_ruedas = 0.0
            self.vx = self.vy = self.w = 0.0
            self.modo, self.fin = "ruta", ""
            self.log("PC: ruta %s de %.1f s; la pose empieza en (0, 0, 0)" % (self.ruta.tipo, self.ruta.total))
            self.responder(dst, msg, True)
            return
        if t == "autotune":
            esc = msg.get("escala", 1)
            lim = msg.get("lim", 0)
            err = None
            if self.modo != "idle":
                err = "solo desde idle"
            elif not isinstance(msg.get("ip"), str) or msg["ip"].count(".") != 3:
                err = "campo no valido: ip"
            elif not 0.1 <= esc <= 1:
                err = "escala fuera de rango (0.1 a 1)"
            elif lim != 0 and not 10 <= lim <= TECHO_PCT:
                err = "limite de potencia fuera de rango (10 al techo de menuconfig, entero)"
            elif not self.enlace(ahora):
                err = "sin latido de la PC"
            if err:
                self.responder(dst, msg, False, err)
                return
            self.modo = "autotune"
            self.fin_autotune = ahora + self.args.autotune_s
            self.log("PC: autotune con %s:%s (simulado: %.0f s, sin servidor)" %
                     (msg["ip"], msg.get("puerto", 8888), self.args.autotune_s))
            self.responder(dst, msg, True)
            return
        self.responder(dst, msg, False, "tipo desconocido")

    @staticmethod
    def revisar_lim(lim):
        if not isinstance(lim, int) or not 10 <= lim <= TECHO_PCT:
            return "limite de potencia fuera de rango (10 al techo de menuconfig)"
        return None

    def vel(self, msg, dst, ahora):
        for k in ("vx", "vy", "w"):  # como el lector del firmware: números finitos
            v = msg.get(k)
            if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
                self.responder(dst, msg, False, "campo no valido: %s" % k)
                return
        vx, vy, w = (float(msg[k]) for k in ("vx", "vy", "w"))
        cero = vx == 0 and vy == 0 and w == 0
        if self.bloqueada and (cero or ahora - self.t_ultima_vel >= VEL_SOLTAR):
            self.bloqueada = False
        self.t_ultima_vel = ahora
        err = None
        if not self.sesion:
            err = self.revisar_lim(msg.get("lim", 50))
            if err is None and self.bloqueada:
                err = "suelte los mandos: la teleoperacion anterior se corto"
            elif err is None and self.modo not in ("idle", "teleop"):
                err = "solo desde idle o teleop"
            elif err is None and not self.enlace(ahora):
                err = "sin latido de la PC"
        if err is None and (math.hypot(vx, vy) > V_MAX or abs(w) > W_MAX):
            err = "velocidad fuera de rango"
        if err:
            self.responder(dst, msg, False, err)
            return
        if not self.sesion and cero:
            self.responder(dst, msg, True)
            return
        if not self.sesion:
            self.sesion = True
            self.modo, self.fin = "teleop", self.fin
            self.log("PC: teleop por la red (salida hasta %s %%)" % msg.get("lim", 50))
        self.cmd = (vx, vy, w, ahora)
        self.fin_orden = ahora + VEL_ORDEN
        self.responder(dst, msg, True)

    # ------------------------------------------------------------------
    def paso(self, dt, ahora):
        # Enlace: sin latido 300 ms en un modo que mueve -> idle.
        if self.modo in ("teleop", "ruta", "autotune") and not self.enlace(ahora):
            self.a_idle(ahora, "enlace perdido")
        bx = by = bw = 0.0
        if self.modo == "teleop":
            if ahora >= self.fin_orden:
                self.a_idle(ahora, "sin 'vel' por 1 s")
            elif ahora - self.cmd[3] < VEL_VIGENCIA:
                bx, by, bw = self.cmd[:3]
            self.ref = (self.x, self.y, self.th)
        elif self.modo == "ruta" and self.ruta is not None:
            t = ahora - self.t_ruta
            xr, yr, thr, fvx, fvy, fw = self.ruta.referencia(t + 0.15)  # anticipo como referenceAhead
            xr, yr, thr = self.ruta.referencia(t)[:3]
            self.ref = (xr, yr, thr)
            ex, ey, eth = xr - self.x, yr - self.y, wrap(thr - self.th)
            cx = max(-MAX_CORR_V, min(MAX_CORR_V, K_POS * ex))
            cy = max(-MAX_CORR_V, min(MAX_CORR_V, K_POS * ey))
            cw = max(-MAX_CORR_W, min(MAX_CORR_W, K_TH * eth))
            wvx, wvy = fvx + cx, fvy + cy
            c, s = math.cos(self.th), math.sin(self.th)
            bx, by, bw = c * wvx + s * wvy, -s * wvx + c * wvy, fw + cw
            if math.hypot(ex, ey) > 0.30 or abs(eth) > math.radians(30):
                self.t_error += dt
            else:
                self.t_error = 0.0
            if self.t_error >= 0.5:
                self.fin = "error"
                self.a_idle(ahora, "abortada: error de mas de 30 cm o 30 grados por 0,5 s")
            elif t >= self.ruta.total + 0.5:
                self.fin = "terminada"
                self.a_idle(ahora, "ruta terminada")
        elif self.modo == "autotune" and ahora >= self.fin_autotune:
            self.a_idle(ahora, "autotune terminado (simulado)")
        # Robot "real": primer orden (tau 0,1 s) y deriva del rumbo al avanzar.
        c, s = math.cos(self.th), math.sin(self.th)
        objetivo = (c * bx - s * by, s * bx + c * by, bw + self.args.deriva * math.hypot(bx, by) / 0.3)
        a = min(1.0, dt / 0.1)
        self.vx += a * (objetivo[0] - self.vx)
        self.vy += a * (objetivo[1] - self.vy)
        self.w += a * (objetivo[2] - self.w)
        if self.modo == "idle" or self.modo == "falla":
            self.vx = self.vy = self.w = 0.0
        self.x += self.vx * dt
        self.y += self.vy * dt
        self.th = wrap(self.th + self.w * dt)
        if self.modo not in ("idle", "falla"):
            deriva = self.args.deriva * math.hypot(bx, by) / 0.3
            self.th_ruedas = wrap(self.th_ruedas + (self.w - deriva) * dt)

    def telemetria(self, ahora):
        if self.pc is None:
            return
        r = self.args.ruido
        tel = {"t": "tel", "ms": int((ahora - self.t0) * 1000), "modo": self.modo,
               "x": round(self.x + random.gauss(0, r), 3), "y": round(self.y + random.gauss(0, r), 3),
               "th": round(wrap(self.th + random.gauss(0, r)), 3),
               "xr": round(self.ref[0], 3), "yr": round(self.ref[1], 3), "thr": round(self.ref[2], 3),
               "thi": round(wrap(self.th + random.gauss(0, r)), 3), "tho": round(self.th_ruedas, 3),
               "falla": self.falla, "fin": self.fin}
        if random.random() >= self.args.perdida:
            self.sock.sendto(json.dumps(tel, separators=(",", ":")).encode(), (self.pc, PUERTO_TEL))

    def correr(self):
        self.log("robot simulado escuchando en el puerto %d; telemetria al %d de la PC que hable" %
                 (self.args.puerto, PUERTO_TEL))
        t_prev = time.monotonic()
        prox_tel = t_prev
        while True:
            try:
                datos, dst = self.sock.recvfrom(2048)
                ahora = time.monotonic()
                if not datos or len(datos) > 512:
                    self.responder(dst, {}, False, "datagrama vacio o de mas de 512 B")
                    continue
                try:
                    msg = json.loads(datos.decode())
                    if not isinstance(msg, dict):
                        raise ValueError
                except (ValueError, UnicodeDecodeError):
                    self.responder(dst, {}, False, "no es un objeto JSON valido")
                    continue
                if "t" not in msg:
                    self.responder(dst, msg, False, "falta el campo t")
                    continue
                self.pc = dst[0]
                self.orden(msg, dst, ahora)
            except socket.timeout:
                pass
            ahora = time.monotonic()
            dt = ahora - t_prev
            if dt >= 0.005:
                self.paso(dt, ahora)
                t_prev = ahora
            if ahora >= prox_tel:
                self.telemetria(ahora)
                prox_tel += 0.02
                if prox_tel < ahora:
                    prox_tel = ahora + 0.02


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--puerto", type=int, default=PUERTO_ORDENES)
    ap.add_argument("--deriva", type=float, default=0.03, help="deriva del rumbo en rad/s a 0,3 m/s")
    ap.add_argument("--ruido", type=float, default=0.002, help="ruido de la pose estimada (m y rad)")
    ap.add_argument("--perdida", type=float, default=0.0, help="fraccion de tramas de telemetria perdidas")
    ap.add_argument("--autotune-s", type=float, default=35.0, help="duracion simulada del autotuning")
    args = ap.parse_args()
    try:
        Robot(args).correr()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
