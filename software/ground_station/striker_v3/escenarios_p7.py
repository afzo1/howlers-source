#!/usr/bin/env python3
"""Striker v3 - carga de red para las mediciones de tiempo real (P7, guía 14).

Mientras la consola del robot mide (stats, hist), este programa genera desde la
PC la carga de red de los escenarios del plan (sección 7.2):

  teleop  (E2) late cada 100 ms y manda 'vel' cada 50 ms: 2 s en cada dirección
          (adelante, izquierda, atrás, derecha, giro a cada lado) y 0,6 s sin
          nada entre una y otra. Para el robot en el soporte.
  rutas   (E3) late cada 100 ms y repite una ruta (círculo de 0,5 m a 0,3 m/s si
          no se elige otra): la manda, espera su fin en la telemetría y 2 s
          después la vuelve a mandar. Con --basura N, además, N datagramas por
          segundo que el robot debe rechazar. Con --una, una sola ruta (para la
          corrida corta en el piso).
  basura  solo los datagramas que se rechazan, sin latido: el robot sigue en Idle.

Ningún datagrama de basura es una orden: no son JSON, son JSON sin un objeto,
con un tipo que no existe, con un campo que no sirve, cortados o de más de
512 B. El robot responde a cada uno «no valido» y los cuenta ('red' en la
consola); si alguno se aceptara, el resumen lo dice.

Al terminar (o con Ctrl+C) manda PARAR, deja de latir y escribe un resumen: lo
enviado, la telemetría recibida y sus huecos, las respuestas y los fines de
ruta. Lo guarda también en logs/p7_<escenario>_AAAAMMDD_HHMMSS.txt.

Uso (cierre antes la estación web: las dos usan el puerto 12346):
    python escenarios_p7.py --robot 192.168.1.50 teleop --min 10
    python escenarios_p7.py --robot 192.168.1.50 rutas --min 10 --basura 500
    python escenarios_p7.py --robot 192.168.1.50 rutas --una --tipo recta --basura 500
    python escenarios_p7.py --robot 192.168.1.50 basura --min 2 --basura 500
    python escenarios_p7.py --robot 127.0.0.1 teleop --min 0.5      # con robot_simulado.py
"""
import argparse
import collections
import json
import os
import random
import socket
import sys
import threading
import time
from datetime import datetime

PUERTO_ROBOT = 12345
PUERTO_TEL = 12346
LATIDO_S = 0.1
VEL_S = 0.05
ESPERA_ACK_S = 0.6
HUECO_S = 0.1  # la telemetría llega cada 20 ms: un hueco de más de 100 ms es pérdida

RUTAS = {
    "circulo": ({"tipo": "circulo", "R": 0.5, "horario": False, "vueltas": 1, "v": 0.3}, 2 * 3.1416 * 0.5 / 0.3),
    "recta": ({"tipo": "recta", "L": 1.5, "rumbo": 0, "v": 0.3}, 1.5 / 0.3),
    "ocho": ({"tipo": "ocho", "R": 0.4, "vueltas": 1, "v": 0.25}, 4 * 3.1416 * 0.4 / 0.25),
}


def basura(rng):
    """Un datagrama que el lector del robot rechaza (nunca una orden)."""
    k = rng.randrange(8)
    if k == 0:
        return b"basura " + bytes(rng.randrange(33, 127) for _ in range(rng.randrange(1, 40)))
    if k == 1:
        return bytes(rng.randrange(256) for _ in range(rng.randrange(1, 200)))
    if k == 2:
        return b'{"t":"xyz","seq":%d}' % rng.randrange(1000)
    if k == 3:
        return b'{"t":"vel","vx":"a","vy":0,"w":0}'
    if k == 4:
        return b'{"t":"ruta","tipo":"rec'
    if k == 5:
        return b"[1,2,3]"
    if k == 6:
        return b'{"seq":5,"vx":0.1}'
    return b'{"t":"xyz",' + b'"a":1,' * 90 + b'"b":2}'  # más de 512 B


class Prueba:
    def __init__(self, args):
        self.args = args
        self.robot = (args.robot, PUERTO_ROBOT)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.sock.bind(("0.0.0.0", PUERTO_TEL))
        except OSError as e:
            sys.exit("No se pudo abrir el puerto UDP %d (%s): cierre la estación web, que usa el mismo." %
                     (PUERTO_TEL, e))
        self.sock.settimeout(0.2)
        self.lock = threading.Lock()
        self.fin_hilos = threading.Event()
        self.latir = threading.Event()
        self.seq_latido = 0
        self.seq_orden = 0
        self.esperas = {}
        self.c = collections.Counter()  # contadores
        self.motivos = collections.Counter()  # rechazos de órdenes por motivo
        self.fines = collections.Counter()  # fines de ruta
        self.t_tel = None
        self.max_hueco = 0.0
        self.modo = ""
        self.fin = ""
        self.t0 = time.monotonic()
        self.lineas = []

    # ------------------------------------------------------------- envío
    def enviar(self, msg):
        try:
            self.sock.sendto(json.dumps(msg, separators=(",", ":")).encode(), self.robot)
            return True
        except OSError:
            with self.lock:
                self.c["errores de envío"] += 1
            return False

    def orden(self, msg):
        """Manda una orden con seq y espera su respuesta. Devuelve (ok, err)."""
        with self.lock:
            self.seq_orden += 1
            seq = self.seq_orden
            espera = [threading.Event(), None]
            self.esperas[seq] = espera
        self.enviar(dict(msg, seq=seq))
        llego = espera[0].wait(ESPERA_ACK_S)
        with self.lock:
            self.esperas.pop(seq, None)
            if not llego:
                self.c["órdenes sin respuesta"] += 1
                return False, "sin respuesta"
            ok, err = bool(espera[1].get("ok")), str(espera[1].get("err", ""))
            if not ok:
                self.motivos[err] += 1
            return ok, err

    def hilo_latido(self):
        prox = time.monotonic()
        while not self.fin_hilos.is_set():
            if self.latir.is_set():
                self.seq_latido += 1
                if self.enviar({"t": "hb", "seq": self.seq_latido}):
                    with self.lock:
                        self.c["latidos"] += 1
            prox = max(prox + LATIDO_S, time.monotonic())
            time.sleep(max(0.0, prox - time.monotonic()))

    def hilo_basura(self, por_s):
        """N datagramas por segundo desde otro socket; cuenta las respuestas."""
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setblocking(False)
        rng = random.Random(7)
        t0 = time.monotonic()
        enviados = 0
        while not self.fin_hilos.is_set():
            deben = int((time.monotonic() - t0) * por_s)
            while enviados < deben:
                try:
                    s.sendto(basura(rng), self.robot)
                except OSError:
                    with self.lock:
                        self.c["errores de envío"] += 1
                enviados += 1
            while True:
                try:
                    datos, _ = s.recvfrom(2048)
                except (BlockingIOError, OSError):
                    break
                try:
                    r = json.loads(datos.decode())
                except (ValueError, UnicodeDecodeError):
                    r = {}
                with self.lock:
                    if r.get("t") == "ack" and r.get("ok") is False:
                        self.c["basura rechazada"] += 1
                    else:
                        self.c["basura ACEPTADA"] += 1
            time.sleep(0.005)
        with self.lock:
            self.c["basura enviada"] = enviados
        s.close()

    # ---------------------------------------------------------- recepción
    def hilo_recepcion(self):
        while not self.fin_hilos.is_set():
            try:
                datos, _ = self.sock.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                time.sleep(0.05)
                continue
            ahora = time.monotonic()
            try:
                msg = json.loads(datos.decode())
            except (ValueError, UnicodeDecodeError):
                continue
            if not isinstance(msg, dict):
                continue
            with self.lock:
                if msg.get("t") == "tel":
                    self.c["telemetría"] += 1
                    if self.t_tel is not None:
                        hueco = ahora - self.t_tel
                        self.max_hueco = max(self.max_hueco, hueco)
                        if hueco > HUECO_S:
                            self.c["huecos de telemetría > 100 ms"] += 1
                    self.t_tel = ahora
                    self.modo = str(msg.get("modo", ""))
                    self.fin = str(msg.get("fin", ""))
                    if msg.get("falla"):
                        self.c["tramas con falla"] += 1
                elif msg.get("t") == "ack":
                    espera = self.esperas.get(msg.get("seq"))
                    if espera is not None:
                        espera[1] = msg
                        espera[0].set()
                    elif msg.get("ok") is False:  # los vel van sin seq
                        self.c["vel rechazados"] += 1
                        self.motivos[str(msg.get("err", ""))] += 1

    # ------------------------------------------------------------ escenarios
    def transcurrido(self):
        return time.monotonic() - self.t0

    def avance(self, prox):
        if self.transcurrido() < prox:
            return prox
        with self.lock:
            c = dict(self.c)
            fines = ", ".join("%s %d" % kv for kv in self.fines.items())
            rechazos = sum(self.motivos.values())
            modo = self.modo
        print("%5.0f s  modo %-8s telemetría %d (huecos %d)  vel %d  rutas %d%s  basura %d rechazada  rechazos %d" %
              (self.transcurrido(), modo or "-", c.get("telemetría", 0), c.get("huecos de telemetría > 100 ms", 0),
               c.get("vel enviados", 0), c.get("rutas aceptadas", 0), " (%s)" % fines if fines else "",
               c.get("basura rechazada", 0), rechazos), flush=True)
        return prox + 10.0

    def teleop(self, fin_s):
        v, w, lim = self.args.v, self.args.w, self.args.lim
        patron = [(v, 0, 0), (0, v, 0), (-v, 0, 0), (0, -v, 0), (0, 0, w), (0, 0, -w)]
        prox_avance = 10.0
        i = 0
        while self.transcurrido() < fin_s:
            vx, vy, wz = patron[i % len(patron)]
            i += 1
            t_fin = min(time.monotonic() + 2.0, self.t0 + fin_s)
            prox = time.monotonic()
            while time.monotonic() < t_fin:
                if self.enviar({"t": "vel", "vx": vx, "vy": vy, "w": wz, "lim": lim}):
                    with self.lock:
                        self.c["vel enviados"] += 1
                prox_avance = self.avance(prox_avance)
                prox += VEL_S
                time.sleep(max(0.0, prox - time.monotonic()))
            time.sleep(0.6)  # suelta los mandos

    def rutas(self, fin_s):
        base, largo_s = RUTAS[self.args.tipo]
        msg = dict({"t": "ruta", "lim": self.args.lim}, **base)
        prox_avance = 10.0
        while self.transcurrido() < fin_s:
            ok, err = self.orden(msg)
            if not ok:
                print("Ruta rechazada: %s; nuevo intento en 2 s" % err, flush=True)
                time.sleep(2.0)
                if self.args.una and self.c["rutas aceptadas"] == 0 and self.transcurrido() > 10:
                    break
                continue
            with self.lock:
                self.c["rutas aceptadas"] += 1
            limite = time.monotonic() + largo_s + 8.0  # aceleración, asentarse y margen
            vio_ruta = False
            while time.monotonic() < limite:
                with self.lock:
                    modo, fin = self.modo, self.fin
                vio_ruta = vio_ruta or modo == "ruta"
                if vio_ruta and modo != "ruta":
                    break
                prox_avance = self.avance(prox_avance)
                time.sleep(0.05)
            with self.lock:
                self.fines[fin if vio_ruta and fin else "sin fin en la telemetría"] += 1
            if self.args.una:
                break
            time.sleep(2.0)
            prox_avance = self.avance(prox_avance)

    def solo_basura(self, fin_s):
        prox_avance = 10.0
        while self.transcurrido() < fin_s:
            prox_avance = self.avance(prox_avance)
            time.sleep(0.1)

    # ------------------------------------------------------------- resumen
    def resumen(self, escenario):
        dur = self.transcurrido()
        with self.lock:
            c = dict(self.c)
            motivos = dict(self.motivos)
            fines = dict(self.fines)
        n_tel = c.get("telemetría", 0)
        lineas = ["Escenario %s contra %s: %.0f s (%s)" % (escenario, self.args.robot, dur,
                                                         datetime.now().strftime("%Y-%m-%d %H:%M"))]
        for k in ("latidos", "vel enviados", "rutas aceptadas", "basura enviada", "basura rechazada",
                  "basura ACEPTADA", "errores de envío", "órdenes sin respuesta", "vel rechazados",
                  "tramas con falla"):
            if c.get(k):
                lineas.append("  %-28s %d" % (k, c[k]))
        if n_tel or escenario != "basura":
            lineas.append("  %-28s %d (%.1f por segundo; huecos de más de 100 ms: %d; el mayor, %.0f ms)" %
                          ("telemetría", n_tel, n_tel / dur if dur > 0 else 0.0,
                           c.get("huecos de telemetría > 100 ms", 0), 1000.0 * self.max_hueco))
        for f, n in sorted(fines.items()):
            lineas.append("  fin de ruta %-16s %d" % (f, n))
        for m, n in sorted(motivos.items(), key=lambda kv: -kv[1]):
            lineas.append("  rechazo «%s»: %d" % (m, n))
        if c.get("basura ACEPTADA"):
            lineas.append("  ATENCIÓN: el robot aceptó datagramas de basura; mande este resumen.")
        texto = "\n".join(lineas)
        print("\n" + texto)
        carpeta = os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs")
        os.makedirs(carpeta, exist_ok=True)
        nombre = os.path.join(carpeta, "p7_%s_%s.txt" % (escenario, datetime.now().strftime("%Y%m%d_%H%M%S")))
        with open(nombre, "w", encoding="utf-8") as f:
            f.write(texto + "\n")
        print("Guardado en %s" % nombre)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robot", required=True, help="IP del robot (127.0.0.1 con robot_simulado.py)")
    ap.add_argument("escenario", choices=("teleop", "rutas", "basura"))
    ap.add_argument("--min", type=float, default=10.0, help="duración en minutos (10 por defecto)")
    ap.add_argument("--basura", type=int, default=0, help="datagramas rechazables por segundo (0 a 1000)")
    ap.add_argument("--v", type=float, default=0.15, help="teleop: velocidad en m/s (hasta 0,3)")
    ap.add_argument("--w", type=float, default=1.0, help="teleop: giro en rad/s (hasta 1,5)")
    ap.add_argument("--lim", type=int, default=None, help="límite de potencia en %% (30 en teleop, 50 en rutas)")
    ap.add_argument("--tipo", choices=sorted(RUTAS), default="circulo", help="rutas: cuál (círculo por defecto)")
    ap.add_argument("--una", action="store_true", help="rutas: una sola ruta y termina")
    args = ap.parse_args()
    if not 0 < args.v <= 0.3 or not 0 < args.w <= 1.5:
        ap.error("--v va de 0 a 0,3 m/s y --w de 0 a 1,5 rad/s")
    if args.lim is None:
        args.lim = 30 if args.escenario == "teleop" else 50
    if not 10 <= args.lim <= 75:
        ap.error("--lim va de 10 a 75")
    if not 0 <= args.basura <= 1000:
        ap.error("--basura va de 0 a 1000 por segundo")
    if args.escenario == "basura" and args.basura == 0:
        args.basura = 500
    if not 0 < args.min <= 30:
        ap.error("--min va de 0 a 30")
    try:
        socket.inet_aton(args.robot)
    except OSError:
        ap.error("--robot %r no es una IP: escriba la IP de la placa, la que da la consola al conectarse "
                 "(por ejemplo, --robot 172.20.10.14)" % args.robot)

    p = Prueba(args)
    hilos = [threading.Thread(target=p.hilo_recepcion, daemon=True),
             threading.Thread(target=p.hilo_latido, daemon=True)]
    if args.basura:
        hilos.append(threading.Thread(target=p.hilo_basura, args=(args.basura,), daemon=True))
    for h in hilos:
        h.start()
    fin_s = 60.0 * args.min
    print("Escenario %s durante %.1f min contra %s (Ctrl+C para terminar antes)." %
          (args.escenario, args.min, args.robot), flush=True)
    try:
        if args.escenario != "basura":
            p.latir.set()
            time.sleep(0.5)  # el robot ve el latido antes de la primera orden
        if args.escenario == "teleop":
            p.teleop(fin_s)
        elif args.escenario == "rutas":
            p.rutas(fin_s)
        else:
            p.solo_basura(fin_s)
    except KeyboardInterrupt:
        print("\nCortado con Ctrl+C.", flush=True)
    finally:
        if args.escenario != "basura":
            ok, err = p.orden({"t": "parar"})
            print("PARAR: %s" % ("aceptado" if ok else err), flush=True)
        p.latir.clear()
        time.sleep(0.3)
        p.fin_hilos.set()
        for h in hilos:
            h.join(timeout=1.0)
        p.resumen(args.escenario)


if __name__ == "__main__":
    main()
