#!/usr/bin/env python3
"""Latido y ordenes para striker_v3 (paquete P3b) desde la PC.

Envia el latido {"t":"hb","seq":N} cada 100 ms a la placa, muestra la
telemetria y las respuestas, y mide cuanto tarda la placa en volver a Idle
cuando el latido se corta. Solo usa la biblioteca estandar de Python 3.

Solo para la segunda placa. El script pide teleop, que hasta P4a no mueve
motores (en P4a solo se mueve un motor con el comando "motor" de la consola,
en modo calibracion). Cuando teleop mueva motores, no lo use con el robot.

Uso:
  python latido_pc.py --ip 192.168.43.17                    # latido y telemetria
  python latido_pc.py --ip 192.168.43.17 --prueba-corte 10  # 10 cortes medidos

Mientras corre sin --prueba-corte, escriba una letra y Enter:
  t  pedir teleop    i  pedir idle    r  rearmar
  c  cortar el latido (otra c lo reanuda)
  e  estado          q  salir
"""

import argparse
import json
import socket
import sys
import threading
import time

PUERTO_PLACA = 12345  # ordenes y latidos (en la placa)
PUERTO_PC = 12346  # telemetria y respuestas (en esta PC)
CRITERIO_PLACA_MS = (280.0, 320.0)  # 300 ms +-20 ms (plan, Fase 3), medido en la placa

_imprimir_lock = threading.Lock()


def imprimir(texto):
    with _imprimir_lock:
        print(texto, flush=True)


def ahora():
    return time.perf_counter()


class Enlace:
    """Un socket UDP en el puerto 12346: envia a la placa y recibe de ella."""

    def __init__(self, ip, puerto_placa, puerto_pc, periodo_s):
        self.destino = (ip, puerto_placa)
        self.periodo_s = periodo_s
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.sock.bind(("", puerto_pc))
        except OSError as e:
            raise SystemExit(
                f"No se pudo abrir el puerto UDP {puerto_pc} de la PC ({e}). "
                "Hay otra ventana con este script abierta?"
            )
        self.sock.settimeout(0.2)
        self.lock = threading.Lock()
        self.cambio = threading.Condition(self.lock)
        self.corriendo = True
        self.latido_activo = True
        self.seq_latido = 0
        self.seq_orden = 0
        self.t_ultimo_latido = None
        self.modo = None
        self.historial = []  # (t, modo, falla) en cada cambio de modo
        self.acks = {}  # seq -> (t, ok, err)
        self.tel_recibidas = 0
        self.t_primera_tel = None
        self.t_ultima_tel = None
        self.ms_placa = None
        self.mostrar = True

    def enviar(self, mensaje):
        datos = json.dumps(mensaje, separators=(",", ":")).encode("ascii")
        try:
            self.sock.sendto(datos, self.destino)
        except OSError as e:
            imprimir(f"No se pudo enviar a la placa: {e}")

    def hilo_latido(self):
        t0 = ahora()
        k = 0
        while self.corriendo:
            k += 1
            espera = t0 + k * self.periodo_s - ahora()
            if espera > 0:
                time.sleep(espera)
            elif espera < -self.periodo_s:
                t0, k = ahora(), 0  # la PC se atraso mucho: sin rafagas
            with self.lock:
                if not self.latido_activo:
                    continue
                self.seq_latido += 1
                self.enviar({"t": "hb", "seq": self.seq_latido})
                self.t_ultimo_latido = ahora()

    def hilo_recepcion(self):
        while self.corriendo:
            try:
                datos, _ = self.sock.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                continue  # en Windows, un aviso de puerto cerrado llega como error al leer
            t = ahora()
            try:
                msg = json.loads(datos.decode("utf-8", "replace"))
            except ValueError:
                continue
            if not isinstance(msg, dict):
                continue
            if msg.get("t") == "tel":
                modo = msg.get("modo")
                falla = msg.get("falla", "")
                with self.cambio:
                    self.tel_recibidas += 1
                    self.ms_placa = msg.get("ms")
                    self.t_ultima_tel = t
                    if self.t_primera_tel is None:
                        self.t_primera_tel = t
                    if modo != self.modo:
                        self.modo = modo
                        self.historial.append((t, modo, falla))
                        if self.mostrar:
                            imprimir(f"  placa: modo {modo}" + (f" (falla: {falla})" if falla else ""))
                    self.cambio.notify_all()
            elif msg.get("t") == "ack":
                with self.cambio:
                    self.acks[msg.get("seq")] = (t, msg.get("ok"), msg.get("err", ""))
                    self.cambio.notify_all()

    def ordenar(self, mensaje, espera_s=1.0):
        """Envia una orden con seq y espera su respuesta. Devuelve (ok, err) o None."""
        with self.lock:
            self.seq_orden += 1
            seq = self.seq_orden
        mensaje = dict(mensaje, seq=seq)
        self.enviar(mensaje)
        limite = ahora() + espera_s
        with self.cambio:
            while seq not in self.acks:
                falta = limite - ahora()
                if falta <= 0:
                    return None
                self.cambio.wait(falta)
            _, ok, err = self.acks.pop(seq)
        return ok, err

    def esperar_cambio(self, modo, desde, espera_s):
        """Instante del primer cambio a 'modo' que llego despues de 'desde'."""
        limite = ahora() + espera_s
        with self.cambio:
            while True:
                for t, m, _ in self.historial:
                    if t >= desde and m == modo:
                        return t
                falta = limite - ahora()
                if falta <= 0:
                    return None
                self.cambio.wait(falta)

    def esperar_telemetria(self, espera_s):
        limite = ahora() + espera_s
        with self.cambio:
            while self.tel_recibidas == 0:
                falta = limite - ahora()
                if falta <= 0:
                    return False
                self.cambio.wait(falta)
        return True

    def cortar(self):
        """Detiene el latido. Devuelve el instante del ultimo latido enviado."""
        with self.lock:
            self.latido_activo = False
            return self.t_ultimo_latido

    def reanudar(self):
        with self.lock:
            self.latido_activo = True

    def cerrar(self):
        self.corriendo = False
        time.sleep(0.3)
        self.sock.close()


def ayuda_sin_telemetria(ip):
    imprimir(
        "No llega telemetria de la placa. Revise:\n"
        f"  1. que {ip} sea la IP que la placa escribe al conectarse ('WiFi: conectado. IP de la placa: ...');\n"
        "  2. que la PC y la placa esten en la misma red de 2,4 GHz;\n"
        "  3. el firewall de Windows: permita Python en redes privadas (o marque la red como privada);\n"
        "  4. en la consola de la placa, el comando 'red': si 'Datagramas' sigue en 0, no le llega nada."
    )


def explicar_rechazo(err):
    if err == "sensores no listos":
        return "escriba 'simular sensores on' en la consola de la placa y repita."
    if err == "sin latido de la PC":
        return "la placa todavia no recibe el latido; espere unos segundos y repita."
    if err.startswith("en falla"):
        return "la placa esta en falla: escriba 'rearmar' en su consola."
    return "vea la consola de la placa."


def prueba_corte(enlace, repeticiones):
    veces = "vez" if repeticiones == 1 else "veces"
    imprimir(f"Prueba de corte: {repeticiones} {veces}. En cada una: teleop, 1,5 s, cortar el latido y medir.")
    imprimir("La medida de la PC suma el viaje por WiFi de ida y vuelta y el ciclo de T_nav (hasta 10 ms);")
    imprimir("el criterio del plan (300 +-20 ms) se revisa con la linea 'enlace perdido' de la consola.")
    enlace.mostrar = False
    medidas = []
    for i in range(1, repeticiones + 1):
        enlace.reanudar()
        time.sleep(1.0)
        t_orden = ahora()
        respuesta = enlace.ordenar({"t": "modo", "m": "teleop"})
        if respuesta is None:
            imprimir("La placa no respondio a la orden de teleop.")
            break
        ok, err = respuesta
        if not ok:
            imprimir(f"La placa rechazo teleop: {err}. Solucion: {explicar_rechazo(err)}")
            break
        if enlace.esperar_cambio("teleop", t_orden, 1.0) is None:
            imprimir("La telemetria no mostro teleop en 1 s.")
            break
        time.sleep(1.5)
        if enlace.modo != "teleop":
            imprimir(f"  corte {i:2d}: la placa salio de teleop antes del corte (perdio latidos?); se repite")
            continue
        t_corte = enlace.cortar()
        t_idle = enlace.esperar_cambio("idle", t_corte, 2.0)
        if t_idle is None:
            imprimir(f"  corte {i:2d}: la placa no volvio a idle en 2 s")
            break
        ms = (t_idle - t_corte) * 1000.0
        medidas.append(ms)
        imprimir(f"  corte {i:2d}: idle {ms:6.1f} ms despues del ultimo latido (vista desde la PC)")
        time.sleep(0.5)
    enlace.reanudar()
    enlace.mostrar = True
    if medidas:
        prom = sum(medidas) / len(medidas)
        imprimir(
            f"Resumen PC ({len(medidas)} corte{'' if len(medidas) == 1 else 's'}): min {min(medidas):.1f} ms, "
            f"prom {prom:.1f} ms, "
            f"max {max(medidas):.1f} ms."
        )
        imprimir(
            "Compare con 'red' en la consola de la placa (perdidas del enlace: min y max). En la placa "
            f"debe quedar entre {CRITERIO_PLACA_MS[0]:.0f} y {CRITERIO_PLACA_MS[1]:.0f} ms."
        )
    return medidas


def estado(enlace):
    with enlace.lock:
        modo = enlace.modo
        tel = enlace.tel_recibidas
        t0 = enlace.t_primera_tel
        t1 = enlace.t_ultima_tel
        seq = enlace.seq_latido
        activo = enlace.latido_activo
        ms = enlace.ms_placa
    tasa = (tel - 1) / (t1 - t0) if tel > 1 and t1 > t0 else 0.0
    imprimir(
        f"  latido {'activo' if activo else 'cortado'} (seq {seq}); modo de la placa: {modo}; "
        f"telemetria: {tel} tramas, {tasa:.1f} por segundo; reloj de la placa: {ms} ms"
    )


def interactivo(enlace):
    imprimir("Comandos: t teleop, i idle, r rearmar, c cortar o reanudar el latido, e estado, q salir.")
    while True:
        try:
            linea = input().strip().lower()
        except (EOFError, KeyboardInterrupt):
            return
        if linea == "q":
            return
        if linea in ("t", "i", "r"):
            mensaje = {"t": "rearmar"} if linea == "r" else {"t": "modo", "m": "teleop" if linea == "t" else "idle"}
            respuesta = enlace.ordenar(mensaje)
            if respuesta is None:
                imprimir("  sin respuesta de la placa")
            elif respuesta[0]:
                imprimir("  orden aceptada")
            else:
                imprimir(f"  rechazada: {respuesta[1]}. {explicar_rechazo(respuesta[1])}")
        elif linea == "c":
            if enlace.latido_activo:
                enlace.cortar()
                imprimir("  latido cortado: la placa debe pasar a idle en 300 ms (escriba c para reanudar)")
            else:
                enlace.reanudar()
                imprimir("  latido reanudado")
        elif linea == "e":
            estado(enlace)
        elif linea:
            imprimir("  comandos: t, i, r, c, e, q")


def main():
    p = argparse.ArgumentParser(description="Latido y ordenes UDP para striker_v3 (P3b).")
    p.add_argument("--ip", required=True, help="IP de la placa (la escribe al conectarse al WiFi)")
    p.add_argument("--puerto", type=int, default=PUERTO_PLACA, help="puerto de ordenes de la placa (12345)")
    p.add_argument("--puerto-pc", type=int, default=PUERTO_PC, help="puerto de telemetria de esta PC (12346)")
    p.add_argument("--periodo", type=float, default=0.1, help="periodo del latido en s (0.1)")
    p.add_argument("--prueba-corte", type=int, default=0, metavar="N", help="medir N cortes del latido y salir")
    args = p.parse_args()
    try:
        socket.inet_aton(args.ip)
    except OSError:
        raise SystemExit(f"IP no valida: {args.ip}")
    if not 0.02 <= args.periodo <= 0.25:
        raise SystemExit("El periodo debe estar entre 0.02 y 0.25 s (el plazo de la placa es 0.3 s).")

    enlace = Enlace(args.ip, args.puerto, args.puerto_pc, args.periodo)
    for hilo in (enlace.hilo_latido, enlace.hilo_recepcion):
        threading.Thread(target=hilo, daemon=True).start()
    imprimir(f"Enviando el latido cada {args.periodo * 1000:.0f} ms a {args.ip}:{args.puerto}. Ctrl+C para salir.")
    if not enlace.esperar_telemetria(5.0):
        ayuda_sin_telemetria(args.ip)
        if args.prueba_corte:
            enlace.cerrar()
            return 1
    else:
        imprimir("Llega la telemetria de la placa.")
    try:
        if args.prueba_corte:
            medidas = prueba_corte(enlace, args.prueba_corte)
            return 0 if len(medidas) == args.prueba_corte else 1
        interactivo(enlace)
    except KeyboardInterrupt:
        pass
    finally:
        enlace.cerrar()
    return 0


if __name__ == "__main__":
    sys.exit(main())
