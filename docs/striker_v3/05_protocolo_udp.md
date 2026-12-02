# Sección 5 (parte 2) — Protocolo Web/UDP entre la estación y el robot

**Proyecto:** firmware unificado Striker v3 (ESP32-S3) · Howlers FC / Robosyn · Universidad de Antioquia
**Rama:** `e2/p6a-estacion-web` de `afzo1/howlers-source` · **Fecha:** 1 de diciembre de 2026 · **Paquete:** P6a del plan de la Entrega 2
**Código:** [`protocolo.h`](../../firmware/apps/striker_v3/main/protocolo.h) y [`protocolo.c`](../../firmware/apps/striker_v3/main/protocolo.c) (lector), [`red.c`](../../firmware/apps/striker_v3/main/red.c) (`T_net` y `T_telemetry`), [`supervisor.c`](../../firmware/apps/striker_v3/main/supervisor.c) (reglas) y la estación web [`software/ground_station/striker_v3`](../../software/ground_station/striker_v3/README.md)

Este documento congela el protocolo del plan (6.1). La otra parte de la sección 5, las pruebas de ciclos de CPU (`float`, punto fijo y SIMD), se mide en el robot con P7.

---

## Resumen

1. **Un objeto JSON plano por datagrama UDP**, de 512 B como máximo. El robot escucha en el puerto **12345**, responde cada orden al puerto de origen y envía la telemetría al puerto **12346** de la PC, a **50 Hz**.
2. **El robot revisa todo.** El lector ([`protocolo.c`](../../firmware/apps/striker_v3/main/protocolo.c), sin memoria dinámica) revisa que cada campo sea de la clase correcta y esté en un rango con sentido, y responde `campo no valido: <campo>` si no. Después, `T_supervisor` y `T_nav` revisan los límites del robot (`RobotConfig` y el techo de potencia de menuconfig) y el modo, y responden el motivo.
3. **Mensajes:** latido, modo, parar, rearmar, teleoperación (`vel`), ruta (`recta`, `circulo`, `ocho` y `wp`, por puntos) y autotuning (`autotune`). Respuesta: `ack`. Telemetría: `tel`, con la pose estimada, la referencia y el resultado de la última ruta.
4. **Seguridad por tiempo:** sin latido 300 ms, el robot vuelve a Idle; cada `vel` vale 250 ms y alarga la orden de motor a 1 s; cada ruta tiene su duración. La estación deja de latir si su página no consulta el estado en 3 s.
5. **Probado sin robot:** 119 revisiones fijas del lector más 300 000 datagramas al azar con AddressSanitizer, la prolongación de la orden en la PC y la estación completa contra [`robot_simulado.py`](../../software/ground_station/striker_v3/robot_simulado.py), incluso con Chrome sin pantalla.

---

## 5.1 Transporte

| Punto | Decisión |
|---|---|
| Red | WiFi del robot en modo estación, sin ahorro de energía (D15). La PC y el robot en la misma red de 2,4 GHz |
| Puertos | El robot escucha en 12345 (`CONFIG_STRIKER_PUERTO_COMANDOS`). La telemetría va al 12346 de la PC (`CONFIG_STRIKER_PUERTO_TELEMETRIA`) |
| Destino de la telemetría | La IP de menuconfig, si se puso; si no, la del último remitente válido |
| Datagrama | Un objeto JSON plano, en ASCII, de 1 a 512 B. Se aceptan espacios y ceros de relleno al final |
| Respuestas | Al puerto de origen de la orden. La estación manda todo desde el 12346, así que respuestas y telemetría llegan al mismo socket |
| Campos desconocidos | Se saltan (aunque traigan listas u objetos): una PC más nueva no rompe nada |
| Campos de otro tipo de mensaje | Se ignoran: un `hb` con `"vx":"a"` es un latido válido |

## 5.2 Mensajes de la PC al robot

Los números son JSON (`0.3`, `-1.5e-3`). Un campo **entero** no admite decimales. `seq` (entero de 0 a 2³² − 1) es opcional en todos: si viene, la respuesta lo repite.

| Mensaje | Campos (obligatorios en **negrita**) | Lo que revisa el lector | Lo que revisa el robot |
|---|---|---|---|
| Latido | **`t`:`"hb"`**, `seq` | — | Cuenta los perdidos por el salto de `seq` |
| Modo | **`t`:`"modo"`**, **`m`**: `idle`, `teleop`, `ruta`, `autotune` o `calibracion` | Nombre válido | Guardas de la máquina de modos |
| Parar | **`t`:`"parar"`** | — | Siempre lleva a Idle (ESC en parada) |
| Rearmar | **`t`:`"rearmar"`** | — | Sale de Falla si la causa ya no está |
| Teleoperación | **`t`:`"vel"`**, **`vx`**, **`vy`** (m/s), **`w`** (rad/s), `lim` (entero, %; 50) | \|vx\|, \|vy\|, \|w\| ≤ 10; `lim` de 1 a 100 | √(vx² + vy²) ≤ 0,35 m/s y \|w\| ≤ 2 rad/s en S1; `lim` de 10 al techo de menuconfig; desde Idle o Teleop (5.5) |
| Ruta recta | **`t`:`"ruta"`**, **`tipo`:`"recta"`**, **`L`** (m), **`v`** (m/s), `rumbo` (rad; 0), `lim` (50) | L de 0 a 100, v de 0 a 10, \|rumbo\| ≤ 7 | L de 0,05 a 3 m; v de 0,02 a 0,35 m/s; ≤ 90 s; desde Idle |
| Ruta círculo | **`tipo`:`"circulo"`**, **`R`** (m), **`v`**, `horario` (`true`/`false`; `false`), `vueltas` (entero; 1), `lim` | R de 0 a 100; `vueltas` de 1 a 255 | R de 0,15 a 1,2 m; 1 a 3 vueltas; ≤ 90 s |
| Ruta ocho | **`tipo`:`"ocho"`**, **`R`**, **`v`**, `vueltas`, `lim` | Igual | Igual. Un círculo antihorario y luego uno horario |
| Ruta por puntos | **`tipo`:`"wp"`**, **`pts`**: `[[x, y, θ, t], …]` (m, m, rad, s), `lim` | De 2 a 20 puntos de 4 números finitos | El primero en (0, 0, 0) con t = 0; t crece ≥ 0,1 s por tramo; v ≤ 0,35 m/s y giro ≤ 2 rad/s por tramo; cada punto a ≤ 3 m del origen; ≤ 90 s |
| Autotuning | **`t`:`"autotune"`**, **`ip`** (`"a.b.c.d"`), `puerto` (entero; el de menuconfig, 8888), `escala` (1), `lim` (entero; 0 = el de siempre), `solo_datos` (`false`) | IP válida y no 0.0.0.0; puerto de 1 a 65535; escala de 0 a 10; `lim` de 0 a 100 | Escala de 0,1 a 1; `lim` 0 o de 10 al techo; desde Idle; encoders al día |

Ejemplos (del plan, 6.1):

```json
{"t":"hb","seq":81}
{"t":"vel","vx":0.2,"vy":0,"w":0,"lim":50}
{"t":"ruta","tipo":"recta","L":1.5,"rumbo":0,"v":0.3,"seq":12}
{"t":"ruta","tipo":"circulo","R":0.5,"horario":false,"vueltas":1,"v":0.3,"seq":13}
{"t":"ruta","tipo":"ocho","R":0.4,"vueltas":1,"v":0.25,"seq":14}
{"t":"ruta","tipo":"wp","pts":[[0,0,0,0],[0.5,0,0,4],[0.5,0.5,0,8],[0,0.5,0,12],[0,0,0,16]],"seq":15}
{"t":"autotune","ip":"192.168.1.10","puerto":8888,"seq":16}
```

Una ruta de 20 puntos con dos decimales cabe en un datagrama (la prueba lo comprueba). La estación redondea los puntos a 3 decimales y rechaza, antes de enviarla, una ruta que no quepa.

## 5.3 Respuestas

```json
{"t":"ack","seq":13,"ok":true,"err":""}
{"t":"ack","seq":14,"ok":false,"err":"solo desde idle"}
```

El robot responde **toda** orden (no los latidos), con `seq` si la orden lo traía. `err` es ASCII, sin comillas ni barras, de 63 caracteres como mucho:

| Quién | Textos de `err` |
|---|---|
| Lector (`T_net`) | `datagrama vacio o de mas de 512 B`, `no es un objeto JSON valido`, `falta el campo t`, `tipo desconocido`, `campo no valido: <campo>` |
| `T_net` | `ocupado` (la cola de `T_supervisor` está llena) |
| `T_supervisor` | El motivo de las guardas (`sin enlace con la PC (latido)`, `sensores no listos`, …), `solo desde idle`, `solo desde idle o teleop`, `velocidad fuera de rango`, `limite de potencia fuera de rango (10 al techo de menuconfig)`, `hay una orden de la consola en curso`, `suelte los mandos: la teleoperacion anterior se corto`, `geometria sin medir: …` |
| `T_nav` (al preparar la ruta) | `fuera de los limites (v <= 0.35 m/s; recta <= 3.0 m; radio 0.15-1.20 m; <= 3 vueltas; <= 90 s)` y `puntos no validos (…)` |

Un `vel` se manda sin `seq` (20 por segundo): su respuesta llega sin `seq`, y la estación la muestra solo si es un rechazo.

## 5.4 Telemetría

```json
{"t":"tel","ms":123456,"modo":"ruta","x":0.412,"y":0.020,"th":0.010,"xr":0.420,"yr":0.000,"thr":0.000,"thi":0.012,"tho":0.008,"falla":"","fin":""}
```

| Campo | Contenido |
|---|---|
| `ms` | Tiempo del robot en ms desde el arranque (de `T_nav`) |
| `modo`, `falla` | Modo y falla vigentes (`idle`, `teleop`, `ruta`, `autotune`, `calibracion`, `falla`; la falla por su nombre) |
| `x`, `y`, `th` | Pose estimada por el EKF (m, m, rad), en el marco de la pose al empezar la ruta: x al frente, y a la izquierda, giro antihorario positivo |
| `xr`, `yr`, `thr` | Referencia de la ruta en el mismo instante |
| `thi`, `tho` | Rumbo de la IMU y rumbo de las ruedas solas (rad) desde el inicio de la ruta o `nav cero`. Si los dos giran, giró el robot; si solo la IMU, patinaron las ruedas (una junta del piso, por ejemplo); si la IMU salta y las ruedas no, es la IMU |
| `fin` | Resultado de la última ruta: `""` (ninguna), `terminada`, `error` (más de 30 cm o 30° durante 0,5 s), `estimador` (dejó de estar sano), `sin_ruta` o `giro` (ruedas e IMU al revés). La estación lo lee cuando el modo sale de `ruta` |

Los errores de la estación son los del plan (6.6): ex = xr − x, ey = yr − y y eθ = θr − θ (llevado a ±180°). Sus RMS y máximos son los que escribe la consola al terminar una ruta.

## 5.5 Reglas de seguridad del enlace

| Regla | Dónde |
|---|---|
| Sin latido 300 ms, Teleop, Ruta y Autotune vuelven a Idle | `revisar_enlace` en [`supervisor.c`](../../firmware/apps/striker_v3/main/supervisor.c) |
| Teleoperación por la red: el primer `vel` distinto de cero abre una sesión con una orden de motor de 1 s; cada `vel` siguiente vale 250 ms y corre el fin de esa orden a 1 s desde que llega (`prolongar`), sin reiniciar los PID. Sin `vel`, el robot frena a los 250 ms y vuelve a Idle al segundo | `pedir_vel_red` en `supervisor.c` y [`prueba_motor.c`](../../firmware/apps/striker_v3/main/prueba_motor.c) |
| La prolongación nunca empieza una orden ni revive una cortada: si ya no hay una `ORDEN_NAV` activa, `T_ctrl` la descarta | `prueba_motor_paso` (en IRAM) |
| Tras un corte (atasco, `parar`, enlace o falla), la sesión siguiente espera a que la PC suelte los mandos: 0,5 s sin `vel` o un `vel` en cero | `pedir_vel_red` |
| Rutas y autotuning, solo desde Idle; cada ruta, con su duración más 2 s | `pedir_ruta` y `pedir_autotune` |
| La consola y la red no se mezclan: mientras una tiene una orden de navegación, la otra recibe un rechazo | `motivo_nav` y `pedir_vel_red` |
| Potencia de cada rueda entre −L y +L, con L de 10 al techo de Autotune de menuconfig (75 en el equipo) | `motivo_nav` y `T_ctrl` |
| La estación deja de latir si la página no pide el estado en 3 s (pestaña cerrada o congelada), y su servidor web solo escucha en la misma PC (127.0.0.1) | [`app.py`](../../software/ground_station/striker_v3/app.py) |

## 5.6 Pruebas sin robot

- **Lector** ([`test_protocolo.c`](../../firmware/apps/striker_v3/test/test_protocolo.c), con [`probar_en_pc.sh`](../../firmware/apps/striker_v3/test/probar_en_pc.sh)): 119 revisiones fijas (los ejemplos de 5.2, 20 puntos que caben en 512 B, campos que faltan, repetidos, de otra clase o fuera de rango, IP mal escritas, listas mal cerradas, 21 puntos) y 300 000 datagramas al azar con AddressSanitizer y UndefinedBehaviorSanitizer, sin lecturas fuera de los *buffers*.
- **Prolongación** ([`test_prueba_motor.c`](../../firmware/apps/striker_v3/test/test_prueba_motor.c)): 100 prolongaciones en 5 s mantienen una sola orden sin reiniciarla; sin ellas termina a los 1000 ms; no revive una orden terminada, cortada por atasco ni desarmada, y no alarga una orden de otro tipo.
- **Compilación:** ESP-IDF v5.5.1 sin avisos (Striker 1 y sin robot); `prueba_motor_paso` sigue en IRAM.
- **Estación contra el robot simulado:** recta (terminada, RMS 0,4 cm), círculo con v = 0,5 y con límite de 90 % (rechazados con el motivo del firmware), ocho cortado con PARAR, ruta por puntos cortada al cerrar la página (el robot simulado pierde el latido), teleoperación (Idle al soltar), PARAR durante la teleoperación y teclas sin soltar (rechazo «suelte los mandos»), autotuning y una IP mal escrita. La página, probada en Chrome sin pantalla: rutas desde los formularios, teclado, barra espaciadora como PARAR y sin errores de JavaScript.
- **En el robot:** pendiente (paquete P6c, con la guía de la estación).
