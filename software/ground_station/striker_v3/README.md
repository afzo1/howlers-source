# Estación web de Striker v3 (P6a)

Página para mandar las rutas, el autotuning y la teleoperación al robot, ver en vivo la pose estimada frente a la referencia y guardar cada corrida con sus errores ex, ey y eθ. Habla el protocolo UDP/JSON de [`05_protocolo_udp.md`](../../../docs/striker_v3/05_protocolo_udp.md) con el firmware [`striker_v3`](../../../firmware/apps/striker_v3/README.md) (desde la rama `e2/p6a-estacion-web`) o con el robot simulado de esta carpeta. Reemplaza, para v3, a [`striker2_udp_server`](../striker2_udp_server/app.py).

| Archivo | Para qué |
|---|---|
| [`app.py`](app.py) | Servidor Flask y enlace UDP: latido cada 100 ms, órdenes con respuesta, teleoperación cada 50 ms, telemetría y un CSV por corrida |
| [`templates/index.html`](templates/index.html) | La página (sin bibliotecas de internet: funciona sin conexión, en la red del robot) |
| [`robot_simulado.py`](robot_simulado.py) | Robot falso con las reglas del firmware, para probar la estación sin el robot |
| [`graficar_ruta.py`](graficar_ruta.py) | Figuras para el informe desde el CSV de una corrida o desde lo que imprime `volcar_ruta` |

## Cómo correrla

Python 3.9 o más nuevo.

```bash
cd software/ground_station/striker_v3
pip install -r requirements.txt        # flask (y matplotlib, solo para graficar_ruta.py)

# Sin robot: dos terminales
python robot_simulado.py
python app.py --robot 127.0.0.1

# Con el robot: la IP que escribe la consola al conectarse ("WiFi: conectado. IP de la placa: ...")
python app.py --robot 192.168.1.50
```

Abrir <http://localhost:5000>. La PC y el robot deben estar en la misma red WiFi de 2,4 GHz.

**Firewall.** El robot manda la telemetría y las respuestas al puerto UDP 12346 de la PC. En Windows, la primera vez aparece un aviso del firewall para Python: permita el acceso en redes privadas (y que la red del robot esté marcada como privada). Si la página dice «sin telemetría» y las órdenes responden «el robot no respondió», casi siempre es esto.

## La página

- **PARAR** (botón rojo, barra espaciadora o Esc): lleva el robot a Idle. **Rearmar** sale de Falla si la causa ya no está.
- **Rutas:** recta (largo, rumbo en grados y velocidad), círculo (radio, sentido, vueltas y velocidad), ocho y por puntos (x, y, θ en grados y t; «Generar cuadrado» arma uno). Todas con el **límite de potencia** (50 % por defecto; el robot acepta de 10 al techo de menuconfig). La pose empieza en (0, 0, 0) donde esté el robot. Si el robot está en Teleop, la estación manda PARAR antes de la ruta.
- **Autotuning:** la IP de esta PC (se llena sola), el puerto del servidor (8888), la escala, el límite (0 = el de siempre, 30 %) y «solo datos». Antes, arranque el servidor ([`python_server.py`](../autotuning_servers/python_server.py)) en esta PC.
- **Teleoperación:** marque «Activar teclado y botones» y mantenga pulsadas W/S (adelante y atrás), A/D (izquierda y derecha) o Q/E (girar), o los botones. Mientras haya algo pulsado, la estación manda `vel` cada 50 ms con la velocidad máxima elegida; al soltar manda un cero, el robot frena a los 250 ms y vuelve a Idle al segundo. Si una teleoperación se cortó (atasco, PARAR, enlace), hay que soltar las teclas medio segundo antes de seguir.
- **Gráficas:** la trayectoria XY estimada (azul) y la referencia (naranja), y ex, ey y eθ en el tiempo con su RMS y su máximo, de la corrida en curso o de la última.
- **Corridas:** las últimas 12, con su resultado (`terminada`, `error`, …), duración, RMS, máximos y archivo.
- **Aviso de batería:** el robot no mide la batería (D18): revísela con el multímetro antes de cada corrida.

## Seguridad

- La estación late solo mientras la página está abierta: si la pestaña se cierra o se congela, a los 3 s deja de latir y el robot, sin latido 300 ms, vuelve a Idle.
- El servidor web solo escucha en esta PC (127.0.0.1): nadie más en la red puede mandar órdenes desde su navegador.
- Todo límite lo vuelve a revisar el robot; la estación solo muestra su respuesta.

## Corridas en CSV

Cada vez que el robot entra en Ruta, Teleop o Autotune, la estación abre `logs/AAAAMMDD_HHMMSS_<nombre>.csv` (por ejemplo, `20261201_101500_circulo_R0.40_v0.20.csv`) y lo cierra cuando el modo cambia:

```text
t_s,ms,modo,x_m,y_m,th_rad,xr_m,yr_m,thr_rad,ex_m,ey_m,eth_rad,thi_rad,tho_rad,falla,fin
0.000,123456,ruta,0.0,0.0,0.0,0.0,0.0,0.0,0.0000,0.0000,0.0000,0.0,0.0,,
```

Los errores son los del plan (6.6): ex = xr − x, ey = yr − y y eθ = θr − θ. `thi_rad` y `tho_rad` son el rumbo de la IMU y el de las ruedas solas: si los dos giran, giró el robot; si solo la IMU, patinaron las ruedas; si la IMU salta y las ruedas no, es la IMU.

## Figuras para el informe

```bash
python graficar_ruta.py logs/20261201_101500_circulo_R0.40_v0.20.csv
python graficar_ruta.py volcar.txt --salida figuras    # lo que imprimió volcar_ruta, copiado del monitor
```

Escribe un PNG por ruta (trayectoria XY y ex, ey y eθ con RMS y máximo), otro con el rumbo (estimado, de la IMU, de las ruedas y referencia) si el archivo los trae, e imprime el resumen. Con lo de `volcar_ruta` (100 Hz de `T_nav` guardados a 50 Hz, con las columnas de las ruedas desde `e0a53d8`), además un PNG con la consigna, la medida y la salida de cada rueda.

## Robot simulado

`robot_simulado.py` sigue las reglas del firmware (modos, latido de 300 ms, límites de Striker 1, perfil de las rutas, teleoperación de 250 ms y 1 s, corte con más de 30 cm o 30° durante 0,5 s) y responde con los mismos textos. La pose «real» sigue la orden con un retardo y algo de deriva del rumbo; `--deriva`, `--ruido`, `--perdida` y `--autotune-s` cambian el comportamiento. No contacta al servidor de autotuning: solo se queda en Autotune el tiempo elegido.
