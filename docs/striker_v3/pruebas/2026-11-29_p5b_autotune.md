# P5b, primera parte, en el robot: autotuning con el servidor de la PC (guía 9)

- **Fecha:** 2026-11-29, Julián Chica.
- **Robot:** Striker 1 en el soporte, con las ruedas sin tocar el piso.
- **Firmware:** `striker_v3` de la rama `e2/p5b-autotune`: `aa0f9f9` en las fases C, D y E, y `cea2019` al repetir la fase D.
- **Límites:** potencia de −30 a +30 %. Trayectoria del banco a escala 0,35 (hasta 6,9 rad/s por rueda), 15,7 s por pasada.
- **PC:** `data_logger_server.py` y `python_server.py` de [`software/ground_station/autotuning_servers/`](../../../software/ground_station/autotuning_servers/), en Windows.

## Resultado

| Fase | Qué se probó | Resultado | ¿Cumple? |
|---|---|---|---|
| C | Escalón de R a 10 rad/s (quedó pendiente en la guía 8) | Error final −0,1 %. Subida 183 ms. Sobrepaso 2,7 %. Establecimiento (±5 %) 336 ms. Salida final 24,9 %, con 7 ms en el límite | Sí |
| D | Una pasada con el registrador de datos (`autotune datos`) | Primera vez (`aa0f9f9`): 3555 muestras enviadas y 12158 perdidas (77 %). Repetida (`cea2019`): 15713 muestras en 158 lotes, 0 perdidas. El CSV tiene una fila por ms, sin huecos, y `check_csv.py` da OK | Sí, con `cea2019` |
| E | Sesión completa con `python_server.py` en MODE = 1 (ganancias clásicas) | Dos pasadas de 15713 muestras, sin pérdidas. El servidor respondió 1,3 s y 3,5 s después de cada pasada. El robot rechazó las dos respuestas porque en la rueda 1 Ki = 0,05 y el máximo es 0,010. `pid` quedó igual | Sí |
| F | `stats` después de las pasadas | T_ctrl: 0 activaciones perdidas de 1 139 958 y duración máxima del lazo de 52 µs. Carga cerca de 4 % por núcleo. T_autotune: pila libre mínima de 4528 de 6144 B | Sí |

## Seguimiento de la trayectoria (fase D repetida)

![Consigna y medida de cada rueda durante la pasada](2026-11-29_p5b_autotune_seguimiento.png)

Figura de `analyze_telemetry.py`. Los datos, uno cada 10 ms, están en [`2026-11-29_p5b_autotune_pasada.csv`](2026-11-29_p5b_autotune_pasada.csv).

Error (consigna − medida) en rad/s, como raíz del promedio de los cuadrados:

| Tramo de la trayectoria | R | L | B |
|---|---|---|---|
| 1: adelante a 90°, de 0 a 3,3 s | 0,65 | 0,64 | 1,37 |
| 2: adelante a 0°, de 3,3 a 5,0 s | 1,79 | 0,31 | 1,04 |
| 3: atrás a 0°, de 5,0 a 7,3 s | 2,73 | 2,86 | 0,03 |
| 4: círculo, de 7,3 a 15,7 s | 1,60 | 1,36 | 1,42 |
| Toda la pasada | 1,70 | 1,52 | 1,26 |

## Qué muestran los datos

1. **Por qué se perdieron muestras la primera vez.** El registrador de datos contesta con un acuse (ACK) a cada lote, y el robot no los leía durante la pasada. La conexión guarda como mucho 6 mensajes sin leer (`CONFIG_LWIP_TCP_RECVMBOX_SIZE` de lwIP, la pila de red del ESP32). Con esa cola llena, la conexión se frenó: en el CSV de esa corrida hay 9 huecos de 0,8 a 1,4 s. `python_server.py` no manda acuses, y por eso la fase E no perdió nada. Con `cea2019`, en el modo de solo datos el robot lee y descarta los acuses después de cada lote.
2. **Los errores más grandes salen de los saltos de la consigna.** Al empezar el tramo 3, a los 5,0 s, la consigna cambia de golpe, y en ese momento el error llega a 9,0 rad/s en R y 9,1 rad/s en L. Ninguna rueda puede seguir un salto así.
3. **Después de cada salto grande hay sobrepaso.** Medio segundo después del salto, R llega a 7,5 rad/s con la consigna en 6,0 (25 % de más). L llega a −8,5 con la consigna en −6,0 (42 %). B llega a −8,2 con la consigna en −6,4, a los 8,1 s. Es el mismo efecto que el sobrepaso de R hacia atrás en la guía 8: mientras la salida está en el límite de 30 %, la integral sigue creciendo. Frenar la integral en ese caso (integración condicional, D36) es decisión del equipo.
4. **B no responde al empezar el círculo.** Entre 7,3 y 7,7 s, la consigna de B baja de 0 a −3,6 rad/s, y B sigue quieta. Después, entre 7,77 y 7,85 s, marca +1,3 rad/s, en el sentido contrario a la consigna. Ahí está el error máximo de B: 6,2 rad/s a los 7,79 s. Desde 8,0 s sigue la consigna. Falta saber si la rueda de verdad giró al revés o si es un salto de la medida, como el de R en la guía 8.
5. **Las ganancias clásicas del servidor no sirven para este robot**, como se esperaba: su Ki va de 0,05 a 0,09, y el máximo seguro es 0,01. Las respuestas del servidor llegan, y el robot las revisa antes de usarlas.
6. **La IMU tarda en arrancar.** Al encender, la TM151 no da datos en los primeros 300 ms. La primera muestra llegó a los 31 s del arranque (a los 107 s en la corrida anterior). Sin IMU, el robot no entra en Autotune, así que hay que esperarla.

## Cómo repetirla

Se necesitan el registrador de datos corriendo en la PC y el programa de enlace mandando latidos. Sin latidos, el robot rechaza `autotune`.

En la consola del robot: `autotune datos <IP de la PC> 0.35`. Después, en PowerShell, dentro de `autotuning_servers`:

```
$f = (Get-ChildItem telemetry_logs\*.csv | Sort-Object LastWriteTime)[-1].FullName
python check_csv.py $f
python analyze_telemetry.py $f
```

El nombre del CSV tiene espacios y corchetes. Si la ruta va sin comillas, PowerShell la parte en varios argumentos; con `$f` no pasa.

## Pendiente

- Revisar el arranque de B del punto 4.
- P5b, segunda parte:
  - guardar las ganancias en NVS al volver a Idle;
  - subir el límite de Autotune con su propia guía (D29: B necesita cerca de 72 % para llegar a 19,7 rad/s);
  - correr la red LSTM (MODE = 0), primero en el soporte y después en el piso.
- Confirmar con el equipo que cada pasada dure 15,7 s (D38).
