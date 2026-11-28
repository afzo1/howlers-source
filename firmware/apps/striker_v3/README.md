# striker_v3: firmware unificado (esqueleto con modos, enlace WiFi y medición de tiempos)

Estado actual (P3a y P3b): todas las tareas de la Entrega 1 creadas de forma estática y fijadas a su núcleo ([`03_freertos_tiempo_real.md`](../../../docs/striker_v3/03_freertos_tiempo_real.md)), el lazo de 1 kHz despertado por el `gptimer`, un módulo que mide los tiempos con el propio ESP32-S3, las primitivas de FreeRTOS de la tabla 3.4, la máquina de modos de [`modes.hpp`](../../components/striker_core/include/striker/modes.hpp) en `T_supervisor` y el enlace WiFi con la PC: latido cada 100 ms y paso a Idle si falta durante 300 ms. Encoders, PID, IMU y estimador todavía no existen: esas tareas solo se miden.

**Seguridad: no configura ningún pin de motor.** Los modos Teleop, Ruta, Autotune y Calibración existen solo como estados: no mueven nada hasta que llegue el driver de los ESC (P4a). El único pin que puede mover es el de medida, y solo si se activa con `pin_medida`, que acepta únicamente GPIO 9 a 14 (libres en Striker 1 y Striker 2). Los comandos `simular` y `prueba_perdidas` sirven solo para probar la lógica en la segunda placa y se quitan cuando lleguen los sensores reales.

## Cómo correrlo

En la **segunda placa** (no hace falta el robot), por el puerto **COM**:

```bash
cd firmware/apps/striker_v3
idf.py set-target esp32s3          # una sola vez: crea sdkconfig desde sdkconfig.defaults
idf.py menuconfig                  # "Striker v3: red WiFi": nombre de la red y clave
idf.py build
idf.py -p PUERTO flash monitor     # PUERTO: COM5, /dev/ttyUSB0, etc.
```

La configuración (`sdkconfig.defaults` y `particiones_v3.csv`) es la de la Entrega 1 para la YD-ESP32-S3 N16R8 (16 MB de flash y 8 MB de PSRAM octal), más la consola solo por UART0. En una placa con otra PSRAM, el arranque falla.

### Red WiFi

En `idf.py menuconfig`, menú **Striker v3: red WiFi**:

| Opción | Qué poner |
|---|---|
| Nombre de la red (SSID) | Una red de 2,4 GHz propia: router o hotspot del celular. La de la universidad suele bloquear el tráfico entre equipos |
| Clave | De 8 a 64 caracteres, o vacía si la red es abierta |
| IP de la PC | Vacía (acepta cualquier PC y responde a la última que le escribió) o la IP de la PC, para aceptar solo esa |
| Puertos | 12345 en la placa (órdenes y latidos) y 12346 en la PC (telemetría), como en el plan |

**La red y la clave quedan en el archivo `sdkconfig` de esta carpeta, que git ignora** (ver `.gitignore`). No lo suban ni copien su contenido en informes. El firmware nunca imprime la red ni la clave, y no las guarda en la flash. `idf.py set-target` borra `sdkconfig`: después hay que volver a poner la red.

Al arrancar, la placa escribe `WiFi: conectado. IP de la placa: ...` con la IP que hay que darle al script de la PC. Usa el WiFi sin ahorro de energía: con el ahorro activo, la latencia sube a 100 ms o más.

## Comandos

| Comando | Qué hace |
|---|---|
| `estado` | Modo, guardas, WiFi, tiempo encendido, activaciones de `T_ctrl` (y perdidas), pin de medida y carga |
| `stats reset` | Reinicia las medidas (hacerlo al empezar cada prueba) |
| `stats` | Tabla de medidas, tareas, carga de cada núcleo, pila libre y memoria |
| `hist <medida>` | Histograma en CSV (casillas de 1 µs) para graficar. Correrlo **antes** de `stats`: `stats` perturba un poco al final |
| `pin_medida <9..14\|off>` | Activa el pin de medida y la captura MCPWM |
| `carga_ctrl <0..200>` | Hace que `T_ctrl` simule ese trabajo, en µs (para validar las medidas) |
| `conteo <on\|off>` | Cada 10 s imprime `conteo <activaciones> <us desde el arranque>` |
| `perdidas` | Cuándo se perdió cada activación, mezclado con los últimos comandos escritos |
| `modo [nombre]` | Sin nombre, muestra el modo. Con `idle`, `teleop`, `ruta`, `autotune` o `calibracion`, se lo pide a `T_supervisor` |
| `rearmar` | Sale de Falla, si la causa ya no está |
| `simular sensores <on\|off\|falla>` y `simular estimador <on\|off>` | Solo P3b: simula sensores y estimador para probar las guardas; `falla` provoca una falla de sensores |
| `red [reset]` | WiFi, datagramas, latidos (intervalo y huecos), pérdidas del enlace y telemetría |
| `params` | Plazos, red (sin mostrar el nombre ni la clave) y simulaciones, leídos con el mutex de ParamStore |
| `colas` | Las primitivas de FreeRTOS entre tareas, quién las usa y cuánto tienen |
| `prueba_perdidas <1..5>` | Solo P3b: `T_ctrl` se detiene una vez lo justo para perder esa cantidad de activaciones |

Medidas de `stats` (en µs):

- `lat_isr`: de la alarma del `gptimer` a la entrada de su ISR (contador del `gptimer`, 0,1 µs).
- `activacion`: de la alarma al momento en que `T_ctrl` empieza. Su variación (`max-min`) es el jitter.
- `periodo`: entre dos ISR seguidas (contador de ciclos de la CPU).
- `duracion`: trabajo de `T_ctrl` (contador de ciclos).
- `cap_periodo` y `cap_ancho`: periodo y ancho del pulso en el pin de medida, medidos por hardware con la captura MCPWM (12,5 ns). Si el pulso es más corto que la latencia de la interrupción de la captura, `stats` lo dice en vez de «sin datos».

La carga de cada núcleo es 100 % menos lo que usó su tarea `IDLE0` o `IDLE1` desde el último `stats reset`. En la tabla de tareas, `ejec` cuenta desde que la activación empieza hasta que termina, con las interrupciones, las tareas más prioritarias y las esperas (por ejemplo, el envío por WiFi en `T_telemetry`); el tiempo de CPU de cada tarea está en la tabla de carga.

## Modos y fallas

`T_supervisor` es el único dueño del modo. Arranca en Boot, revisa las primitivas y la PSRAM, y pasa a Idle. Cada orden (de la consola o de la PC) se evalúa con `striker::next()` y sus guardas:

- De Idle a Teleop o Autotune: latido de la PC vigente y sensores listos. Ruta pide además el estimador. Calibración no pide sensores. La batería se toma como buena: en la Entrega 2 no hay medición (D18).
- Desde cualquier modo armado: `parar`, `modo idle` o 300 ms sin latido → Idle.
- `T_ctrl` pierde 3 activaciones seguidas con un modo armado → Falla (`desborde_ctrl`). `simular sensores falla` → Falla (`sensores`). De Falla solo se sale con `rearmar`, cuando la causa ya no está.

Cada transición se publica en el grupo de eventos `eg_mode` (un bit por modo y el bit `ARMADO`, que se apaga antes de salir de un modo armado) y en el buzón `mb_ctrl_cmd`, y la consola escribe una línea con la hora y el motivo:

```
[   12.345] consola pide teleop: rechazado (sin latido de la PC); sigue en idle
[   45.678] enlace perdido: ultimo latido (seq 412) hace 300.4 ms; teleop -> idle
```

`T_supervisor` despierta cada 20 ms, con cada comando y justo cuando vence el plazo del latido, así que detecta la pérdida con 1 ms de resolución.

## Protocolo con la PC

Un JSON por datagrama UDP, de 512 B como máximo (plan de la Entrega 2, 6.1):

| Mensaje | Dirección | Ejemplo |
|---|---|---|
| Latido | PC → placa (12345), cada 100 ms | `{"t":"hb","seq":81}` |
| Modo | PC → placa | `{"t":"modo","m":"teleop","seq":5}` |
| Parar y rearmar | PC → placa | `{"t":"parar","seq":6}` · `{"t":"rearmar","seq":7}` |
| Respuesta | placa → PC (al puerto de origen) | `{"t":"ack","seq":5,"ok":false,"err":"sensores no listos"}` |
| Telemetría | placa → PC (12346), 50 Hz y en cada cambio de modo | `{"t":"tel","ms":123456,"modo":"idle","x":0.000,"y":0.000,"th":0.000,"xr":0.000,"yr":0.000,"thr":0.000,"falla":""}` |

La pose va en cero hasta que llegue el estimador (P6b). `vel`, `ruta` y `autotune` se reconocen y se responden con `"todavia no disponible en este firmware"`. El lector de JSON ([`protocolo.c`](main/protocolo.c)) no usa memoria dinámica y rechaza cualquier datagrama que no sea un objeto válido.

El script [`herramientas/latido_pc.py`](herramientas/latido_pc.py) (Python 3, sin paquetes extra) envía el latido, muestra la telemetría y mide los cortes:

```bash
python herramientas/latido_pc.py --ip 192.168.43.17                    # latido y comandos t, i, r, c, e, q
python herramientas/latido_pc.py --ip 192.168.43.17 --prueba-corte 10  # 10 cortes medidos
```

## Pruebas en la PC

[`test/probar_en_pc.sh`](test/probar_en_pc.sh) compila con `gcc` y `g++` (con AddressSanitizer) y corre dos pruebas sin placa: el lector del protocolo, con casos fijos y 300 000 datagramas al azar, y el puente C de la máquina de modos, comparado con `striker::next()` en los 7 modos × 17 eventos × 32 combinaciones de guardas.

## Qué se espera (placa sola)

| Prueba | Cómo | Esperado |
|---|---|---|
| Arranque | `flash monitor` | Mensaje de inicio, `arranque correcto: boot -> idle` y el prompt `v3>` en menos de 1 s |
| Activaciones | `stats` a los 60 s de un `stats reset` | ~60 000 en `periodo`, 0 perdidas |
| Periodo | `stats` | `periodo` entre ~995 y ~1005 µs |
| Latencia de la ISR | `stats` | `lat_isr` casi constante; en la placa, 3,6 µs (de 3,6 a 3,9) |
| Activación | `stats` | `activacion` casi constante; en la placa, 12,2 µs, con una variación (jitter) de 1,2 a 4,3 µs sin WiFi. Con el WiFi conectado y la telemetría, hasta 10,6 µs en el peor caso, con el 99,9 % a menos de 4 µs del mínimo (criterio: 10 µs al 99,9 % y 25 µs en el peor caso) |
| Captura | `pin_medida 14`, `carga_ctrl 20`, `stats reset`, 60 s, `stats` | `cap_periodo` de 1000 µs ± unos pocos µs, igual a `periodo`. Necesita pulsos de algunos µs: con `carga_ctrl 0` el pulso dura ≈ 0,1 µs y `stats` avisa «pulso demasiado corto» |
| Duración vacía | `stats` con `carga_ctrl 0` | `duracion` menor a 5 µs (en la placa, 0,06–0,12 µs) |
| Cadena de medida | `carga_ctrl 20`, `stats reset`, 60 s, `stats` | `duracion` y `cap_ancho` ≈ 20 µs; carga del Core 1 ≈ 2 % |
| Multímetro | `carga_ctrl 20` y el multímetro en voltaje DC entre GPIO 14 y GND | Promedio = 20 µs ÷ 1000 µs × V del pin 3V3: ~66 mV con 3,30 V |
| Reloj externo | `idf.py -p PUERTO monitor --timestamp-format "%H:%M:%S.%f"`, `conteo on` y después `Ctrl+T` y luego la tecla `I` sola (en la terminal de VS Code, `Ctrl+I` lo captura el editor); 5 min | (activaciones finales − iniciales) ÷ segundos de la PC ≈ 1000 por segundo (±0,01 %). Con `--timestamps` desde el principio, la consola no dejó escribir el comando |
| WiFi | Arranque con la red puesta en menuconfig | `WiFi: conectado. IP de la placa: ...` en unos segundos |
| Latido | `latido_pc.py --ip ...` y `red` en la consola | `enlace con la PC establecido`; intervalo entre latidos de unos 100 ms (en la placa, de 31 a 191 ms, con promedio de 100,0); telemetría a 50 tramas por segundo, sin fallidas |
| Guardas | `modo teleop` sin `simular sensores on` | `rechazado (sensores no listos)`; sin el script, `rechazado (sin latido de la PC)` |
| Corte del latido | `simular sensores on` y `latido_pc.py --ip ... --prueba-corte 10` | En la placa, cada corte escribe `enlace perdido: ... hace 300.x ms; teleop -> idle`: criterio 300 ms ± 20 ms (en la placa, de 300,1 a 300,9 ms en 10 cortes). Desde la PC se ve unos ms más tarde, por el viaje por WiFi y el ciclo de `T_nav` (de 306,8 a 386,4 ms) |
| Desborde | En teleop, `prueba_perdidas 3` | `teleop -> falla`; `rearmar` → Idle. En idle, la misma prueba solo queda anotada en `perdidas` |
| Consola sin pérdidas | `stats reset` diez veces y luego `perdidas` | Ninguna activación perdida junto a los `stats reset`. Antes, `stats`, `stats reset` y el arranque de la consola usaban `uxTaskGetSystemState`, que bloquea el kernel cerca de 1 ms, y a veces costaban una activación |

Resultados medidos en la placa: [`2026-11-28_p2_p3a.md`](../../../docs/striker_v3/pruebas/2026-11-28_p2_p3a.md) (P2 y P3a) y [`2026-11-28_p3b.md`](../../../docs/striker_v3/pruebas/2026-11-28_p3b.md) (P3b).
