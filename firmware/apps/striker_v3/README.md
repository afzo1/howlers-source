# striker_v3: firmware unificado (esqueleto con modos, enlace WiFi, medición de tiempos y ESC)

Estado actual (P3a, P3b y P4a): todas las tareas de la Entrega 1 creadas de forma estática y fijadas a su núcleo ([`03_freertos_tiempo_real.md`](../../../docs/striker_v3/03_freertos_tiempo_real.md)), el lazo de 1 kHz despertado por el `gptimer`, un módulo que mide los tiempos con el propio ESP32-S3, las primitivas de FreeRTOS de la tabla 3.4, la máquina de modos de [`modes.hpp`](../../components/striker_core/include/striker/modes.hpp) en `T_supervisor`, el enlace WiFi con la PC (latido cada 100 ms y paso a Idle si falta durante 300 ms) y el driver de los ESC ([`bldc_pwm`](../../components/actuators/bldc_pwm/README.md) sobre el canal MCPWM de `striker_hal`). Encoders, PID, IMU y estimador todavía no existen: esas tareas solo se miden.

**Seguridad.** Por defecto (robot «ninguno» en `menuconfig`) no se configura ningún pin de motor. Con Striker 1 elegido, los ESC arrancan con pulsos de parada y un motor solo se mueve con el comando `motor`, en modo Calibración (que pide el latido de la PC), hasta 30 % y 5 s; vuelve solo a parada al cumplirse el tiempo, con `parar`, al salir del modo o si se corta el latido (detalle en «Robot y motores»). Teleop, Ruta y Autotune todavía no mueven nada. El pin de medida solo se mueve si se activa con `pin_medida`, que acepta únicamente GPIO 9 a 14 (libres en Striker 1). Los comandos `simular` y `prueba_perdidas` sirven solo para probar la lógica en la segunda placa y se quitan cuando lleguen los sensores reales.

## Cómo correrlo

En la **segunda placa** (no hace falta el robot), por el puerto **COM**:

```bash
cd firmware/apps/striker_v3
idf.py set-target esp32s3          # una sola vez: crea sdkconfig desde sdkconfig.defaults
idf.py menuconfig                  # "Striker v3: red WiFi" y "Striker v3: robot y motores"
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

### Robot y motores (P4a)

En `idf.py menuconfig`, menú **Striker v3: robot y motores**:

| Opción | Valores | Qué hace |
|---|---|---|
| Robot | Ninguno (por defecto) o Striker 1 | Con «ninguno» no se toca ningún pin de motor. Con Striker 1, `T_ctrl` configura los tres ESC antes de arrancar el lazo, solo con pulsos de parada |
| Potencia máxima | 5 a 30 % (30) | Límite del comando `motor` y de toda orden a los ESC (`RobotConfig::limits.max_duty_pct`) |
| Duración máxima | 100 a 5000 ms (5000) | Cada orden de `motor` termina sola a lo sumo en este tiempo |

Striker 1 ([`robot.cpp`](main/robot.cpp)), con los valores de su firmware original, probados en el robot con `striker_hw_test`:

| Motor | Acelerador | Sentido | Grupo MCPWM |
|---|---|---|---|
| 1, derecho (R) | GPIO 20 | GPIO 21 | 0 |
| 2, izquierdo (L) | GPIO 47 | GPIO 48 | 0 |
| 3, trasero (B) | GPIO 38 | GPIO 39 | 1 |

Pulsos a 50 Hz (1 tick = 1 µs, comparadores actualizados al empezar cada periodo): parada 700 µs; P % = 700 + 20 × ⌊0,85 × P⌋ µs (10 % = 860, 20 % = 1040, 30 % = 1200); sentido 860 µs adelante y 2220 µs atrás. Es exactamente lo que generan `striker_hw_test` y el driver viejo, así que valen la curva de los motores medida en el robot y los modelos del autotuning. En la segunda placa, GPIO 20 es la línea D+ del USB nativo: conectarla siempre por el conector **COM**.

Cómo se mueve un motor:

1. Con el latido de la PC corriendo (`herramientas/latido_pc.py`), `modo calibracion`: `T_supervisor` arma los motores (`IMotors::arm()`), sin moverlos.
2. `motor 2 10 3000` llega a `T_supervisor` por la cola `q_cmd`. Solo la acepta desde la consola, en Calibración y dentro de los límites, y la pasa a `T_ctrl` por el buzón `mb_motor_test` (agregado en P4a a la tabla 3.4).
3. `T_ctrl` la aplica desde su siguiente activación y la termina a los 3000 ms de su propio reloj; los ESC vuelven a parada y `T_supervisor` escribe el motivo.

Formas de detenerlo antes: `parar` (o `modo idle`), `motor 2 0`, cortar el latido (Idle a los 300 ms) o una falla. Al salir de Calibración, `T_supervisor` escribe la parada en el acto desde el Core 0 y `T_ctrl` también, en su siguiente activación; una orden terminada nunca se retoma ([`prueba_motor.c`](main/prueba_motor.c)). Si `T_ctrl` pierde 3 activaciones seguidas con los motores armados, o el `gptimer` deja de avisar, pone la parada antes de avisar a `T_supervisor` (Falla). Y si `T_ctrl` no termina una orden a los 50 ms de su plazo, `T_supervisor` la detiene y pasa a Falla (respaldo).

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
| `esc` | Robot, pines, grupo y último ancho escrito en cada ESC, límites, orden de prueba activa y cuántas terminaron por cada motivo |
| `motor <1\|2\|3> <porcentaje> [ms] [rev]` | Prueba de un motor (solo en Calibración): potencia de 0 al límite, duración por defecto 1500 ms, `rev` hacia atrás. `motor 2 0` lo para sin salir del modo |
| `parar` | De cualquier modo armado a Idle: motores desarmados y en parada |
| `medir_pulso <9..14> [ms]` | Captura MCPWM en un pin que solo es entrada, para medir una señal traída con un cable puente (por ejemplo, desde GPIO 47): ancho y periodo con resolución de 12,5 ns. Ese pin queda vedado para `pin_medida` hasta reiniciar |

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
- Desde cualquier modo armado: `parar`, `modo idle` o 300 ms sin latido → Idle. Al entrar en un modo armado se arman los motores y al salir se desarman, con parada inmediata.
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

[`test/probar_en_pc.sh`](test/probar_en_pc.sh) compila con `gcc` y `g++` (con AddressSanitizer) y corre cuatro pruebas sin placa: el lector del protocolo, con casos fijos y 300 000 datagramas al azar; el puente C de la máquina de modos, comparado con `striker::next()` en los 7 modos × 17 eventos × 32 combinaciones de guardas; el modelo de pulsos de los ESC, comparado con `striker_hw_test` y con el driver viejo de 0 a 100 %; y las órdenes de prueba de motor (duración exacta, desarmado, reemplazo, corte y vuelta del reloj).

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

### P4a en la segunda placa (sin motores)

Nada conectado a los pines de motor. Multímetro en voltaje DC entre el pin y GND: el promedio de un pulso de 50 Hz es ancho ÷ 20 000 µs × V del pin 3V3.

| Prueba | Cómo | Esperado |
|---|---|---|
| Sin robot | Robot «ninguno» (por defecto) y `esc` | `robot: ninguno ... ningun pin de motor configurado` al arrancar; `motor` responde `rechazado (sin robot ...)` |
| Arranque con Striker 1 | Elegirlo en menuconfig, cargar y `esc` | `robot: Striker 1; ESC en parada (acelerador 700 us, sentido 860 us) y desarmados`; los tres motores en 700 / 860 µs |
| Parada en el pin | Multímetro en GPIO 47 y en GPIO 48 | ~0,116 V y ~0,142 V con 3,30 V en el pin 3V3 |
| Orden fuera de Calibración | `motor 2 10` en idle | `rechazado (solo en modo calibracion)` |
| Potencia | Latido de la PC, `modo calibracion`, `motor 2 10 5000`, `motor 2 20 5000`, `motor 2 30 5000`, multímetro en GPIO 47 | ~0,142, ~0,172 y ~0,198 V (proporción frente a la parada: 1,23, 1,49 y 1,71) |
| Sentido | `motor 2 10 5000 rev`, multímetro en GPIO 48 | ~0,366 V (proporción ~2,58 frente a adelante) |
| Captura (opcional) | Placa apagada, cable puente de GPIO 47 a GPIO 13; `medir_pulso 13 2000`, en parada y durante una orden | Periodo de 20 000,0 µs (50 Hz) y anchos de 700,0 / 860,0 / 1040,0 / 1200,0 µs (±0,1 µs) |
| Fin por tiempo | `motor 2 10 3000` | A los 3,0 s, `motor 2: tiempo cumplido; ESC en parada` |
| Paradas | Durante una orden: `parar`; cortar el latido (`c` en el script); `prueba_perdidas 3` | Con `parar` y con el latido cortado (a los 300 ms), `detenido al salir de calibracion` e Idle; con las pérdidas, `detenido por T_ctrl (activaciones perdidas)` y Falla |
| Límites | `motor 2 50 9000` | `Potencia limitada a 30 %` y `Duracion limitada a 5000 ms` |
| Duración de `T_ctrl` | Con Striker 1 y en Calibración, `stats reset`, 60 s, `stats` | `duracion` de unos pocos µs (el lazo escribe los 6 comparadores en cada activación); jitter igual que en P3b |

Resultados medidos en la placa: [`2026-11-28_p2_p3a.md`](../../../docs/striker_v3/pruebas/2026-11-28_p2_p3a.md) (P2 y P3a) y [`2026-11-28_p3b.md`](../../../docs/striker_v3/pruebas/2026-11-28_p3b.md) (P3b).
