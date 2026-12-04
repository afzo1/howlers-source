# striker_v3: firmware unificado (esqueleto con modos, enlace WiFi, medición de tiempos, ESC, encoders en el ULP, IMU y PID de rueda)

Estado actual (P3a, P3b, P4a, P4b, P4c y P5a): todas las tareas de la Entrega 1 creadas de forma estática y fijadas a su núcleo ([`03_freertos_tiempo_real.md`](../../../docs/striker_v3/03_freertos_tiempo_real.md)), el lazo de 1 kHz despertado por el `gptimer`, un módulo que mide los tiempos con el propio ESP32-S3, las primitivas de FreeRTOS de la tabla 3.4, la máquina de modos de [`modes.hpp`](../../components/striker_core/include/striker/modes.hpp) en `T_supervisor`, el enlace WiFi con la PC (latido cada 100 ms y paso a Idle si falta durante 300 ms) el driver de los ESC ([`bldc_pwm`](../../components/actuators/bldc_pwm/README.md) sobre el canal MCPWM de `striker_hal`) los encoders leídos por el ULP-RISC-V, que además vigila el lazo (P4b), la IMU TM151 por UART (P4c) y el PID de cada rueda en `T_ctrl`, que por ahora solo se usa en los escalones de prueba (P5a). El estimador todavía no existe: esa tarea solo se mide.

**Seguridad.** Por defecto (robot «ninguno» en `menuconfig`) no se configura ningún pin de motor. Con Striker 1 elegido, los ESC arrancan con pulsos de parada y un motor solo se mueve con los comandos `motor` y `escalon`, en modo Calibración (que pide el latido de la PC), hasta 30 % y 5 s; vuelve solo a parada al cumplirse el tiempo, con `parar`, al salir del modo o si se corta el latido (detalle en «Robot y motores»). Teleop, Ruta y Autotune todavía no mueven nada. El pin de medida solo se mueve si se activa con `pin_medida`, que acepta únicamente GPIO 9 a 14 (libres en Striker 1). La UART de la IMU solo se abre con Striker 1. Los comandos `simular` y `prueba_perdidas` sirven solo para probar la lógica: con robot, encoders e IMU son reales y solo queda `simular imu muda`, que prueba la falla de la IMU. `prueba_vigilancia` (solo en Calibración) reinicia el chip a propósito para probar el vigilante del ULP.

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

### Encoders y vigilante del ULP (P4b)

Con Striker 1 elegido, `app_main` arranca el ULP-RISC-V (el coprocesador de bajo consumo del ESP32-S3, que corre su propio programa) antes de crear las tareas: [`ulp_encoders.c`](../../components/striker_hal/src/ulp_encoders.c) en `striker_hal` y su programa, [`ulp/ulp_main.c`](../../components/striker_hal/ulp/ulp_main.c). Sin robot no se tocan ni el ULP ni el ADC. Diseño: sección 4.8 de [`04_memoria_ulp.md`](../../../docs/striker_v3/04_memoria_ulp.md).

- **Rondas.** Cada 250 µs el ULP lee los 3 AS5600 (ADC1, canales 4, 5 y 6, atenuación de 12 dB) y publica las lecturas, su contador de ciclos y el número de ronda en la memoria RTC con un *seqlock*: escribe un contador impar, los datos y el contador par, y quien lee repite si lo vio cambiar. El ULP nunca espera a la CPU. Su reloj (un RC de ~17,5 MHz) se calibra contra el de la CPU al arrancar y cada 10 s; si las 3 conversiones ocupan más del 80 % de la ronda, la ronda pasa a 500 µs.
- **En `T_ctrl`** (cada 1 ms, todo en IRAM): toma la última ronda sin bloquearse, pasa cada lectura a mV con una tabla que arma al arrancar con la calibración de fábrica del ADC y le da las tensiones a [`EncoderVelocity`](../../components/striker_domain/include/striker_domain/encoder_velocity.hpp) (`striker_domain`): ángulo, vueltas (desenrolladas: no saltan de 360° a 0°) y velocidad filtrada como en el banco, `v = 0,99·v + 0,01·Δángulo/Δt` (hasta P4b era 0,9, el de Striker 1: ver «PID de rueda»). Descarta un salto de más de 0,5 rad entre dos rondas (después de 5 seguidos, toma la lectura nueva). Publica la velocidad en `mb_wheel_state` cada 10 ms. Si el ULP no publica una ronda nueva en 2 ms, pone los ESC en parada y `T_supervisor` pasa a Falla (`ulp`).
- **Rango de cada encoder** (modo 10–90 %): el mínimo y el máximo medidos en el robot con `striker_hw_test`, E1 y E2 de 320 a 2995 mV y E3 de 310 a 3000 mV (`RobotConfig::encoder_range` en [`robot.cpp`](main/robot.cpp)). Las rpm y los rad/s son del eje del encoder (`gear_ratio` = 1 hasta medir M2), como en `striker_hw_test`.
- **Vigilante.** Con los motores armados, `T_ctrl` sube un contador (el latido) en cada activación y el ULP lo vigila. Si no cambia en 240 rondas (60 ms), el ULP interrumpe a la CPU: `T_supervisor` pone los ESC en parada, pasa a Falla (`desborde_ctrl`) y confirma el aviso. Si nadie confirma ni desarma en 400 rondas más (100 ms), el ULP anota las rondas en la memoria RTC y reinicia el chip; en el arranque siguiente, `T_supervisor` lo informa. Es el único vigilante que sigue andando si los dos núcleos se bloquean.
- **Órdenes de motor.** Al terminar cada `motor`, `T_supervisor` escribe la velocidad media del eje de cada encoder sin el primer cuarto de la orden (el arranque), las vueltas y la tensión mínima y máxima, como `striker_hw_test`. La duración sale del contador de ciclos del ULP (antes se sumaba en un `float`, que con la placa encendida horas dejaba de avanzar: [registro](../../../docs/striker_v3/pruebas/2026-11-29_p5a_ajuste.md)).

Programa del ULP: 640 B de código y 24 B de valores iniciales (`ulp_main.bin`, 664 B) más 80 B de variables, de los 4096 B reservados (`CONFIG_ULP_COPROC_RESERVE_MEM`); el resto es su pila.

### IMU TM151 (P4c)

Con Striker 1 elegido, `app_main` abre la UART1 de la TM151 (TX GPIO 17, RX GPIO 18, 115 200 baudios) antes de crear las tareas: [`tm151_imu.cpp`](../../components/sensors/tm151/src/tm151_imu.cpp), en el componente [`tm151`](../../components/sensors/tm151/README.md), sobre el puerto UART de `striker_hal` ([`uart_port.cpp`](../../components/striker_hal/src/uart_port.cpp)). Sin robot no se toca la UART.

- **Escucha del flujo (D34).** La TM151 de Striker 1 envía por su cuenta unas 90 tramas crudas (giroscopio, acelerómetro y magnetómetro, 49 B) y 90 de estado por segundo. Cada 10 ms, `T_imu` lee sin esperar lo que llegó (la UART entrega los bytes cada 32 o tras 3 bytes de silencio, y su buffer guarda ~150 ms) y lo pasa por el lector de tramas de [`tm151_protocolo.c`](../../components/sensors/tm151/src/tm151_protocolo.c), que busca la cabecera, revisa el CRC y entrega cada trama apenas llega su último byte (probado en la PC contra la biblioteca del fabricante). Si no llegan muestras crudas en 50 ms, `T_imu` las pide (una por ciclo): así también sirve una TM151 que solo responde a pedidos.
- **Rumbo con el giroscopio.** El rumbo que calcula la TM151 no sirve en el robot: su magnetómetro mide unas 3,5 veces el campo de la Tierra, porque domina el de los imanes de los motores, que gira con el robot, y el rumbo queda fijo (pruebas del 2026-11-28 con `imu_crudo` de `striker_hw_test`). Por eso el rumbo sale de integrar el giro del eje z con [`GyroHeading`](../../components/striker_domain/include/striker_domain/gyro_heading.hpp) (`striker_domain`): el sesgo del giroscopio se mide con el robot quieto (giro bajo 1 °/s durante 0,5 s; el primer segundo quieto se promedia y después sigue un filtro de 5 s), y mientras está quieto el rumbo no cambia, así que en reposo no deriva. Una muestra repetida no se integra, y tampoco un hueco de más de 250 ms ni un reinicio de la TM151 (su reloj vuelve atrás): el rumbo sigue desde el último valor.
- **Interrupción en el Core 0.** La Entrega 1 (sección 3.2.2) inicializa la UART de los sensores desde el Core 1. Aquí se abre desde `app_main`, en el Core 0: la interrupción de la UART no retrasa la activación de `T_ctrl`, y `T_imu` no espera a la UART: lee lo que ya llegó. La UART tiene un solo dueño (`T_imu`), así que no lleva mutex (sección 3.5.1).
- **Muestra.** En cada ciclo con al menos una muestra cruda nueva, `T_imu` publica en `mb_imu` el rumbo (en radianes; en Striker 1 crece en sentido antihorario visto desde arriba), el giro z sin el sesgo, las aceleraciones en x e y del acelerómetro filtrado (con el robot horizontal, la gravedad queda en z; la TM151 da la aceleración con el signo de la gravedad y se invierte) y la hora de la última muestra; `calibration` es 3 cuando ya se midió el sesgo. El alabeo y el cabeceo salen del acelerómetro (solo en la consola). El sentido del rumbo frente al robot se mide en el robot antes de usarlo en el estimador (P6b).
- **Guarda y falla.** La guarda de sensores pide encoders al día e IMU al día (una muestra cruda de hace 50 ms o menos, unas 4 muestras). En Teleop, Ruta o Autotune, 500 ms sin datos de la IMU → Falla (`sensores`), detectada con 1 ms de resolución; `rearmar` sale de ahí cuando vuelven los datos. `simular imu muda` hace que `T_imu` descarte lo que llega de la TM151 (como si no enviara nada) y `simular imu normal` lo devuelve.
- **Medidas.** `stats` agrega `imu_inicio`, `imu_dt` e `imu_cpu` (ver «Comandos»). Como `T_imu` ya no espera respuestas, su tiempo es solo el de leer y decodificar: el periodo vuelve a los 10 ms de la Entrega 1 y desaparece la opción «Periodo de T_imu» (D33, cuando `T_imu` pedía los ángulos y la respuesta tardaba hasta 8 ms).
- Striker 1 no tiene sensor de distancia: `T_range` queda sin trabajo y `RobotConfig::range_i2c`, sin pines.

### PID de rueda (P5a)

Cada rueda tiene su PID en `T_ctrl`, a 1 kHz y todo en IRAM ([`motores.cpp`](main/motores.cpp)). Por ahora solo lo usa el escalón de prueba (`escalon`): una rueda pasa de 0 a una velocidad fija; Teleop y Ruta lo usarán desde P6. Todo replica el banco de autotuning (`bench_pid_autotuning`), con el que se obtuvieron las ganancias y se entrenó la red del autotuning (decisión D35):

- **Ecuación.** [`PidExt`](../../components/striker_domain/include/striker_domain/pid_ext.hpp) (`striker_domain`) es la forma discreta de `pid_ext` ([`pid_ext.c:71-106`](../../components/control/pid_lib/autotuning_rnn/pid_ext.c#L71-L106)) con β = 0,4 y Ts = 1 ms. En la PC da los mismos bits que el código del banco en 200 000 pasos.
- **Medida.** La velocidad de `EncoderVelocity` con el filtro del banco, `v = 0,99·v + 0,01·Δángulo/Δt` ([`sensor_fusion.c:75-79`](../../components/control/sensor_fusion/autotuning/sensor_fusion.c#L75-L79), la versión que enlaza el banco), y encima un segundo filtro de 10 Hz, `m = 0,9391·m + 0,0609·v` ([`control_main.c:180`](../bench_pid_autotuning/main/control_main.c#L180) y [`:216`](../bench_pid_autotuning/main/control_main.c#L216)). Hasta P4b, `EncoderVelocity` usaba β = 0,9, el de Striker 1 ([`v1_striker1/sensor_fusion.c:73-74`](../../components/control/sensor_fusion/v1_striker1/sensor_fusion.c#L73-L74)), que dejaba de 0,30 a 0,74 rad/s RMS con las ruedas quietas; con 0,99 la prueba en la PC baja de 0,91 a 0,16 rad/s RMS. Su constante de tiempo es de unos 100 ms: para la odometría (P6b) conviene la diferencia de las vueltas.
- **Ganancias.** Las del banco ([`control_main.h:77-87`](../bench_pid_autotuning/main/include/control_main.h#L77-L87)) son Kp 2,4658 / 2,6909 / 2,8562, Ki 0,0019 / 0,0033 / 0,0023 y Kd 0,0019 / 0,0021 / 0,0034 para R, L y B (`kGananciasBanco` en [`robot.cpp`](main/robot.cpp)). Al arrancar, el PID usa `kGananciasIniciales`, ajustadas a mano en el robot ([registro](../../../docs/striker_v3/pruebas/2026-11-29_p5a_ajuste.md)): R Kp 1,7, Ki 0,00114, Kd 0,00114 (acción integral × 0,6); L Kp 1,7, Ki 0,00165, Kd 0,00105 (× 0,5); B, las del banco, hasta que baje el rizado de su encoder. `T_supervisor` las guarda en ParamStore y las pasa a `T_ctrl` por `mb_gains`; `T_ctrl` las toma al empezar cada escalón, nunca a mitad de uno. `pid` las muestra (Ki y Kd con 5 decimales) y las cambia; `pid inicial` y `pid banco` vuelven a unas u otras. Desde P5b se guardan en NVS (ver «Autotuning»).
- **Qué hacen Ki y Kd en esta forma.** No lo mismo que en un PID de libro: con un error constante e, la salida salta a Kp·e y después sube (6·Ki + 4·Kd)·e cada ms, y a la frecuencia más alta la ganancia sigue siendo Kp, así que Kd no da acción derivativa (los dos términos de `b1` de `pid_ext.c` llevan el signo contrario al de un PID discretizado de la forma usual). Con las ganancias del banco es casi un PI: Kp ≈ 2,5–2,9 % por rad/s y acción integral de 19 a 28 % por rad/s y por segundo. Lo comprueba la prueba en la PC. Para ajustar a mano: subir Ki o Kd acelera la corrección del error final; Kp, la respuesta inmediata.
- **Seguridad.** Mismos límites que `motor`: solo en Calibración, desde la consola, con encoders al día, consigna de 1 a 20 rad/s y duración de 1 s al límite (5 s). Tres diferencias con el banco, todas de seguridad: la salida queda entre 0 y +30 % (o entre −30 % y 0 con consigna negativa) en vez de ±80 %, así que la rueda nunca cambia de sentido durante el escalón; termina sola a su tiempo; y si la salida está al 95 % del límite o más y la rueda va por debajo del 20 % de la consigna (o al revés) durante 500 ms, `T_ctrl` la detiene (rueda frenada, encoder suelto o signo cambiado). La cuenta solo vuelve a cero tras 50 ms seguidos sin atasco (`striker::StallDetector`; antes exigía la salida exacta en el límite y el ruido la reiniciaba: en la guía 11 una rueda bloqueada 2,4 s no cortó). Al terminar, por cualquier motivo, la rueda queda en parada; salir del modo, `parar` o perder el latido la detienen como a `motor`.
- **Registro y métricas.** Durante el escalón, `T_ctrl` guarda cada ms la medida que vio el PID y su salida (en centésimas, 20 KB en RAM interna para 5 s). Al terminar, `T_supervisor` escribe las métricas del plan 5.1 ([`escalon.c`](main/escalon.c), probado en la PC): error final (media del último 20 %), tiempo de subida del 10 al 90 % de la consigna, sobrepaso, tiempo de establecimiento en ±5 %, ruido, salida máxima y final, y cuántos ms estuvo en el límite. `volcar` da la respuesta en CSV.
- **Hasta dónde llega cada rueda.** Con el límite de 30 %, la rueda 1 llega a unos 12,7 rad/s, la 2 a 12,4 y la 3 a 9,8 (curva de la Fase 1). Por eso los escalones de prueba son de 5 y 10 rad/s, no de 15 como dice el plan, y a 10 rad/s la rueda 3 se queda corta, con la salida en el límite.

### Autotuning (P5b)

Sesión con el servidor de autotuning de la PC ([`autotuning_servers`](../../../software/ground_station/autotuning_servers/)), como en el banco ([`bench_pid_autotuning`](../bench_pid_autotuning/README.md), secciones 2 y 11), decisión D38:

- **Trayectoria.** La de excitación del banco ([`ExcitationTrajectory`](../../components/striker_domain/include/striker_domain/excitation_trajectory.hpp)): cuatro tramos en velocidad del cuerpo, pasados a consignas de rueda con la cinemática del banco. En el banco, sus tres tareas de control adelantan el reloj de la trayectoria 3 ms por cada ms, así que los tramos duran un tercio de lo nominal: 3,33, 1,67, 2,33 y 8,38 s (dos vueltas del círculo), 15,7 s en total. Así son los datos con que se entrenó la red, y así se reproducen aquí con una sola llamada por ms: la prueba en la PC la compara con `mov_calculation.c` del banco y difiere 0,05 rad/s como mucho. Con escala 1, las consignas llegan a 17 rad/s en los tramos rectos y a 19,7 en el círculo; la escala (0,1 a 1) las achica.
- **Lazo.** `T_ctrl` corre la orden `ORDEN_AUTOTUNE`: las consignas de la trayectoria, los tres PID con las ganancias vigentes y una muestra de 64 B por ms en `sb_autotune`, sin esperar. Cada muestra lleva el tiempo, la medida y la consigna de R, L y B, y e(k), e(k−1) y e(k−2) de cada rueda (en cero al empezar cada pasada). Si el buffer está lleno, la muestra se cuenta como perdida. Todo queda en IRAM; la trayectoria no usa libm.
- **Red.** `T_autotune` (Core 0, prioridad 10) habla con el servidor con [`autotune_client`](../../components/comms/autotune_client/include/autotune_client.h), el protocolo de `telemetry.c` del banco sin cambios: lotes de 100 muestras, pedido de inferencia al terminar cada pasada y respuesta con las 9 ganancias, con 30 s de plazo. Los envíos y las lecturas siguen hasta completar el mensaje, la espera se corta con `parar` y los ACK de `data_logger_server.py` se saltan.
- **Sesión.** `autotune <IP de la PC> [escala] [limite]`, desde Idle, pasa a Autotune, que pide latido, encoders e IMU, como Teleop. Después: conexión, pasada 1, respuesta, 500 ms de pausa, pasada 2 con las ganancias nuevas y respuesta final (`converged`). `autotune datos <IP> [escala]` hace una sola pasada y cierra, para `data_logger_server.py` (paso 2 de la lista del banco). Al terminar o fallar, vuelve a Idle.
- **Seguridad.** La potencia de cada rueda va de −L a +L. L es el límite que pide la sesión (`limite`, un entero en %; 30 si no se da) y nunca pasa del techo de menuconfig, «Límite de potencia en Autotune» (30 % por defecto, hasta 80; se sube solo con su guía, D29). Con 30 %, las ruedas no llegan a las consignas de escala 1: la rueda B necesita cerca de 72 % para 19,7 rad/s. Como el techo puede pasar de 30 %, `EscMotors` satura al mayor de los dos límites de menuconfig y `T_ctrl` recorta antes cada orden al suyo: las de `motor` y `escalon` siguen en `STRIKER_MOTOR_MAX_PCT` (≤ 30 %). Una pasada dura 15,7 s, más que los 5 s de las pruebas de Calibración, porque es la trayectoria del banco. La cortan `parar`, la pérdida del latido, una falla o una rueda atascada durante 1 s (la regla de `escalon`, con consignas de 2 rad/s o más), y una sesión tiene como mucho 4 pasadas aunque el servidor no converja. Las ganancias que llegan se aplican solo si están en el rango seguro del README del banco (7.7); si no, siguen las de antes y queda escrito.
- **Ganancias en NVS.** Se guardan en la partición `nvs_striker` ([`almacen.cpp`](main/almacen.cpp): `NvsParamStore`, que implementa `striker::IParamStore`), las cambie la consola o el autotuning: en Idle, con los motores desarmados y 2 s después del último cambio, `T_supervisor` se lo pide a `T_storage` (prioridad 3, Core 0) por `q_storage`, y solo esa tarea escribe la flash. Al arrancar, el PID usa las guardadas si están en el rango de `pid`; si no hay, las iniciales. `params` dice si las vigentes ya están guardadas y cuánto tardó la última escritura.
- **Por la red (P6a).** La estación web manda `{"t":"autotune","ip":"…","puerto":8888,"escala":1,"lim":0}` con las mismas reglas que la consola (`lim` 0 = el de siempre; `"solo_datos":true` = `autotune datos`).

### Navegación (P6b)

Teleoperación y rutas con la odometría y la IMU (decisión D42 del plan; dominio en [`striker_domain`](../../components/striker_domain/include/striker_domain/), probado en la PC):

- **Marco.** x al frente del robot, y a la izquierda y giro antihorario positivo visto desde arriba, como el rumbo de la TM151. La cinemática ([`OmniKinematics`](../../components/striker_domain/include/striker_domain/omni_kinematics.hpp)) usa la geometría de [`robot.cpp`](main/robot.cpp): r = 2,75 cm y L = 7,51 cm, medidos en la guía 12, y las ruedas R en −60°, L en +60° y B en 180°, como el banco. En Striker 1, una rueda con velocidad + empuja el robot en sentido horario (`drive_sign` −1): con el signo del banco, el giro salió al revés y el avance fue hacia B. `geometria` cambia r y L en RAM para calibrar. Si el giro de las ruedas y el de la IMU tienen signo contrario 0,3 s, la ruta se aborta, y `nav` cuenta esos ciclos.
- **`T_nav`** ([`nav.cpp`](main/nav.cpp), Core 1, cada 10 ms): giro de cada rueda en el ciclo (vueltas enteras más el giro dentro de la vuelta, sin la pérdida de precisión de un ángulo acumulado en `float`), EKF de 6 estados ([`PoseEkf`](../../components/striker_domain/include/striker_domain/pose_ekf.hpp)) con la odometría y el rumbo y el giro de la IMU, y consignas de rueda en `mb_wheel_sp` con su hora, limitadas a 12 rad/s (si una rueda pasa, se achican las tres). En Teleop, la velocidad pedida mientras esté vigente; en Ruta, la referencia ([`RouteTrajectory`](../../components/striker_domain/include/striker_domain/route_trajectory.hpp), con 0,15 s de anticipo en la prealimentación) y el seguidor ([`PoseTracker`](../../components/striker_domain/include/striker_domain/pose_tracker.hpp)), con una parte integral en el rumbo para el giro que deja una rueda que empuja menos (guía 12). Antes de pasar a las ruedas, en Teleop y en Ruta, resta de la orden de giro el que el robot hace solo al trasladarse porque sus ruedas patinan: 0,87·vx + 2,36·vy rad/s en el piso de la guía 13 (`slip_yaw` en [`robot.cpp`](main/robot.cpp), [`compensateSlipYaw`](../../components/striker_domain/include/striker_domain/pose_tracker.hpp)); `nav patinaje <kx> <ky>` lo cambia en RAM y `nav patinaje 0 0` lo apaga. En otro piso hay que medirlo: compensar un patinaje que no existe tuerce el robot tanto como no compensar uno que sí. También arma la telemetría (pose y referencia) y registra la ruta a 50 Hz en la PSRAM.
- **`T_ctrl`** corre la orden `ORDEN_NAV`: el PID de cada rueda hacia la consigna de `T_nav`. Una consigna con más de 30 ms vale cero; 200 ms sin consignas terminan la orden.
- **Por la red (P6a).** La estación web ([`software/ground_station/striker_v3`](../../../software/ground_station/striker_v3/README.md)) manda las rutas (`recta`, `circulo`, `ocho` y `wp`, por puntos) y la teleoperación con el protocolo de [`05_protocolo_udp.md`](../../../docs/striker_v3/05_protocolo_udp.md). En la teleoperación por la red, cada `vel` vale 250 ms y corre el fin de la orden de motor a 1 s desde que llega, sin reiniciar los PID (`prolongar` en `orden_motor_t`); si la PC deja de mandar `vel`, el robot frena a los 250 ms y vuelve a Idle al segundo. Tras un corte (atasco, `parar`, enlace o falla), la sesión siguiente espera a que la PC suelte los mandos (0,5 s sin `vel` o un `vel` en cero). La consola y la red no se mezclan: mientras una tiene una orden de navegación, la otra recibe «hay una orden … en curso».
- **Seguridad.** Por consola o por la red, y desde Idle (`vel` también desde Teleop). Teleop pide el latido de la PC, encoders e IMU, y Ruta, además, el estimador sano (geometría válida y encoders al día). La salida de cada rueda va de −L a +L, con L de la orden (30 % por defecto) bajo el techo de menuconfig de Autotune. Toda orden tiene tiempo: `vel`, de 100 a 10 000 ms más 300 ms de frenado; una ruta, su duración más 2 s, y `T_nav` la termina 0,5 s después de su final. Se cortan con `parar`, la pérdida del latido, una falla, una rueda atascada 1 s (la regla del autotuning; la consola dice cuál y con qué consigna, medida y salida) o, en Ruta, un error de más de 30 cm o 30° durante 0,5 s o el giro al revés. Al terminar, el robot vuelve a Idle.

## Comandos

| Comando | Qué hace |
|---|---|
| `estado` | Modo, guardas, WiFi, tiempo encendido, activaciones de `T_ctrl` (y perdidas), pin de medida y carga |
| `stats reset` | Reinicia las medidas (hacerlo al empezar cada prueba) |
| `stats` | Tabla de medidas, tareas, carga de cada núcleo, pila libre y memoria |
| `hist <medida>` | Histograma en CSV para graficar (casillas de 1 µs; de 10 µs en `imu_inicio` y de 100 µs en `imu_dt`). Correrlo **antes** de `stats`: `stats` perturba un poco al final |
| `pin_medida <9..14\|off>` | Activa el pin de medida y la captura MCPWM |
| `carga_ctrl <0..200>` | Hace que `T_ctrl` simule ese trabajo, en µs (para validar las medidas) |
| `conteo <on\|off>` | Cada 10 s imprime `conteo <activaciones> <us desde el arranque>` |
| `perdidas` | Cuándo se perdió cada activación, mezclado con los últimos comandos escritos |
| `modo [nombre]` | Sin nombre, muestra el modo. Con `idle`, `teleop`, `ruta`, `autotune` o `calibracion`, se lo pide a `T_supervisor` |
| `rearmar` | Sale de Falla, si la causa ya no está |
| `simular sensores <on\|off\|falla>` y `simular estimador <on\|off>` | Simula sensores y estimador para probar las guardas; `falla` provoca una falla de sensores. `sensores` solo sin robot: con robot, encoders e IMU son reales |
| `simular imu <muda\|normal>` | Con robot: `T_imu` descarta lo que llega de la TM151, como si no enviara nada (en Teleop, Ruta o Autotune, Falla a los 500 ms), o la vuelve a leer |
| `red [reset]` | WiFi, datagramas, latidos (intervalo y huecos), pérdidas del enlace y telemetría |
| `params` | Plazos, red (sin mostrar el nombre ni la clave), simulaciones y ganancias del PID, leídos con el mutex de ParamStore |
| `colas` | Las primitivas de FreeRTOS entre tareas, quién las usa y cuánto tienen |
| `prueba_perdidas <1..5>` | Solo P3b: `T_ctrl` se detiene una vez lo justo para perder esa cantidad de activaciones |
| `esc` | Robot, pines, grupo y último ancho escrito en cada ESC, límites, orden de prueba activa y cuántas terminaron por cada motivo |
| `motor <1\|2\|3> <porcentaje> [ms] [rev]` | Prueba de un motor (solo en Calibración): potencia de 0 al límite, duración por defecto 1500 ms, `rev` hacia atrás. `motor 2 0` lo para sin salir del modo |
| `parar` | De cualquier modo armado a Idle: motores desarmados y en parada |
| `medir_pulso <9..14> [ms]` | Captura MCPWM en un pin que solo es entrada, para medir una señal traída con un cable puente (por ejemplo, desde GPIO 47): ancho y periodo con resolución de 12,5 ns. Ese pin queda vedado para `pin_medida` hasta reiniciar |
| `encoders [s]` | Durante s segundos (10 por defecto), 5 veces por segundo: mV, ángulo y velocidad (rad/s y rpm) de cada encoder. Al final, tensión mínima y máxima y velocidad RMS y pico. Enter termina antes |
| `ulp [s]` | Cuenta las rondas del ULP durante s segundos (1 por defecto) frente a `esp_timer`; reloj del ULP, tiempo de las 3 conversiones, rondas largas, lecturas del seqlock, vigilante y canales |
| `prueba_vigilancia` | Solo en Calibración: `T_ctrl` deja de latir y el aviso no se confirma. Parada a los ~60 ms y reinicio del chip unos 100 ms después; al arrancar de nuevo, la placa escribe las rondas |
| `prueba_consigna [ms]` | Solo P7 (7.5), en Teleop o Ruta y en el soporte: `T_nav` deja de mandar consignas de rueda durante `ms` (50 a 1000; 300 por defecto). Dice a cuántos ms de la última consigna la dio `T_ctrl` por vencida y pidió cero a las ruedas (esperado 30–31) y, si pasaron 200 ms más sin ninguna, cuándo terminó la orden (~230) |
| `escalon <1\|2\|3> <rad/s> [ms]` | Escalón de velocidad de una rueda con su PID (solo en Calibración): consigna de 1 a 20 rad/s con signo, de 1000 ms al límite (3000 por defecto). Al terminar, `T_supervisor` escribe las métricas |
| `pid` | Ganancias del PID de cada rueda. `pid <1\|2\|3> <Kp> <Ki> <Kd>` las cambia (Kp de 0 a 20; Ki y Kd de 0 a 0,5), `pid inicial` vuelve a las de `robot.cpp` y `pid banco`, a las del banco; se aplican desde el siguiente escalón |
| `volcar [paso_ms]` | El último escalón en CSV (`t_ms,consigna_rad_s,medida_rad_s,salida_pct,giro_rad`), una fila cada `paso_ms` (5 por defecto; 1 = todas). `giro_rad` es lo que giró la rueda desde el inicio, sin filtrar: un salto de la medida aparece en una sola muestra |
| `autotune [datos] <IP de la PC> [escala] [limite]` | Sesión de autotuning con el servidor de la PC (P5b), desde Idle; escala de 0,1 a 1 (1 por defecto) y límite de potencia en % (30 por defecto, hasta el techo de menuconfig). Con `datos`, una sola pasada para `data_logger_server.py`. Sin argumentos, el estado: fase, pasada, muestras puestas y perdidas, lotes enviados y la última respuesta del servidor |
| `vel <vx> <vy> <w> [ms] [limite]` | Teleop por un tiempo (P6b): velocidad del cuerpo en m/s y rad/s (hasta 0,35 m/s y 2 rad/s en Striker 1), de 100 a 10 000 ms (2000 por defecto) y límite de potencia en % (30 por defecto, hasta el techo de Autotune). Desde Idle o Teleop; al terminar, Idle |
| `ruta recta\|circulo\|ocho\|cuadrado ...` | Ruta desde Idle (P6b): `ruta recta <largo m> <rumbo grados> <v>`, `ruta circulo <radio> <a\|h> <vueltas> <v>`, `ruta ocho <radio> <vueltas> <v>` o `ruta cuadrado <lado> <v>`, con el límite al final si se quiere. La pose empieza en (0, 0, 0). Al terminar, el error frente a la referencia |
| `nav [cero \| patinaje [<kx> <ky>]]` | Estimador (pose, velocidad, desviación, sensores, rechazos del rumbo), la compensación del patinaje, lo que dicen solo las ruedas y solo la IMU desde el último `nav cero` o ruta, el giro de cada rueda y la ruta en curso o la última con su error. `nav cero` pone todo en cero. `nav patinaje` muestra o cambia en RAM los coeficientes del giro por patinaje (rad/s por m/s de vx y de vy, de −5 a 5; `0 0` la apaga), desde el siguiente ciclo de `T_nav` |
| `volcar_ruta` | La última ruta en CSV a 50 Hz: `t_ms,x_m,y_m,th_rad,xr_m,yr_m,thr_rad` (estimado y referencia) y, de cada rueda, la consigna (`cR,cL,cB`, rad/s), lo que mide su PID (`mR,mL,mB`) y su salida (`uR,uL,uB`, %); desde P6a, el rumbo de la IMU y el de las ruedas solas (`thi_rad,tho_rad`) |
| `geometria [<r_cm> <L_cm>]` | Radio de rueda y distancia del centro al apoyo de cada rueda: los muestra o los cambia en RAM (al reiniciar vuelven los de `robot.cpp`) |
| `imu [s]` | IMU: puerto, sesgo del giroscopio, acelerómetro, campo magnético, temperatura, contadores desde el arranque (muestras crudas, tramas de estado, CRC malo, repetidas, huecos, reinicios de la TM151, pedidos) y, durante s segundos (10 por defecto; 0 = solo eso), rumbo, giro, alabeo y cabeceo 5 veces por segundo. Al final, el cambio del rumbo (promedio del último segundo menos el del primero) y su variación total |

Medidas de `stats` (en µs):

- `lat_isr`: de la alarma del `gptimer` a la entrada de su ISR (contador del `gptimer`, 0,1 µs).
- `activacion`: de la alarma al momento en que `T_ctrl` empieza. Su variación (`max-min`) es el jitter.
- `periodo`: entre dos ISR seguidas (contador de ciclos de la CPU).
- `duracion`: trabajo de `T_ctrl` (contador de ciclos).
- `cap_periodo` y `cap_ancho`: periodo y ancho del pulso en el pin de medida, medidos por hardware con la captura MCPWM (12,5 ns). Si el pulso es más corto que la latencia de la interrupción de la captura, `stats` lo dice en vez de «sin datos».
- `imu_inicio`: de la liberación de `T_imu` al inicio de su trabajo (`esp_timer`).
- `imu_dt`: tiempo entre dos muestras crudas de la TM151, con su reloj (~11 ms en Striker 1).
- `imu_cpu`: CPU de cada ciclo de `T_imu`: leer lo que llegó, decodificar e integrar (contador de ciclos).

La carga de cada núcleo es 100 % menos lo que usó su tarea `IDLE0` o `IDLE1` desde el último `stats reset`. En la tabla de tareas, `ejec` cuenta desde que la activación empieza hasta que termina, con las interrupciones, las tareas más prioritarias y las esperas (por ejemplo, el envío por WiFi en `T_telemetry`); el tiempo de CPU de cada tarea está en la tabla de carga.

## Modos y fallas

`T_supervisor` es el único dueño del modo. Arranca en Boot, revisa las primitivas y la PSRAM, y pasa a Idle. Cada orden (de la consola o de la PC) se evalúa con `striker::next()` y sus guardas:

- De Idle a Teleop o Autotune: latido de la PC vigente y sensores listos (con robot, encoders al día e IMU al día; sin robot, simulados). Ruta pide además el estimador. Calibración no pide sensores. La batería se toma como buena: en la Entrega 2 no hay medición (D18).
- Desde cualquier modo armado: `parar`, `modo idle` o 300 ms sin latido → Idle. Al entrar en un modo armado se arman los motores y al salir se desarman, con parada inmediata.
- `T_ctrl` pierde 3 activaciones seguidas con un modo armado, o el vigilante del ULP no ve su latido en 60 ms → Falla (`desborde_ctrl`). El ULP deja de publicar rondas 2 ms o su programa falla → Falla (`ulp`). En Teleop, Ruta o Autotune, la IMU sin datos 500 ms (o, sin robot, `simular sensores falla`) → Falla (`sensores`). De Falla solo se sale con `rearmar`, cuando la causa ya no está.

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
| Teleoperación (P6a) | PC → placa, cada 50 ms | `{"t":"vel","vx":0.2,"vy":0,"w":0,"lim":50}` |
| Ruta (P6a) | PC → placa | `{"t":"ruta","tipo":"circulo","R":0.5,"horario":false,"vueltas":1,"v":0.3,"lim":50,"seq":9}` |
| Autotuning (P6a) | PC → placa | `{"t":"autotune","ip":"192.168.1.10","puerto":8888,"seq":10}` |
| Respuesta | placa → PC (al puerto de origen) | `{"t":"ack","seq":5,"ok":false,"err":"sensores no listos"}` |
| Telemetría | placa → PC (12346), 50 Hz y en cada cambio de modo | `{"t":"tel","ms":123456,"modo":"ruta","x":0.412,"y":0.020,"th":0.010,"xr":0.420,"yr":0.000,"thr":0.000,"thi":0.012,"tho":0.008,"falla":"","fin":""}` |

Todos los campos, rangos y respuestas, en [`05_protocolo_udp.md`](../../../docs/striker_v3/05_protocolo_udp.md). `thi` y `tho` son el rumbo de la IMU y el de las ruedas solas desde el inicio de la ruta (o `nav cero`): si los dos giran, giró el robot; si solo la IMU, patinaron las ruedas; si la IMU salta, es ella. `fin` es el resultado de la última ruta (`terminada`, `error`, `estimador`, `sin_ruta` o `giro`). Un campo que falta o no sirve se responde con `"campo no valido: <campo>"`. El lector de JSON ([`protocolo.c`](main/protocolo.c)) no usa memoria dinámica y rechaza cualquier datagrama que no sea un objeto válido.

El script [`herramientas/latido_pc.py`](herramientas/latido_pc.py) (Python 3, sin paquetes extra) envía el latido, muestra la telemetría y mide los cortes:

```bash
python herramientas/latido_pc.py --ip 192.168.43.17                    # latido y comandos t, i, r, c, e, q
python herramientas/latido_pc.py --ip 192.168.43.17 --prueba-corte 10  # 10 cortes medidos
```

## Pruebas en la PC

[`test/probar_en_pc.sh`](test/probar_en_pc.sh) compila con `gcc` y `g++` (con AddressSanitizer) y corre cuatro pruebas sin placa: el lector del protocolo, con casos fijos y 300 000 datagramas al azar; el puente C de la máquina de modos, comparado con `striker::next()` en los 7 modos × 17 eventos × 32 combinaciones de guardas; el modelo de pulsos de los ESC, comparado con `striker_hw_test` y con el driver viejo de 0 a 100 %; y las órdenes de prueba de motor (duración exacta, desarmado, reemplazo, corte y vuelta del reloj). Desde P5a, también las órdenes de velocidad (aviso de inicio, órdenes mal formadas que no se aplican y fin por atasco) y las métricas del escalón, con respuestas de resultado conocido (primer orden, segundo orden subamortiguado, consigna negativa, rueda que no llega y ruido). Desde P6a, los mensajes `vel`, `ruta` (los 4 tipos, hasta 20 puntos) y `autotune` con sus campos faltantes, repetidos, de otra clase o fuera de rango, y la prolongación de la orden de navegación (no reinicia los PID, nunca empieza una orden ni revive una cortada).

Desde P4b hay dos más, cada una con su `probar_en_pc.sh`: [`striker_domain/test`](../../components/striker_domain/test/prueba_encoder_velocity.cpp), el estimador de las ruedas (ángulo, desenrollado, saltos descartados y ruido), y [`striker_hal/test`](../../components/striker_hal/test/prueba_ulp.c), el programa del ULP tal cual con un reloj simulado: periodo exacto de la ronda aunque el contador dé la vuelta, seqlock y ocho casos del vigilante (aviso a las 240 rondas, reinicio a las 640 si nadie atiende, sin reinicio si la CPU confirma o desarma, y rearme).

Desde P4c, [`tm151/test`](../../components/sensors/tm151/test/prueba_protocolo.c) compara las tramas de la TM151 con la biblioteca del fabricante: el pedido, byte a byte; 3000 respuestas armadas por el fabricante, con los mismos bits al decodificarlas; y bytes sueltos antes de la trama, tramas cortadas, cada bit cambiado y tramas de otro comando. El lector del flujo continuo recibe 4000 tramas crudas, de estado y de ángulos armadas por el fabricante, con basura entre ellas y algunas con un bit cambiado: entrega las buenas con los mismos bits y en orden, descarta las malas y encuentra una trama buena que empieza dentro de una mala. La prueba de `striker_domain` agrega [`GyroHeading`](../../components/striker_domain/test/prueba_gyro_heading.cpp): sesgo medido quieto, giro de 90° (±1°), sin deriva en 60 s de reposo, paso por ±180° y huecos. Desde P5a agrega [`PidExt`](../../components/striker_domain/test/prueba_pid_ext.cpp): los mismos bits que `pid_ext.c` del banco, compilado tal cual, y lo que hacen sus ganancias (salto de Kp·e, rampa de (6·Ki + 4·Kd)·e por ms y ganancia Kp a alta frecuencia).

Desde P5b, la prueba de `striker_domain` agrega la [trayectoria de excitación](../../components/striker_domain/test/prueba_excitation_trajectory.cpp), comparada con `mov_calculation.c` del banco compilado tal cual y llamado tres veces por ms, como lo hacen sus tres tareas: misma duración (15 713 ms), mismos cambios de tramo y 0,05 rad/s de diferencia como máximo. [`autotune_client/test`](../../components/comms/autotune_client/test/prueba_proto.c) prueba los mensajes del servidor: el CRC32 de zlib, el lote (que también lee bien el lector de `data_logger_server.py`), el pedido de inferencia y la respuesta, que se rechaza con un bit cambiado, otro largo u otro tipo. Las órdenes de prueba agregan la de autotuning (dura lo pedido, la corta el desarmado y no se aplica con escala o límite fuera de rango).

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

### P4b en el robot (en el soporte)

Con Striker 1 en menuconfig. Las ruedas no giran a mano: todo movimiento, con `motor`.

| Prueba | Cómo | Esperado |
|---|---|---|
| Arranque | `flash monitor` | `encoders: ULP en marcha (ADC1, canales 4, 5 y 6); reloj ~17,5 MHz; ronda de 250 us; 3 conversiones en ... us; programa de 664 B` |
| Rondas | `ulp 10` | 40 000 en 10 s (±1 %); 0 rondas largas; 0 lecturas sin copia coherente |
| Tensión | Ruedas quietas: `encoders 10` y multímetro en GPIO 5, 6 y 7 | Diferencia menor a ~30 mV |
| Ruido en reposo | `encoders 10` con las ruedas quietas | El plan pide < 0,4 rad/s. Desde P5a, con el filtro de 0,99, la prueba en la PC da 0,16 rad/s RMS con ±6 mV de ruido (con el de 0,9, en el robot: de 0,30 a 0,74) |
| Vueltas | `motor N 10 3000` | Las mismas vueltas que `striker_hw_test` con la misma orden (±2 %) |
| Velocidad | `motor N 10 3000` y `motor N 20 3000` | Las rpm de la Fase 1 (40,3 / 38,7 / 30,1 al 10 % y 83,7 / 80,5 / 61,5 al 20 %): ±10 % para P4a y, al 20 %, ±5 % para P4b |
| Vigilante | `motor 1 10 5000` y, durante la orden, `prueba_vigilancia` | Aviso a las ~240 rondas (60 ms) con el motor en parada; reinicio a las ~640 rondas (~160 ms); al arrancar, `el arranque anterior lo termino el vigilante del ULP` |
| Duración de `T_ctrl` | En Calibración, `stats reset`, 60 s, `stats` | `duracion` mayor que en P4a (lee el ULP y calcula las 3 velocidades), muy por debajo de los 60 µs supuestos en la Entrega 1 |

### P4c en el robot (solo con USB, salvo que la IMU lo pida)

Con Striker 1 en menuconfig. El robot no se empuja ni se giran sus ruedas: para el giro, se gira todo el soporte con el robot encima.

| Prueba | Cómo | Esperado |
|---|---|---|
| Arranque | `flash monitor` | `imu: TM151 en UART1 (TX 17, RX 18, 115200 baudios) envia muestras crudas; rumbo por el giroscopio ...; T_imu cada 10 ms` |
| Contadores | `imu 0` con el robot quieto 2 s | ~90 muestras crudas y ~90 de estado por segundo; CRC malo, huecos y reinicios en 0 o casi; sesgo medido (unas décimas de grado/s o menos) |
| Deriva en reposo | `imu 10` con el robot quieto | Cambio y variación del rumbo menores a 0,5° |
| Giro de 90° | `imu 20`; a los 3 s, girar el soporte 90° (antihorario visto desde arriba) y dejarlo quieto | Cambio de 90° ± 3°; si sale −90°, el eje z de la IMU apunta hacia abajo |
| Tiempos | `stats reset`, 100 s, `hist imu_dt` y `stats` | `imu_dt` de ~11 ms; `imu_cpu` y la ejecución de `T_imu` muy por debajo de 1 ms; con la IMU andando, `activacion` cumple la Entrega 1: el 99,9 % dentro de 10 µs y el peor caso en 25 µs o menos |
| IMU muda | Latido de la PC, `modo teleop`, `simular imu muda` | A los 500 ms, `IMU sin datos hace 500 ms con el robot en movimiento: teleop -> falla`; `rearmar` se rechaza hasta `simular imu normal` |

### P5a en el robot (en el soporte)

Con Striker 1 en menuconfig, la batería conectada, las tres ruedas en el aire y el latido de la PC, en Calibración. Una rueda por vez.

| Prueba | Cómo | Esperado |
|---|---|---|
| Ganancias | `pid` | Las iniciales de `robot.cpp`, versión 1 |
| Ruido en reposo | `encoders 10` con las ruedas quietas | Velocidad RMS menor a 0,4 rad/s en los 3 encoders |
| Escalón de 5 rad/s | `escalon N 5` para N = 1, 2 y 3, y `volcar` después de cada uno | Plan 5.1: sobrepaso < 20 %, error final < 5 % y subida < 300 ms, sin oscilar. La simulación con un modelo aproximado del motor da subidas de ~0,16 s y sobrepasos cerca del 20 % (más en la rueda 3) |
| Escalón de 10 rad/s | `escalon N 10` y `volcar` | Ruedas 1 y 2 como a 5 rad/s; la rueda 3 se queda en ~9,7 rad/s con la salida en el límite |
| Sentido contrario | `escalon 1 -5` | Métricas parecidas a las de `escalon 1 5`, con la velocidad negativa |
| Corte | `escalon 1 5 5000` y `parar` a mitad | Parada en el acto; `escalon rueda 1: detenido al salir de calibracion` |
| Duración de `T_ctrl` | `stats reset`, tres escalones, `stats` | `duracion` máxima muy por debajo de 60 µs (el PID añade unos pocos µs) y 0 activaciones perdidas |

### P5b en el robot (en el soporte, límite de 30 %)

Pasos 1 a 4 de la lista del banco (sección 11 de su README), con la escala 0,35 (consignas de hasta 6,9 rad/s) para que las tres ruedas sigan la consigna con 30 %.

| Prueba | Cómo | Esperado |
|---|---|---|
| Servidor solo | En la PC: `python_server.py` con `MODE = 0` y [`fake_robot.py 5`](../../../software/ground_station/autotuning_servers/fake_robot.py) | Dos respuestas: `converged: 0` y después `converged: 1` |
| Telemetría | En la PC: `data_logger_server.py`; en la consola: `autotune datos <IP de la PC> 0.35` | Una pasada de 15,7 s con 15 713 muestras y 0 perdidas, en 158 lotes; vuelve a Idle. En la PC, [`check_csv.py`](../../../software/ground_station/autotuning_servers/check_csv.py) da un dt mediano de 1,0 ms y el historial de errores bien |
| Unidades y orden | `analyze_telemetry.py <csv>` | `state` sigue a `setpoint` en R, L y B, con la misma escala y signo |
| Modo clásico | `python_server.py` con `MODE = 1`; `autotune <IP de la PC> 0.35` | Dos pasadas; las dos respuestas traen Kp 8,38/6,53/3,57, Ki 0,05/0,08/0,09 y Kd 0,008/0,013/0,016 (orden R, L, B) y se rechazan (Ki fuera del rango seguro); las ganancias siguen igual y vuelve a Idle |
| Duración de `T_ctrl` | `stats reset`, una sesión, `stats` | `duracion` máxima muy por debajo de 60 µs y 0 activaciones perdidas |

### P5b, segunda parte, en el robot (en el soporte, límite subido por pasos)

Con el techo de Autotune en 75 % en menuconfig. Paso 5 de la lista del banco (red con `MODE = 0`), primero con 50 % y escala 0,7 y después con 75 % y escala 1.

| Prueba | Cómo | Esperado |
|---|---|---|
| NVS | `pid 1 1.8 0.00114 0.00114` en Idle; 2 s después, reiniciar | `nvs: ganancias guardadas ...`; al arrancar, `PID: ganancias guardadas en NVS, de la consola`; con `pid inicial` y otro reinicio, vuelven las iniciales. Ninguna activación perdida al guardar |
| Arranque de B en reversa | `escalon 3 -4 1500` y `volcar 1` | Si `giro_rad` salta en una sola muestra, es la medida; si sube como una curva, la rueda giró |
| Red con 50 % | `autotune <IP de la PC> 0.7 50` | Dos pasadas de 15 713 muestras sin pérdidas y dos respuestas; si están en el rango seguro, se aplican y se guardan al volver a Idle |
| Red con 75 % | `autotune <IP de la PC> 1 75` | Igual, con las consignas completas del banco (hasta 19,7 rad/s) |

Resultados medidos en la placa: [`2026-11-28_p2_p3a.md`](../../../docs/striker_v3/pruebas/2026-11-28_p2_p3a.md) (P2 y P3a) y [`2026-11-28_p3b.md`](../../../docs/striker_v3/pruebas/2026-11-28_p3b.md) (P3b). En el robot: [`2026-11-28_p4b.md`](../../../docs/striker_v3/pruebas/2026-11-28_p4b.md) (P4a y P4b: rondas del ULP a −0,02 %, vigilante a los 60 y 160 ms, `duracion` de 15,75 µs en promedio y ninguna activación perdida; no cumplen el motor 2 al 20 %, que tenía la rueda frenada, ni el ruido en reposo de E2 y E3) y [`2026-11-28_p4c.md`](../../../docs/striker_v3/pruebas/2026-11-28_p4c.md) (P4c: deriva de 0,00° en 10 s, giro de 90° medido en +88,3°, `T_imu` de 227 µs como máximo y jitter de 8,7 µs; la TM151 se reinicia a veces con el motor 3) y [`2026-11-29_p5a.md`](../../../docs/striker_v3/pruebas/2026-11-29_p5a.md) (P5a: ruido en reposo de 0,06 a 0,08 rad/s; con las ganancias del banco cumple la rueda R, pero L se pasa 47 a 55 % a 5 rad/s y B oscila y no llega a 10 rad/s con 30 %; `duracion` de 16,53 µs en promedio y ninguna activación perdida) y [`2026-11-29_p5a_ajuste.md`](../../../docs/striker_v3/pruebas/2026-11-29_p5a_ajuste.md) (ajuste a mano: con Kp 1,7 y la mitad de la acción integral, L cumple a 5 y 10 rad/s; R cumple hacia adelante y en reversa baja de 57 a 39 %; B se queda en 21 % por el rizado de su encoder), [`2026-11-29_p5b_autotune.md`](../../../docs/striker_v3/pruebas/2026-11-29_p5b_autotune.md) (P5b, primera parte: el protocolo con el servidor, sin pérdidas desde `cea2019`) y [`2026-11-29_p5b_red.md`](../../../docs/striker_v3/pruebas/2026-11-29_p5b_red.md) (la red en el soporte y en el piso: 14 pasadas sin pérdidas ni fallas; la red mejora L y empeora B, así que quedan las iniciales; en el piso la escala 1 no se alcanza con 75 %; un bloqueo de 2,4 s no se cortó y se corrigió la regla de atasco). P6b: [`2026-12-01_p6b_guia12.md`](../../../docs/striker_v3/pruebas/2026-12-01_p6b_guia12.md) (guía 12, primera corrida: el signo de la cinemática estaba al revés; corregido con `drive_sign` −1). P6a y P6c: [`2026-12-02_p6a_p6c_guia13.md`](../../../docs/striker_v3/pruebas/2026-12-02_p6a_p6c_guia13.md) (estación web y las 3 rutas del plan: posición dentro del objetivo y rumbo de 4,2 a 6,0° RMS, porque el robot gira solo al trasladarse). P7: [`2026-12-02_p7_guia14.md`](../../../docs/striker_v3/pruebas/2026-12-02_p7_guia14.md) (jitter de `T_ctrl` por debajo de 5,8 µs en el 99,9 % y de 13,1 µs en el peor caso, Core 1 hasta 6,3 % y holgura de 6,26 con lo medido; 5 de las 6 pruebas de seguridad; rutas con la compensación del giro en otro piso, con 1,3°, 3,7° y 2,5° RMS en la mejor de cada una).
