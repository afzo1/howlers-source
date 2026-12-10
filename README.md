# Striker v3

Firmware de tiempo real para Striker, el robot omnidireccional de tres ruedas del equipo de fútbol de robots **Howlers FC** (Grupo de Investigación Robosyn, Universidad de Antioquia). Omnidireccional quiere decir que se mueve en cualquier dirección sin tener que girar primero.

Corre en una **ESP32-S3** con **ESP-IDF v6.0.2** y FreeRTOS SMP (el FreeRTOS que usa los dos núcleos). El núcleo 1 se dedica al lazo de control de 1 kHz. El núcleo 0 atiende la red WiFi, la supervisión y la telemetría. El ULP, un coprocesador de bajo consumo que corre aparte de los dos núcleos, lee los encoders de las ruedas y vigila que el lazo de control siga vivo.

Además del firmware, el repositorio trae:

- la estación web, para manejar el robot desde un computador;
- el servidor de autotuning del PID;
- un benchmark de matemáticas para el ESP32-S3;
- pruebas que corren en el computador, sin el robot;
- herramientas para medir y analizar el tiempo real.

**Equipo:** Andrés Felipe Zuluaga Ortiz, Julián David Chica Osorio, Luis Andrés Castillo Chicaiza y Daniel Galvis. Facultad de Ingeniería, Universidad de Antioquia.

## Contenido

```
├── firmware/
│   ├── apps/
│   │   ├── striker_v3/            firmware del robot
│   │   └── striker_bench_math/    benchmark de matemáticas
│   └── components/
│       ├── striker_core/          contrato entre las capas: tipos, interfaces y máquina de modos
│       ├── striker_hal/           MCPWM, UART y el programa del ULP (encoders y vigilante)
│       ├── bldc_pwm/              pulsos de los ESC
│       ├── tm151/                 protocolo de la IMU TM151
│       ├── striker_domain/        PID, encoders, cinemática, EKF y rutas
│       └── autotune_client/       cliente TCP del servidor de autotuning
├── software/
│   ├── estacion_web/              estación web y robot simulado
│   └── servidor_autotuning/       servidor de autotuning y registrador de datos
├── herramientas/                  instalación de ESP-IDF y análisis del tiempo real
└── docs/protocolo_udp.md          mensajes entre la estación y el robot
```

## Arquitectura

El firmware está dividido en capas que se comunican a través de las interfaces de `striker_core`, el contrato.

| Capa | Qué hace | Dónde |
|---|---|---|
| 4. Aplicación | Tareas de FreeRTOS, modos, consola, red, supervisión y la tabla de cada robot | `firmware/apps/striker_v3/main` |
| 3. Dominio | PID de cada rueda, velocidad de las ruedas, cinemática, estimador de pose (EKF), rutas y seguidor. Es C++ sin ESP-IDF, así que se prueba en el computador | `striker_domain` |
| 2. Drivers | Los tres ESC y la IMU TM151 | `bldc_pwm`, `tm151` |
| 1. HAL | Periféricos del ESP32-S3: MCPWM, UART y el ULP, que es el único que usa el ADC | `striker_hal` |
| Contrato | Tipos, interfaces y máquina de modos. Sin memoria dinámica, sin RTTI y sin excepciones | `striker_core` |

Cada robot es una tabla en [`robot.cpp`](firmware/apps/striker_v3/main/robot.cpp): pines, pulsos de los ESC, encoders, IMU, geometría y límites. En menuconfig se elige el robot. El repositorio trae la tabla de **Striker 1**. Con la opción **Ninguno** el firmware no configura ningún pin de motor (sirve para una placa sin robot). Para otro robot se agrega su tabla y su opción en [`Kconfig.projbuild`](firmware/apps/striker_v3/main/Kconfig.projbuild).

## Hardware de Striker 1

| Parte | Detalle |
|---|---|
| Placa | YD-ESP32-S3 N16R8: 16 MB de flash y 8 MB de PSRAM |
| Motores | 3 motores sin escobillas, cada uno con su ESC (el controlador electrónico de velocidad), a 50 Hz. Cada ESC recibe un pulso de acelerador y uno de sentido: derecho (R) en GPIO 20 y 21, izquierdo (L) en 47 y 48, trasero (B) en 38 y 39 |
| Encoders | AS5600 con salida analógica en GPIO 5, 6 y 7 (ADC1). El ULP los lee cada 250 µs |
| IMU | TM151 (giroscopio, acelerómetro y magnetómetro) por UART: TX en GPIO 17, RX en GPIO 18, 115 200 baudios. El rumbo sale de integrar el giroscopio, porque los imanes de los motores engañan al magnetómetro |
| Geometría | Ruedas de 2,75 cm de radio, a 7,51 cm del centro, en −60° (R), +60° (L) y 180° (B) |
| Batería | LiPo 6S. El firmware no mide su tensión: se revisa con el multímetro |

## Seguridad

- Al encender, los ESC solo reciben pulsos de parada. Los motores se mueven solo con una orden explícita (desde la consola o la estación web), y toda orden tiene límite de potencia y de tiempo (las de prueba, por defecto, 30 % y 5 s).
- Para mover los motores, incluso desde la consola, la PC tiene que estar enviando el **latido**: un mensaje cada 100 ms que confirma que el enlace sigue vivo. Lo envían la estación web y `herramientas/latido_pc.py`. Si pasan 300 ms sin latido, el robot vuelve a Idle con los motores detenidos.
- Las pruebas de motores se hacen con el robot sobre un soporte, con las ruedas en el aire. El conector de la batería es el paro de emergencia.
- La placa se programa por el conector USB-C marcado **COM**, nunca por el marcado **USB**: en Striker 1, GPIO 20 (una línea del USB nativo) es la señal de un motor.
- El firmware se carga con la batería desconectada. Para conectar: primero el USB y después la batería. Para desconectar, al revés.

## Instalar ESP-IDF v6.0.2

- **Linux:** `herramientas/instalar_esp_idf.sh` lo instala en `~/esp/esp-idf`, solo con las herramientas del ESP32-S3. En cada terminal nueva hay que activarlo con `. ~/esp/esp-idf/export.sh`.
- **Windows:** con el instalador de Espressif, ESP-IDF Installation Manager (`winget install Espressif.EIM`), eligiendo la versión v6.0.2. Los comandos se escriben en la terminal de ESP-IDF que deja el instalador.

La estación web y las herramientas necesitan Python 3.8 o más reciente.

## Compilar y cargar el firmware

```bash
cd firmware/apps/striker_v3
idf.py set-target esp32s3        # solo la primera vez
idf.py menuconfig                # red WiFi, robot y límites
idf.py build
idf.py -p PUERTO flash monitor   # PUERTO: COM5, /dev/ttyUSB0, etc. Para salir: Ctrl + ]
```

En menuconfig:

| Menú | Opción | Por defecto |
|---|---|---|
| Striker v3: red WiFi | Nombre (SSID) y clave de una red de 2,4 GHz | vacío: sin WiFi |
| | IP de la PC | vacío: acepta cualquier PC |
| | Puerto UDP de órdenes (en la placa) y de telemetría (en la PC) | 12345 y 12346 |
| Striker v3: robot y motores | Robot | Ninguno. Para el robot, **Striker 1** |
| | Potencia y duración máximas de una orden de prueba | 30 % y 5000 ms |
| | Límite de potencia en Autotune | 30 % (en el piso se usó 75 %) |
| | Puerto del servidor de autotuning | 8888 |

La configuración queda en el archivo `sdkconfig`, que guarda la clave del WiFi. Git lo ignora: nunca se sube al repositorio. Al conectarse, la placa imprime su IP (`WiFi: conectado. IP de la placa: ...`), que es la que pide la estación web.

## Consola

El monitor serie abre la consola del robot (`v3>`). `help` lista todos los comandos. Los principales:

| Para qué | Comandos |
|---|---|
| Ver el estado | `estado`, `red`, `params`, `colas`, `esc`, `imu [s]`, `encoders [s]`, `ulp [s]` |
| Modos | `modo [idle\|teleop\|ruta\|autotune\|calibracion]`, `parar`, `rearmar` (sale de Falla si la causa ya no está) |
| Probar una rueda (en calibración, en el soporte) | `motor <1\|2\|3> <%> [ms] [rev]`, `escalon <1\|2\|3> <rad/s> [ms]` y `volcar` (la respuesta en CSV) |
| Ganancias del PID | `pid`, `pid <1\|2\|3> <Kp> <Ki> <Kd>`, `pid inicial`, `pid banco` |
| Mover el robot | `vel <vx m/s> <vy m/s> <w rad/s> [ms] [límite %]` y `ruta recta\|circulo\|ocho\|cuadrado ...` (sin nada, la ayuda) |
| Navegación | `nav`, `nav cero`, `nav patinaje [<kx> <ky>]`, `volcar_ruta` (la última ruta en CSV), `geometria` |
| Autotuning | `autotune <IP de la PC> [escala] [límite]`; con `datos`, solo registra (`data_logger_server.py`) |
| Medir el tiempo real | `stats reset` y luego `stats`; `hist activacion` (histograma en CSV); `conteo on`; `perdidas` |
| Probar la seguridad | `prueba_perdidas <1..5>`, `prueba_vigilancia`, `simular sensores\|imu\|estimador ...` |

Ejemplos de rutas: `ruta recta 1.5 0 0.3`, `ruta circulo 0.5 a 1 0.3`, `ruta ocho 0.4 1 0.25`. El robot sale de donde está, mantiene el rumbo, acelera con 0,5 m/s² y aborta la ruta si se aleja más de 30 cm o 30° durante 0,5 s.

**Patinaje.** El robot gira solo al trasladarse, porque la rueda trasera entrega cerca de la mitad de su velocidad. El firmware resta ese giro de la orden con el modelo de la tabla del robot (0,87·vx + 2,36·vy rad/s). Ese giro cambia con el piso: en el de la universidad se midió 0,37·vx + 1,19·vy, que se carga con `nav patinaje 0.37 1.19` (dura hasta reiniciar; `nav patinaje 0 0` lo apaga).

## Estación web

```bash
cd software/estacion_web
pip install -r requirements.txt
python app.py --robot 192.168.1.50    # la IP que imprime la placa
```

y abrir http://localhost:5000. Mientras la página está abierta, la estación envía el latido. Desde la página se mandan rutas, el autotuning y la teleoperación: W/S adelante y atrás, A/D a los lados y Q/E para girar, después de marcar «Activar teclado y botones». **PARAR**: el botón rojo, la barra espaciadora o Esc. La página muestra la telemetría (50 tramas por segundo) y guarda cada corrida en `logs/AAAAMMDD_HHMMSS_<ruta>.csv`. `graficar_ruta.py` hace las gráficas de una corrida.

Sin el robot: `python robot_simulado.py` en una terminal y `python app.py --robot 127.0.0.1` en otra.

Si la página no muestra telemetría o el autotuning no conecta: el computador y la placa deben estar en la misma red de 2,4 GHz, la IP debe ser la que imprimió la placa y el firewall de Windows debe dejar pasar a Python (con la red marcada como privada). El protocolo está en [`docs/protocolo_udp.md`](docs/protocolo_udp.md).

## Autotuning del PID

```bash
cd software/servidor_autotuning      # el servidor busca el modelo en models/
pip install -r requirements.txt
python python_server.py              # escucha en el puerto 8888
```

Con el robot en el soporte, la sesión se inicia desde la página o con `autotune <IP de la PC>`. El robot recorre la trayectoria de excitación del banco de autotuning y envía una muestra por milisegundo. El servidor responde ganancias del PID, y el robot las usa solo si están dentro de un rango seguro (si no, conserva las suyas).

- `MODE` en `python_server.py`: 1 (por defecto) responde ganancias clásicas; 0 usa el modelo LSTM de `models/`. Las clásicas tienen Ki fuera del rango seguro de Striker 1, así que el robot las rechaza.
- El servidor carga el modelo aunque use las clásicas, por eso necesita TensorFlow y Keras.
- `data_logger_server.py` solo guarda las muestras en `telemetry_logs/` (con `autotune datos <IP de la PC>`). Usa solo la biblioteca estándar de Python y el mismo puerto, así que no corre a la vez que `python_server.py`.

## Pruebas en el computador

No necesitan la placa. Corren en Linux, WSL o macOS, con gcc y g++:

```bash
firmware/apps/striker_v3/test/probar_en_pc.sh             # protocolo, modos, ESC, prueba de motor y escalón
firmware/components/striker_domain/test/probar_en_pc.sh   # PID, encoders, cinemática, EKF y rutas
firmware/components/tm151/test/probar_en_pc.sh            # tramas de la IMU contra la biblioteca del fabricante
firmware/components/striker_hal/test/probar_en_pc.sh      # programa del ULP con un reloj simulado
firmware/components/autotune_client/test/probar_en_pc.sh  # mensajes del cliente de autotuning
```

`firmware/components/striker_core/test/verificar_contrato.sh` compila el contrato en C++17 y C++20 y, con ESP-IDF activo, también para el ESP32-S3, y revisa que no use memoria dinámica, RTTI ni excepciones. Con `--idf`, además lo compila como componente de un proyecto de ESP-IDF.

## Benchmark de matemáticas

```bash
cd firmware/apps/striker_bench_math
idf.py set-target esp32s3
idf.py build                       # la primera vez descarga esp-dsp (necesita internet)
idf.py -p PUERTO flash monitor
```

Mide cuántos ciclos de CPU cuesta cada variante de los cálculos del firmware. No usa ningún pin, así que se puede correr en una placa sin robot. Imprime una tabla y un bloque CSV; con RST se repite. Resultados a 240 MHz, en el núcleo 1 y con el WiFi apagado (mediana de 5 repeticiones de 1000 llamadas):

| Cálculo | Resultado |
|---|---|
| Un paso del PID de una rueda | float: 44 ciclos; punto fijo Q16.16: 69; double: 938, porque el S3 no tiene unidad de punto flotante para double |
| Error del PID frente a double (20 000 pasos) | float: RMS 4,4·10⁻⁴; Q16.16: RMS 7,5·10⁻³, unas 17 veces más |
| Multiplicación de matrices de 4×4, 8×8 y 16×16 con esp-dsp (`aes3`, las instrucciones SIMD del S3) | 5,2, 6,2 y 6,5 veces más rápida que en C simple |
| Un paso del EKF de 6 estados | 32,9 µs en C simple y 21,8 µs con esp-dsp, rellenando las matrices a 8×8 |

Por eso el firmware calcula en float.

## Diseño de tiempo real

Cada tarea está fijada a un núcleo y tiene prioridad fija. FreeRTOS es expropiativo: en cada núcleo corre siempre la tarea lista de mayor prioridad.

| Núcleo | Tarea | Prioridad | Activación | Qué hace |
|---|---|---|---|---|
| 1 | `T_ctrl` | 22 | cada 1 ms, la despierta la interrupción de un `gptimer` | Lee los encoders, corre el PID de cada rueda y manda los ESC. Plazo: 500 µs |
| 1 | `T_imu` | 21 | cada 10 ms | Lee las muestras de la TM151 e integra el giroscopio |
| 1 | `T_nav` | 20 | cada 10 ms, desfasada 6 ms | Estimador de pose, seguidor de rutas y tramas de telemetría |
| 1 | `T_range` | 18 | cada 50 ms | Sin trabajo en Striker 1, que no tiene sensor de distancia |
| 0 | `T_supervisor` | 19 | cada 20 ms y por eventos | Modos, latido, guardas y fallas |
| 0 | `T_net` | 15 | con cada datagrama | Recibe las órdenes UDP |
| 0 | `T_telemetry` | 12 | con cada trama de `T_nav` (20 ms) | Envía la telemetría |
| 0 | `T_autotune` | 10 | por eventos | Habla con el servidor de autotuning |
| 0 | `T_storage` | 3 | por eventos | Guarda los parámetros en la flash (NVS) |

- **Comunicación entre tareas.** Buzones (colas de un elemento que se sobrescriben) para consignas y estados, colas para órdenes, un *stream buffer* de 16 KB para las muestras del autotuning, un *message buffer* de 4 KB para la telemetría, grupos de eventos para el modo y el arranque, y un mutex con herencia de prioridad para los parámetros. Todo se crea de forma estática al arrancar ([`primitivas.h`](firmware/apps/striker_v3/main/primitivas.h)).
- **Memoria.** Las pilas y las primitivas están en la RAM interna. El lazo rápido (la interrupción, el lazo de `T_ctrl`, el PID, el filtro de velocidad, los ESC y la lectura del ULP) está en IRAM, la RAM interna de instrucciones. Los buffers del WiFi van en la PSRAM, y el código se copia de la flash a la PSRAM al arrancar, así que escribir la NVS no detiene al otro núcleo.
- **Modos.** Boot, Idle, Teleop, Ruta, Autotune, Calibración y Falla. Los motores solo se arman en Teleop, Ruta, Autotune y Calibración, y solo con latido vigente.
- **Protecciones.** Sin latido por 300 ms: Idle. Tres activaciones perdidas seguidas de `T_ctrl` con los motores armados: parada y Falla. IMU sin datos por 500 ms con el robot en movimiento: Falla. Si `T_ctrl` deja de latir con los motores armados, a los 60 ms el ULP avisa al núcleo 0, que pone los ESC en parada; si nadie atiende el aviso, el ULP reinicia el chip a los 160 ms.

[`analisis_tiempo_real.py`](herramientas/analisis_tiempo_real.py) calcula la utilización y el tiempo de respuesta en el peor caso de cada tarea a partir de un conjunto de tareas en JSON; [`tareas_medidas.json`](herramientas/tareas_medidas.json) tiene los tiempos medidos en el robot. [`latido_pc.py`](herramientas/latido_pc.py) envía el latido sin la estación y mide cuánto tarda el robot en detenerse cuando se corta. [`escenarios_red.py`](herramientas/escenarios_red.py) genera cargas de red conocidas (teleoperación, rutas repetidas y datagramas basura) mientras la consola mide.

## Resultados en el robot

Medidos en Striker 1. El *jitter* es la variación del retraso con que arranca `T_ctrl` en cada periodo.

| Medida | Resultado |
|---|---|
| Activaciones de `T_ctrl` perdidas | 0 de 1 071 445 en la sesión de verificación final (reposo, autotuning e IMU muda) y 0 de 4 162 027 en una sesión de 69 minutos con todo el sistema |
| Jitter | Menos de 5,8 µs en el 99,9 % de las activaciones. Peor caso: 13,1 µs en la verificación final y 20,7 µs en la sesión de 69 minutos |
| Duración de `T_ctrl` | 16 a 17 µs en promedio. Máximo en la verificación final: 50,47 µs, durante el autotuning (plazo: 500 µs) |
| Carga de los núcleos | Núcleo 1: 6,25 % como máximo. Núcleo 0: 5,82 % como máximo |
| Análisis de tiempo de respuesta | Con el máximo medido más 20 %, todas las tareas del núcleo 1 cumplen su plazo, y su cómputo podría crecer 6,26 veces antes de que alguna lo incumpla |
| Memoria | Pila libre mínima de 44 % o más en todas las tareas. Memoria interna libre mínima: 103 339 B |
| Pérdida del latido | Idle y motores detenidos a los 300,8 ms, en plena ruta. En 10 cortes en una placa sin robot: de 300,1 a 300,9 ms |
| Otras protecciones | Al encender, ESC en parada. Con `prueba_perdidas 3`, parada y Falla. Con la IMU muda y el robot en movimiento, Falla a los 500 ms sin datos. Con `prueba_vigilancia`, que a propósito no atiende el aviso del ULP: ESC en parada a los 60 ms y reinicio del chip a los 160 ms |
| Encoders | El ULP completó 39 989 rondas en 9,999 s, de 39 997 esperadas: −0,02 % |
| Autotuning | Dos pasadas de 15 713 muestras cada una, sin pérdidas |

Rutas en el piso de la universidad, con la compensación del patinaje de la tabla (0,87·vx + 2,36·vy). Son errores de la pose estimada frente a la referencia:

| Ruta | Corridas completas | RMS de ex y ey | Error máximo de posición | RMS del rumbo |
|---|---|---|---|---|
| Recta de 1,5 m a 0,2 m/s | 4 de 4 | 0,4 cm o menos | 1,8 cm | de 1,3° a 7,4° |
| Círculo de 0,5 m de radio a 0,3 m/s | 3 de 3 | 0,8 cm o menos | 3,0 cm | de 3,7° a 4,5° |
| Ocho de 0,4 m de radio a 0,2 m/s | 2 de 5 | 0,5 cm o menos | 1,3 cm | 2,5° y 2,9° |

En las otras tres corridas del ocho el rumbo se desvió; dos se abortaron por el límite de error.

## Limitaciones conocidas

- `T_supervisor` puede pasarse de su plazo de 20 ms mientras escribe líneas largas en la consola (se midieron 26,9 ms), porque la consola por UART no tiene buffer de salida. Las protecciones usan tiempos absolutos y no se pierden, pero la detección del corte del latido se puede atrasar ese mismo tiempo.
- Con 500 datagramas basura por segundo, el robot siguió las rutas y la telemetría siguió a 50 tramas por segundo, pero faltó el 19 % de las respuestas a las órdenes. La parada no depende de esas respuestas, sino del latido.
- El giro por el patinaje de la rueda trasera cambia con el piso: hay que medir el modelo en cada piso y cargarlo con `nav patinaje`.

## Créditos

- Basado en el repositorio de Howlers FC ([ravelasqvel/howlers-source](https://github.com/ravelasqvel/howlers-source)) y en sus firmwares anteriores de Striker 1, Striker 2 y el banco de autotuning PID.
- `software/servidor_autotuning/` (servidores y modelo LSTM) y el código del banco en `firmware/components/striker_domain/test/referencia/`: Nelson Fernando Parra Guardia, del banco de autotuning PID.
- `firmware/components/tm151/test/easyprofile/`: biblioteca EasyProfile de SYD Dynamics, el fabricante de la TM151. Solo se usa en la prueba en el computador.
