# tm151 — driver canónico de la IMU TM151 (Striker v3)

Componente ESP-IDF de la capa 2 de Striker v3 ([`02_arquitectura_capas.md`](../../../../docs/striker_v3/02_arquitectura_capas.md), sección 2.3). Lee las muestras crudas que envía la IMU TM151 de Striker 1 (marca Syd Dynamics) por UART, calcula el rumbo integrando su giroscopio y lo entrega como `striker::ImuSample`. Lo usa `firmware/apps/striker_v3` desde el paquete P4c.

| Archivo | Contenido |
|---|---|
| [`include/tm151_protocolo.h`](include/tm151_protocolo.h), [`src/tm151_protocolo.c`](src/tm151_protocolo.c) | Tramas del protocolo EasyProfile en C, sin ESP-IDF: pedidos, lector del flujo continuo, decodificación de las tramas crudas, de estado y de ángulos. Se prueba en la PC |
| [`include/tm151_imu.hpp`](include/tm151_imu.hpp), [`src/tm151_imu.cpp`](src/tm151_imu.cpp) | `Tm151Imu`: implementa `striker::ISensorIMU` ([`sensors.hpp`](../../striker_core/include/striker/sensors.hpp)) con el puerto UART de `striker_hal` ([`uart_port.hpp`](../../striker_hal/include/striker_hal/uart_port.hpp)) y el rumbo de [`GyroHeading`](../../striker_domain/include/striker_domain/gyro_heading.hpp) (`striker_domain`) |
| `v1_striker1/` | Biblioteca del fabricante (EasyProfile), la que usan `robot-mov` y `striker_hw_test` con sus propias rutas. Este componente no la compila; la prueba en la PC la usa como referencia |
| `standalone/` | Proyecto viejo de prueba; este componente no lo usa |

## Protocolo

Cada trama es `AA 55`, un byte con el largo de la carga, la carga y un CRC-16 Modbus de 2 bytes (el bajo primero), calculado sobre el largo y la carga ([`EasyProtocol.c`](v1_striker1/EasyProtocol.c), `EasyProtocol_CreateOutputPackage`). La carga empieza con un encabezado de 32 bits: comando (7 bits), calidad de servicio (3), identificador de quien envía (11) y de quien recibe (11). Las estructuras están en [`EasyObjectDictionary.h`](v1_striker1/include/EasyObjectDictionary.h).

| Trama | Largo | Carga |
|---|---|---|
| Pedido (comando 12, del host al broadcast) | 13 B; el de ángulos es `AA 55 08 0C 08 00 00 23 00 00 00 EF 21` | Encabezado y el comando pedido ([`EasyProfile.c`](v1_striker1/EasyProfile.c), `EasyProfile_C_Interface_TX_Request`) |
| Datos crudos (comando 41) | 49 B | Encabezado, marca de tiempo de la IMU (µs) y giroscopio (rad/s), acelerómetro (g) y magnetómetro (1 = campo de la Tierra), tres `float` de cada uno: `Ep_Raw_GyroAccMag` |
| Estado (comando 22) | 21 B | Encabezado, marca de tiempo, temperatura (`float`, °C), frecuencia interna de muestreo (`uint16`, Hz) y estado (`uint16`): `Ep_Status` |
| Ángulos (comando 35) | 25 B | Encabezado, marca de tiempo y alabeo, cabeceo y rumbo (`float`, grados): `Ep_RPY` |

La TM151 de Striker 1 envía por su cuenta unas 90 tramas crudas y 90 de estado por segundo (6,8 kB/s, casi el 60 % de lo que cabe a 115 200 baudios), además de responder a los pedidos. Por eso la primera versión de P4c, que pedía los ángulos y esperaba la respuesta, la recibía tarde (hasta 8 ms): la respuesta llegaba detrás de las tramas que la TM151 ya estaba enviando.

## Por qué el rumbo no sale de la TM151

En el robot, el magnetómetro mide unas 3,5 veces el campo de la Tierra y su dirección casi no cambia cuando el robot gira (6° en una vuelta de unos 100°): domina el campo de los imanes de los motores, que gira con el robot. El filtro de la TM151 usa ese campo para corregir el rumbo, y el rumbo queda fijo. El giroscopio, en cambio, sí ve el giro (pruebas del 2026-11-28 con `imu_crudo` de `striker_hw_test`). `Tm151Imu` integra el giro del eje z con `GyroHeading`: el sesgo se mide con el robot quieto y, mientras está quieto, el rumbo no cambia.

## Diferencias con la biblioteca del fabricante

- Sin memoria dinámica: la biblioteca reserva sus buffers con `calloc` en `EasyProfile_C_Interface_Init` y guarda los bytes en una cola interna; aquí todo va en buffers fijos.
- El lector recibe los bytes uno a uno y entrega cada trama apenas llega su último byte. Ante un CRC malo descarta solo el primer byte y vuelve a buscar en lo que ya tenía, así que una trama buena que empiece dentro de la mala no se pierde (la biblioteca descarta la trama entera).
- Mismo resultado: [`test/prueba_protocolo.c`](test/prueba_protocolo.c) compara los pedidos byte a byte, decodifica 3000 respuestas de ángulos armadas por el fabricante con los mismos bits que su lector, pasa por el lector un flujo de 4000 tramas crudas, de estado y de ángulos (con basura entre ellas y algunas con un bit cambiado) y revisa bytes sueltos, tramas cortadas, cada bit cambiado, largos imposibles y tramas de otro comando.
- El `BasicTypes.h` del fabricante elige la plataforma `EP_STC32_C251_`, donde `uint32` es `unsigned long`: 32 bits en el ESP32-S3, pero 64 en una PC. La prueba compila la biblioteca con los tipos de `stdint` ([`test/compat/tipos_easyprofile.h`](test/compat/tipos_easyprofile.h)).

## Lo que entrega `Tm151Imu`

- `init()`: abre la UART (8N1, sin control de flujo, buffer de 1 KB, interrupción cada 32 B o tras 3 bytes de silencio). Striker v3 lo llama desde `app_main`, así que la interrupción de la UART queda en el Core 0.
- `read()`: lee sin esperar lo que llegó desde la llamada anterior. Con cada muestra cruda nueva integra el giroscopio z y filtra el acelerómetro. Una muestra con la marca de tiempo de la anterior (la respuesta a un pedido repite la última) no se usa; un hueco de más de 250 ms o un reinicio de la TM151 (su reloj vuelve atrás) no se integran. Si no llegan muestras en 50 ms, envía un pedido de datos crudos por llamada. Devuelve `Ok` si hubo al menos una muestra nueva y `Timeout` si no.
- La muestra: rumbo en radianes en [−π, π), con el sentido del eje z de la TM151 (en Striker 1 crece en sentido antihorario visto desde arriba, el sentido de la cinemática); giro z sin el sesgo; aceleraciones en x e y del acelerómetro filtrado (con el robot horizontal, la gravedad queda en z); `calibration` en 3 cuando ya se midió el sesgo y en 0 antes. La TM151 da la aceleración con el signo de la gravedad (quieta marca −1 g en z con su eje z hacia arriba); `Tm151Imu` la invierte para tener la fuerza específica. Falta medir cómo quedan sus ejes x e y frente al frente del robot (P6b).
- `last()`, `counters()`, `heading()`, `raw()`, `statusFrame()`, `rollDeg()` y `pitchDeg()`: detalle de la última llamada (bytes, muestras, tiempo entre muestras, ciclos de CPU), contadores desde el arranque y lo último que llegó. Con eso `striker_v3` mide y muestra el estado en la consola.
- `setMute(true)`: descarta todo lo que llega y no pide nada, para probar qué pasa si la IMU deja de enviar datos.

## Pruebas

`test/probar_en_pc.sh` compila el protocolo y la biblioteca del fabricante con `gcc` (con AddressSanitizer y UBSan) y corre `prueba_protocolo.c`. `GyroHeading` tiene su prueba en [`striker_domain/test`](../../striker_domain/test/prueba_gyro_heading.cpp).
