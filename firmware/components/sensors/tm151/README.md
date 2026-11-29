# tm151 — driver canónico de la IMU TM151 (Striker v3)

Componente ESP-IDF de la capa 2 de Striker v3 ([`02_arquitectura_capas.md`](../../../../docs/striker_v3/02_arquitectura_capas.md), sección 2.3). Pide los ángulos a la IMU TM151 de Striker 1 (marca Syd Dynamics) por UART y los entrega como `striker::ImuSample`. Lo usa `firmware/apps/striker_v3` desde el paquete P4c.

| Archivo | Contenido |
|---|---|
| [`include/tm151_protocolo.h`](include/tm151_protocolo.h), [`src/tm151_protocolo.c`](src/tm151_protocolo.c) | Tramas del protocolo EasyProfile en C, sin ESP-IDF: el pedido de ángulos y la búsqueda y revisión de la respuesta. Se prueba en la PC |
| [`include/tm151_imu.hpp`](include/tm151_imu.hpp), [`src/tm151_imu.cpp`](src/tm151_imu.cpp) | `Tm151Imu`: implementa `striker::ISensorIMU` ([`sensors.hpp`](../../striker_core/include/striker/sensors.hpp)) con el puerto UART de `striker_hal` ([`uart_port.hpp`](../../striker_hal/include/striker_hal/uart_port.hpp)) |
| `v1_striker1/` | Biblioteca del fabricante (EasyProfile), la que usan `robot-mov` y `striker_hw_test` con sus propias rutas. Este componente no la compila; la prueba en la PC la usa como referencia |
| `standalone/` | Proyecto viejo de prueba; este componente no lo usa |

## Protocolo

La TM151 responde a solicitudes: no basta con escuchar. Cada trama es `AA 55`, un byte con el largo de la carga, la carga y un CRC-16 Modbus de 2 bytes (el bajo primero), calculado sobre el largo y la carga ([`EasyProtocol.c`](v1_striker1/EasyProtocol.c), `EasyProtocol_CreateOutputPackage`). La carga empieza con un encabezado de 32 bits: comando (7 bits), calidad de servicio (3), identificador de quien envía (11) y de quien recibe (11).

| Trama | Largo | Carga |
|---|---|---|
| Pedido de ángulos (comando 12, pide el 35, del host al broadcast) | 13 B: `AA 55 08 0C 08 00 00 23 00 00 00 EF 21` | Encabezado y el comando pedido ([`EasyProfile.c`](v1_striker1/EasyProfile.c), `EasyProfile_C_Interface_TX_Request`) |
| Respuesta de ángulos (comando 35) | 25 B | Encabezado, marca de tiempo de la IMU (µs) y alabeo, cabeceo y rumbo (`float` de 32 bits, en grados): `Ep_RPY` en [`EasyObjectDictionary.h`](v1_striker1/include/EasyObjectDictionary.h) |

A 115 200 baudios, pedido y respuesta ocupan la línea unos 3,3 ms, más lo que tarde la IMU en contestar. Por eso `T_imu` usa la respuesta de ángulos y no la combinada (`Ep_Combo`, 73 B: más de 6 ms).

## Diferencias con la biblioteca del fabricante

- Sin memoria dinámica: la biblioteca reserva sus buffers con `calloc` en `EasyProfile_C_Interface_Init` y guarda los bytes en una cola interna; aquí todo va en buffers fijos.
- Lee exactamente el largo de la respuesta. `striker_hw_test` pide 128 B con una espera de 100 ms y la lectura termina por la espera; aquí vuelve apenas llega el byte 25 (la UART avisa cuando su FIFO tiene 25 B).
- Mismo resultado: [`test/prueba_protocolo.c`](test/prueba_protocolo.c) compara el pedido byte a byte, decodifica 3000 respuestas armadas por el fabricante con los mismos bits que su lector, y revisa bytes sueltos antes de la trama, tramas cortadas, cada bit cambiado y tramas de otro comando.
- El `BasicTypes.h` del fabricante elige la plataforma `EP_STC32_C251_`, donde `uint32` es `unsigned long`: 32 bits en el ESP32-S3, pero 64 en una PC. La prueba compila la biblioteca con los tipos de `stdint` ([`test/compat/tipos_easyprofile.h`](test/compat/tipos_easyprofile.h)).

## Lo que entrega `Tm151Imu`

- `init()`: abre la UART (8N1, sin control de flujo). Striker v3 lo llama desde `app_main`, así que la interrupción de la UART queda en el Core 0.
- `read()`: una transacción completa. Descarta lo que haya llegado, envía el pedido y lee hasta tener una respuesta de ángulos o hasta `response_timeout_us`. La TM151 de Striker 1 también envía tramas por su cuenta (en el robot, la mitad de lo que llegaba): las que no son de ángulos se descartan y se sigue leyendo. Devuelve `Ok`, `Timeout` (no llegó nada o llegó incompleta) o `BusError` (CRC malo, otra trama, bytes sin cabecera o un ángulo que no es un número).
- La muestra: rumbo en radianes en [−π, π), con el sentido de la TM151; velocidad de giro con dos respuestas seguidas y el reloj de la IMU (si la marca se repite, la IMU todavía no tenía un dato nuevo); aceleraciones en 0, porque la respuesta de ángulos no las trae; `calibration` en 3, porque la TM151 no la informa en esa respuesta.
- `last()`: detalle de la última transacción (instantes del pedido y de la respuesta, ciclos de CPU, bytes, resultado). Con eso `striker_v3` mide el tiempo de respuesta y el de CPU.
- `setMute(true)`: no envía el pedido, para probar qué pasa si la IMU no responde.

## Pruebas

`test/probar_en_pc.sh` compila el protocolo y la biblioteca del fabricante con `gcc` (con AddressSanitizer) y corre `prueba_protocolo.c`.
