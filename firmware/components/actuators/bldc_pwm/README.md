# bldc_pwm — driver canónico de los ESC (Striker v3)

Componente ESP-IDF de la capa 2 de Striker v3 ([`02_arquitectura_capas.md`](../../../../docs/striker_v3/02_arquitectura_capas.md), sección 2.3). Convierte una orden de potencia en los dos pulsos que recibe cada ESC y los escribe con el canal MCPWM de `striker_hal`. Lo usa `firmware/apps/striker_v3` desde el paquete P4a.

| Archivo | Contenido |
|---|---|
| [`include/bldc_pwm.h`](include/bldc_pwm.h) | Modelo de pulsos en C, sin ESP-IDF: ancho del acelerador para un porcentaje y ancho del sentido. Se prueba en la PC |
| [`include/esc_motors.hpp`](include/esc_motors.hpp), [`src/esc_motors.cpp`](src/esc_motors.cpp) | `EscMotors`: implementa `striker::IMotors` ([`actuators.hpp`](../../striker_core/include/striker/actuators.hpp)) para los tres ESC, con los datos de `RobotConfig` |
| `v1_striker1/`, `v2_striker2/`, `autotuning/` | Variantes viejas. Las compilan las apps viejas con sus propias rutas; este componente no las usa |

## Modelo de pulsos

Cada ESC recibe, a 50 Hz, un pulso de acelerador y uno de sentido. Todos los números salen de `RobotConfig::esc_pulse`; el driver no decide nada por su cuenta (sección 2.4.4 del informe):

ancho = parada + paso × ⌊pct × niveles ÷ 100⌋, con niveles = (máximo − parada) ÷ paso.

Con los valores de Striker 1 (parada 700 µs, máximo 2400 µs, paso 20 µs) queda 700 + 20 × ⌊0,85 × pct⌋: el mismo ancho que el driver viejo [`v1_striker1/bldc_pwm.c`](v1_striker1/bldc_pwm.c) (`bldc_set_duty`), el banco de autotuning y `striker_hw_test`. Así valen la curva de los motores medida en el robot y los modelos LSTM del autotuning. Con paso de 1 µs se usaría toda la resolución del MCPWM (1700 niveles en lugar de 85, hallazgo N4 del diagnóstico); ese cambio se evalúa con el PID (P5a).

| Orden | Acelerador (S1) | Sentido (S1) |
|---|---|---|
| Parada | 700 µs | 860 µs |
| 10 % | 860 µs | 860 µs adelante, 2220 µs atrás |
| 20 % | 1040 µs | ídem |
| 30 % | 1200 µs | ídem |

## Seguridad

- `init()` revisa los 6 pines antes de crear nada (ninguno de GPIO 26 a 37, que en la N16R8 son de la flash y la PSRAM, ni de la consola, GPIO 43 y 44, ni repetidos) y arranca los tres canales con pulsos de parada, programados antes de conectar los pines.
- `set()` solo mueve si los motores están armados; satura cada orden a `limits.max_duty_pct` y convierte NaN en parada. Desarmado, escribe la parada.
- `disarm()` escribe la parada desde el núcleo que lo llama, y `set()` vuelve a mirar si sigue armado después de escribir: si coinciden en el tiempo, lo último que queda en los comparadores es la parada.
- Los comparadores se actualizan al empezar cada periodo (evento TEZ): nunca sale un pulso a medio cambiar.
- `set()`, `stopAll()` y lo que llaman quedan en IRAM (con `CONFIG_MCPWM_CTRL_FUNC_IN_IRAM=y`); `T_ctrl` los llama a 1 kHz sin bloquearse.

## Pruebas

`firmware/apps/striker_v3/test/probar_en_pc.sh` compila [`test_bldc.c`](../../../apps/striker_v3/test/test_bldc.c), que compara el modelo con las fórmulas de `striker_hw_test` y del driver viejo de 0 a 100 % y revisa saturación, NaN y modelos inválidos.
