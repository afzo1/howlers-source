/*
 * Striker v3 - consola de depuracion por UART0 (conector COM).
 *
 * Medicion (P3a): estado, stats, stats reset, hist, pin_medida, carga_ctrl,
 * conteo, perdidas. Modos y red (P3b): modo, rearmar, simular, red, params,
 * colas, prueba_perdidas. Motores (P4a): esc, motor, parar, medir_pulso.
 * Encoders y ULP (P4b): encoders, ulp, prueba_vigilancia. IMU (P4c): imu.
 * PID de rueda (P5a): escalon, pid, volcar. Solo "motor" y "escalon" mueven
 * un motor, y solo en modo calibracion, con el robot elegido en menuconfig y
 * con limite de potencia y de tiempo (lo revisa T_supervisor). La consola
 * corre en el Core 0.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "driver/uart.h"
#include "esp_console.h"
#include "esp_heap_caps.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#include "almacen.h"
#include "autotune.h"
#include "consola.h"
#include "encoders.h"
#include "imu.h"
#include "medicion.h"
#include "mensajes.h"
#include "modos.h"
#include "motores.h"
#include "nav.h"
#include "primitivas.h"
#include "red.h"
#include "supervisor.h"
#include "tareas.h"

#define MAX_CARGA    24 /* tareas que entran en la tabla de carga */
#define REG_COMANDOS 16

/* Los contadores de tiempo de ejecucion de FreeRTOS deben estar en us de
 * esp_timer: la carga se calcula contra esp_timer_get_time(). */
#if !CONFIG_FREERTOS_RUN_TIME_STATS_USING_ESP_TIMER
#error "La tabla de carga supone CONFIG_FREERTOS_RUN_TIME_STATS_USING_ESP_TIMER=y"
#endif

static medidor_t *const MEDIDORES[] = {
    &g_med_lat_isr,    &g_med_activacion, &g_med_periodo,  &g_med_duracion, &g_med_cap_periodo,
    &g_med_cap_ancho,  &g_med_imu_inicio, &g_med_imu_dt, &g_med_imu_cpu,
};
#define NUM_MEDIDORES ((int)(sizeof(MEDIDORES) / sizeof(MEDIDORES[0])))

static medidor_t s_copia; /* grande para la pila: se deja estatica */

/* Muestra de la carga: contador de tiempo de ejecucion de cada tarea en el
 * ultimo "stats reset". Solo la usa la tarea de la consola. */
typedef struct {
    TaskHandle_t h;
    const char *nombre;
    uint64_t cuenta;
} muestra_carga_t;
static muestra_carga_t s_carga[MAX_CARGA];
static int s_carga_n;
static int64_t s_carga_t0;

/* Tareas del sistema que tambien entran en la tabla, por su nombre. */
static const char *const TAREAS_SISTEMA[] = {"wifi", "tcpip", "esp_timer", "sys_evt", "ipc0", "ipc1", "console_repl"};

/* Ultimos comandos escritos, para el comando "perdidas". Solo los usa la
 * tarea de la consola. */
typedef struct {
    uint32_t ms; /* tareas_ms_ctrl() */
    char texto[20];
} reg_comando_t;
static reg_comando_t s_comandos[REG_COMANDOS];
static uint32_t s_comandos_n;

/* ---------------------------------------------------------------------- */

static void anotar_comando(int argc, char **argv)
{
    reg_comando_t *r = &s_comandos[s_comandos_n % REG_COMANDOS];
    r->ms = tareas_ms_ctrl();
    snprintf(r->texto, sizeof(r->texto), "%s%s%s", argv[0], argc > 1 ? " " : "", argc > 1 ? argv[1] : "");
    s_comandos_n++;
}

/* Una tecla en la consola (para terminar antes un comando que dura varios
 * segundos). Igual que striker_hw_test: la UART ya tiene su driver. */
static bool consola_tecla_pulsada(void)
{
    uint8_t c;
    return uart_read_bytes(CONFIG_ESP_CONSOLE_UART_NUM, &c, 1, 0) > 0;
}

static const char *si_no(bool v)
{
    return v ? "si" : "no";
}

/* Entero en base 10, sin nada extra (atoi acepta "10abc"). */
static bool leer_entero(const char *texto, int *valor)
{
    char *fin = NULL;
    long v = strtol(texto, &fin, 10);
    if (fin == texto || *fin != '\0' || v < -100000 || v > 100000) {
        return false;
    }
    *valor = (int)v;
    return true;
}

static bool leer_real(const char *texto, float *valor)
{
    char *fin = NULL;
    float v = strtof(texto, &fin);
    if (fin == texto || *fin != '\0' || !isfinite(v)) {
        return false;
    }
    *valor = v;
    return true;
}

/* Una linea con el robot y el estado de los ESC (para estado y esc). */
static void imprimir_robot_corto(void)
{
    if (!motores_hay_robot()) {
        printf("  robot: ninguno (idf.py menuconfig -> 'Striker v3: robot y motores'); ningun pin de motor configurado\n");
    } else if (!motores_listos()) {
        printf("  robot: %s; los ESC NO se configuraron (%s)\n", motores_robot_nombre(), motores_error());
    } else {
        printf("  robot: %s; ESC %s\n", motores_robot_nombre(),
               motores_armados() ? "ARMADOS (en parada salvo una orden de 'motor')" : "desarmados, en parada");
    }
}

static void imprimir_sin_datos_captura(const medidor_t *m)
{
    uint32_t subidas = g_cap_subidas;
    uint32_t bajadas = g_cap_bajadas;
    uint32_t sin_subida = g_cap_bajadas_sin_subida;
    uint32_t seguidas = g_cap_subidas_seguidas;
    bool corto = (m == &g_med_cap_ancho) ? (sin_subida > 0 || seguidas > 0) : (sin_subida > 0);
    if (med_pin_actual() < 0) {
        printf("%-12s %9s (pin_medida apagado)\n", m->nombre, "sin datos");
    } else if (subidas == 0 && bajadas == 0) {
        printf("%-12s %9s (la captura no vio ningun flanco)\n", m->nombre, "sin datos");
    } else if (corto) {
        printf("%-12s pulso demasiado corto para la captura: %lu subidas y %lu bajadas, %lu sin su pareja.\n"
               "%-12s La interrupcion de la captura tarda mas que el pulso; use una carga de algunos us (carga_ctrl 20).\n",
               m->nombre, (unsigned long)subidas, (unsigned long)bajadas, (unsigned long)(sin_subida + seguidas), "");
    } else {
        printf("%-12s %9s\n", m->nombre, "sin datos");
    }
}

static void imprimir_medidor(const medidor_t *m)
{
    med_copiar(m, &s_copia);
    const medidor_t *c = &s_copia;
    if (c->n == 0) {
        if (m == &g_med_cap_periodo || m == &g_med_cap_ancho) {
            imprimir_sin_datos_captura(m);
        } else {
            printf("%-12s %9s\n", c->nombre, "sin datos");
        }
        return;
    }
    float tpu = (float)c->ticks_por_us;
    float min = (float)c->min / tpu;
    float max = (float)c->max / tpu;
    float prom = (float)((double)c->suma / (double)c->n) / tpu;

    /* Percentil 99,9: borde superior de la casilla donde el acumulado llega al 99,9 %. */
    uint32_t objetivo = c->n - c->n / 1000;
    uint32_t acumulado = c->bajo;
    int casilla = MED_CASILLAS;
    for (int i = 0; i <= MED_CASILLAS; i++) {
        acumulado += c->hist[i];
        if (acumulado >= objetivo) {
            casilla = i;
            break;
        }
    }
    char p999[16];
    const long ancho = (long)med_ancho_us(c);
    if (casilla >= MED_CASILLAS) {
        snprintf(p999, sizeof(p999), ">%ld", (long)c->base_us + MED_CASILLAS * ancho);
    } else {
        snprintf(p999, sizeof(p999), "<=%ld", (long)c->base_us + (casilla + 1) * ancho);
    }
    printf("%-12s %9lu %9.2f %9.2f %9.2f %9s %9.2f\n", c->nombre, (unsigned long)c->n, min, prom, max, p999, max - min);
}

/* Carga de CPU por tarea. No se usa uxTaskGetSystemState: esa funcion recorre
 * la pila de todas las tareas con el candado del kernel tomado (cerca de 1 ms
 * con unas 18 tareas), y mientras tanto la ISR del gptimer, en el Core 1, no
 * puede despertar a T_ctrl: se perdia una activacion (registro de P3b del
 * 2026-11-28). vTaskGetInfo sin medir la pila toma el candado unos pocos us. */
static uint64_t contador_de(TaskHandle_t h)
{
    TaskStatus_t st;
    vTaskGetInfo(h, &st, pdFALSE, eReady); /* pdFALSE: sin recorrer la pila */
    return (uint64_t)st.ulRunTimeCounter;
}

static void carga_marcar(void)
{
    int n = 0;
    for (int i = 0; i < tareas_cantidad() && n < MAX_CARGA; i++) {
        tarea_info_t *t = tareas_info(i);
        s_carga[n++] = (muestra_carga_t){.h = t->handle, .nombre = t->nombre};
    }
    for (BaseType_t nucleo = 0; nucleo < 2 && n < MAX_CARGA; nucleo++) {
        s_carga[n++] = (muestra_carga_t){.h = xTaskGetIdleTaskHandleForCore(nucleo), .nombre = nucleo ? "IDLE1" : "IDLE0"};
    }
    for (size_t i = 0; i < sizeof(TAREAS_SISTEMA) / sizeof(TAREAS_SISTEMA[0]) && n < MAX_CARGA; i++) {
        TaskHandle_t h = xTaskGetHandle(TAREAS_SISTEMA[i]); /* NULL si no existe (por ejemplo, sin WiFi) */
        if (h != NULL) {
            s_carga[n++] = (muestra_carga_t){.h = h, .nombre = TAREAS_SISTEMA[i]};
        }
    }
    for (int i = 0; i < n; i++) {
        s_carga[i].cuenta = contador_de(s_carga[i].h);
    }
    s_carga_t0 = esp_timer_get_time();
    s_carga_n = n;
}

static void carga_imprimir(void)
{
    int64_t dt = esp_timer_get_time() - s_carga_t0;
    if (s_carga_n == 0 || dt <= 0) {
        printf("\nCarga de CPU: sin datos (corra 'stats reset' y espere).\n");
        return;
    }
    double idle0 = 0.0, idle1 = 0.0, suma = 0.0;
    printf("\nCarga de CPU desde el ultimo 'stats reset' (%% del tiempo de un nucleo; se omiten las de 0 %%):\n");
    for (int i = 0; i < s_carga_n; i++) {
        uint64_t ahora = contador_de(s_carga[i].h);
        double pct = 100.0 * (double)(ahora - s_carga[i].cuenta) / (double)dt;
        suma += pct;
        if (s_carga[i].h == xTaskGetIdleTaskHandleForCore(0)) {
            idle0 = pct;
        } else if (s_carga[i].h == xTaskGetIdleTaskHandleForCore(1)) {
            idle1 = pct;
        }
        if (pct >= 0.005) {
            printf("  %-16s %7.2f %%\n", s_carga[i].nombre, pct);
        }
    }
    printf("  Carga del Core 0: %.2f %%   Carga del Core 1: %.2f %%   (suma de las listadas: %.0f %%, debe dar ~200 %%)\n",
           100.0 - idle0, 100.0 - idle1, suma);
}

static void imprimir_wifi_corto(void)
{
    estado_red_t r;
    red_estado(&r);
    if (!r.configurada) {
        printf("  WiFi: sin configurar (idf.py menuconfig -> 'Striker v3: red WiFi')\n");
    } else if (!r.iniciada) {
        printf("  WiFi: no arranco (ver los mensajes del arranque)\n");
    } else if (!r.conectada) {
        printf("  WiFi: buscando la red (desconexiones: %lu)\n", (unsigned long)r.desconexiones);
    } else {
        char ip[16];
        int rssi = 0, canal = 0;
        red_ip_texto(r.ip_placa, ip, sizeof(ip));
        red_rssi(&rssi, &canal);
        printf("  WiFi: conectado, IP de la placa %s, RSSI %d dBm\n", ip, rssi);
    }
}

static void imprimir_imu_corto(void)
{
    imu_estado_t e;
    imu_estado(&e);
    if (!e.hay) {
        printf("  imu: sin robot (no se toca la UART)\n");
    } else if (!e.inicio_ok) {
        printf("  imu: la UART NO abrio (%s)\n", imu_error());
    } else if (!e.hay_muestra) {
        printf("  imu: TM151 SIN DATOS desde el arranque (%lu pedidos)%s\n", (unsigned long)e.pedidos,
               e.muda ? "; simulada muda" : "");
    } else if (imu_al_dia()) {
        printf("  imu: TM151 al dia (muestra de hace %lu ms), rumbo %+.1f grados, sesgo del giroscopio %s%s\n",
               (unsigned long)e.edad_ms, (double)e.rumbo_gr, e.sesgo_ok ? "medido" : "SIN MEDIR",
               e.muda ? "; simulada muda" : "");
    } else {
        printf("  imu: TM151 SIN DATOS hace %lu ms (%s)%s\n", (unsigned long)e.edad_ms,
               e.ultimo_error[0] ? e.ultimo_error : "sin error", e.muda ? "; simulada muda" : "");
    }
}

/* ---------------------------------------------------------------------- */

static int cmd_estado(int argc, char **argv)
{
    anotar_comando(argc, argv);
    sup_estado_t e;
    supervisor_estado(&e);
    int pin = med_pin_actual();
    printf("Striker v3 (P5b: autotuning)\n");
    imprimir_robot_corto();
    if (!encoders_hay()) {
        printf("  encoders: sin robot (el ULP no arranca)\n");
    } else if (!encoders_inicio_ok()) {
        printf("  encoders: el ULP NO arranco (%s)\n", encoders_error());
    } else {
        printf("  encoders: %s; vigilante del ULP %s\n", encoders_ok() ? "al dia" : "SIN RONDAS NUEVAS",
               motores_armados() ? "activo (motores armados)" : "en espera (motores desarmados)");
    }
    imprimir_imu_corto();
    if (e.falla != FALLA_NINGUNA) {
        printf("  modo: %s (causa: %s)\n", modos_nombre(e.modo), supervisor_nombre_falla(e.falla));
    } else {
        printf("  modo: %s\n", modos_nombre(e.modo));
    }
    printf("  guardas: latido %s | sensores %s (%s) | estimador %s (simulado) | bateria si (sin medicion)\n",
           si_no(e.guardas.enlace_ok), si_no(e.guardas.sensores_ok),
           encoders_hay() ? "encoders e IMU reales" : "simulados", si_no(e.guardas.estimador_listo));
    imprimir_wifi_corto();
    printf("  encendido hace: %.1f s\n", (double)esp_timer_get_time() / 1e6);
    printf("  activaciones de T_ctrl: %lu (perdidas: %lu; detalle con 'perdidas')\n", (unsigned long)g_activaciones,
           (unsigned long)g_perdidas);
    if (pin >= 0) {
        printf("  pin de medida: GPIO %d\n", pin);
    } else {
        printf("  pin de medida: apagado\n");
    }
    printf("  carga_ctrl: %lu us\n", (unsigned long)(g_carga_ciclos / esp_rom_get_cpu_ticks_per_us()));
    printf("  conteo: %s\n", g_conteo_activo ? "activo" : "apagado");
    return 0;
}

static int cmd_stats(int argc, char **argv)
{
    anotar_comando(argc, argv);
    if (argc > 1 && strcmp(argv[1], "reset") == 0) {
        carga_marcar();
        vTaskDelay(pdMS_TO_TICKS(5)); /* lo de arriba no debe caer en las medidas nuevas */
        med_reiniciar_todo();
        med_cap_reiniciar_flancos();
        printf("Medidas reiniciadas.\n");
        return 0;
    }

    /* Primero se copian las medidas; despues lo que puede perturbar un poco. */
    printf("\nMedidas en us desde el ultimo 'stats reset' (p99.9: el 99,9 %% de las muestras queda por debajo):\n");
    printf("%-12s %9s %9s %9s %9s %9s %9s\n", "medida", "n", "min", "prom", "max", "p99.9", "max-min");
    for (int i = 0; i < NUM_MEDIDORES; i++) {
        imprimir_medidor(MEDIDORES[i]);
    }
    printf("Activaciones de T_ctrl desde el arranque: %lu, perdidas: %lu\n",
           (unsigned long)g_activaciones, (unsigned long)g_perdidas);

    printf("\nTareas (us; ejec = de que empieza a que termina cada activacion, contando lo que la interrumpe o\n"
           "espera; resp = desde que debia activarse hasta que termina; el tiempo de CPU esta en la tabla de carga):\n");
    printf("%-13s %3s %4s %7s %9s %9s %9s %9s\n", "tarea", "nuc", "prio", "periodo", "n", "ejec_prom", "ejec_max", "resp_max");
    for (int i = 0; i < tareas_cantidad(); i++) {
        tarea_info_t *t = tareas_info(i);
        if (i == 0) {
            printf("%-13s %3ld %4lu %7s %9s\n", t->nombre, (long)t->nucleo, (unsigned long)t->prioridad, "1 ms",
                   "ver 'duracion' y 'activacion'");
            continue;
        }
        med_copiar(&t->ejec, &s_copia);
        uint32_t n = s_copia.n;
        float ejec_prom = n ? (float)((double)s_copia.suma / n) / 240.0f : 0.0f;
        float ejec_max = n ? (float)s_copia.max / 240.0f : 0.0f;
        if (t->periodo_ms == 0) {
            if (n == 0) {
                printf("%-13s %3ld %4lu %7s %9s\n", t->nombre, (long)t->nucleo, (unsigned long)t->prioridad, "eventos",
                       "0");
            } else {
                printf("%-13s %3ld %4lu %7s %9lu %9.2f %9.2f\n", t->nombre, (long)t->nucleo,
                       (unsigned long)t->prioridad, "eventos", (unsigned long)n, ejec_prom, ejec_max);
            }
            continue;
        }
        med_copiar(&t->resp, &s_copia);
        char periodo[12];
        snprintf(periodo, sizeof(periodo), "%lu ms", (unsigned long)t->periodo_ms);
        printf("%-13s %3ld %4lu %7s %9lu %9.2f %9.2f %9lu\n", t->nombre, (long)t->nucleo, (unsigned long)t->prioridad,
               periodo, (unsigned long)n, ejec_prom, ejec_max, (unsigned long)(s_copia.n ? s_copia.max : 0));
    }

    carga_imprimir();

    printf("\nPila libre (minimo desde el arranque):\n");
    for (int i = 0; i < tareas_cantidad(); i++) {
        tarea_info_t *t = tareas_info(i);
        UBaseType_t libre = uxTaskGetStackHighWaterMark(t->handle); /* en bytes en ESP-IDF */
        printf("  %-13s %5lu de %5lu B (%3lu %%)\n", t->nombre, (unsigned long)libre, (unsigned long)t->pila,
               (unsigned long)(100u * libre / t->pila));
    }
    printf("\nMemoria interna libre: %u B (minimo desde el arranque: %u B). PSRAM libre: %u B.\n",
           (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
           (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL),
           (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
    return 0;
}

static int cmd_hist(int argc, char **argv)
{
    anotar_comando(argc, argv);
    const medidor_t *m = NULL;
    if (argc > 1) {
        for (int i = 0; i < NUM_MEDIDORES; i++) {
            if (strcmp(argv[1], MEDIDORES[i]->nombre) == 0) {
                m = MEDIDORES[i];
            }
        }
    }
    if (m == NULL) {
        printf("Uso: hist <medida>. Medidas:");
        for (int i = 0; i < NUM_MEDIDORES; i++) {
            printf(" %s", MEDIDORES[i]->nombre);
        }
        printf("\n");
        return 1;
    }
    med_copiar(m, &s_copia);
    const long ancho = (long)med_ancho_us(&s_copia);
    printf("# %s: %s\n# %lu muestras. Casillas de %ld us (borde inferior). CSV:\nus,muestras\n",
           s_copia.nombre, s_copia.descripcion, (unsigned long)s_copia.n, ancho);
    if (s_copia.bajo) {
        printf("<%ld,%lu\n", (long)s_copia.base_us, (unsigned long)s_copia.bajo);
    }
    for (int i = 0; i < MED_CASILLAS; i++) {
        if (s_copia.hist[i]) {
            printf("%ld,%lu\n", (long)s_copia.base_us + i * ancho, (unsigned long)s_copia.hist[i]);
        }
    }
    if (s_copia.hist[MED_CASILLAS]) {
        printf(">=%ld,%lu\n", (long)s_copia.base_us + MED_CASILLAS * ancho,
               (unsigned long)s_copia.hist[MED_CASILLAS]);
    }
    return 0;
}

static int cmd_pin_medida(int argc, char **argv)
{
    anotar_comando(argc, argv);
    if (argc < 2) {
        printf("Uso: pin_medida <9|10|11|12|13|14|off>. Ahora: %d (-1 = apagado)\n", med_pin_actual());
        return 0;
    }
    if (strcmp(argv[1], "off") == 0) {
        med_pin_configurar(-1);
        printf("Pin de medida apagado.\n");
        return 0;
    }
    int pin = atoi(argv[1]);
    if (!med_pin_configurar(pin)) {
        printf("No se pudo usar GPIO %d. Pines permitidos: 9 a 14 (libres en Striker 1), salvo los que\n", pin);
        printf("ya se usaron con medir_pulso desde el arranque (pueden tener un puente a un pin de motor).\n");
        return 1;
    }
    printf("Pin de medida en GPIO %d: T_ctrl lo sube al empezar y lo baja al terminar.\n", pin);
    printf("La captura MCPWM llena cap_periodo y cap_ancho. En la placa del robot, confirmar antes\n");
    printf("que no haya nada conectado a ese pin.\n");
    return 0;
}

static int cmd_carga(int argc, char **argv)
{
    anotar_comando(argc, argv);
    uint32_t mhz = esp_rom_get_cpu_ticks_per_us();
    if (argc < 2) {
        printf("Uso: carga_ctrl <0..200> (us de trabajo simulado en T_ctrl). Ahora: %lu us\n",
               (unsigned long)(g_carga_ciclos / mhz));
        return 0;
    }
    int us = atoi(argv[1]);
    if (us < 0 || us > 200) {
        printf("Fuera de rango: de 0 a 200 us.\n");
        return 1;
    }
    g_carga_ciclos = (uint32_t)us * mhz;
    printf("T_ctrl simula %d us de trabajo por activacion.\n", us);
    return 0;
}

static int cmd_conteo(int argc, char **argv)
{
    anotar_comando(argc, argv);
    if (argc < 2 || (strcmp(argv[1], "on") != 0 && strcmp(argv[1], "off") != 0)) {
        printf("Uso: conteo <on|off>. Con 'on', cada 10 s imprime: conteo <activaciones> <us desde el arranque>\n");
        return 1;
    }
    g_conteo_activo = (strcmp(argv[1], "on") == 0);
    return 0;
}

static bool enviar_al_supervisor(tipo_cmd_t tipo, uint8_t arg)
{
    comando_t c = {
        .tipo = (uint8_t)tipo,
        .origen = ORIGEN_CONSOLA,
        .arg = arg,
        .t_us = esp_timer_get_time(),
    };
    if (!supervisor_enviar(&c)) {
        printf("La cola de T_supervisor esta llena; intente de nuevo.\n");
        return false;
    }
    return true; /* T_supervisor (mas prioritario) escribe el resultado enseguida */
}

static int cmd_modo(int argc, char **argv)
{
    anotar_comando(argc, argv);
    modo_t pedido;
    if (argc < 2) {
        sup_estado_t e;
        supervisor_estado(&e);
        printf("Modo: %s%s%s%s. Uso: modo <idle|teleop|ruta|autotune|calibracion>\n", modos_nombre(e.modo),
               e.falla ? " (causa: " : "", e.falla ? supervisor_nombre_falla(e.falla) : "", e.falla ? ")" : "");
        printf("Para pasar de idle a otro modo hace falta el latido de la PC y, salvo calibracion, sensores listos\n");
        printf("(con robot, encoders e IMU al dia; sin robot se simulan con 'simular sensores on'). Ruta pide ademas\n");
        printf("el estimador ('simular estimador on').\n");
        printf("Las pruebas de motor ('motor') solo se aceptan en calibracion.\n");
        return 0;
    }
    if (!modos_desde_nombre(argv[1], &pedido)) {
        printf("Modo desconocido: %s. Opciones: idle, teleop, ruta, autotune, calibracion.\n", argv[1]);
        return 1;
    }
    return enviar_al_supervisor(CMD_MODO, (uint8_t)pedido) ? 0 : 1;
}

static int cmd_rearmar(int argc, char **argv)
{
    anotar_comando(argc, argv);
    return enviar_al_supervisor(CMD_REARMAR, 0) ? 0 : 1;
}

static int cmd_simular(int argc, char **argv)
{
    anotar_comando(argc, argv);
    int sim = -1;
    if (argc >= 3 && strcmp(argv[1], "sensores") == 0) {
        if (strcmp(argv[2], "on") == 0) {
            sim = SIM_SENSORES_ON;
        } else if (strcmp(argv[2], "off") == 0) {
            sim = SIM_SENSORES_OFF;
        } else if (strcmp(argv[2], "falla") == 0) {
            sim = SIM_SENSORES_FALLA;
        }
    } else if (argc >= 3 && strcmp(argv[1], "estimador") == 0) {
        if (strcmp(argv[2], "on") == 0) {
            sim = SIM_ESTIMADOR_ON;
        } else if (strcmp(argv[2], "off") == 0) {
            sim = SIM_ESTIMADOR_OFF;
        }
    } else if (argc >= 3 && strcmp(argv[1], "imu") == 0) {
        if (strcmp(argv[2], "muda") == 0) {
            sim = SIM_IMU_MUDA;
        } else if (strcmp(argv[2], "normal") == 0) {
            sim = SIM_IMU_NORMAL;
        }
    }
    if (sim < 0) {
        printf("Uso: simular sensores <on|off|falla> (solo sin robot) | simular imu <muda|normal> (con robot) |\n"
               "     simular estimador <on|off>\n");
        return 1;
    }
    bool sim_sensores = (sim == SIM_SENSORES_ON || sim == SIM_SENSORES_OFF || sim == SIM_SENSORES_FALLA);
    if (sim_sensores && encoders_hay()) {
        printf("Con robot, los encoders y la IMU son reales: 'simular sensores' es solo para la placa sin robot.\n");
        printf("Para probar la falla de la IMU: 'simular imu muda' (y 'simular imu normal' para volver).\n");
        return 1;
    }
    return enviar_al_supervisor(CMD_SIMULAR, (uint8_t)sim) ? 0 : 1;
}

static int cmd_red(int argc, char **argv)
{
    anotar_comando(argc, argv);
    if (argc > 1 && strcmp(argv[1], "reset") == 0) {
        red_reiniciar_contadores();
        enviar_al_supervisor(CMD_REINICIAR_ENLACE, 0);
        printf("Contadores de la red y del enlace reiniciados.\n");
        return 0;
    }
    estado_red_t r;
    sup_estado_t e;
    char ip[16];
    red_estado(&r);
    supervisor_estado(&e);
    int64_t ahora = esp_timer_get_time();

    imprimir_wifi_corto();
    if (r.conectada) {
        int rssi = 0, canal = 0;
        red_rssi(&rssi, &canal);
        printf("  canal %d; conexiones %lu, desconexiones %lu\n", canal, (unsigned long)r.conexiones,
               (unsigned long)r.desconexiones);
    }
    if (r.ip_filtro != 0) {
        red_ip_texto(r.ip_filtro, ip, sizeof(ip));
        printf("  solo acepta datagramas de %s (IP de la PC en menuconfig)\n", ip);
    } else {
        printf("  acepta datagramas de cualquier PC%s\n", r.filtro_invalido ? " (la IP de menuconfig no es valida)" : "");
    }
    if (r.ip_pc != 0) {
        red_ip_texto(r.ip_pc, ip, sizeof(ip));
        printf("  ultima PC: %s, puerto %u; la telemetria va a su puerto %d\n", ip, (unsigned)r.puerto_pc,
               CONFIG_STRIKER_PUERTO_TELEMETRIA);
    } else {
        printf("  todavia no llega ningun datagrama valido (puerto de ordenes de la placa: %d)\n",
               CONFIG_STRIKER_PUERTO_COMANDOS);
    }
    printf("Datagramas: %lu (latidos %lu, invalidos %lu, de otra IP %lu, no disponibles %lu, cola llena %lu); "
           "respuestas %lu\n",
           (unsigned long)r.datagramas, (unsigned long)r.latidos, (unsigned long)r.invalidos,
           (unsigned long)r.rechazados_ip, (unsigned long)r.sin_soporte, (unsigned long)r.cola_llena,
           (unsigned long)r.acks);
    printf("Latidos: ultimo seq %lu; huecos en el seq %lu; seq reiniciado %lu veces\n", (unsigned long)r.ultimo_seq,
           (unsigned long)r.latidos_perdidos, (unsigned long)r.seq_reiniciado);
    if (r.intervalos > 0) {
        printf("Intervalo entre latidos (ms): min %.1f, prom %.1f, max %.1f, en %lu intervalos; pausas de 300 ms o "
               "mas: %lu\n",
               r.intervalo_min_us / 1000.0, (double)r.intervalo_suma_us / r.intervalos / 1000.0,
               r.intervalo_max_us / 1000.0, (unsigned long)r.intervalos, (unsigned long)r.pausas);
    }
    if (e.hay_latido) {
        printf("Enlace: %s; ultimo latido hace %.1f ms\n", e.guardas.enlace_ok ? "vigente" : "perdido",
               (double)(ahora - e.t_latido_us) / 1000.0);
    } else {
        printf("Enlace: sin latidos desde el arranque\n");
    }
    if (e.enlaces_perdidos > 0) {
        printf("Perdidas del enlace: %lu; tiempo desde el ultimo latido hasta detectarla (ms): min %.1f, max %.1f, "
               "ultima %.1f\n",
               (unsigned long)e.enlaces_perdidos, e.retraso_min_us / 1000.0, e.retraso_max_us / 1000.0,
               e.retraso_ultimo_us / 1000.0);
    }
    printf("Telemetria: %lu tramas enviadas, %lu fallidas, %lu sin espacio en el buffer\n",
           (unsigned long)r.tel_enviadas, (unsigned long)r.tel_fallidas, (unsigned long)g_tel_sin_espacio);
    return 0;
}

/* IP con puntos (a.b.c.d) a 32 bits en el orden de la red. */
static bool leer_ip(const char *s, uint32_t *ip)
{
    unsigned a, b, c, d;
    char resto;
    if (sscanf(s, "%u.%u.%u.%u%c", &a, &b, &c, &d, &resto) != 4 || a > 255 || b > 255 || c > 255 || d > 255) {
        return false;
    }
    *ip = (uint32_t)a | ((uint32_t)b << 8) | ((uint32_t)c << 16) | ((uint32_t)d << 24);
    return *ip != 0;
}

static const char *texto_fase(uint8_t f)
{
    static const char *const FASE[] = {"sin sesion", "conectando", "recorriendo la trayectoria",
                                       "esperando al servidor", "pausa entre pasadas"};
    return f < 5 ? FASE[f] : "?";
}

/* autotune (P5b): sesion con el servidor de autotuning, o su estado. */
static int cmd_autotune(int argc, char **argv)
{
    anotar_comando(argc, argv);
    if (argc == 1) {
        supervisor_autotune_t a;
        supervisor_autotune(&a);
        at_estado_t e;
        autotune_estado(&e);
        motores_autotune_t m;
        motores_autotune(&m);
        const int techo = motores_limite_autotune_pct();
        printf("Autotuning (P5b): trayectoria del banco de %.1f s; potencia de -%d a +%d %% por defecto, hasta %d %% "
               "(techo de menuconfig); servidor en el puerto %d.\n",
               (double)motores_duracion_autotune_ms() / 1000.0, techo < 30 ? techo : 30, techo < 30 ? techo : 30,
               techo, CONFIG_STRIKER_AUTOTUNE_PUERTO);
        if (a.activa) {
            printf("Sesion %lu: %s, pasada %u, escala %.2f, potencia hasta %d %%, %s.\n", (unsigned long)a.sesion,
                   texto_fase(a.fase), (unsigned)a.pasada, (double)a.escala, a.limite,
                   a.solo_datos ? "solo datos" : "con inferencia");
        } else {
            printf("Sin sesion en curso (ultima: %lu).\n", (unsigned long)a.sesion);
        }
        printf("Pasada en curso o ultima: %lu ms, tramo %u de 4; %lu muestras puestas, %lu perdidas.\n",
               (unsigned long)m.ms, (unsigned)(m.tramo < 4 ? m.tramo + 1 : 4), (unsigned long)m.muestras,
               (unsigned long)m.perdidas);
        printf("Envio: %s; %lu lotes, %lu muestras, %lu pedidos de inferencia; ultimo error: %s.\n",
               e.conectado ? "conectado" : "sin conexion", (unsigned long)e.lotes, (unsigned long)e.muestras,
               (unsigned long)e.pedidos, autotune_texto_error(e.ultimo_error));
        if (a.hay_resultado) {
            printf("Ultima respuesta %u (convergio %u), %s: Kp %.4f/%.4f/%.4f, Ki %.5f/%.5f/%.5f, Kd %.5f/%.5f/%.5f.\n",
                   (unsigned)a.iteracion, (unsigned)a.convergio, a.aceptadas ? "aplicada" : "rechazada",
                   (double)a.kp[0], (double)a.kp[1], (double)a.kp[2], (double)a.ki[0], (double)a.ki[1],
                   (double)a.ki[2], (double)a.kd[0], (double)a.kd[1], (double)a.kd[2]);
        }
        printf("Uso: autotune [datos] <IP de la PC> [escala] [limite]   (escala de 0.1 a 1, por defecto 1; limite en %%, "
               "de 10 a %d, por defecto 30). 'parar' la corta.\n", techo);
        return 0;
    }
    int k = 1;
    bool datos = false;
    if (strcmp(argv[1], "datos") == 0) {
        datos = true;
        k = 2;
    }
    uint32_t ip = 0;
    float escala = 1.0f;
    int limite = 0; /* 0 = el de siempre (30 %) */
    if (argc < k + 1 || argc > k + 3 || !leer_ip(argv[k], &ip) || (argc >= k + 2 && !leer_real(argv[k + 1], &escala)) ||
        (argc == k + 3 && (!leer_entero(argv[k + 2], &limite) || limite < 10 ||
                           limite > motores_limite_autotune_pct()))) {
        printf("Uso: autotune | autotune [datos] <IP de la PC> [escala] [limite]   (escala de 0.1 a 1, por defecto 1; "
               "limite en %%, entero de 10 a %d (menuconfig), por defecto 30)\n", motores_limite_autotune_pct());
        return 1;
    }
    comando_t c = {
        .tipo = (uint8_t)CMD_AUTOTUNE,
        .origen = ORIGEN_CONSOLA,
        .arg = datos ? 1 : 0,
        .t_us = esp_timer_get_time(),
        .ip_servidor = ip,
    };
    c.f[0] = escala;
    c.f[1] = (float)limite;
    if (!supervisor_enviar(&c)) {
        printf("La cola de T_supervisor esta llena; intente de nuevo.\n");
        return 1;
    }
    return 0;
}

/* De donde salieron las ganancias del PID (fuente_ganancias de ParamStore). */
static const char *fuente_ganancias(uint8_t f)
{
    static const char *const FUENTE[] = {"las iniciales de robot.cpp", "de la consola", "del autotuning",
                                         "las del banco"};
    return f < 4 ? FUENTE[f] : "?";
}

static int cmd_params(int argc, char **argv)
{
    anotar_comando(argc, argv);
    parametros_t p;
    if (!supervisor_params(&p)) {
        printf("No se pudo leer ParamStore (mutex ocupado).\n");
        return 1;
    }
    size_t largo_ssid = strlen(CONFIG_STRIKER_WIFI_SSID);
    printf("Parametros (ParamStore en RAM; las ganancias, tambien en la NVS):\n");
    printf("  latido esperado: cada %u ms; plazo del enlace: %u ms; ciclo de T_supervisor: %u ms\n",
           (unsigned)p.latido_ms, (unsigned)p.plazo_enlace_ms, (unsigned)p.periodo_sup_ms);
    if (largo_ssid > 0) {
        printf("  red WiFi: configurada (nombre de %u caracteres; no se muestra)\n", (unsigned)largo_ssid);
    } else {
        printf("  red WiFi: sin configurar\n");
    }
    printf("  IP de la PC: %s; puerto de ordenes %d (placa), de telemetria %d (PC)\n",
           CONFIG_STRIKER_PC_IP[0] ? CONFIG_STRIKER_PC_IP : "cualquiera", CONFIG_STRIKER_PUERTO_COMANDOS,
           CONFIG_STRIKER_PUERTO_TELEMETRIA);
    printf("  simulacion (solo P3b): sensores %s, estimador %s\n", p.sim_sensores ? "on" : "off",
           p.sim_estimador ? "on" : "off");
    printf("  robot: %s (menuconfig); ordenes de prueba de motor: hasta %d %% y %d ms\n", motores_robot_nombre(),
           motores_limite_pct(), motores_limite_ms());
    printf("  ganancias del PID (version %lu, %s; 'pid' para cambiarlas):\n", (unsigned long)p.version_ganancias,
           fuente_ganancias(p.fuente_ganancias));
    for (int i = 0; i < 3; i++) {
        printf("    rueda %d, %-15s Kp %.4f  Ki %.5f  Kd %.5f\n", i + 1, motores_nombre(i), (double)p.kp[i],
               (double)p.ki[i], (double)p.kd[i]);
    }
    almacen_estado_t a;
    almacen_estado(&a);
    if (!a.lista) {
        printf("  NVS (nvs_striker): no disponible (%s); las ganancias no se guardan\n", a.ultimo_error);
    } else if (a.version_guardada == p.version_ganancias) {
        printf("  NVS (nvs_striker): estas ganancias ya estan guardadas; %lu escrituras desde el arranque%s\n",
               (unsigned long)a.escrituras, a.fallas ? " (hubo fallas)" : "");
    } else {
        printf("  NVS (nvs_striker): se guardan 2 s despues del ultimo cambio, en idle con los motores desarmados\n");
    }
    if (a.escrituras > 0) {
        printf("  ultima escritura: hace %.1f s, en %.1f ms\n",
               (double)(esp_timer_get_time() - a.ultima_us) / 1e6, (double)a.ultima_duracion_us / 1000.0);
    }
    return 0;
}

static int cmd_colas(int argc, char **argv)
{
    anotar_comando(argc, argv);
    primitivas_imprimir();
    return 0;
}

static int cmd_perdidas(int argc, char **argv)
{
    anotar_comando(argc, argv);
    static reg_perdida_t copia[REG_PERDIDAS];
    uint32_t n1, n2;
    do {
        n1 = g_reg_perdidas_n;
        memcpy(copia, g_reg_perdidas, sizeof(copia));
        n2 = g_reg_perdidas_n;
    } while (n1 != n2);

    uint32_t np = (n1 < REG_PERDIDAS) ? n1 : REG_PERDIDAS;
    uint32_t nc = (s_comandos_n < REG_COMANDOS) ? s_comandos_n : REG_COMANDOS;
    printf("Activaciones perdidas desde el arranque: %lu, en %lu evento%s. T_ctrl arranco hace %.3f s.\n",
           (unsigned long)g_perdidas, (unsigned long)n1, n1 == 1 ? "" : "s", tareas_ms_ctrl() / 1000.0);
    printf("Ultimos eventos y comandos, en s desde que arranco T_ctrl:\n");
    uint32_t ip = n1 - np;
    uint32_t ic = s_comandos_n - nc;
    while (ip < n1 || ic < s_comandos_n) {
        bool perdida;
        if (ip >= n1) {
            perdida = false;
        } else if (ic >= s_comandos_n) {
            perdida = true;
        } else {
            perdida = copia[ip % REG_PERDIDAS].ms <= s_comandos[ic % REG_COMANDOS].ms;
        }
        if (perdida) {
            const reg_perdida_t *r = &copia[ip % REG_PERDIDAS];
            if (r->cuantas == 0) {
                printf("  %10.3f  el gptimer no aviso en 2 ms%s\n", r->ms / 1000.0, r->armado ? " (motores armados)" : "");
            } else {
                printf("  %10.3f  %u activacion%s perdida%s%s\n", r->ms / 1000.0, (unsigned)r->cuantas,
                       r->cuantas == 1 ? "" : "es", r->cuantas == 1 ? "" : "s", r->armado ? " (motores armados)" : "");
            }
            ip++;
        } else {
            const reg_comando_t *c = &s_comandos[ic % REG_COMANDOS];
            printf("  %10.3f  comando: %s\n", c->ms / 1000.0, c->texto);
            ic++;
        }
    }
    if (n1 == 0) {
        printf("  (ninguna perdida desde el arranque)\n");
    }
    return 0;
}

static int cmd_prueba_perdidas(int argc, char **argv)
{
    anotar_comando(argc, argv);
    int n = (argc > 1) ? atoi(argv[1]) : 0;
    if (n < 1 || n > 5) {
        printf("Uso: prueba_perdidas <1..5>. T_ctrl se detiene una vez lo justo para perder esa cantidad de\n");
        printf("activaciones. Con 3 o mas y un modo armado (teleop, ruta, autotune o calibracion) debe pasar a falla.\n");
        return 1;
    }
    g_prueba_perdidas = (uint32_t)n;
    vTaskDelay(pdMS_TO_TICKS(20)); /* que T_ctrl lo haga antes de volver al prompt */
    printf("T_ctrl se detuvo %d,5 ms: debio perder %d activacion%s. Vea 'perdidas'.\n", n + 1, n, n == 1 ? "" : "es");
    return 0;
}

/* ---------------------------------------------------------------------- */
/* Motores (P4a)                                                           */
/* ---------------------------------------------------------------------- */

static int cmd_esc(int argc, char **argv)
{
    anotar_comando(argc, argv);
    motores_estado_t e;
    motores_estado(&e);
    if (!e.hay_robot) {
        printf("Robot: ninguno. No se configuro ningun pin de motor y 'motor' no funciona.\n");
        printf("Para usar los ESC: idf.py menuconfig -> 'Striker v3: robot y motores' -> Striker 1; compilar y cargar.\n");
        return 0;
    }
    if (!e.listos) {
        printf("Robot: %s. Los ESC NO se configuraron: %s. Ver los mensajes del arranque.\n", e.robot, motores_error());
        return 0;
    }
    uint16_t a = 0, adelante = 0, atras = 0;
    motores_anchos(0.0f, &a, &adelante);
    motores_anchos(-1.0f, &a, &atras);
    printf("Robot: %s. ESC por MCPWM a %u Hz (periodo de %u us); 1 tick = 1 us; acelerador en pasos de %u us.\n",
           e.robot, e.periodo_us ? (unsigned)(1000000u / e.periodo_us) : 0u, (unsigned)e.periodo_us,
           (unsigned)e.paso_us);
    sup_estado_t sup;
    supervisor_estado(&sup);
    printf("Motores: %s (modo %s). Limites de las pruebas: %d %% y %d ms. Parada: %u us.\n",
           e.armados ? "ARMADOS" : "desarmados", modos_nombre(sup.modo), e.limite_pct, e.limite_ms,
           (unsigned)e.parada_us);
    printf("  motor  nombre          acel/sent  grupo  acelerador   sentido\n");
    for (int i = 0; i < 3; i++) {
        uint16_t s_us = e.motor[i].sentido_us;
        printf("  %d      %-15s %2d / %-2d    %u      %4u us      %4u us (%s)\n", i + 1, e.motor[i].nombre,
               e.motor[i].pin_acelerador, e.motor[i].pin_sentido, (unsigned)e.motor[i].grupo,
               (unsigned)e.motor[i].acelerador_us, (unsigned)s_us,
               s_us == adelante ? "adelante" : (s_us == atras ? "atras" : "?"));
    }
    if (e.seq_activa && e.tipo_activa == ORDEN_VELOCIDAD) {
        printf("Orden de prueba activa: escalon en la rueda %d hacia %+.2f rad/s con su PID; faltan %lu ms.\n",
               e.rueda_activa + 1, (double)e.consigna_activa, (unsigned long)e.restante_ms);
    } else if (e.seq_activa) {
        for (int i = 0; i < 3; i++) {
            if (e.pct_activa[i] != 0.0f) {
                printf("Orden de prueba activa: motor %d al %.0f %% %s; faltan %lu ms.\n", i + 1,
                       (double)(e.pct_activa[i] < 0 ? -e.pct_activa[i] : e.pct_activa[i]),
                       e.pct_activa[i] < 0 ? "atras" : "adelante", (unsigned long)e.restante_ms);
            }
        }
    } else {
        printf("Orden de prueba: ninguna.\n");
    }
    printf("Ordenes aplicadas: %lu. Terminadas: por tiempo %lu, al salir del modo %lu, reemplazadas %lu,\n"
           "descartadas %lu, cortadas por T_ctrl %lu, por rueda que no seguia la consigna %lu.\n",
           (unsigned long)e.aplicadas, (unsigned long)e.terminadas[PM_FIN_TIEMPO],
           (unsigned long)e.terminadas[PM_FIN_DESARMADO], (unsigned long)e.terminadas[PM_FIN_REEMPLAZADA],
           (unsigned long)e.terminadas[PM_FIN_DESCARTADA], (unsigned long)e.terminadas[PM_FIN_CORTADA],
           (unsigned long)e.terminadas[PM_FIN_ATASCO]);
    return 0;
}

static int cmd_motor(int argc, char **argv)
{
    anotar_comando(argc, argv);
    int lim_pct = motores_limite_pct();
    int lim_ms = motores_limite_ms();
    int n = 0, pct = 0, ms = 1500;
    bool rev = false;
    bool ok = argc >= 3 && leer_entero(argv[1], &n) && n >= 1 && n <= 3 && leer_entero(argv[2], &pct) && pct >= 0;
    for (int i = 3; ok && i < argc; i++) {
        if (strcmp(argv[i], "rev") == 0) {
            rev = true;
        } else if (!leer_entero(argv[i], &ms)) {
            ok = false;
        }
    }
    if (!ok) {
        printf("Uso: motor <1|2|3> <porcentaje> [milisegundos] [rev]   (por defecto 1500 ms, adelante)\n");
        printf("Ejemplos: motor 2 10 3000    motor 2 15 2000 rev    motor 2 0 (parada sin salir del modo)\n");
        printf("Solo en modo calibracion. Hasta %d %% y %d ms. Para detener todo: parar\n", lim_pct, lim_ms);
        return 1;
    }
    if (pct > lim_pct) {
        printf("Potencia limitada a %d %%.\n", lim_pct);
        pct = lim_pct;
    }
    if (ms < 100) {
        ms = 100;
    }
    if (ms > lim_ms) {
        printf("Duracion limitada a %d ms.\n", lim_ms);
        ms = lim_ms;
    }
    comando_t c = {
        .tipo = (uint8_t)CMD_MOTOR,
        .origen = ORIGEN_CONSOLA,
        .arg = (uint8_t)n,
        .t_us = esp_timer_get_time(),
        .valor = (int16_t)(rev ? -pct : pct),
        .duracion_ms = (uint32_t)ms,
    };
    if (!supervisor_enviar(&c)) {
        printf("La cola de T_supervisor esta llena; intente de nuevo.\n");
        return 1;
    }
    return 0; /* T_supervisor escribe si la acepto o por que no */
}

static int cmd_escalon(int argc, char **argv)
{
    anotar_comando(argc, argv);
    int lim_ms = motores_limite_ms();
    int n = 0, ms = 3000;
    float r = 0.0f;
    bool ok = (argc == 3 || argc == 4) && leer_entero(argv[1], &n) && n >= 1 && n <= 3 && leer_real(argv[2], &r) &&
              (argc == 3 || leer_entero(argv[3], &ms));
    if (!ok) {
        printf("Uso: escalon <1|2|3> <rad/s> [milisegundos]   (por defecto 3000 ms)\n");
        printf("Ejemplos: escalon 1 5    escalon 3 -8 4000\n");
        printf("La rueda pasa de 0 a la consigna (1 a 20 rad/s, con signo) con su PID; al terminar se escriben\n");
        printf("las metricas y 'volcar' da la respuesta en CSV. Solo en modo calibracion; salida del PID hasta\n");
        printf("%d %% y de %d a %d ms. Para detener todo: parar\n", motores_limite_pct(), 1000, lim_ms);
        return 1;
    }
    if (ms < 1000) {
        printf("Duracion llevada a 1000 ms (las metricas usan el ultimo 20 %%).\n");
        ms = 1000;
    }
    if (ms > lim_ms) {
        printf("Duracion limitada a %d ms.\n", lim_ms);
        ms = lim_ms;
    }
    comando_t c = {
        .tipo = (uint8_t)CMD_ESCALON,
        .origen = ORIGEN_CONSOLA,
        .arg = (uint8_t)n,
        .t_us = esp_timer_get_time(),
        .duracion_ms = (uint32_t)ms,
        .f = {r, 0.0f, 0.0f},
    };
    if (!supervisor_enviar(&c)) {
        printf("La cola de T_supervisor esta llena; intente de nuevo.\n");
        return 1;
    }
    return 0; /* T_supervisor escribe si lo acepto o por que no */
}

/* ---------------------------------------------------------------------- */
/* Navegacion (P6b)                                                        */
/* ---------------------------------------------------------------------- */

static bool enviar_o_avisar(const comando_t *c)
{
    if (!supervisor_enviar(c)) {
        printf("La cola de T_supervisor esta llena; intente de nuevo.\n");
        return false;
    }
    return true; /* T_supervisor escribe si lo acepto o por que no */
}

static int cmd_vel(int argc, char **argv)
{
    anotar_comando(argc, argv);
    float vx = 0.0f, vy = 0.0f, w = 0.0f;
    int ms = 2000, lim = 30;
    bool ok = argc >= 4 && argc <= 6 && leer_real(argv[1], &vx) && leer_real(argv[2], &vy) &&
              leer_real(argv[3], &w) && (argc < 5 || leer_entero(argv[4], &ms)) &&
              (argc < 6 || leer_entero(argv[5], &lim)) && ms > 0;
    if (!ok) {
        printf("Uso: vel <vx m/s> <vy m/s> <w rad/s> [ms] [limite %%]   (por defecto 2000 ms y 30 %%)\n");
        printf("Ejemplos: vel 0.1 0 0      (al frente)      vel 0 0.1 0 1500   (a la izquierda)\n");
        printf("          vel 0 0 0.5 3000 (giro antihorario, 1,5 rad)\n");
        printf("x al frente, y a la izquierda; giro antihorario positivo (como la IMU). Pasa a teleop (pide el\n");
        printf("latido de la PC, los sensores y la geometria), mueve el robot el tiempo pedido (100 a 10000 ms),\n");
        printf("frena 300 ms y vuelve a idle. Para detener todo: parar\n");
        return 1;
    }
    comando_t c = {
        .tipo = (uint8_t)CMD_VEL,
        .origen = ORIGEN_CONSOLA,
        .t_us = esp_timer_get_time(),
        .valor = (int16_t)lim,
        .duracion_ms = (uint32_t)ms,
        .f = {vx, vy, w},
    };
    return enviar_o_avisar(&c) ? 0 : 1;
}

static void uso_ruta(void)
{
    printf("Uso: ruta recta <largo m> <rumbo grados> <v m/s> [limite %%]\n");
    printf("     ruta circulo <radio m> <a|h> <vueltas> <v m/s> [limite %%]   (a = antihorario, h = horario)\n");
    printf("     ruta ocho <radio m> <vueltas> <v m/s> [limite %%]\n");
    printf("     ruta cuadrado <lado m> <v m/s> [limite %%]\n");
    printf("Ejemplos: ruta recta 1.5 0 0.3   ruta circulo 0.5 a 1 0.3   ruta ocho 0.4 1 0.25   ruta cuadrado 1 0.25\n");
    printf("Desde idle. La pose empieza en (0, 0, 0): el robot donde esta, x hacia su frente. Mantiene el rumbo,\n");
    printf("acelera con 0,5 m/s2 y se detiene al final; se aborta si se aleja mas de 30 cm o 30 grados por 0,5 s.\n");
    printf("Limite por defecto: 30 %%. Al terminar: el error y 'volcar_ruta'. Para detener todo: parar\n");
}

static int cmd_ruta(int argc, char **argv)
{
    anotar_comando(argc, argv);
    float a = 0.0f, b = 0.0f, v = 0.0f;
    int lim = 30, vueltas = 1;
    int tipo = 0;
    int resto = 0; /* indice del limite opcional */
    bool ok = false;
    if (argc >= 2 && strcmp(argv[1], "recta") == 0) {
        tipo = RUTA_RECTA;
        ok = argc >= 5 && leer_real(argv[2], &a) && leer_real(argv[3], &b) && leer_real(argv[4], &v);
        b *= 0.01745329f; /* grados a rad */
        resto = 5;
    } else if (argc >= 2 && strcmp(argv[1], "circulo") == 0) {
        ok = argc >= 6 && leer_real(argv[2], &a) && (strcmp(argv[3], "a") == 0 || strcmp(argv[3], "h") == 0) &&
             leer_entero(argv[4], &vueltas) && leer_real(argv[5], &v);
        tipo = (ok && strcmp(argv[3], "h") == 0) ? RUTA_CIRCULO_HORARIO : RUTA_CIRCULO_ANTIHORARIO;
        b = (float)vueltas;
        resto = 6;
    } else if (argc >= 2 && strcmp(argv[1], "ocho") == 0) {
        tipo = RUTA_OCHO;
        ok = argc >= 5 && leer_real(argv[2], &a) && leer_entero(argv[3], &vueltas) && leer_real(argv[4], &v);
        b = (float)vueltas;
        resto = 5;
    } else if (argc >= 2 && strcmp(argv[1], "cuadrado") == 0) {
        tipo = RUTA_CUADRADO;
        ok = argc >= 4 && leer_real(argv[2], &a) && leer_real(argv[3], &v);
        resto = 4;
    }
    ok = ok && (argc == resto || (argc == resto + 1 && leer_entero(argv[resto], &lim)));
    if (!ok) {
        uso_ruta();
        return 1;
    }
    comando_t c = {
        .tipo = (uint8_t)CMD_RUTA,
        .origen = ORIGEN_CONSOLA,
        .arg = (uint8_t)tipo,
        .t_us = esp_timer_get_time(),
        .valor = (int16_t)lim,
        .f = {a, b, v},
    };
    return enviar_o_avisar(&c) ? 0 : 1;
}

static const char *texto_fin_nav(uint8_t f)
{
    switch (f) {
    case NAV_FIN_TERMINADA:
        return "terminada";
    case NAV_FIN_ERROR:
        return "abortada por el error";
    case NAV_FIN_ESTIMADOR:
        return "abortada: estimador";
    case NAV_FIN_SIN_RUTA:
        return "sin ruta preparada";
    case NAV_FIN_GIRO:
        return "abortada: giro al reves";
    default:
        return "ninguna o cortada";
    }
}

static int cmd_nav(int argc, char **argv)
{
    anotar_comando(argc, argv);
    if (argc == 2 && strcmp(argv[1], "cero") == 0) {
        nav_reiniciar_pose();
        printf("Pose, odometria y rumbo de la IMU en cero desde el siguiente ciclo de T_nav.\n");
        return 0;
    }
    if ((argc == 2 || argc == 4) && strcmp(argv[1], "patinaje") == 0) {
        float kx = 0.0f, ky = 0.0f;
        if (argc == 4) {
            char err[64];
            if (!leer_real(argv[2], &kx) || !leer_real(argv[3], &ky)) {
                printf("Uso: nav patinaje [<rad/m al avanzar> <rad/m hacia la izquierda>]   (0 0 la apaga)\n");
                return 1;
            }
            if (!nav_fijar_patinaje(kx, ky, err, sizeof(err))) {
                printf("No: %s\n", err);
                return 1;
            }
        }
        nav_patinaje(&kx, &ky);
        printf("Compensacion del giro por patinaje: %+.2f*vx %+.2f*vy rad/s restado de la orden (%s)\n", (double)kx,
               (double)ky, (kx == 0.0f && ky == 0.0f) ? "apagada" : "encendida");
        if (argc == 4) {
            printf("Vale desde el siguiente ciclo de T_nav y queda en RAM: al reiniciar vuelve la de robot.cpp.\n");
        }
        return 0;
    }
    if (argc != 1) {
        printf("Uso: nav [cero | patinaje [<kx> <ky>]]   (estado del estimador y de la ultima ruta; 'cero' pone la "
               "pose en (0, 0, 0); 'patinaje', la compensacion del giro al trasladarse)\n");
        return 1;
    }
    float r, l;
    bool geo_ok;
    nav_geometria(&r, &l, &geo_ok);
    nav_info_t i;
    nav_info(&i);
    const float g = 57.29578f;
    printf("Geometria: r = %.2f cm, L = %.2f cm (%s)\n", (double)(100.0f * r), (double)(100.0f * l),
           geo_ok ? "valida" : "SIN MEDIR: geometria <r_cm> <L_cm>");
    float kx, ky;
    nav_patinaje(&kx, &ky);
    printf("Compensacion del giro por patinaje: %+.2f*vx %+.2f*vy rad/s (%s; 'nav patinaje <kx> <ky>' la cambia)\n",
           (double)kx, (double)ky, (kx == 0.0f && ky == 0.0f) ? "apagada" : "encendida");
    if (!i.hay) {
        printf("T_nav todavia no corrio.\n");
        return 0;
    }
    printf("Sensores: encoders %s, IMU %s; estimador %s (%lu rechazos del rumbo, %lu nuevas referencias)\n",
           i.odo_ok ? "bien" : "NO", i.imu_ok ? "bien" : "NO", i.sano ? "sano" : "NO listo",
           (unsigned long)i.rechazos_imu, (unsigned long)i.reanclajes);
    printf("Pose (EKF): x %+.3f m, y %+.3f m, th %+.1f grados (desv. %.3f m, %.2f grados)\n", (double)i.x,
           (double)i.y, (double)(g * i.th), (double)i.std_pos, (double)(g * i.std_th));
    printf("Velocidad: vx %+.3f m/s, vy %+.3f m/s, w %+.3f rad/s\n", (double)i.vx, (double)i.vy, (double)i.w);
    printf("Desde 'nav cero' o la ultima ruta: solo ruedas x %+.3f m, y %+.3f m, th %+.1f grados; IMU %+.1f grados\n",
           (double)i.x_odo, (double)i.y_odo, (double)(g * i.th_odo), (double)(g * i.th_imu));
    printf("  giro de las ruedas R %+.2f, L %+.2f, B %+.2f rad (%+.1f, %+.1f, %+.1f cm de recorrido)\n",
           (double)i.giro_rad[0], (double)i.giro_rad[1], (double)i.giro_rad[2], (double)(100.0f * r * i.giro_rad[0]),
           (double)(100.0f * r * i.giro_rad[1]), (double)(100.0f * r * i.giro_rad[2]));
    if (i.en_ruta) {
        printf("Ruta en curso: %.1f de %.1f s; referencia x %+.3f y %+.3f th %+.1f; error ex %+.1f cm, ey %+.1f cm, "
               "eth %+.1f grados\n",
               (double)i.t_s, (double)i.dur_s, (double)i.xr, (double)i.yr, (double)(g * i.thr),
               (double)(100.0f * i.ex), (double)(100.0f * i.ey), (double)(g * i.eth));
    } else {
        printf("Ultima ruta: %s; RMS ex %.1f cm, ey %.1f cm, eth %.1f grados; max %.1f cm y %.1f grados; %lu muestras\n",
               texto_fin_nav(i.fin), (double)(100.0f * i.rms_ex), (double)(100.0f * i.rms_ey),
               (double)(g * i.rms_eth), (double)(100.0f * i.max_pos), (double)(g * i.max_th),
               (unsigned long)i.muestras);
    }
    printf("Ciclos de T_nav: %lu; con una rueda en su maximo (ultima ruta o teleop): %lu\n", (unsigned long)i.ciclos,
           (unsigned long)i.limitadas);
    printf("Ciclos con el giro de las ruedas al reves del de la IMU (desde 'nav cero' o la ruta): %lu (debe ser 0)\n",
           (unsigned long)i.giro_al_reves);
    return 0;
}

/* P7 (7.5, consigna vencida): T_nav deja de mandar consignas de rueda; T_ctrl
 * debe ponerlas en cero a los 30 ms de la ultima y, tras 200 ms sin ninguna,
 * terminar la orden. Solo en Teleop o Ruta, con el robot en el soporte. */
static int cmd_prueba_consigna(int argc, char **argv)
{
    anotar_comando(argc, argv);
    int ms = (argc > 1) ? atoi(argv[1]) : 300;
    if (argc > 2 || ms < 50 || ms > 1000) {
        printf("Uso: prueba_consigna [ms]   (de 50 a 1000; 300 si no se da). Solo en teleop o ruta, en el soporte.\n");
        return 1;
    }
    sup_estado_t e;
    supervisor_estado(&e);
    if (e.modo != MODO_TELEOP && e.modo != MODO_RUTA) {
        printf("Solo en teleop o ruta (ahora: %s). Por ejemplo, 'vel 0.1 0 0 5000 30' y enseguida esta prueba.\n",
               modos_nombre(e.modo));
        return 1;
    }
    motores_vencida_t a, b;
    motores_consigna_vencida(&a);
    nav_congelar_consignas((uint32_t)ms);
    vTaskDelay(pdMS_TO_TICKS(ms + 300));
    motores_consigna_vencida(&b);
    if (b.seq == a.seq) {
        printf("T_ctrl no vio ninguna consigna vencida: la orden termino antes o T_nav no mandaba consignas.\n");
        return 1;
    }
    printf("T_nav dejo de mandar consignas durante %d ms.\n", ms);
    printf("T_ctrl dio la ultima por vencida a los %.1f ms (esperado: de 30 a 31) y desde ahi pidio cero a las ruedas.\n",
           (double)(b.vencida_us - b.ultima_us) / 1000.0);
    if (b.fin_us != 0) {
        printf("Y termino la orden a los %.1f ms de la ultima consigna (esperado: 30 + 200 = ~230 ms).\n",
               (double)(b.fin_us - b.ultima_us) / 1000.0);
    } else {
        printf("La orden siguio: T_nav volvio a mandar consignas antes de 200 ms sin ninguna.\n");
    }
    return 0;
}

static int cmd_volcar_ruta(int argc, char **argv)
{
    anotar_comando(argc, argv);
    nav_volcar();
    return 0;
}

static int cmd_geometria(int argc, char **argv)
{
    anotar_comando(argc, argv);
    float r_cm = 0.0f, l_cm = 0.0f;
    if (argc == 3 && leer_real(argv[1], &r_cm) && leer_real(argv[2], &l_cm)) {
        char err[96];
        if (!nav_fijar_geometria(r_cm / 100.0f, l_cm / 100.0f, err, sizeof(err))) {
            printf("No: %s\n", err);
            return 1;
        }
        printf("Geometria: r = %.2f cm y L = %.2f cm; T_nav la usa desde el siguiente ciclo fuera de teleop y ruta.\n",
               (double)r_cm, (double)l_cm);
        printf("Queda en RAM: al reiniciar vuelve la de robot.cpp.\n");
        return 0;
    }
    if (argc != 1) {
        printf("Uso: geometria [<r_cm> <L_cm>]   (radio de rueda y distancia del centro al apoyo de cada rueda)\n");
        return 1;
    }
    float r, l;
    bool ok;
    nav_geometria(&r, &l, &ok);
    printf("Geometria: r = %.2f cm, L = %.2f cm (%s); ruedas R en -60, L en +60 y B en 180 grados\n",
           (double)(100.0f * r), (double)(100.0f * l), ok ? "valida" : "SIN MEDIR");
    return 0;
}

static int cmd_pid(int argc, char **argv)
{
    anotar_comando(argc, argv);
    if (argc == 1) {
        parametros_t p;
        if (!supervisor_params(&p)) {
            printf("No se pudo leer ParamStore (mutex ocupado).\n");
            return 1;
        }
        printf("PID de rueda: forma discreta de pid_ext del banco (beta 0.4, Ts 1 ms), a 1 kHz en T_ctrl.\n");
        printf("Medida: velocidad del encoder con el filtro de 0.99 y otro de 10 Hz, como en el banco.\n");
        printf("Ganancias (version %lu, %s; se aplican al empezar cada escalon):\n",
               (unsigned long)p.version_ganancias, fuente_ganancias(p.fuente_ganancias));
        for (int i = 0; i < 3; i++) {
            printf("  rueda %d, %-15s Kp %.4f  Ki %.5f  Kd %.5f\n", i + 1, motores_nombre(i), (double)p.kp[i],
                   (double)p.ki[i], (double)p.kd[i]);
        }
        printf("Cambiar: pid <1|2|3> <Kp> <Ki> <Kd>   Volver: pid inicial (las de robot.cpp) | pid banco\n");
        return 0;
    }
    comando_t c = {
        .tipo = (uint8_t)CMD_GANANCIAS,
        .origen = ORIGEN_CONSOLA,
        .t_us = esp_timer_get_time(),
    };
    int n = 0;
    if (argc == 2 && strcmp(argv[1], "banco") == 0) {
        c.arg = 0;
    } else if (argc == 2 && strcmp(argv[1], "inicial") == 0) {
        c.arg = 4;
    } else if (argc == 5 && leer_entero(argv[1], &n) && n >= 1 && n <= 3 && leer_real(argv[2], &c.f[0]) &&
               leer_real(argv[3], &c.f[1]) && leer_real(argv[4], &c.f[2])) {
        c.arg = (uint8_t)n;
    } else {
        printf("Uso: pid | pid <1|2|3> <Kp> <Ki> <Kd> | pid inicial | pid banco   (Kp de 0 a 20; Ki y Kd de 0 a "
               "0.5)\n");
        return 1;
    }
    if (!supervisor_enviar(&c)) {
        printf("La cola de T_supervisor esta llena; intente de nuevo.\n");
        return 1;
    }
    return 0;
}

static int cmd_volcar(int argc, char **argv)
{
    anotar_comando(argc, argv);
    int paso = 5;
    if (argc > 2 || (argc == 2 && (!leer_entero(argv[1], &paso) || paso < 1 || paso > 100))) {
        printf("Uso: volcar [paso_ms]   (1 a 100; por defecto 5: una fila cada 5 ms)\n");
        return 1;
    }
    motores_registro_t r;
    if (!motores_registro(&r)) {
        printf("Todavia no hay ningun escalon registrado.\n");
        return 1;
    }
    if (!r.completo) {
        printf("El escalon sigue en curso; espere a que termine.\n");
        return 1;
    }
    printf("# escalon rueda %d (%s): consigna %+.2f rad/s; Kp %.4f Ki %.5f Kd %.5f; salida hasta %.0f %%; "
           "%lu muestras; %s\n",
           r.rueda + 1, motores_nombre(r.rueda), (double)r.consigna_rad_s, (double)r.kp, (double)r.ki, (double)r.kd,
           (double)r.limite_pct, (unsigned long)r.n, motores_texto_fin(r.motivo));
    printf("t_ms,consigna_rad_s,medida_rad_s,salida_pct,giro_rad\n");
    uint32_t filas = 0;
    for (uint32_t i = 0; i < r.n; i += (uint32_t)paso) {
        float y = 0.0f, u = 0.0f, g = 0.0f;
        if (!motores_muestra(r.version, i, &y, &u, &g)) {
            printf("# el registro cambio durante el volcado (otro escalon): repetir\n");
            return 1;
        }
        printf("%lu,%.2f,%.2f,%.2f,%.2f\n", (unsigned long)i, (double)r.consigna_rad_s, (double)y, (double)u,
               (double)g);
        filas++;
    }
    printf("# fin del volcado: %lu filas\n", (unsigned long)filas);
    return 0;
}

static int cmd_parar(int argc, char **argv)
{
    anotar_comando(argc, argv);
    return enviar_al_supervisor(CMD_PARAR, 0) ? 0 : 1;
}

static int cmd_medir_pulso(int argc, char **argv)
{
    anotar_comando(argc, argv);
    int pin = -1, ms = 1000;
    if (argc < 2 || !leer_entero(argv[1], &pin) || (argc >= 3 && !leer_entero(argv[2], &ms))) {
        printf("Uso: medir_pulso <9..14> [ms]   (por defecto 1000 ms; de 100 a 5000)\n");
        printf("Mide con la captura MCPWM la senal que llega por un cable puente a ese pin, que solo es entrada.\n");
        printf("Conecte el puente con la placa apagada. Con el puente puesto, no use pin_medida en ese pin.\n");
        return 1;
    }
    if (ms < 100) {
        ms = 100;
    }
    if (ms > 5000) {
        ms = 5000;
    }
    printf("Midiendo GPIO %d durante %d ms...\n", pin, ms);
    med_pulso_t r;
    if (!med_pulso_medir(pin, (uint32_t)ms, &r)) {
        printf("No se pudo medir en GPIO %d: use un pin de 9 a 14 que no sea el pin de medida activo.\n", pin);
        return 1;
    }
    if (r.subidas == 0 && r.bajadas == 0) {
        printf("No se vio ningun pulso en GPIO %d. Revise el puente y que haya un robot elegido en menuconfig.\n", pin);
        return 0;
    }
    printf("GPIO %d durante %d ms: %lu pulsos completos (%lu subidas, %lu bajadas).\n", pin, ms,
           (unsigned long)r.anchos, (unsigned long)r.subidas, (unsigned long)r.bajadas);
    const double tpu = MED_TICKS_POR_US;
    if (r.anchos) {
        printf("  ancho:   min %.2f us, prom %.2f us, max %.2f us\n", r.ancho_min / tpu,
               (double)r.ancho_suma / r.anchos / tpu, r.ancho_max / tpu);
    }
    if (r.periodos) {
        double prom = (double)r.periodo_suma / r.periodos / tpu;
        printf("  periodo: min %.2f us, prom %.2f us, max %.2f us (%.3f Hz)\n", r.periodo_min / tpu, prom,
               r.periodo_max / tpu, 1e6 / prom);
    }
    if (r.anchos && (r.ancho_max - r.ancho_min) > 2 * MED_TICKS_POR_US) {
        printf("  El ancho cambio durante la medida: empezo o termino una orden de motor.\n");
    }
    return 0;
}

/* ---------------------------------------------------------------------- */
/* Encoders y ULP (P4b)                                                    */
/* ---------------------------------------------------------------------- */

static bool encoders_disponibles(void)
{
    if (!encoders_hay()) {
        printf("Sin robot: el ULP no arranca. Elija Striker 1 en idf.py menuconfig -> 'Striker v3: robot y motores'.\n");
        return false;
    }
    if (!encoders_inicio_ok()) {
        printf("El ULP no arranco: %s. Ver los mensajes del arranque.\n", encoders_error());
        return false;
    }
    return true;
}

static int cmd_encoders(int argc, char **argv)
{
    anotar_comando(argc, argv);
    int s = 10;
    if (argc >= 2 && (!leer_entero(argv[1], &s) || s < 1 || s > 120)) {
        printf("Uso: encoders [segundos 1..120]   (por defecto 10)\n");
        return 1;
    }
    if (!encoders_disponibles()) {
        return 1;
    }
    const double rpm = 60.0 / 6.283185307;
    printf("Encoders leidos por el ULP, 5 veces por segundo durante %d s. Enter para terminar antes.\n", s);
    uart_flush_input(CONFIG_ESP_CONSOLE_UART_NUM);
    printf("Cada uno: mV, angulo y velocidad filtrada del eje del encoder (rad/s y rpm).\n");
    uint16_t mn[ENC_N] = {0xFFFF, 0xFFFF, 0xFFFF}, mx[ENC_N] = {0, 0, 0};
    float vmin[ENC_N] = {1e9f, 1e9f, 1e9f}, vmax[ENC_N] = {-1e9f, -1e9f, -1e9f};
    double suma2[ENC_N] = {0.0, 0.0, 0.0};
    int n = 0;
    enc_estado_t e;
    for (int k = 0; k < s * 5; k++) {
        encoders_estado(&e);
        for (int i = 0; i < ENC_N; i++) {
            printf("E%d %4u mV %5.1f gr %+6.2f rad/s %+6.1f rpm   ", i + 1, (unsigned)e.mv[i],
                   (double)e.angulo_gr[i], (double)e.rad_s[i], (double)e.rad_s[i] * rpm);
            if (e.mv[i] < mn[i]) {
                mn[i] = e.mv[i];
            }
            if (e.mv[i] > mx[i]) {
                mx[i] = e.mv[i];
            }
            if (e.rad_s[i] < vmin[i]) {
                vmin[i] = e.rad_s[i];
            }
            if (e.rad_s[i] > vmax[i]) {
                vmax[i] = e.rad_s[i];
            }
            suma2[i] += (double)e.rad_s[i] * (double)e.rad_s[i];
        }
        n++;
        printf("%s\n", e.ok ? "" : "  (SIN RONDAS NUEVAS)");
        if (consola_tecla_pulsada()) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(200));
    }
    printf("Resumen de %d lecturas:\n", n);
    for (int i = 0; i < ENC_N; i++) {
        double rms = sqrt(suma2[i] / (double)(n > 0 ? n : 1));
        double pico = fmax(fabs((double)vmin[i]), fabs((double)vmax[i]));
        printf("  E%d: %4u..%4u mV (variacion %u mV); velocidad %+.2f..%+.2f rad/s, RMS %.2f, pico %.2f; "
               "rechazadas %lu\n",
               i + 1, (unsigned)mn[i], (unsigned)mx[i], (unsigned)(mx[i] - mn[i]), (double)vmin[i], (double)vmax[i],
               rms, pico, (unsigned long)e.rechazadas[i]);
    }
    printf("Con las ruedas quietas, el plan pide velocidad < 0,4 rad/s (2 %% de la maxima).\n");
    return 0;
}

static const char *nombre_vig(uint32_t estado)
{
    switch (estado) {
    case 0:
        return "normal";
    case 1:
        return "AVISO sin confirmar";
    case 2:
        return "aviso confirmado";
    case 3:
        return "REINICIANDO";
    default:
        return "?";
    }
}

static int cmd_ulp(int argc, char **argv)
{
    anotar_comando(argc, argv);
    int s = 1;
    if (argc >= 2 && (!leer_entero(argv[1], &s) || s < 1 || s > 60)) {
        printf("Uso: ulp [segundos 1..60]   (por defecto 1; el plan cuenta 10)\n");
        return 1;
    }
    if (!encoders_disponibles()) {
        return 1;
    }
    if (s > 1) {
        printf("Contando las rondas del ULP durante %d s...\n", s);
    }
    ulp_enc_diag_t d0, d;
    ulp_enc_diag(&d0);
    int64_t t0 = esp_timer_get_time();
    vTaskDelay(pdMS_TO_TICKS(1000 * s));
    ulp_enc_diag(&d);
    int64_t t1 = esp_timer_get_time();
    uint32_t rondas = (uint32_t)(d.ronda - d0.ronda);
    double seg = (double)(t1 - t0) / 1e6;
    double esperado = seg * 1e6 / (double)d.ronda_us;
    double mhz = (double)d.mhz;
    printf("ULP-RISC-V: programa de %lu B (reservados 4096). Reloj %.3f MHz %s.\n",
           (unsigned long)encoders_tam_programa(), mhz, d.calibrado ? "(calibrado con el de la CPU)" : "(nominal)");
    printf("Rondas en %.3f s (esp_timer): %lu; esperado %.0f; diferencia %+.2f %%. Ronda de %lu us = %lu ciclos.\n",
           seg, (unsigned long)rondas, esperado, ((double)rondas - esperado) * 100.0 / esperado,
           (unsigned long)d.ronda_us, (unsigned long)d.ciclos_ronda);
    printf("3 conversiones del ADC: ultima %.1f us, maxima %.1f us. Ronda sin la espera: maxima %.1f us.\n",
           (double)d.conv_ultimo / mhz, (double)d.conv_max / mhz, (double)d.trabajo_max / mhz);
    printf("Rondas que no cupieron en su periodo: %lu.\n", (unsigned long)d.rondas_largas);
    printf("Lecturas de T_ctrl (seqlock): repetidas %lu, sin copia coherente %lu.\n", (unsigned long)d.reintentos,
           (unsigned long)d.fallidas);
    enc_estado_t e;
    encoders_estado(&e);
    printf("Activaciones de T_ctrl sin ronda nueva: %lu; perdidas del ULP (2 ms sin rondas): %lu.\n",
           (unsigned long)e.sin_ronda, (unsigned long)e.perdidas_ulp);
    printf("Vigilante: %s; estado %s; sin latido ahora %lu rondas; avisos %lu, confirmados %lu.\n",
           d.armado ? "activo (motores armados)" : "en espera", nombre_vig(d.vig_estado),
           (unsigned long)d.vig_sin_latido, (unsigned long)d.alarmas, (unsigned long)d.confirmacion);
    printf("Limites: aviso a las %lu rondas (%.0f ms); reinicio %lu rondas despues (%.0f ms).\n",
           (unsigned long)d.limite_aviso, (double)d.limite_aviso * d.ronda_us / 1000.0,
           (unsigned long)d.limite_reinicio, (double)d.limite_reinicio * d.ronda_us / 1000.0);
    const ulp_enc_previo_t *pv = encoders_previo();
    if (pv->reinicio_por_vigilante) {
        printf("Arranque anterior: lo termino el vigilante (aviso a las %lu rondas, %.1f ms; reinicio a las %lu, %.1f ms).\n",
               (unsigned long)pv->rondas_aviso, (double)pv->rondas_aviso * pv->ronda_us / 1000.0,
               (unsigned long)pv->rondas_reinicio, (double)pv->rondas_reinicio * pv->ronda_us / 1000.0);
    }
    for (int i = 0; i < ENC_N; i++) {
        uint16_t a = 0, b = 0;
        encoders_rango(i, &a, &b);
        printf("E%d: ADC1 canal %d; 0 grados = %u mV, 360 grados = %u mV.\n", i + 1, encoders_canal(i), (unsigned)a,
               (unsigned)b);
    }
    return 0;
}

static int cmd_prueba_vigilancia(int argc, char **argv)
{
    anotar_comando(argc, argv);
    if (!encoders_disponibles()) {
        return 1;
    }
    printf("T_ctrl dejara de latir. El ULP debe avisar a los ~60 ms (ESC en parada y falla) y reiniciar el chip\n");
    printf("~100 ms despues. Al arrancar de nuevo, la placa escribe cuantas rondas pasaron.\n");
    return enviar_al_supervisor(CMD_PRUEBA_VIGILANCIA, 0) ? 0 : 1;
}

/* ---------------------------------------------------------------------- */
/* IMU (P4c)                                                               */
/* ---------------------------------------------------------------------- */

/* Contadores de la IMU (desde el arranque, o la diferencia entre dos copias). */
static void imprimir_imu_contadores(const imu_estado_t *a, const imu_estado_t *b)
{
#define DIF(campo) ((unsigned long)(b->campo - (a ? a->campo : 0u)))
    printf("  ciclos de T_imu %lu, bytes %lu; muestras crudas %lu, tramas de estado %lu, de angulos %lu, otras %lu\n",
           DIF(ciclos), DIF(bytes), DIF(crudas), DIF(estados), DIF(rpy), DIF(otras));
    printf("  CRC malo %lu, bytes descartados %lu, muestras repetidas %lu, huecos %lu, reinicios de la TM151 %lu,\n"
           "  pedidos %lu, ciclos con 'imu muda' %lu\n",
           DIF(crc_malo), DIF(descartados), DIF(repetidas), DIF(huecos), DIF(reinicios), DIF(pedidos), DIF(mudas));
#undef DIF
}

/* Diferencia entre dos rumbos, llevada a (-180, 180]. */
static float dif_rumbo(float a, float b)
{
    float d = a - b;
    while (d > 180.0f) {
        d -= 360.0f;
    }
    while (d <= -180.0f) {
        d += 360.0f;
    }
    return d;
}

#define IMU_POR_SEG 5

static int cmd_imu(int argc, char **argv)
{
    anotar_comando(argc, argv);
    int s = 10;
    if (argc >= 2 && (!leer_entero(argv[1], &s) || s < 0 || s > 120)) {
        printf("Uso: imu [segundos 0..120]   (por defecto 10; con 0 solo escribe el estado y los contadores)\n");
        return 1;
    }
    imu_estado_t e0;
    imu_estado(&e0);
    if (!e0.hay) {
        printf("Sin robot: no se toca la UART. Elija Striker 1 en idf.py menuconfig -> 'Striker v3: robot y motores'.\n");
        return 1;
    }
    if (!e0.inicio_ok) {
        printf("La UART de la IMU no abrio: %s. Ver los mensajes del arranque.\n", imu_error());
        return 1;
    }
    printf("IMU TM151 en UART%d (TX GPIO %d -> IMU, IMU -> RX GPIO %d), %lu baudios. T_imu cada %lu ms lee las muestras\n"
           "crudas que envia la TM151; el rumbo sale de integrar su giroscopio z.%s\n",
           e0.puerto, e0.tx, e0.rx, (unsigned long)e0.baudios, (unsigned long)e0.periodo_ms,
           e0.muda ? " SIMULADA MUDA ('simular imu normal' la devuelve)." : "");
    if (e0.hay_muestra) {
        printf("Primera muestra a los %lu ms del arranque; la ultima, hace %lu ms (identificador de la IMU %u).\n",
               (unsigned long)e0.primera_ms, (unsigned long)e0.edad_ms, (unsigned)e0.de_id);
        printf("Sesgo del giroscopio z: %+.3f grados/s (%s); robot %s.\n", (double)e0.sesgo_gr_s,
               e0.sesgo_ok ? "medido con el robot quieto" : "SIN MEDIR: deje el robot quieto 2 s",
               e0.quieto ? "quieto" : "en movimiento");
        printf("Acelerometro %+.3f %+.3f %+.3f g (el eje z de la IMU apunta hacia arriba si el ultimo es cerca de +1).\n",
               (double)e0.acel_g[0], (double)e0.acel_g[1], (double)e0.acel_g[2]);
        printf("Campo magnetico: %.2f veces el de la Tierra (no se usa).", (double)e0.mag_modulo);
        if (e0.hay_estado) {
            printf(" TM151: %.1f grados C, muestreo interno %u Hz.", (double)e0.temperatura_c,
                   (unsigned)e0.frecuencia_hz);
        }
        printf("\n");
    } else {
        printf("No ha llegado ninguna muestra desde el arranque.\n");
    }
    printf("Desde el arranque:\n");
    imprimir_imu_contadores(NULL, &e0);
    if (e0.ultimo_error[0]) {
        printf("  ultimo error: %s, hace %lu ms\n", e0.ultimo_error,
               (unsigned long)((uint32_t)(esp_timer_get_time() / 1000) - e0.ultimo_error_ms));
    }
    if (s == 0) {
        return 0;
    }

    printf("Rumbo (integrado) y giro del giroscopio; alabeo y cabeceo del acelerometro (grados), %d veces por\n"
           "segundo durante %d s. Enter para terminar antes.\n",
           IMU_POR_SEG, s);
    uart_flush_input(CONFIG_ESP_CONSOLE_UART_NUM);
    float primeros[IMU_POR_SEG];
    float ultimos[IMU_POR_SEG];
    int n = 0;
    float previo = 0.0f, acumulado = 0.0f, umin = 0.0f, umax = 0.0f;
    float amin = 1e9f, amax = -1e9f, cmin = 1e9f, cmax = -1e9f;
    imu_estado_t e = e0;
    int64_t t0 = esp_timer_get_time();
    for (int k = 0; k < s * IMU_POR_SEG; k++) {
        imu_estado(&e);
        if (!e.hay_muestra) {
            printf("(sin muestras todavia)\n");
        } else {
            printf("rumbo %+8.2f  giro %+7.1f gr/s  alabeo %+6.2f  cabeceo %+6.2f  hace %3lu ms%s%s\n",
                   (double)e.rumbo_gr, (double)e.giro_gr_s, (double)e.alabeo_gr, (double)e.cabeceo_gr,
                   (unsigned long)e.edad_ms, e.quieto ? "  quieto" : "", imu_al_dia() ? "" : "  (SIN MUESTRA NUEVA)");
            /* Rumbo acumulado sin saltos de 360 grados. */
            if (n == 0) {
                acumulado = 0.0f;
                umin = umax = 0.0f;
            } else {
                acumulado += dif_rumbo(e.rumbo_gr, previo);
            }
            previo = e.rumbo_gr;
            if (acumulado < umin) {
                umin = acumulado;
            }
            if (acumulado > umax) {
                umax = acumulado;
            }
            if (n < IMU_POR_SEG) {
                primeros[n] = acumulado;
            }
            ultimos[n % IMU_POR_SEG] = acumulado;
            amin = fminf(amin, e.alabeo_gr);
            amax = fmaxf(amax, e.alabeo_gr);
            cmin = fminf(cmin, e.cabeceo_gr);
            cmax = fmaxf(cmax, e.cabeceo_gr);
            n++;
        }
        if (consola_tecla_pulsada()) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(1000 / IMU_POR_SEG));
    }
    double dur = (double)(esp_timer_get_time() - t0) / 1e6;
    printf("Resumen de %d lecturas en %.1f s:\n", n, dur);
    if (n > 0) {
        int np = (n < IMU_POR_SEG) ? n : IMU_POR_SEG;
        double ini = 0.0, fin = 0.0;
        for (int i = 0; i < np; i++) {
            ini += primeros[i];
            fin += ultimos[i];
        }
        ini /= np;
        fin /= np;
        float rumbo_ini = e0.hay_muestra ? e0.rumbo_gr : e.rumbo_gr;
        printf("  rumbo: cambio %+.2f grados (promedio del ultimo segundo menos el del primero); variacion total "
               "%.2f grados (maximo menos minimo)\n",
               fin - ini, (double)(umax - umin));
        printf("  rumbo al empezar %+.2f y al terminar %+.2f grados; alabeo %+.2f..%+.2f; cabeceo %+.2f..%+.2f\n",
               (double)rumbo_ini, (double)e.rumbo_gr, (double)amin, (double)amax, (double)cmin, (double)cmax);
        printf("  sesgo del giroscopio z: %+.3f grados/s (%s)\n", (double)e.sesgo_gr_s,
               e.sesgo_ok ? "medido" : "SIN MEDIR");
    }
    printf("Durante la lectura:\n");
    imprimir_imu_contadores(&e0, &e);
    printf("En reposo, el plan pide que el rumbo varie menos de 0,5 grados en 10 s. Al girar el robot 90 grados,\n");
    printf("el cambio debe dar 90 +- 3 grados; su signo dice hacia donde crece el rumbo.\n");
    return 0;
}

/* La consola se prepara en dos partes. consola_preparar() instala el driver de
 * la UART0 y registra los comandos antes de crear las tareas: si se instala
 * mientras otra tarea imprime, se pierde parte del texto (guia 10: la linea
 * "PID: ganancias ..." del arranque salia cortada). consola_iniciar() arranca
 * la tarea de la consola al final. */
static esp_console_repl_t *s_repl = NULL;

void consola_preparar(void)
{
    esp_console_repl_config_t cfg = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    cfg.prompt = "v3>";
    cfg.max_cmdline_length = 128;
    cfg.task_stack_size = 6144;
    cfg.task_core_id = 0; /* el Core 1 queda para el tiempo real */
    esp_console_dev_uart_config_t uart = ESP_CONSOLE_DEV_UART_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_console_new_repl_uart(&uart, &cfg, &s_repl));

    const esp_console_cmd_t comandos[] = {
        {.command = "estado", .help = "Resumen: modo, guardas, WiFi, activaciones, pin de medida y carga", .func = cmd_estado},
        {.command = "stats", .help = "Medidas de tiempo, carga, pilas y memoria. 'stats reset' las reinicia", .func = cmd_stats},
        {.command = "hist", .help = "Histograma de una medida en CSV: hist <medida>", .func = cmd_hist},
        {.command = "pin_medida", .help = "Pin para la captura MCPWM: pin_medida <9..14|off>", .func = cmd_pin_medida},
        {.command = "carga_ctrl", .help = "Trabajo simulado en T_ctrl: carga_ctrl <0..200 us>", .func = cmd_carga},
        {.command = "conteo", .help = "Imprime activaciones cada 10 s: conteo <on|off>", .func = cmd_conteo},
        {.command = "perdidas", .help = "Cuando se perdio cada activacion, junto a los ultimos comandos", .func = cmd_perdidas},
        {.command = "modo", .help = "Ver o pedir un modo: modo [idle|teleop|ruta|autotune|calibracion]", .func = cmd_modo},
        {.command = "rearmar", .help = "Salir de falla, si la causa ya no esta", .func = cmd_rearmar},
        {.command = "simular", .help = "simular sensores <on|off|falla> (sin robot) | simular imu <muda|normal> | simular estimador <on|off>", .func = cmd_simular},
        {.command = "red", .help = "WiFi, latidos, perdidas del enlace y telemetria. 'red reset' reinicia", .func = cmd_red},
        {.command = "params", .help = "Parametros: plazos, red (sin mostrar la clave) y simulaciones", .func = cmd_params},
        {.command = "colas", .help = "Primitivas de FreeRTOS entre tareas y su ocupacion", .func = cmd_colas},
        {.command = "prueba_perdidas", .help = "Solo P3b: T_ctrl pierde n activaciones una vez: prueba_perdidas <1..5>", .func = cmd_prueba_perdidas},
        {.command = "esc", .help = "Robot, pines y pulsos de cada ESC, y la orden de prueba activa", .func = cmd_esc},
        {.command = "motor", .help = "Prueba de un motor, solo en calibracion: motor <1|2|3> <porcentaje> [ms] [rev]", .func = cmd_motor},
        {.command = "parar", .help = "De cualquier modo armado a idle: motores desarmados y en parada", .func = cmd_parar},
        {.command = "medir_pulso", .help = "Captura en un pin de entrada traido con un puente: medir_pulso <9..14> [ms]", .func = cmd_medir_pulso},
        {.command = "encoders", .help = "Encoders leidos por el ULP: mV, angulo y velocidad: encoders [segundos]", .func = cmd_encoders},
        {.command = "ulp", .help = "ULP: rondas contadas, tiempo de las conversiones, seqlock y vigilante: ulp [segundos]", .func = cmd_ulp},
        {.command = "prueba_vigilancia", .help = "Solo en calibracion: T_ctrl deja de latir y el ULP reinicia el chip", .func = cmd_prueba_vigilancia},
        {.command = "imu", .help = "IMU TM151: estado, contadores y rumbo (giroscopio) 5 veces por segundo: imu [segundos] (0 = solo estado)", .func = cmd_imu},
        {.command = "escalon", .help = "Escalon de velocidad de una rueda con su PID, solo en calibracion: escalon <1|2|3> <rad/s> [ms]", .func = cmd_escalon},
        {.command = "pid",
         .help = "Ganancias del PID de cada rueda: pid | pid <1|2|3> <Kp> <Ki> <Kd> | pid inicial | pid banco",
         .func = cmd_pid},
        {.command = "volcar", .help = "Respuesta del ultimo escalon en CSV: volcar [paso_ms]", .func = cmd_volcar},
        {.command = "vel", .help = "Teleop por un tiempo (P6b): vel <vx m/s> <vy m/s> <w rad/s> [ms] [limite %]", .func = cmd_vel},
        {.command = "ruta", .help = "Ruta desde idle (P6b): ruta recta|circulo|ocho|cuadrado ... (sin nada, la ayuda)", .func = cmd_ruta},
        {.command = "nav",
         .help = "Estimador y ultima ruta (P6b): nav [cero]; compensacion del patinaje (P7): nav patinaje [<kx> <ky>]",
         .func = cmd_nav},
        {.command = "volcar_ruta", .help = "Registro de la ultima ruta en CSV, a 50 Hz (P6b)", .func = cmd_volcar_ruta},
        {.command = "prueba_consigna",
         .help = "Solo P7, en el soporte: T_nav deja de mandar consignas en teleop o ruta: prueba_consigna [ms]",
         .func = cmd_prueba_consigna},
        {.command = "geometria", .help = "Radio de rueda y de la base (P6b): geometria [<r_cm> <L_cm>]", .func = cmd_geometria},
        {.command = "autotune",
         .help = "Autotuning con el servidor de la PC: autotune [datos] <IP de la PC> [escala] [limite]; sin nada, el estado",
         .func = cmd_autotune},
    };
    for (size_t i = 0; i < sizeof(comandos) / sizeof(comandos[0]); i++) {
        ESP_ERROR_CHECK(esp_console_cmd_register(&comandos[i]));
    }
    esp_console_register_help_command();
}

void consola_iniciar(void)
{
    carga_marcar();
    ESP_ERROR_CHECK(esp_console_start_repl(s_repl));
}
