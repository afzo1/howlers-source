/*
 * Striker v3 - consola de depuracion por UART0 (conector COM).
 *
 * Medicion (P3a): estado, stats, stats reset, hist, pin_medida, carga_ctrl,
 * conteo, perdidas. Modos y red (P3b): modo, rearmar, simular, red, params,
 * colas, prueba_perdidas. Ninguno mueve motores: no hay pines de motor
 * configurados. La consola corre en el Core 0.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_console.h"
#include "esp_heap_caps.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#include "consola.h"
#include "medicion.h"
#include "mensajes.h"
#include "modos.h"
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
    &g_med_lat_isr, &g_med_activacion, &g_med_periodo,
    &g_med_duracion, &g_med_cap_periodo, &g_med_cap_ancho,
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

static const char *si_no(bool v)
{
    return v ? "si" : "no";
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
    if (casilla >= MED_CASILLAS) {
        snprintf(p999, sizeof(p999), ">%ld", (long)(c->base_us + MED_CASILLAS));
    } else {
        snprintf(p999, sizeof(p999), "<=%ld", (long)(c->base_us + casilla + 1));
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

/* ---------------------------------------------------------------------- */

static int cmd_estado(int argc, char **argv)
{
    anotar_comando(argc, argv);
    sup_estado_t e;
    supervisor_estado(&e);
    int pin = med_pin_actual();
    printf("Striker v3 (P3b): ningun pin de motor configurado\n");
    if (e.falla != FALLA_NINGUNA) {
        printf("  modo: %s (causa: %s)\n", modos_nombre(e.modo), supervisor_nombre_falla(e.falla));
    } else {
        printf("  modo: %s\n", modos_nombre(e.modo));
    }
    printf("  guardas: latido %s | sensores %s (simulado) | estimador %s (simulado) | bateria si (sin medicion)\n",
           si_no(e.guardas.enlace_ok), si_no(e.guardas.sensores_ok), si_no(e.guardas.estimador_listo));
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
    printf("# %s: %s\n# %lu muestras. Casillas de 1 us (borde inferior). CSV:\nus,muestras\n",
           s_copia.nombre, s_copia.descripcion, (unsigned long)s_copia.n);
    if (s_copia.bajo) {
        printf("<%ld,%lu\n", (long)s_copia.base_us, (unsigned long)s_copia.bajo);
    }
    for (int i = 0; i < MED_CASILLAS; i++) {
        if (s_copia.hist[i]) {
            printf("%ld,%lu\n", (long)(s_copia.base_us + i), (unsigned long)s_copia.hist[i]);
        }
    }
    if (s_copia.hist[MED_CASILLAS]) {
        printf(">=%ld,%lu\n", (long)(s_copia.base_us + MED_CASILLAS), (unsigned long)s_copia.hist[MED_CASILLAS]);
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
        printf("No se pudo usar GPIO %d. Pines permitidos: 9 a 14 (libres en Striker 1 y Striker 2).\n", pin);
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
        printf("(en P3b se simulan con 'simular sensores on'). Ruta pide ademas el estimador ('simular estimador on').\n");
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
    }
    if (sim < 0) {
        printf("Uso: simular sensores <on|off|falla> | simular estimador <on|off>\n");
        printf("Solo para probar la maquina de modos en P3b (no hay sensores ni motores). Se quita en P4b/P4c.\n");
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

static int cmd_params(int argc, char **argv)
{
    anotar_comando(argc, argv);
    parametros_t p;
    if (!supervisor_params(&p)) {
        printf("No se pudo leer ParamStore (mutex ocupado).\n");
        return 1;
    }
    size_t largo_ssid = strlen(CONFIG_STRIKER_WIFI_SSID);
    printf("Parametros (ParamStore en RAM; NVS llega con P5b):\n");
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
    printf("  robot, limites y ganancias: llegan con P4a y P5a\n");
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

void consola_iniciar(void)
{
    esp_console_repl_t *repl = NULL;
    esp_console_repl_config_t cfg = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    cfg.prompt = "v3>";
    cfg.max_cmdline_length = 128;
    cfg.task_stack_size = 6144;
    cfg.task_core_id = 0; /* el Core 1 queda para el tiempo real */
    esp_console_dev_uart_config_t uart = ESP_CONSOLE_DEV_UART_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_console_new_repl_uart(&uart, &cfg, &repl));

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
        {.command = "simular", .help = "Solo P3b: simular sensores <on|off|falla> | simular estimador <on|off>", .func = cmd_simular},
        {.command = "red", .help = "WiFi, latidos, perdidas del enlace y telemetria. 'red reset' reinicia", .func = cmd_red},
        {.command = "params", .help = "Parametros: plazos, red (sin mostrar la clave) y simulaciones", .func = cmd_params},
        {.command = "colas", .help = "Primitivas de FreeRTOS entre tareas y su ocupacion", .func = cmd_colas},
        {.command = "prueba_perdidas", .help = "Solo P3b: T_ctrl pierde n activaciones una vez: prueba_perdidas <1..5>", .func = cmd_prueba_perdidas},
    };
    for (size_t i = 0; i < sizeof(comandos) / sizeof(comandos[0]); i++) {
        ESP_ERROR_CHECK(esp_console_cmd_register(&comandos[i]));
    }
    esp_console_register_help_command();
    carga_marcar();
    ESP_ERROR_CHECK(esp_console_start_repl(repl));
}
