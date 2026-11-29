// Striker v3 - parámetros en la flash (NVS), P5b segunda parte. Ver almacen.h.
//
// NvsParamStore implementa striker::IParamStore (striker_core/storage.hpp)
// sobre la partición "nvs_striker": un blob por clave (ParamKey) en el espacio
// "striker". NVS revisa cada entrada con su CRC; si el tamaño guardado no es el
// de la estructura actual (por ejemplo, tras cambiar WheelGains), load() lo
// rechaza y el robot usa las ganancias iniciales.
#include "almacen.h"

#include <cstdio>

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/queue.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "striker/storage.hpp"
#include "striker/types.hpp"

#include "mensajes.h"
#include "motores.h"
#include "primitivas.h"
#include "supervisor.h"

using striker::ParamKey;
using striker::Status;

namespace {

constexpr const char* kParticion = "nvs_striker";
constexpr const char* kEspacio = "striker";

const char* claveNvs(ParamKey k) noexcept
{
    switch (k) {
    case ParamKey::RobotVariant:
        return "robot";
    case ParamKey::Geometry:
        return "geometria";
    case ParamKey::EncoderCalibration:
        return "cal_encoders";
    case ParamKey::ImuCalibration:
        return "cal_imu";
    case ParamKey::WheelGains:
        return "ganancias";
    case ParamKey::Network:
        return "red";
    }
    return nullptr;
}

class NvsParamStore final : public striker::IParamStore {
public:
    Status iniciar() noexcept
    {
        esp_err_t err = nvs_flash_init_partition(kParticion);
        if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
            std::printf("NVS: la particion '%s' venia sin formato o de otra version; se borra y se crea.\n",
                        kParticion);
            err = nvs_flash_erase_partition(kParticion);
            if (err == ESP_OK) {
                err = nvs_flash_init_partition(kParticion);
            }
        }
        lista_ = (err == ESP_OK);
        error_ = err;
        return lista_ ? Status::Ok : Status::BusError;
    }

    bool lista() const noexcept { return lista_; }
    esp_err_t error() const noexcept { return error_; }

    Status load(ParamKey key, void* data, std::size_t size) noexcept override
    {
        const char* clave = claveNvs(key);
        if (!lista_ || clave == nullptr || data == nullptr) {
            return Status::NotReady;
        }
        nvs_handle_t h;
        esp_err_t err = nvs_open_from_partition(kParticion, kEspacio, NVS_READONLY, &h);
        if (err != ESP_OK) {
            error_ = err;
            return Status::NotReady;  // sin el espacio todavía: nada guardado
        }
        std::size_t largo = size;
        err = nvs_get_blob(h, clave, data, &largo);
        nvs_close(h);
        error_ = err;
        if (err == ESP_ERR_NVS_NOT_FOUND) {
            return Status::NotReady;
        }
        if (err == ESP_ERR_NVS_INVALID_LENGTH || (err == ESP_OK && largo != size)) {
            return Status::InvalidArgument;  // de otra versión de la estructura
        }
        return (err == ESP_OK) ? Status::Ok : Status::BusError;
    }

    Status save(ParamKey key, const void* data, std::size_t size) noexcept override
    {
        const char* clave = claveNvs(key);
        if (!lista_ || clave == nullptr || data == nullptr) {
            return Status::NotReady;
        }
        nvs_handle_t h;
        esp_err_t err = nvs_open_from_partition(kParticion, kEspacio, NVS_READWRITE, &h);
        if (err == ESP_OK) {
            err = nvs_set_blob(h, clave, data, size);
            if (err == ESP_OK) {
                err = nvs_commit(h);
            }
            nvs_close(h);
        }
        error_ = err;
        return (err == ESP_OK) ? Status::Ok : Status::BusError;
    }

private:
    bool lista_ = false;
    esp_err_t error_ = ESP_OK;
};

NvsParamStore s_store;

// Escribe T_storage; leen T_supervisor y la consola.
volatile std::uint32_t s_guardada = 0;
volatile std::uint32_t s_fallida = 0;
volatile std::uint32_t s_escrituras = 0;
volatile std::uint32_t s_fallas = 0;
volatile std::int64_t s_ultima_us = 0;
volatile std::uint32_t s_ultima_dur_us = 0;
const char* volatile s_ultimo_error = "";

const char* textoFuente(std::uint8_t f)
{
    static const char* const kNombres[] = {"iniciales", "consola", "autotuning", "banco"};
    return (f < 4) ? kNombres[f] : "?";
}

void guardarGanancias(std::uint32_t version)
{
    parametros_t par;
    if (!supervisor_params(&par)) {
        return;  // ParamStore ocupado: T_supervisor lo vuelve a pedir
    }
    if (par.version_ganancias != version || motores_armados()) {
        return;  // ya cambiaron, o se armaron los motores: se pide de nuevo en Idle
    }
    striker::WheelGains g{};
    for (std::size_t i = 0; i < 3; i++) {
        g.wheel[i].kp = par.kp[i];
        g.wheel[i].ki = par.ki[i];
        g.wheel[i].kd = par.kd[i];
    }
    g.version = version;
    g.source = par.fuente_ganancias;
    const std::int64_t t0 = esp_timer_get_time();
    const Status st = s_store.saveAs(ParamKey::WheelGains, g);
    const std::int64_t t1 = esp_timer_get_time();
    if (st == Status::Ok) {
        s_guardada = version;
        s_escrituras = s_escrituras + 1;
        s_ultima_us = t1;
        s_ultima_dur_us = static_cast<std::uint32_t>(t1 - t0);
        std::printf("[%9.3f] nvs: ganancias guardadas en %s (version %lu, %s) en %.1f ms\n",
                    static_cast<double>(t1) / 1e6, kParticion, static_cast<unsigned long>(version),
                    textoFuente(g.source), static_cast<double>(t1 - t0) / 1000.0);
    } else {
        s_fallida = version;
        s_fallas = s_fallas + 1;
        s_ultimo_error = esp_err_to_name(s_store.error());
        std::printf("[%9.3f] nvs: ERROR al guardar las ganancias (version %lu): %s; se intenta con el proximo cambio\n",
                    static_cast<double>(t1) / 1e6, static_cast<unsigned long>(version), s_ultimo_error);
    }
}

}  // namespace

extern "C" bool almacen_iniciar(void)
{
    if (s_store.iniciar() != Status::Ok) {
        s_ultimo_error = esp_err_to_name(s_store.error());
        std::printf("NVS: no se pudo abrir '%s' (%s): las ganancias no se guardaran.\n", kParticion,
                    s_ultimo_error);
        return false;
    }
    nvs_stats_t st{};
    if (nvs_get_stats(kParticion, &st) == ESP_OK) {
        std::printf("NVS: particion '%s' lista (%u de %u entradas usadas).\n", kParticion,
                    static_cast<unsigned>(st.used_entries), static_cast<unsigned>(st.total_entries));
    }
    return true;
}

extern "C" bool almacen_cargar_ganancias(float kp[3], float ki[3], float kd[3], std::uint8_t* fuente)
{
    striker::WheelGains g{};
    if (s_store.loadAs(ParamKey::WheelGains, g) != Status::Ok) {
        return false;
    }
    for (std::size_t i = 0; i < 3; i++) {
        if (!motores_ganancias_validas(g.wheel[i].kp, g.wheel[i].ki, g.wheel[i].kd)) {
            std::printf("NVS: las ganancias guardadas de la rueda %u estan fuera de rango; se usan las iniciales.\n",
                        static_cast<unsigned>(i + 1));
            return false;
        }
    }
    for (std::size_t i = 0; i < 3; i++) {
        kp[i] = g.wheel[i].kp;
        ki[i] = g.wheel[i].ki;
        kd[i] = g.wheel[i].kd;
    }
    *fuente = (g.source < 4) ? g.source : 1;
    return true;
}

extern "C" bool almacen_pedir_guardar_ganancias(std::uint32_t version)
{
    pedido_nvs_t p{};
    p.clave = static_cast<std::uint8_t>(ParamKey::WheelGains);
    p.version = version;
    return xQueueSend(q_storage, &p, 0) == pdTRUE;
}

extern "C" void almacen_marcar_guardada(std::uint32_t version)
{
    s_guardada = version;
}

extern "C" std::uint32_t almacen_version_guardada(void)
{
    return s_guardada;
}

extern "C" std::uint32_t almacen_version_fallida(void)
{
    return s_fallida;
}

extern "C" void almacen_estado(almacen_estado_t* e)
{
    e->lista = s_store.lista();
    e->version_guardada = s_guardada;
    e->escrituras = s_escrituras;
    e->fallas = s_fallas;
    e->ultima_us = s_ultima_us;
    e->ultima_duracion_us = s_ultima_dur_us;
    e->ultimo_error = s_ultimo_error;
}

extern "C" void almacen_tarea(void* arg)
{
    (void)arg;
    xEventGroupWaitBits(eg_system, EG_INICIO_LISTO, pdFALSE, pdTRUE, portMAX_DELAY);
    for (;;) {
        pedido_nvs_t p;
        if (xQueueReceive(q_storage, &p, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        if (p.clave == static_cast<std::uint8_t>(ParamKey::WheelGains)) {
            guardarGanancias(p.version);
        }
    }
}
