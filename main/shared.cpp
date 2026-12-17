// shared.cpp - Estado compartido protegido por mutex y utilidades
#include "shared.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include "nvs.h"

Snapshot g_snap = {};
EventGroupHandle_t g_evt = nullptr;
static SemaphoreHandle_t s_mtx = nullptr;
static const char *NVS_NS = "simofm";

void shared_init()
{
    s_mtx = xSemaphoreCreateMutex();
    g_evt = xEventGroupCreate();
    configASSERT(s_mtx && g_evt);
    g_snap.state = SysState::INIT;
    g_snap.mode = ExMode::DYNAMIC;
    g_snap.fat.level = FatLevel::NONE;
}

void snap_lock() { xSemaphoreTake(s_mtx, portMAX_DELAY); }
void snap_unlock() { xSemaphoreGive(s_mtx); }

Snapshot snap_copy()
{
    snap_lock();
    Snapshot s = g_snap;
    snap_unlock();
    return s;
}

int64_t now_us() { return esp_timer_get_time(); }

const char *mode_str(ExMode m) { return m == ExMode::ISOMETRIC ? "isometric" : "dynamic"; }

const char *state_str(SysState s)
{
    switch (s) {
    case SysState::INIT:        return "INICIALIZACION";
    case SysState::IDLE:        return "ESPERA";
    case SysState::SELECT:      return "SELECCION";
    case SysState::CALIBRATION: return "CALIBRACION";
    case SysState::MONITORING:  return "MONITORIZACION";
    case SysState::ALERT:       return "AVISO";
    case SysState::FINISH:      return "FINALIZACION";
    case SysState::PORTAL:      return "CONFIGURACION_AP";
    case SysState::ERROR:       return "ERROR";
    }
    return "?";
}

const char *level_str(FatLevel l)
{
    switch (l) {
    case FatLevel::BAJO:     return "BAJO";
    case FatLevel::MODERADO: return "MODERADO";
    case FatLevel::ALTO:     return "ALTO";
    case FatLevel::EXTREMO:  return "EXTREMO";
    default:                 return "SIN_DATOS";
    }
}

esp_err_t kv_set_str(const char *key, const char *val)
{
    nvs_handle_t h;
    esp_err_t r = nvs_open(NVS_NS, NVS_READWRITE, &h);
    if (r != ESP_OK) return r;
    r = nvs_set_str(h, key, val);
    if (r == ESP_OK) r = nvs_commit(h);
    nvs_close(h);
    return r;
}

esp_err_t kv_get_str(const char *key, char *buf, size_t len)
{
    nvs_handle_t h;
    esp_err_t r = nvs_open(NVS_NS, NVS_READONLY, &h);
    if (r != ESP_OK) return r;
    size_t l = len;
    r = nvs_get_str(h, key, buf, &l);
    nvs_close(h);
    return r;
}

esp_err_t kv_erase(const char *key)
{
    nvs_handle_t h;
    esp_err_t r = nvs_open(NVS_NS, NVS_READWRITE, &h);
    if (r != ESP_OK) return r;
    r = nvs_erase_key(h, key);
    if (r == ESP_OK) r = nvs_commit(h);
    nvs_close(h);
    return r;
}
