// shared.h - Tipos y estado compartido entre tareas (SiMo-FM)
#pragma once
#include <stddef.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "esp_err.h"

#define FW_TAG "SiMo-FM"

// Bits del grupo de eventos global g_evt
#define EVT_WIFI_UP   BIT0
#define EVT_MQTT_UP   BIT1
#define EVT_TIME_SYNC BIT2
#define EVT_PORTAL    BIT3

enum class ExMode : uint8_t { DYNAMIC = 0, ISOMETRIC = 1 };
enum class SysState : uint8_t { INIT, IDLE, SELECT, CALIBRATION, MONITORING, ALERT, FINISH, PORTAL, ERROR };
enum class FatLevel : uint8_t { NONE = 0, BAJO, MODERADO, ALTO, EXTREMO };

struct EmgFeatures {
    uint32_t seq;            // +1 en cada analisis (cada 2 s); 0 = aun sin datos
    bool     emg_ok;         // ventana de 4 s sin subventanas rechazadas
    float    quality;        // fraccion de subventanas de 200 ms aceptadas (0-1)
    float    rms_mv;         // RMS filtrado, mV a la SALIDA del modulo (sin offset)
    float    mdf_hz;         // frecuencia mediana (solo si mdf_valid)
    bool     mdf_valid;
    float    mean_mv;        // media de la salida (referencia ~1,5 V)
    float    oob_rms_mv;     // RMS eliminado por el filtrado (zumbido, deriva, artefactos)
    uint32_t sat_subwin;     // subventanas con muestras cerca de los limites
    uint32_t timing_errors;  // acumulado desde el arranque
};

struct ImuFeatures {
    bool     imu_ok;
    float    tilt_deg;            // inclinacion del segmento (NO es el angulo del codo)
    float    rate_dps;            // velocidad angular en el eje de flexion configurado
    float    gyro_dps[3];
    float    tilt_sd_deg;         // desviacion tipica de la inclinacion en 2 s
    uint32_t reps;                // repeticiones validas de la sesion
    uint32_t rep_seq;             // contador monotono (no se reinicia)
    float    last_rep_s;
    float    last_rep_rom_deg;
    float    last_rep_speed_dps;
};

struct FatigueOut {
    bool     valid;
    float    score;               // 0-100, indicador experimental (no probabilidad de lesion)
    FatLevel level;
};

struct Snapshot {
    SysState    state;
    ExMode      mode;
    bool        session_active;
    char        session_id[32];
    int64_t     session_start_us;
    float       session_duration_s;
    bool        calibration_ok;
    bool        simulated;        // EMG sintetico (segun fichero de configuracion)
    bool        buzzer_active;
    char        stop_reason[24];
    EmgFeatures emg;
    ImuFeatures imu;
    FatigueOut  fat;
};

extern Snapshot g_snap;           // acceder con snap_lock()/snap_unlock() o snap_copy()
extern EventGroupHandle_t g_evt;

void     shared_init();
void     snap_lock();
void     snap_unlock();
Snapshot snap_copy();
int64_t  now_us();

const char *mode_str(ExMode m);
const char *state_str(SysState s);
const char *level_str(FatLevel l);

// Almacen clave-valor en NVS (resumenes de sesion)
esp_err_t kv_set_str(const char *key, const char *val);
esp_err_t kv_get_str(const char *key, char *buf, size_t len);
esp_err_t kv_erase(const char *key);
