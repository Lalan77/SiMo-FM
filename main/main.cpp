// main.cpp - Lectura EMG + MPU6050 y envio a ThingsBoard cada 1 s (sin sesiones)
// Claves con los nombres del dashboard "SiMo-FM | Monitorizacion de la fatiga muscular".

#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_log.h"
#include "esp_app_desc.h"
#include "nvs_flash.h"
#include "cJSON.h"

#include "app_config.h"
#include "shared.h"
#include "emg.h"
#include "imu.h"
#include "net.h"
#include "tb_mqtt.h"

static const char *TAG = "TEST_TB";
#define TELEMETRY_PERIOD_MS 1000   // envio a ThingsBoard
#define PRINT_EVERY         5      // consola: una linea cada 5 envios
//#define SIM_CYCLE_S         180    // rampa EMG simulada en bucle
#define BOOT_GYRO_CAL_S     3

static void init_nvs()
{
    esp_err_t r = nvs_flash_init();
    if (r == ESP_ERR_NVS_NO_FREE_PAGES || r == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        r = nvs_flash_init();
    }
    ESP_ERROR_CHECK(r);
}

static void halt(const char *why)
{
    ESP_LOGE(TAG, "%s. Prueba detenida.", why);
    while (true) vTaskDelay(pdMS_TO_TICKS(10000));
}

static void print_calibration()
{
    ESP_LOGI(TAG, "gyro_off_dps=[%.3f, %.3f, %.3f] acc_off_g=[%.4f, %.4f, %.4f] axis=%c sign=%d",
             g_cfg.gyro_off_dps[0], g_cfg.gyro_off_dps[1], g_cfg.gyro_off_dps[2],
             g_cfg.acc_off_g[0], g_cfg.acc_off_g[1], g_cfg.acc_off_g[2], g_cfg.imu_axis, g_cfg.imu_sign);
    ESP_LOGI(TAG, "emg_ref_mv=%d emg_min_rms_mv=%.1f | EMG %s", g_cfg.emg_ref_mv, g_cfg.emg_min_rms_mv,
             g_cfg.simulate_emg ? "SIMULADO" : "real");
}

static void boot_gyro_calibration()
{
    for (int i = 0; i < 30 && !snap_copy().imu.imu_ok; i++) vTaskDelay(pdMS_TO_TICKS(100));
    if (!snap_copy().imu.imu_ok) { ESP_LOGW(TAG, "IMU sin datos: calibracion omitida"); return; }
    ESP_LOGW(TAG, "Calibrando giroscopio %d s: NO mover la placa", BOOT_GYRO_CAL_S);
    imu_begin_calibration();
    vTaskDelay(pdMS_TO_TICKS(BOOT_GYRO_CAL_S * 1000));
    float base = 0;
    if (imu_end_calibration(&base)) ESP_LOGI(TAG, "Giroscopio calibrado; reposo %.1f deg", base);
    else ESP_LOGW(TAG, "Calibracion rechazada (movimiento); se usan solo los offsets de config.json");
}

static float r2(float x) { return (float)((int)(x * 100.0f + (x >= 0 ? 0.5f : -0.5f))) / 100.0f; }

// Telemetria con los nombres del dashboard. Un dato no valido no se envia (nunca un 0 falso).
#define SLOW_EVERY_S 30   // claves de estado: cada 30 s (o al cambiar)

// fast: cada 1 s | EMG: solo cuando hay analisis nuevo | estado: cada 30 s o si cambia
static cJSON *build_values(const Snapshot &s, bool slow)
{
    static uint32_t last_emg_seq = 0, last_rep_seq = 0;
    static bool last_imu_ok = false, last_emg_ok = false;
    cJSON *v = cJSON_CreateObject();

    // Rapido (1 s): 2 datos
	// Rapido (1 s): solo el angulo
	if (s.imu.imu_ok) cJSON_AddNumberToObject(v, "arm_angle", r2(s.imu.tilt_deg));

    // EMG: solo con un bloque nuevo (cada 2 s, o 1 s con BLOCK_N 1000)
    if (s.emg.seq != last_emg_seq) {
        last_emg_seq = s.emg.seq;
        if (s.emg.emg_ok) cJSON_AddNumberToObject(v, "emg_rms", r2(s.emg.rms_mv));
        if (s.emg.mdf_valid) cJSON_AddNumberToObject(v, "emg_mdf", r2(s.emg.mdf_hz));
    }

    // Repeticion nueva
    if (s.imu.rep_seq != last_rep_seq) {
        last_rep_seq = s.imu.rep_seq;
        cJSON_AddNumberToObject(v, "repetitions", s.imu.reps);
        cJSON_AddNumberToObject(v, "rep_angular_velocity", r2(s.imu.last_rep_speed_dps));
    }

    // Estado: periodico o al cambiar
    const bool changed = (s.imu.imu_ok != last_imu_ok) || (s.emg.emg_ok != last_emg_ok);
    if (slow || changed) {
        last_imu_ok = s.imu.imu_ok;
        last_emg_ok = s.emg.emg_ok;
        cJSON_AddBoolToObject(v, "simulated", s.simulated);
        cJSON_AddStringToObject(v, "exercise_mode", mode_str(s.mode));
        cJSON_AddBoolToObject(v, "session_active", false);
        cJSON_AddBoolToObject(v, "imu_ok", s.imu.imu_ok);
        cJSON_AddBoolToObject(v, "emg_ok", s.emg.emg_ok);
        cJSON_AddNumberToObject(v, "repetitions", s.imu.reps);
        if (s.emg.seq > 0) cJSON_AddNumberToObject(v, "emg_quality", r2(s.emg.quality));
    }

    if (cJSON_GetArraySize(v) == 0) { cJSON_Delete(v); return nullptr; }   // nada que enviar
    return v;
}

extern "C" void app_main(void)
{
    ESP_LOGI(TAG, "==== SiMo-FM: EMG + IMU -> ThingsBoard cada %d ms | fw %s ====",
             TELEMETRY_PERIOD_MS, esp_app_get_description()->version);

    init_nvs();
    shared_init();
    const esp_err_t mount_r = config_mount();
    const esp_err_t cfg_r = config_load();
    if (mount_r != ESP_OK || cfg_r != ESP_OK) ESP_LOGW(TAG, "config.json ausente o invalido: valores por defecto");

	g_cfg.simulate_emg = false;   // EMG real siempre, diga lo que diga config.json
    snap_lock();
    g_snap.simulated = g_cfg.simulate_emg;
    snap_unlock();
    print_calibration();

    if (emg_start() != ESP_OK) ESP_LOGE(TAG, "EMG no iniciado");
    if (imu_start() != ESP_OK) ESP_LOGE(TAG, "IMU no iniciada");
    boot_gyro_calibration();

    //int64_t sim_t0 = 0;
    //if (g_cfg.simulate_emg) { sim_t0 = now_us(); emg_set_sim_origin(sim_t0); }

    // ---- WiFi ----
    if (!config_has_wifi()) halt("Falta wifi_ssid (config.json o menuconfig)");
    ESP_ERROR_CHECK(net_init(false));
    net_start_sta();
    xEventGroupWaitBits(g_evt, EVT_WIFI_UP, pdFALSE, pdTRUE, portMAX_DELAY);
    ESP_LOGI(TAG, "WiFi OK");
    const EventBits_t b = xEventGroupWaitBits(g_evt, EVT_TIME_SYNC, pdFALSE, pdTRUE, pdMS_TO_TICKS(15000));
    ESP_LOGI(TAG, "SNTP %s", (b & EVT_TIME_SYNC) ? "OK" : "sin sincronizar");

    // ---- ThingsBoard: solo nuestra telemetria de 1 s ----
    tb_set_auto_publish(false);
    if (tb_start() != ESP_OK) halt("ThingsBoard no iniciado (revisar tb_host / tb_token)");

	TickType_t wake = xTaskGetTickCount();
	    uint32_t n = 0, sent = 0;
	    while (true) {
	        vTaskDelayUntil(&wake, pdMS_TO_TICKS(TELEMETRY_PERIOD_MS));

	        /*if (sim_t0 && now_us() - sim_t0 >= (int64_t)SIM_CYCLE_S * 1000000) {
	            sim_t0 = now_us();
	            emg_set_sim_origin(sim_t0);
	        }*/

	        const Snapshot s = snap_copy();
	        cJSON *vals = build_values(s, (n % SLOW_EVERY_S) == 0);
	        if (vals && tb_publish_values(vals)) sent++;

	        if (++n % PRINT_EVERY == 0) {
	            const EventBits_t ev = xEventGroupGetBits(g_evt);
	            printf("t=%.0f s | MQTT:%s enviados=%lu | arm_angle=%.1f | gyro x/y/z=%.1f/%.1f/%.1f dps rate=%.1f dps | emg_rms=%.1f emg_mdf=%s\n",
	                   now_us() / 1e6, (ev & EVT_MQTT_UP) ? "OK" : "--", (unsigned long)sent,
	                   s.imu.tilt_deg,
	                   s.imu.gyro_dps[0], s.imu.gyro_dps[1], s.imu.gyro_dps[2], s.imu.rate_dps,
	                   s.emg.rms_mv, s.emg.mdf_valid ? "valida" : "no valida");
	        }
	    }
	}