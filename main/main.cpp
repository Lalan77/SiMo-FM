// main.cpp - Prueba de WiFi + ThingsBoard (MQTT/TLS) con EMG + MPU6050
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_log.h"
#include "esp_app_desc.h"
#include "nvs_flash.h"

#include "app_config.h"
#include "shared.h"
#include "emg.h"
#include "imu.h"
#include "net.h"
#include "tb_mqtt.h"

static const char *TAG = "TEST_TB";

static void init_nvs()
{
    esp_err_t r = nvs_flash_init();
    if (r == ESP_ERR_NVS_NO_FREE_PAGES || r == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "NVS sin espacio o de otra version: se borra");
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

extern "C" void app_main(void)
{
    ESP_LOGI(TAG, "==== PRUEBA WIFI + THINGSBOARD | fw %s ====",
             esp_app_get_description()->version);

    init_nvs();
    shared_init();

    const esp_err_t mount_r = config_mount();
    const esp_err_t cfg_r = config_load();
    if (mount_r != ESP_OK || cfg_r != ESP_OK)
        ESP_LOGW(TAG, "config.json ausente o invalido: valores por defecto");

    snap_lock();
    g_snap.simulated = g_cfg.simulate_emg;
    snap_unlock();

    

    // ---- WiFi STA ----
    if (!config_has_wifi()) halt("Falta wifi_ssid en /spiffs/config.json");
    ESP_ERROR_CHECK(net_init(false));
    net_start_sta();

    EventBits_t b = xEventGroupWaitBits(g_evt, EVT_WIFI_UP, pdFALSE, pdTRUE, pdMS_TO_TICKS(30000));
    if (!(b & EVT_WIFI_UP)) {
        ESP_LOGW(TAG, "Sin WiFi tras 30 s; se sigue esperando");
        xEventGroupWaitBits(g_evt, EVT_WIFI_UP, pdFALSE, pdTRUE, portMAX_DELAY);
    }
    ESP_LOGI(TAG, "WiFi OK");
	
	if (emg_start() != ESP_OK) ESP_LOGE(TAG, "EMG no iniciado");
	if (imu_start() != ESP_OK) ESP_LOGE(TAG, "IMU no iniciada");

    b = xEventGroupWaitBits(g_evt, EVT_TIME_SYNC, pdFALSE, pdTRUE, pdMS_TO_TICKS(15000));
    ESP_LOGI(TAG, "SNTP %s", (b & EVT_TIME_SYNC) ? "OK" : "sin sincronizar");

    // ---- ThingsBoard MQTT/TLS ----
    if (tb_start() != ESP_OK) halt("ThingsBoard no iniciado (revisar tb_host / tb_token)");

    b = xEventGroupWaitBits(g_evt, EVT_MQTT_UP, pdFALSE, pdTRUE, pdMS_TO_TICKS(30000));
    if (b & EVT_MQTT_UP) {
        ESP_LOGI(TAG, "MQTT conectado a %s:%d", g_cfg.tb_host, g_cfg.tb_port);
        tb_event("test_boot", "prueba wifi+thingsboard");
    } else {
        ESP_LOGW(TAG, "MQTT aun sin conectar (reconexion automatica cada 10 s)");
    }

    // ---- Monitor por consola ----
    while (true) {
        const EventBits_t ev = xEventGroupGetBits(g_evt);
        const Snapshot s = snap_copy();

        printf("\n------------------------------------\n");
        printf("t=%.1f s | WiFi:%s MQTT:%s SNTP:%s | EMG %s\n",
               now_us() / 1e6,
               (ev & EVT_WIFI_UP) ? "OK" : "--",
               (ev & EVT_MQTT_UP) ? "OK" : "--",
               (ev & EVT_TIME_SYNC) ? "OK" : "--",
               s.simulated ? "SIMULADO" : "real");

        if (s.imu.imu_ok)
            printf("tilt_deg=%.2f  gyro_x/y/z_dps=%.1f/%.1f/%.1f\n",
                   s.imu.tilt_deg, s.imu.gyro_dps[0], s.imu.gyro_dps[1], s.imu.gyro_dps[2]);
        else
            printf("imu_ok=false\n");

        if (s.emg.seq > 0)
            printf("emg_ok=%d emg_quality=%.2f emg_rms_mv=%.1f emg_mdf_hz=%s\n",
                   s.emg.emg_ok, s.emg.quality, s.emg.rms_mv,
                   s.emg.mdf_valid ? "valida" : "no valida");
        else
            printf("EMG: esperando primer bloque\n");

        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}