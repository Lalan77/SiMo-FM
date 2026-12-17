// main.cpp - Prueba conjunta EMG + MPU6050

#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#include "app_config.h"
#include "shared.h"
#include "emg.h"
#include "imu.h"

static const char *TAG = "TEST_SENSORES";

extern "C" void app_main(void)
{
    ESP_LOGI(TAG, "================================");
    ESP_LOGI(TAG, "PRUEBA CONJUNTA EMG + MPU6050");
    ESP_LOGI(TAG, "================================");

    // Inicializacion del estado compartido
    shared_init();

    // Cargar configuracion.
    // config_load establece valores por defecto
    // incluso si no existe config.json.
    esp_err_t mount_result = config_mount();
    esp_err_t config_result = config_load();

    if (mount_result != ESP_OK ||
        config_result != ESP_OK) {
        ESP_LOGW(TAG, "Usando configuracion por defecto");
    }

    // Forzar adquisicion EMG real
    g_cfg.simulate_emg = false;

    snap_lock();
    g_snap.simulated = false;
    snap_unlock();

    // Inicializar sensor EMG
    ESP_LOGI(TAG, "Inicializando EMG...");

    esp_err_t emg_result = emg_start();

    if (emg_result != ESP_OK) {
        ESP_LOGE(TAG, "Error EMG: %s",
                 esp_err_to_name(emg_result));
    } else {
        ESP_LOGI(TAG, "EMG iniciado");
    }

    // Inicializar MPU6050
    ESP_LOGI(TAG, "Inicializando MPU6050...");

    esp_err_t imu_result = imu_start();

    if (imu_result != ESP_OK) {
        ESP_LOGE(TAG, "Error IMU: %s",
                 esp_err_to_name(imu_result));
    } else {
        ESP_LOGI(TAG, "Tarea IMU iniciada");
    }

    // Esperar primeras adquisiciones
    vTaskDelay(pdMS_TO_TICKS(5000));

    ESP_LOGI(TAG, "Comenzando monitorizacion");

    uint32_t last_emg_seq = 0;

    while (true) {

        // Obtener copia protegida de las medidas
        Snapshot s = snap_copy();

        printf("\n====================================\n");
        printf("Tiempo: %.2f s\n", now_us() / 1000000.0);

        // ====================================
        // SENSOR EMG
        // ====================================

        printf("\n--- SENSOR EMG ---\n");

        if (s.emg.seq == 0) {

            printf("Esperando primeras muestras EMG\n");

        } else {

            printf("Estado: %s\n",
                   s.emg.emg_ok ? "VALIDO" : "NO VALIDO");

            printf("Bloque: %lu (%s)\n",
                   (unsigned long)s.emg.seq,
                   s.emg.seq != last_emg_seq
                       ? "NUEVO" : "REPETIDO");

            printf("RMS: %.2f mV\n",
                   s.emg.rms_mv);

            printf("Tension media: %.2f mV\n",
                   s.emg.mean_mv);

            printf("Energia residual del filtrado: %.2f mV\n",
                   s.emg.oob_rms_mv);

            printf("Calidad: %.1f %%\n",
                   s.emg.quality * 100.0f);

            if (s.emg.mdf_valid) {
                printf("MDF: %.2f Hz\n",
                       s.emg.mdf_hz);
            } else {
                printf("MDF: NO VALIDA\n");
            }

            printf("Subventanas saturadas: %lu\n",
                   (unsigned long)s.emg.sat_subwin);

            printf("Errores temporales acumulados: %lu\n",
                   (unsigned long)s.emg.timing_errors);

            last_emg_seq = s.emg.seq;
        }

        // ====================================
        // MPU6050
        // ====================================

        printf("\n--- MPU6050 ---\n");

        printf("Estado: %s\n",
               s.imu.imu_ok ? "VALIDO" : "NO VALIDO");

        if (s.imu.imu_ok) {

            printf("Giroscopio X: %8.2f grados/s\n",
                   s.imu.gyro_dps[0]);

            printf("Giroscopio Y: %8.2f grados/s\n",
                   s.imu.gyro_dps[1]);

            printf("Giroscopio Z: %8.2f grados/s\n",
                   s.imu.gyro_dps[2]);

            printf("Inclinacion: %.2f grados\n",
                   s.imu.tilt_deg);

            printf("Velocidad angular: %.2f grados/s\n",
                   s.imu.rate_dps);

            printf("Desviacion inclinacion: %.2f grados\n",
                   s.imu.tilt_sd_deg);

        } else {

            printf("MPU6050 sin datos validos\n");

        }

        printf("====================================\n");

        // Mostrar resultados cada 500 ms
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}
