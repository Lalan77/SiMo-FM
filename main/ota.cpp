// ota.cpp - Descarga de firmware por HTTPS (p. ej. GitHub Releases), validando el certificado.
// Rechazada durante una sesion. La imagen nueva arranca "pendiente de verificar" y solo se
// marca valida al conectar con ThingsBoard; si se reinicia antes, el bootloader vuelve a la anterior.
#include "ota.h"
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_app_desc.h"
#include "esp_crt_bundle.h"
#include "esp_https_ota.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "app_config.h"
#include "session.h"
#include "shared.h"
#include "tb_mqtt.h"
#include "telegram.h"

static const char *TAG = "OTA";
static bool s_pending_verify;
static volatile bool s_running;
static char s_url[256];

void ota_boot_check()
{
    const esp_partition_t *run = esp_ota_get_running_partition();
    esp_ota_img_states_t st;
    if (esp_ota_get_state_partition(run, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY) {
        s_pending_verify = true;
        ESP_LOGW(TAG, "Imagen nueva pendiente de verificar (se valida al conectar con ThingsBoard)");
    }
    ESP_LOGI(TAG, "Ejecutando desde la particion %s", run->label);
}

void ota_mark_valid_if_pending()
{
    if (!s_pending_verify) return;
    if (esp_ota_mark_app_valid_cancel_rollback() == ESP_OK) {
        s_pending_verify = false;
        ESP_LOGW(TAG, "Imagen marcada como valida");
        tb_event("ota_ok", esp_app_get_description()->version);
    }
}

bool ota_in_progress() { return s_running; }

static void ota_task(void *)
{
    ESP_LOGW(TAG, "Descargando firmware...");
    tb_event("ota_start", s_url);
    esp_http_client_config_t hc = {};
    hc.url = s_url;
    hc.crt_bundle_attach = esp_crt_bundle_attach;
    hc.timeout_ms = 15000;
    hc.keep_alive_enable = true;
    hc.buffer_size = 4096;       // cabeceras grandes (redireccion de GitHub)
    hc.buffer_size_tx = 2048;
    esp_https_ota_config_t oc = {};
    oc.http_config = &hc;
    const esp_err_t r = esp_https_ota(&oc);
    if (r == ESP_OK) {
        tb_event("ota_downloaded", "reinicio");
        telegram_notify("OTA completada; reiniciando con el firmware nuevo.");
        vTaskDelay(pdMS_TO_TICKS(3000));
        esp_restart();
    }
    ESP_LOGE(TAG, "OTA fallida: %s", esp_err_to_name(r));
    tb_event("ota_error", esp_err_to_name(r));
    telegram_notify("OTA fallida; se mantiene el firmware actual.");
    s_running = false;
    vTaskDelete(nullptr);
}

esp_err_t ota_request(const char *url, char *msg, size_t n)
{
    if (s_running) { snprintf(msg, n, "OTA ya en curso"); return ESP_ERR_INVALID_STATE; }
    if (session_is_active()) { snprintf(msg, n, "rechazada: sesion activa"); return ESP_ERR_INVALID_STATE; }
    if (!url || strncmp(url, "https://", 8) != 0 || strlen(url) >= sizeof(s_url)) {
        snprintf(msg, n, "URL no valida (solo https)");
        return ESP_ERR_INVALID_ARG;
    }
    if (cfg_is_set(g_cfg.ota_url_prefix) && strncmp(url, g_cfg.ota_url_prefix, strlen(g_cfg.ota_url_prefix)) != 0) {
        snprintf(msg, n, "URL fuera de ota_url_prefix");
        return ESP_ERR_INVALID_ARG;
    }
    strlcpy(s_url, url, sizeof(s_url));
    s_running = true;
    if (xTaskCreate(ota_task, "ota", 8192, nullptr, 5, nullptr) != pdPASS) {
        s_running = false;
        snprintf(msg, n, "sin memoria");
        return ESP_ERR_NO_MEM;
    }
    snprintf(msg, n, "OTA iniciada");
    return ESP_OK;
}
