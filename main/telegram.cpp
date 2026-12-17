// telegram.cpp - Long polling a la Bot API por HTTPS (certificado validado).
// Solo atiende al chat autorizado (tg_chat_id). Comandos: /estado, /ultima_sesion, /parar.
// No permite iniciar sesiones en remoto: el inicio se hace en el dispositivo o en el dashboard.
#include "telegram.h"
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "cJSON.h"
#include "esp_crt_bundle.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "app_config.h"
#include "session.h"
#include "shared.h"

static const char *TAG = "TELEGRAM";
#define POLL_S   10        // los avisos salen con un retraso maximo de ~POLL_S
#define RESP_MAX 6144

static QueueHandle_t s_q;
static esp_http_client_handle_t s_http;
static char *s_resp;
static int s_resp_len;
static bool s_overflow;
static long long s_offset;

static esp_err_t on_http(esp_http_client_event_t *e)
{
    if (e->event_id == HTTP_EVENT_ON_DATA && e->data_len > 0) {
        if (s_resp_len + e->data_len < RESP_MAX) {
            memcpy(s_resp + s_resp_len, e->data, e->data_len);
            s_resp_len += e->data_len;
            s_resp[s_resp_len] = '\0';
        } else {
            s_overflow = true;
        }
    }
    return ESP_OK;
}

// El token va en la URL: no se imprime nunca
static int api(const char *path, const char *json_body)
{
    char url[200];
    snprintf(url, sizeof(url), "https://api.telegram.org/bot%s/%s", g_cfg.tg_token, path);
    if (!s_http) {
        esp_http_client_config_t hc = {};
        hc.url = url;
        hc.crt_bundle_attach = esp_crt_bundle_attach;
        hc.event_handler = on_http;
        hc.timeout_ms = (POLL_S + 10) * 1000;
        hc.keep_alive_enable = true;
        s_http = esp_http_client_init(&hc);
        if (!s_http) return -1;
    } else {
        esp_http_client_set_url(s_http, url);
    }
    s_resp_len = 0;
    s_resp[0] = '\0';
    s_overflow = false;
    if (json_body) {
        esp_http_client_set_method(s_http, HTTP_METHOD_POST);
        esp_http_client_set_header(s_http, "Content-Type", "application/json");
        esp_http_client_set_post_field(s_http, json_body, strlen(json_body));
    } else {
        esp_http_client_set_method(s_http, HTTP_METHOD_GET);
        esp_http_client_delete_header(s_http, "Content-Type");
        esp_http_client_set_post_field(s_http, nullptr, 0);
    }
    const esp_err_t r = esp_http_client_perform(s_http);
    if (r != ESP_OK) {
        ESP_LOGW(TAG, "Fallo HTTP: %s", esp_err_to_name(r));
        esp_http_client_cleanup(s_http);
        s_http = nullptr;
        return -1;
    }
    return esp_http_client_get_status_code(s_http);
}

static void send_text(const char *text)
{
    cJSON *b = cJSON_CreateObject();
    cJSON_AddStringToObject(b, "chat_id", g_cfg.tg_chat_id);
    cJSON_AddStringToObject(b, "text", text);
    char *p = cJSON_PrintUnformatted(b);
    cJSON_Delete(b);
    if (!p) return;
    const int st = api("sendMessage", p);
    cJSON_free(p);
    if (st != 200) ESP_LOGW(TAG, "sendMessage -> %d", st);
}

static void app(char *o, size_t n, const char *fmt, ...)
{
    const size_t l = strlen(o);
    if (l + 1 >= n) return;
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(o + l, n - l, fmt, ap);
    va_end(ap);
}

static void reply_estado()
{
    const Snapshot s = snap_copy();
    char o[512] = "";
    app(o, sizeof(o), "SiMo-FM%s\nEstado: %s\nModo: %s\n", s.simulated ? " [EMG SIMULADO]" : "",
        state_str(s.state), mode_str(s.mode));
    if (s.session_active)
        app(o, sizeof(o), "Sesion: %s (%.0f s)\nRepeticiones: %lu\n", s.session_id, s.session_duration_s,
            (unsigned long)s.imu.reps);
    else
        app(o, sizeof(o), "Sesion: ninguna\n");
    app(o, sizeof(o), "IMU: %s | EMG: %s\n", s.imu.imu_ok ? "OK" : "FALLO", s.emg.emg_ok ? "OK" : "no valido");
    if (s.emg.emg_ok) app(o, sizeof(o), "EMG RMS: %.1f mV (salida del sensor)\n", s.emg.rms_mv);
    if (s.emg.mdf_valid) app(o, sizeof(o), "MDF: %.0f Hz\n", s.emg.mdf_hz);
    if (s.fat.valid) app(o, sizeof(o), "Indice experimental: %.0f/100 (%s)\n", s.fat.score, level_str(s.fat.level));
    else if (s.session_active) app(o, sizeof(o), "Indice experimental: sin datos validos\n");
    app(o, sizeof(o), "Indicador experimental; no es un diagnostico.");
    send_text(o);
}

static void reply_ultima()
{
    char buf[1024];
    if (kv_get_str("last_sum", buf, sizeof(buf)) != ESP_OK) { send_text("No hay sesiones guardadas."); return; }
    cJSON *j = cJSON_Parse(buf);
    char o[768] = "Ultima sesion:\n";
    const cJSON *it;
    cJSON_ArrayForEach(it, j) {
        if (cJSON_IsString(it)) app(o, sizeof(o), "%s: %s\n", it->string, it->valuestring);
        else if (cJSON_IsNumber(it)) app(o, sizeof(o), "%s: %g\n", it->string, it->valuedouble);
        else if (cJSON_IsBool(it)) app(o, sizeof(o), "%s: %s\n", it->string, cJSON_IsTrue(it) ? "si" : "no");
    }
    cJSON_Delete(j);
    send_text(o);
}

static void handle_command(const char *t)
{
    if (strncmp(t, "/estado", 7) == 0) {
        reply_estado();
    } else if (strncmp(t, "/ultima_sesion", 14) == 0) {
        reply_ultima();
    } else if (strncmp(t, "/parar", 6) == 0) {
        session_post(Cmd::STOP, "telegram");
        send_text("Parada solicitada.");
    } else {
        send_text("Comandos: /estado, /ultima_sesion, /parar");
    }
}

static void process_updates(bool execute)
{
    cJSON *r = cJSON_Parse(s_resp);
    const cJSON *res = cJSON_GetObjectItemCaseSensitive(r, "result");
    const cJSON *u;
    cJSON_ArrayForEach(u, res) {
        const cJSON *id = cJSON_GetObjectItemCaseSensitive(u, "update_id");
        if (cJSON_IsNumber(id)) s_offset = (long long)id->valuedouble + 1;
        if (!execute) continue;
        const cJSON *msg = cJSON_GetObjectItemCaseSensitive(u, "message");
        const cJSON *chat = cJSON_GetObjectItemCaseSensitive(msg, "chat");
        const cJSON *cid = cJSON_GetObjectItemCaseSensitive(chat, "id");
        const cJSON *txt = cJSON_GetObjectItemCaseSensitive(msg, "text");
        if (!cJSON_IsNumber(cid) || !cJSON_IsString(txt)) continue;
        char cid_s[24];
        snprintf(cid_s, sizeof(cid_s), "%lld", (long long)cid->valuedouble);
        if (strcmp(cid_s, g_cfg.tg_chat_id) != 0) {
            ESP_LOGW(TAG, "Mensaje de un chat no autorizado ignorado");
            continue;
        }
        handle_command(txt->valuestring);
    }
    cJSON_Delete(r);
}

static void tg_task(void *)
{
    xEventGroupWaitBits(g_evt, EVT_WIFI_UP, pdFALSE, pdTRUE, portMAX_DELAY);
    if (api("getUpdates?offset=-1&timeout=0", nullptr) == 200) process_updates(false);   // ignora mensajes antiguos
    send_text("SiMo-FM conectado. Comandos: /estado, /ultima_sesion, /parar");
    char path[96];
    while (true) {
        xEventGroupWaitBits(g_evt, EVT_WIFI_UP, pdFALSE, pdTRUE, portMAX_DELAY);
        char *m;
        while (xQueueReceive(s_q, &m, 0) == pdTRUE) {
            send_text(m);
            free(m);
            vTaskDelay(pdMS_TO_TICKS(1100));   // limite de envio de la API
        }
        snprintf(path, sizeof(path), "getUpdates?timeout=%d&limit=5&offset=%lld", POLL_S, s_offset);
        const int st = api(path, nullptr);
        if (st == 200 && !s_overflow) {
            process_updates(true);
        } else {
            if (st != 200) ESP_LOGW(TAG, "getUpdates -> %d", st);
            vTaskDelay(pdMS_TO_TICKS(5000));
        }
    }
}

esp_err_t telegram_start()
{
    if (!cfg_is_set(g_cfg.tg_token) || !cfg_is_set(g_cfg.tg_chat_id)) {
        ESP_LOGW(TAG, "Telegram sin configurar: desactivado");
        return ESP_ERR_INVALID_STATE;
    }
    s_resp = (char *)malloc(RESP_MAX);
    s_q = xQueueCreate(8, sizeof(char *));
    if (!s_resp || !s_q) return ESP_ERR_NO_MEM;
    return xTaskCreate(tg_task, "telegram", 8192, nullptr, 3, nullptr) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM;
}

void telegram_notify(const char *text)
{
    if (!s_q) return;
    char *c = strdup(text);
    if (c && xQueueSend(s_q, &c, 0) != pdTRUE) free(c);
}
