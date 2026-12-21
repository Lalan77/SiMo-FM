// tb_mqtt.cpp - Telemetria con el contrato acordado, eventos, resumenes, atributos y RPC
#include "tb_mqtt.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/time.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "cJSON.h"
#include "esp_app_desc.h"
#include "esp_crt_bundle.h"
#include "esp_log.h"
#include "mqtt_client.h"
#include "app_config.h"
#include "ota.h"
#include "power.h"
#include "session.h"
#include "shared.h"

static const char *TAG = "TB";
static const char *T_TELEMETRY = "v1/devices/me/telemetry";
static const char *T_ATTRIBUTES = "v1/devices/me/attributes";
static const char *T_RPC_REQ = "v1/devices/me/rpc/request/";

static esp_mqtt_client_handle_t s_cli;
static char s_uri[96];
static volatile int s_sum_msg_id = -1;
static volatile bool s_auto_pub = true;

static float r2(float x) { return roundf(x * 100.0f) / 100.0f; }
static bool mqtt_up() { return (xEventGroupGetBits(g_evt) & EVT_MQTT_UP) != 0; }

// Con hora valida se envia {"ts": ms, "values": {...}}; si no, ThingsBoard pone la hora de llegada
static char *to_payload(cJSON *values)
{
    cJSON *root = values;
    if (xEventGroupGetBits(g_evt) & EVT_TIME_SYNC) {
        struct timeval tv;
        gettimeofday(&tv, nullptr);
        root = cJSON_CreateObject();
        cJSON_AddNumberToObject(root, "ts", (double)tv.tv_sec * 1000.0 + (double)(tv.tv_usec / 1000));
        cJSON_AddItemToObject(root, "values", values);
    }
    char *p = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    return p;
}

// Un dato ausente o invalido NO se publica (nunca se sustituye por 0)
static cJSON *telemetry_values(const Snapshot &s)
{
    cJSON *v = cJSON_CreateObject();
    cJSON_AddBoolToObject(v, "simulated", s.simulated);
    cJSON_AddBoolToObject(v, "imu_ok", s.imu.imu_ok);
    cJSON_AddBoolToObject(v, "emg_ok", s.emg.emg_ok);
    cJSON_AddStringToObject(v, "exercise_mode", mode_str(s.mode));
    cJSON_AddBoolToObject(v, "session_active", s.session_active);
    cJSON_AddStringToObject(v, "system_state", state_str(s.state));
    cJSON_AddBoolToObject(v, "buzzer_active", s.buzzer_active);
    if (s.session_active) {
        cJSON_AddStringToObject(v, "session_id", s.session_id);
        cJSON_AddNumberToObject(v, "session_duration_s", roundf(s.session_duration_s));
        cJSON_AddBoolToObject(v, "calibration_ok", s.calibration_ok);
        cJSON_AddNumberToObject(v, "repetitions", s.imu.reps);
        cJSON_AddBoolToObject(v, "fatigue_valid", s.fat.valid);
        if (s.fat.valid) cJSON_AddNumberToObject(v, "fatigue_score", roundf(s.fat.score));
        if (s.fat.level != FatLevel::NONE) cJSON_AddStringToObject(v, "fatigue_level", level_str(s.fat.level));
    }
    if (s.imu.imu_ok) {
        cJSON_AddNumberToObject(v, "tilt_deg", r2(s.imu.tilt_deg));
        cJSON_AddNumberToObject(v, "gyro_x_dps", r2(s.imu.gyro_dps[0]));
        cJSON_AddNumberToObject(v, "gyro_y_dps", r2(s.imu.gyro_dps[1]));
        cJSON_AddNumberToObject(v, "gyro_z_dps", r2(s.imu.gyro_dps[2]));
    }
    if (s.emg.seq > 0) cJSON_AddNumberToObject(v, "emg_quality", r2(s.emg.quality));
    if (s.emg.emg_ok) cJSON_AddNumberToObject(v, "emg_rms_mv", r2(s.emg.rms_mv));
    if (s.emg.mdf_valid) cJSON_AddNumberToObject(v, "emg_mdf_hz", roundf(s.emg.mdf_hz * 10) / 10);
    return v;
}

static void publish_attributes(bool sleeping, const char *reason, bool blocking)
{
    cJSON *a = cJSON_CreateObject();
    cJSON_AddStringToObject(a, "fw_version", esp_app_get_description()->version);
    cJSON_AddStringToObject(a, "device_name", g_cfg.device_name);
    cJSON_AddBoolToObject(a, "simulated_emg", g_cfg.simulate_emg);
    cJSON_AddBoolToObject(a, "sleeping", sleeping);
    if (sleeping) cJSON_AddStringToObject(a, "sleep_reason", reason);
    else cJSON_AddStringToObject(a, "wake_cause", power_wake_cause());
    cJSON_AddNumberToObject(a, "boot_count", power_boot_count());
    char *p = cJSON_PrintUnformatted(a);
    cJSON_Delete(a);
    if (!p) return;
    if (blocking) esp_mqtt_client_publish(s_cli, T_ATTRIBUTES, p, 0, 1, 0);
    else esp_mqtt_client_enqueue(s_cli, T_ATTRIBUTES, p, 0, 1, 0, true);
    cJSON_free(p);
}

void tb_event(const char *event, const char *detail)
{
    if (!s_cli) return;
    const Snapshot s = snap_copy();
    cJSON *v = cJSON_CreateObject();
    cJSON_AddStringToObject(v, "event", event);
    if (detail) cJSON_AddStringToObject(v, "event_detail", detail);
    if (s.session_id[0]) cJSON_AddStringToObject(v, "session_id", s.session_id);
    if (s.fat.level != FatLevel::NONE) cJSON_AddStringToObject(v, "fatigue_level", level_str(s.fat.level));
    cJSON_AddBoolToObject(v, "simulated", s.simulated);
    char *p = to_payload(v);
    if (p) {
        esp_mqtt_client_enqueue(s_cli, T_TELEMETRY, p, 0, 1, 0, true);   // no bloquea a quien llama
        cJSON_free(p);
    }
}

void tb_set_auto_publish(bool on) { s_auto_pub = on; }

bool tb_publish_values(cJSON *values)
{
    if (!s_cli || !mqtt_up()) { cJSON_Delete(values); return false; }
    char *p = to_payload(values);   // anade "ts" si hay hora SNTP y libera values
    if (!p) return false;
    const int id = esp_mqtt_client_enqueue(s_cli, T_TELEMETRY, p, 0, 0, 0, true);   // QoS 0, no bloquea
    cJSON_free(p);
    return id >= 0;
}

void tb_publish_summary(const char *json)
{
    if (!s_cli) return;
    cJSON *v = cJSON_Parse(json);
    if (!v) return;
    char *p = to_payload(v);
    if (p) {
        s_sum_msg_id = esp_mqtt_client_enqueue(s_cli, T_TELEMETRY, p, 0, 1, 0, true);
        cJSON_free(p);
    }
}

void tb_notify_sleep(const char *reason)
{
    if (s_cli && mqtt_up()) publish_attributes(true, reason, true);
}

static void handle_rpc(const char *topic, int tlen, const char *data, int dlen)
{
    const int plen = strlen(T_RPC_REQ);
    char req_id[16];
    snprintf(req_id, sizeof(req_id), "%.*s", tlen - plen, topic + plen);
    char *buf = strndup(data, dlen);
    cJSON *rq = buf ? cJSON_Parse(buf) : nullptr;
    free(buf);
    const cJSON *method = cJSON_GetObjectItemCaseSensitive(rq, "method");
    const cJSON *params = cJSON_GetObjectItemCaseSensitive(rq, "params");
    cJSON *resp = cJSON_CreateObject();

    if (!cJSON_IsString(method)) {
        cJSON_AddStringToObject(resp, "error", "sin metodo");
    } else if (strcmp(method->valuestring, "startSession") == 0) {
        const cJSON *md = cJSON_IsObject(params) ? cJSON_GetObjectItemCaseSensitive(params, "mode") : params;
        const bool iso = cJSON_IsString(md) && strcmp(md->valuestring, "isometric") == 0;
        session_post(iso ? Cmd::START_ISOMETRIC : Cmd::START_DYNAMIC, "thingsboard");
        cJSON_AddStringToObject(resp, "result", "inicio solicitado");
    } else if (strcmp(method->valuestring, "stopSession") == 0) {
        session_post(Cmd::STOP, "thingsboard");
        cJSON_AddStringToObject(resp, "result", "parada solicitada");
    } else if (strcmp(method->valuestring, "getState") == 0) {
        const Snapshot s = snap_copy();
        cJSON_AddStringToObject(resp, "system_state", state_str(s.state));
        cJSON_AddStringToObject(resp, "exercise_mode", mode_str(s.mode));
        cJSON_AddBoolToObject(resp, "session_active", s.session_active);
        cJSON_AddStringToObject(resp, "fw_version", esp_app_get_description()->version);
    } else if (strcmp(method->valuestring, "otaUpdate") == 0) {
        const cJSON *u = cJSON_IsObject(params) ? cJSON_GetObjectItemCaseSensitive(params, "url") : params;
        char msg[64];
        const esp_err_t e = ota_request(cJSON_IsString(u) ? u->valuestring : nullptr, msg, sizeof(msg));
        cJSON_AddStringToObject(resp, e == ESP_OK ? "result" : "error", msg);
    } else {
        cJSON_AddStringToObject(resp, "error", "metodo desconocido");
    }

    char rt[64];
    snprintf(rt, sizeof(rt), "v1/devices/me/rpc/response/%s", req_id);
    char *out = cJSON_PrintUnformatted(resp);
    if (out) {
        esp_mqtt_client_enqueue(s_cli, rt, out, 0, 1, 0, true);
        cJSON_free(out);
    }
    cJSON_Delete(resp);
    cJSON_Delete(rq);
}

static void on_mqtt(void *, esp_event_base_t, int32_t id, void *data)
{
    esp_mqtt_event_handle_t e = (esp_mqtt_event_handle_t)data;
    switch ((esp_mqtt_event_id_t)id) {
    case MQTT_EVENT_CONNECTED: {
        ESP_LOGI(TAG, "Conectado a ThingsBoard");
        xEventGroupSetBits(g_evt, EVT_MQTT_UP);
        esp_mqtt_client_subscribe(s_cli, "v1/devices/me/rpc/request/+", 1);
        publish_attributes(false, nullptr, false);
        ota_mark_valid_if_pending();   // la imagen nueva demuestra que alcanza la nube
        static char sum[1024];
        if (kv_get_str("pend_sum", sum, sizeof(sum)) == ESP_OK) {
            ESP_LOGI(TAG, "Reenviando resumen de sesion pendiente");
            tb_publish_summary(sum);
        }
        break;
    }
    case MQTT_EVENT_DISCONNECTED:
        xEventGroupClearBits(g_evt, EVT_MQTT_UP);
        ESP_LOGW(TAG, "Desconectado de ThingsBoard (reconexion automatica)");
        break;
    case MQTT_EVENT_PUBLISHED:
        if (e->msg_id == s_sum_msg_id) {
            kv_erase("pend_sum");
            s_sum_msg_id = -1;
            ESP_LOGI(TAG, "Resumen de sesion confirmado");
        }
        break;
    case MQTT_EVENT_DATA:
        if (e->topic_len > (int)strlen(T_RPC_REQ) && strncmp(e->topic, T_RPC_REQ, strlen(T_RPC_REQ)) == 0)
            handle_rpc(e->topic, e->topic_len, e->data, e->data_len);
        break;
    case MQTT_EVENT_ERROR:
        ESP_LOGW(TAG, "Error MQTT/TLS");
        break;
    default:
        break;
    }
}

// Publicacion periodica: periodo configurado en sesion; en espera, x6 (minimo 30 s) para ahorrar energia
static void tb_task(void *)
{
    int64_t last = 0;
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(500));
        if (!mqtt_up()) continue;
		if (!s_auto_pub) continue;
        const Snapshot s = snap_copy();
        int period = g_cfg.publish_period_s;
        if (!s.session_active) period = (period * 6 > 30) ? period * 6 : 30;
        if (now_us() - last < (int64_t)period * 1000000) continue;
        last = now_us();
        char *p = to_payload(telemetry_values(s));
        if (p) {
            esp_mqtt_client_publish(s_cli, T_TELEMETRY, p, 0, 0, 0);
            cJSON_free(p);
        }
    }
}

esp_err_t tb_start()
{
    if (!cfg_is_set(g_cfg.tb_token) || !cfg_is_set(g_cfg.tb_host)) {
        ESP_LOGW(TAG, "ThingsBoard sin configurar: desactivado");
        return ESP_ERR_INVALID_STATE;
    }
    snprintf(s_uri, sizeof(s_uri), "mqtts://%s:%d", g_cfg.tb_host, g_cfg.tb_port);
    esp_mqtt_client_config_t mc = {};
    mc.broker.address.uri = s_uri;
    mc.broker.verification.crt_bundle_attach = esp_crt_bundle_attach;   // TLS con validacion de certificado
    mc.credentials.username = g_cfg.tb_token;                           // token de acceso como usuario
    mc.session.keepalive = 30;
    mc.network.reconnect_timeout_ms = 10000;
    mc.buffer.size = 2048;
    mc.buffer.out_size = 2048;
    mc.task.stack_size = 6144;
    s_cli = esp_mqtt_client_init(&mc);
    if (!s_cli) return ESP_FAIL;
    esp_mqtt_client_register_event(s_cli, MQTT_EVENT_ANY, on_mqtt, nullptr);
    esp_mqtt_client_start(s_cli);
    return xTaskCreate(tb_task, "tb_pub", 4096, nullptr, 4, nullptr) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM;
}
