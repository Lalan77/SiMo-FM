// app_config.cpp - Carga, validacion y guardado del fichero de configuracion
#include "app_config.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "sdkconfig.h"
#include "cJSON.h"
#include "esp_log.h"
#include "esp_spiffs.h"

static const char *TAG = "CONFIG";
static const char *CFG_PATH = "/spiffs/config.json";
static const char *TMP_PATH = "/spiffs/config.tmp";
static const char *MASK = "***";
static const char *const SECRET_KEYS[] = {"wifi_pass", "ap_pass", "tb_token", "tg_token"};

// Plantilla incrustada en el binario (data/config.example.json)
extern const char cfg_example_start[] asm("_binary_config_example_json_start");

AppConfig g_cfg;

bool cfg_is_set(const char *s) { return s != nullptr && s[0] != '\0' && s[0] != '<'; }

static void set_defaults(AppConfig &c)
{
    memset(&c, 0, sizeof(c));
    strlcpy(c.device_name, "SiMo-FM-ESP32-01", sizeof(c.device_name));
    strlcpy(c.tb_host, "mqtt.thingsboard.cloud", sizeof(c.tb_host));
    c.tb_port = 8883;
    c.publish_period_s = 5;
    c.simulate_emg = false;        // seguridad: sin contacto corporal hasta validar
    c.emg_ref_mv = 1500;
    c.emg_oob_max_mv = 450.0f;    // PROVISIONAL, a validar en banco
    c.emg_min_rms_mv = 60.0f;     // PROVISIONAL (ruido en corto medido: 3-4 mV)
    c.imu_addr = 0x68;
    c.imu_axis = 'x';
    c.imu_sign = 1;
    c.rep_low_deg = 20.0f;
    c.rep_high_deg = 70.0f;
    c.rep_hyst_deg = 5.0f;
    c.rep_min_s = 1.0f;
    c.rep_max_s = 8.0f;
    c.calib_s = 8;
    c.ref_reps = 3;
    c.ref_iso_s = 8;
    c.max_session_s = 900;
    c.idle_sleep_s = 300;
    c.sleep_timer_wakeup_s = 0;
    c.buzzer_passive = false;
    FatigueCfg &f = c.fat;
    f.w_rms = 0.40f; f.w_speed = 0.35f; f.w_reg = 0.25f;
    f.w_mdf = 0.70f; f.w_stab = 0.30f;
    f.k_rms = 0.50f; f.k_speed = 0.30f; f.k_cv = 0.15f; f.k_mdf = 0.20f; f.k_sd_deg = 5.0f;
    f.th_mod = 35; f.th_high = 70; f.th_recover = 60;
    f.recover_s = 20; f.extreme_s = 120; f.stale_s = 15;
    f.high_confirm = 2; f.notify_min_s = 300;
}

static void rd(const cJSON *o, const char *k, char *dst, size_t n)
{
    const cJSON *it = cJSON_GetObjectItemCaseSensitive(o, k);
    if (cJSON_IsString(it) && it->valuestring) strlcpy(dst, it->valuestring, n);
}
static void rd(const cJSON *o, const char *k, int &dst)
{
    const cJSON *it = cJSON_GetObjectItemCaseSensitive(o, k);
    if (cJSON_IsNumber(it)) dst = (int)it->valuedouble;
}
static void rd(const cJSON *o, const char *k, float &dst)
{
    const cJSON *it = cJSON_GetObjectItemCaseSensitive(o, k);
    if (cJSON_IsNumber(it)) dst = (float)it->valuedouble;
}
static void rd(const cJSON *o, const char *k, bool &dst)
{
    const cJSON *it = cJSON_GetObjectItemCaseSensitive(o, k);
    if (cJSON_IsBool(it)) dst = cJSON_IsTrue(it);
}
static void rd3(const cJSON *o, const char *k, float *dst)
{
    const cJSON *a = cJSON_GetObjectItemCaseSensitive(o, k);
    if (!cJSON_IsArray(a) || cJSON_GetArraySize(a) != 3) return;
    for (int i = 0; i < 3; i++) {
        const cJSON *v = cJSON_GetArrayItem(a, i);
        if (cJSON_IsNumber(v)) dst[i] = (float)v->valuedouble;
    }
}

#define RD_STR(k) rd(r, #k, c.k, sizeof(c.k))
#define RD(k)     rd(r, #k, c.k)
#define RDF(k)    rd(f, #k, c.fat.k)

static void parse(const cJSON *r, AppConfig &c)
{
    RD_STR(device_name); RD_STR(wifi_ssid); RD_STR(wifi_pass); RD_STR(ap_pass);
    RD_STR(tb_host); RD(tb_port); RD_STR(tb_token); RD_STR(tg_token); RD_STR(ota_url_prefix);
    const cJSON *cid = cJSON_GetObjectItemCaseSensitive(r, "tg_chat_id");
    if (cJSON_IsNumber(cid)) snprintf(c.tg_chat_id, sizeof(c.tg_chat_id), "%lld", (long long)cid->valuedouble);
    else RD_STR(tg_chat_id);
    RD(publish_period_s); RD(simulate_emg); RD(emg_ref_mv); RD(emg_oob_max_mv); RD(emg_min_rms_mv);
    RD(imu_addr); RD(imu_sign);
    char axis[4] = "";
    rd(r, "imu_axis", axis, sizeof(axis));
    if (axis[0]) c.imu_axis = axis[0];
    rd3(r, "gyro_off_dps", c.gyro_off_dps);
    rd3(r, "acc_off_g", c.acc_off_g);
    RD(rep_low_deg); RD(rep_high_deg); RD(rep_hyst_deg); RD(rep_min_s); RD(rep_max_s);
    RD(calib_s); RD(ref_reps); RD(ref_iso_s); RD(max_session_s); RD(idle_sleep_s);
    RD(sleep_timer_wakeup_s); RD(buzzer_passive);
    const cJSON *f = cJSON_GetObjectItemCaseSensitive(r, "fatigue");
    if (cJSON_IsObject(f)) {
        RDF(w_rms); RDF(w_speed); RDF(w_reg); RDF(w_mdf); RDF(w_stab);
        RDF(k_rms); RDF(k_speed); RDF(k_cv); RDF(k_mdf); RDF(k_sd_deg);
        RDF(th_mod); RDF(th_high); RDF(th_recover);
        RDF(recover_s); RDF(extreme_s); RDF(stale_s);
        RDF(high_confirm); RDF(notify_min_s);
    }
}

#define REQ(cond, msg) do { if (!(cond)) { snprintf(err, n, "%s", msg); return false; } } while (0)

static bool validate(const AppConfig &c, char *err, size_t n)
{
    REQ(c.tb_port > 0 && c.tb_port < 65536, "tb_port fuera de rango");
    REQ(c.publish_period_s >= 1 && c.publish_period_s <= 3600, "publish_period_s: 1-3600");
    REQ(c.emg_ref_mv >= 500 && c.emg_ref_mv <= 2500, "emg_ref_mv: 500-2500");
    REQ(c.emg_oob_max_mv > 0 && c.emg_min_rms_mv > 0, "umbrales EMG deben ser > 0");
    REQ(c.imu_addr == 0x68 || c.imu_addr == 0x69, "imu_addr: 104 (0x68) o 105 (0x69)");
    REQ(c.imu_axis == 'x' || c.imu_axis == 'y', "imu_axis: \"x\" o \"y\"");
    REQ(c.imu_sign == 1 || c.imu_sign == -1, "imu_sign: 1 o -1");
    REQ(c.rep_hyst_deg >= 0 && c.rep_high_deg - c.rep_low_deg > 2 * c.rep_hyst_deg,
        "rep_high_deg - rep_low_deg debe superar 2*rep_hyst_deg");
    REQ(c.rep_min_s > 0 && c.rep_max_s > c.rep_min_s, "rep_min_s / rep_max_s no validos");
    REQ(c.calib_s >= 3 && c.calib_s <= 60, "calib_s: 3-60");
    REQ(c.ref_reps >= 2 && c.ref_reps <= 8, "ref_reps: 2-8");
    REQ(c.ref_iso_s >= 4 && c.ref_iso_s <= 60, "ref_iso_s: 4-60");
    REQ(c.max_session_s >= 30 && c.max_session_s <= 7200, "max_session_s: 30-7200");
    REQ(c.idle_sleep_s == 0 || c.idle_sleep_s >= 30, "idle_sleep_s: 0 (desactivado) o >= 30");
    REQ(c.sleep_timer_wakeup_s >= 0, "sleep_timer_wakeup_s >= 0");
    REQ(!cfg_is_set(c.wifi_pass) || strlen(c.wifi_pass) >= 8, "wifi_pass: minimo 8 caracteres");
    REQ(!cfg_is_set(c.ap_pass) || strlen(c.ap_pass) >= 8, "ap_pass: minimo 8 caracteres");
    const FatigueCfg &f = c.fat;
    REQ(f.w_rms >= 0 && f.w_speed >= 0 && f.w_reg >= 0 && f.w_mdf >= 0 && f.w_stab >= 0, "pesos >= 0");
    REQ(fabsf(f.w_rms + f.w_speed + f.w_reg - 1.0f) < 0.01f, "w_rms + w_speed + w_reg debe ser 1");
    REQ(fabsf(f.w_mdf + f.w_stab - 1.0f) < 0.01f, "w_mdf + w_stab debe ser 1");
    REQ(f.k_rms > 0 && f.k_speed > 0 && f.k_cv > 0 && f.k_mdf > 0 && f.k_sd_deg > 0, "k_* deben ser > 0");
    REQ(f.th_mod > 0 && f.th_mod < f.th_high && f.th_high <= 100, "0 < th_mod < th_high <= 100");
    REQ(f.th_recover < f.th_high, "th_recover < th_high");
    REQ(f.recover_s > 0 && f.extreme_s > 0 && f.stale_s > 0, "tiempos de nivel > 0");
    REQ(f.high_confirm >= 1 && f.notify_min_s >= 0, "high_confirm >= 1 y notify_min_s >= 0");
    return true;
}

static char *read_file(const char *path)
{
    FILE *f = fopen(path, "r");
    if (!f) return nullptr;
    fseek(f, 0, SEEK_END);
    const long n = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (n <= 0 || n > 8192) { fclose(f); return nullptr; }
    char *b = (char *)malloc(n + 1);
    if (!b) { fclose(f); return nullptr; }
    const size_t got = fread(b, 1, n, f);
    fclose(f);
    b[got] = '\0';
    return b;
}

static void apply_menuconfig_wifi(AppConfig &c)
{
    if (CONFIG_ESP_WIFI_SSID[0] == '\0') return;
#if defined(CONFIG_SIMOFM_WIFI_MENUCONFIG_FIRST)
    const bool force = true;
#else
    const bool force = false;
#endif
    if (force || !cfg_is_set(c.wifi_ssid)) {
        strlcpy(c.wifi_ssid, CONFIG_ESP_WIFI_SSID, sizeof(c.wifi_ssid));
        strlcpy(c.wifi_pass, CONFIG_ESP_WIFI_PASSWORD, sizeof(c.wifi_pass));
        ESP_LOGI(TAG, "WiFi tomado de menuconfig (SSID '%s')", c.wifi_ssid);
    }
}

esp_err_t config_mount()
{
    esp_vfs_spiffs_conf_t conf = {};
    conf.base_path = "/spiffs";
    conf.partition_label = "storage";
    conf.max_files = 4;
    conf.format_if_mount_failed = true;   // solo si la particion no tiene SPIFFS valido
    const esp_err_t r = esp_vfs_spiffs_register(&conf);
    if (r != ESP_OK) ESP_LOGE(TAG, "No se pudo montar SPIFFS: %s", esp_err_to_name(r));
    return r;
}

esp_err_t config_load()
{
    set_defaults(g_cfg);
    char *txt = read_file(CFG_PATH);
    if (!txt) {
        ESP_LOGW(TAG, "%s no existe: se abrira el portal de configuracion", CFG_PATH);
        return ESP_ERR_NOT_FOUND;
    }
    cJSON *root = cJSON_Parse(txt);
    free(txt);
    if (!cJSON_IsObject(root)) {
        cJSON_Delete(root);
        ESP_LOGE(TAG, "config.json no es JSON valido");
        return ESP_ERR_INVALID_ARG;
    }
    AppConfig tmp;
    set_defaults(tmp);
    parse(root, tmp);
    cJSON_Delete(root);
    char err[96];
    if (!validate(tmp, err, sizeof(err))) {
        ESP_LOGE(TAG, "config.json rechazado: %s", err);
        return ESP_ERR_INVALID_ARG;
    }
	apply_menuconfig_wifi(tmp);
    g_cfg = tmp;
    ESP_LOGI(TAG, "Configuracion cargada: %s | EMG %s | publicacion %d s", g_cfg.device_name,
             g_cfg.simulate_emg ? "SIMULADO" : "real", g_cfg.publish_period_s);
    return ESP_OK;
}

bool config_has_wifi() { return cfg_is_set(g_cfg.wifi_ssid); }

char *config_get_masked_json()
{
    char *txt = read_file(CFG_PATH);
    cJSON *root = cJSON_Parse(txt ? txt : cfg_example_start);
    free(txt);
    if (!root) return strdup(cfg_example_start);
    for (const char *k : SECRET_KEYS) {
        const cJSON *it = cJSON_GetObjectItemCaseSensitive(root, k);
        if (cJSON_IsString(it) && cfg_is_set(it->valuestring))
            cJSON_ReplaceItemInObjectCaseSensitive(root, k, cJSON_CreateString(MASK));
    }
    char *out = cJSON_Print(root);
    cJSON_Delete(root);
    return out;
}

esp_err_t config_save_json(const char *json, char *err, size_t n)
{
    cJSON *root = cJSON_Parse(json);
    if (!cJSON_IsObject(root)) {
        cJSON_Delete(root);
        snprintf(err, n, "JSON no valido");
        return ESP_ERR_INVALID_ARG;
    }
    // Un secreto enviado como "***" conserva el valor guardado
    char *cur = read_file(CFG_PATH);
    cJSON *old = cur ? cJSON_Parse(cur) : nullptr;
    free(cur);
    for (const char *k : SECRET_KEYS) {
        const cJSON *it = cJSON_GetObjectItemCaseSensitive(root, k);
        if (cJSON_IsString(it) && strcmp(it->valuestring, MASK) == 0) {
            const cJSON *o = cJSON_GetObjectItemCaseSensitive(old, k);
            cJSON_ReplaceItemInObjectCaseSensitive(root, k, cJSON_CreateString(cJSON_IsString(o) ? o->valuestring : ""));
        }
    }
    cJSON_Delete(old);

    AppConfig tmp;
    set_defaults(tmp);
    parse(root, tmp);
    if (!validate(tmp, err, n)) { cJSON_Delete(root); return ESP_ERR_INVALID_ARG; }

    char *out = cJSON_Print(root);
    cJSON_Delete(root);
    if (!out) { snprintf(err, n, "sin memoria"); return ESP_ERR_NO_MEM; }
    FILE *f = fopen(TMP_PATH, "w");
    if (!f) { free(out); snprintf(err, n, "no se puede escribir en SPIFFS"); return ESP_FAIL; }
    const size_t len = strlen(out);
    const bool ok = fwrite(out, 1, len, f) == len;
    fclose(f);
    free(out);
    if (!ok) { unlink(TMP_PATH); snprintf(err, n, "escritura incompleta"); return ESP_FAIL; }
    unlink(CFG_PATH);
    if (rename(TMP_PATH, CFG_PATH) != 0) { snprintf(err, n, "no se pudo renombrar"); return ESP_FAIL; }
    ESP_LOGI(TAG, "config.json actualizado");
    return ESP_OK;
}
