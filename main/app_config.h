// app_config.h - Fichero de configuracion externo (/spiffs/config.json)
#pragma once
#include <stddef.h>
#include "esp_err.h"

struct FatigueCfg {
    float w_rms, w_speed, w_reg;                 // dinamico (suman 1) - HIPOTESIS
    float w_mdf, w_stab;                         // isometrico (suman 1) - HIPOTESIS
    float k_rms, k_speed, k_cv, k_mdf, k_sd_deg; // cambio que satura cada componente
    float th_mod, th_high, th_recover;
    float recover_s, extreme_s, stale_s;
    int   high_confirm;
    int   notify_min_s;
};

struct AppConfig {
    char  device_name[32];
    char  wifi_ssid[33];
    char  wifi_pass[65];
    char  ap_pass[65];
    char  tb_host[64];
    int   tb_port;
    char  tb_token[64];
    char  tg_token[64];
    char  tg_chat_id[24];
    char  ota_url_prefix[128];
    int   publish_period_s;
    bool  simulate_emg;
    int   emg_ref_mv;
    float emg_oob_max_mv;
    float emg_min_rms_mv;
    int   imu_addr;
    char  imu_axis;
    int   imu_sign;
    float gyro_off_dps[3];
    float acc_off_g[3];
    float rep_low_deg, rep_high_deg, rep_hyst_deg, rep_min_s, rep_max_s;
    int   calib_s, ref_reps, ref_iso_s, max_session_s, idle_sleep_s, sleep_timer_wakeup_s;
    bool  buzzer_passive;
    FatigueCfg fat;
};

extern AppConfig g_cfg;   // solo lectura tras config_load(); los cambios se aplican al reiniciar

bool      cfg_is_set(const char *s);          // false si vacio o marcador "<...>"
esp_err_t config_mount();
esp_err_t config_load();
bool      config_has_wifi();
char     *config_get_masked_json();           // liberar con free()
esp_err_t config_save_json(const char *json, char *err, size_t errlen);
