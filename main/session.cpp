// session.cpp - Estados: INICIALIZACION, ESPERA, SELECCION, CALIBRACION, MONITORIZACION,
// AVISO, FINALIZACION, ERROR y Deep-sleep por inactividad.
// Pulsadores (a GND, pull-up): GPIO32 corta = seleccionar/cambiar modo, larga = iniciar
// (o parar en sesion); GPIO33 = PARADA inmediata y despertar del Deep-sleep.
#include "session.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "cJSON.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "app_config.h"
#include "buzzer.h"
#include "emg.h"
#include "fatigue.h"
#include "imu.h"
#include "ota.h"
#include "power.h"
#include "shared.h"
#include "tb_mqtt.h"
#include "telegram.h"

static const char *TAG = "SESION";

#define PIN_BTN_CTRL     GPIO_NUM_32
#define PIN_BTN_STOP     GPIO_NUM_33
#define LOOP_MS          50
#define LONG_PRESS_MS    1500
#define SELECT_TIMEOUT_S 15
#define INIT_WAIT_S      3

enum NotifyKind { N_HIGH = 0, N_EXTREME, N_RECOVER, N_COUNT };

struct CmdMsg { Cmd cmd; char src[16]; };
struct Button { gpio_num_t pin; bool pressed; bool last_raw; bool long_fired; int64_t t_down; };

static QueueHandle_t s_q;
static volatile bool s_active;
static SysState s_st = SysState::INIT;
static ExMode s_mode = ExMode::DYNAMIC;
static int64_t s_t_state, s_t_activity, s_t_start;
static uint32_t s_emg_seq, s_rep_seq;
static int s_cal_win, s_cal_ok_win;
static FatLevel s_max_level;
static int s_alerts;
static FatigueOut s_last_fat;
static float s_last_rms, s_last_mdf;
static int64_t s_last_notify[N_COUNT];
static Button s_b1 = {PIN_BTN_CTRL, false, false, false, 0};
static Button s_b2 = {PIN_BTN_STOP, false, false, false, 0};

// Antirrebote por muestreo (dos lecturas iguales a 50 ms). 0 = nada, 1 = corta, 2 = larga
static int poll_button(Button &b)
{
    const bool raw = gpio_get_level(b.pin) == 0;
    int ev = 0;
    if (raw == b.last_raw && raw != b.pressed) {
        b.pressed = raw;
        if (raw) { b.t_down = now_us(); b.long_fired = false; }
        else if (!b.long_fired) ev = 1;
    }
    b.last_raw = raw;
    if (b.pressed && !b.long_fired && now_us() - b.t_down >= LONG_PRESS_MS * 1000LL) {
        b.long_fired = true;
        ev = 2;
    }
    return ev;
}

static void set_state(SysState s)
{
    if (s == s_st) return;
    ESP_LOGI(TAG, "%s -> %s", state_str(s_st), state_str(s));
    s_st = s;
    s_t_state = now_us();
    snap_lock();
    g_snap.state = s;
    snap_unlock();
}

// Evento a ThingsBoard siempre; Telegram con intervalo minimo por tipo (kind < 0: sin limite)
static void notify(int kind, const char *event, const char *text)
{
    tb_event(event, text);
    const int64_t t = now_us();
    if (kind >= 0) {
        if (s_last_notify[kind] && t - s_last_notify[kind] < (int64_t)g_cfg.fat.notify_min_s * 1000000) {
            ESP_LOGI(TAG, "Aviso '%s' no reenviado a Telegram (intervalo minimo)", event);
            return;
        }
        s_last_notify[kind] = t;
    }
    telegram_notify(text);
}

static void make_session_id(char *out, size_t n)
{
    if (xEventGroupGetBits(g_evt) & EVT_TIME_SYNC) {
        const time_t t = time(nullptr);
        struct tm tm;
        localtime_r(&t, &tm);
        strftime(out, n, "S%Y%m%d-%H%M%S", &tm);
    } else {
        snprintf(out, n, "B%lu-%llu", (unsigned long)power_boot_count(), (unsigned long long)(now_us() / 1000000));
    }
}

static void start_calibration(ExMode m, const char *src)
{
    if (ota_in_progress()) { ESP_LOGW(TAG, "OTA en curso: no se inicia sesion"); buzzer_play(Beep::ERROR); return; }
    s_mode = m;
    s_active = true;
    s_cal_win = s_cal_ok_win = 0;
    snap_lock();
    g_snap.mode = m;
    g_snap.session_active = true;
    make_session_id(g_snap.session_id, sizeof(g_snap.session_id));
    g_snap.calibration_ok = false;
    g_snap.fat = FatigueOut{};
    g_snap.stop_reason[0] = '\0';
    g_snap.session_start_us = now_us();
    g_snap.session_duration_s = 0;
    s_emg_seq = g_snap.emg.seq;
    snap_unlock();
    emg_set_sim_origin(0);
    imu_begin_calibration();
    power_session_lock(true);
    buzzer_play(Beep::ACK);
    set_state(SysState::CALIBRATION);
    ESP_LOGI(TAG, "Calibracion %s (origen: %s): mantener el brazo quieto y relajado %d s", mode_str(m), src, g_cfg.calib_s);
}

static void abort_session(const char *why)
{
    ESP_LOGW(TAG, "Sesion cancelada: %s", why);
    s_active = false;
    power_session_lock(false);
    emg_set_sim_origin(0);
    snap_lock();
    g_snap.session_active = false;
    strlcpy(g_snap.stop_reason, "cancelada", sizeof(g_snap.stop_reason));
    snap_unlock();
    buzzer_play(Beep::ERROR);
    tb_event("session_cancelled", why);
    set_state(SysState::IDLE);
    s_t_activity = now_us();
}

static void begin_monitoring()
{
    fatigue_reset(s_mode);
    imu_reset_session();
    s_t_start = now_us();
    emg_set_sim_origin(s_t_start);
    s_max_level = FatLevel::NONE;
    s_alerts = 0;
    s_last_fat = FatigueOut{};
    s_last_rms = s_last_mdf = 0;
    memset(s_last_notify, 0, sizeof(s_last_notify));
    snap_lock();
    g_snap.calibration_ok = true;
    g_snap.session_start_us = s_t_start;
    s_rep_seq = g_snap.imu.rep_seq;
    s_emg_seq = g_snap.emg.seq;
    const Snapshot s = g_snap;
    snap_unlock();
    buzzer_play(Beep::START);
    set_state(SysState::MONITORING);
    char txt[128];
    snprintf(txt, sizeof(txt), "Sesion %s iniciada (%s)%s.", s.session_id, mode_str(s_mode),
             s.simulated ? " [EMG SIMULADO]" : "");
    notify(-1, "session_start", txt);
}

static void end_calibration()
{
    float base = 0;
    const bool imu_ok = imu_end_calibration(&base);
    const bool emg_ok = s_cal_win >= 2 && s_cal_ok_win * 4 >= s_cal_win * 3;   // >= 75 % de ventanas validas
    if (imu_ok && emg_ok) { begin_monitoring(); return; }
    char why[80];
    snprintf(why, sizeof(why), "calibracion_invalida imu=%s emg=%d/%d", imu_ok ? "ok" : "fallo", s_cal_ok_win, s_cal_win);
    abort_session(why);
}

static void finish(const char *reason)
{
    set_state(SysState::FINISH);
    const Snapshot s = snap_copy();
    const float dur = (now_us() - s_t_start) / 1e6f;
    const FatigueRefs refs = fatigue_refs();

    cJSON *j = cJSON_CreateObject();
    cJSON_AddStringToObject(j, "session_id", s.session_id);
    cJSON_AddBoolToObject(j, "simulated", s.simulated);
    cJSON_AddStringToObject(j, "summary_mode", mode_str(s_mode));
    if (xEventGroupGetBits(g_evt) & EVT_TIME_SYNC) {
        char ts[24];
        const time_t st = time(nullptr) - (time_t)dur;
        struct tm tm;
        localtime_r(&st, &tm);
        strftime(ts, sizeof(ts), "%Y-%m-%d %H:%M:%S", &tm);
        cJSON_AddStringToObject(j, "summary_start", ts);
    }
    cJSON_AddNumberToObject(j, "summary_duration_s", roundf(dur));
    cJSON_AddNumberToObject(j, "summary_repetitions", s.imu.reps);
    if (refs.ready && refs.rms0_mv > 0) cJSON_AddNumberToObject(j, "summary_rms_ref_mv", roundf(refs.rms0_mv * 10) / 10);
    if (s_last_rms > 0) cJSON_AddNumberToObject(j, "summary_rms_end_mv", roundf(s_last_rms * 10) / 10);
    if (refs.ready && refs.mdf0_hz > 0) cJSON_AddNumberToObject(j, "summary_mdf_ref_hz", roundf(refs.mdf0_hz));
    if (s_last_mdf > 0) cJSON_AddNumberToObject(j, "summary_mdf_end_hz", roundf(s_last_mdf));
    if (s_last_fat.valid) {
        cJSON_AddNumberToObject(j, "summary_score_end", roundf(s_last_fat.score));
        cJSON_AddStringToObject(j, "summary_level_end", level_str(s_last_fat.level));
    }
    if (s_max_level != FatLevel::NONE) cJSON_AddStringToObject(j, "summary_level_max", level_str(s_max_level));
    cJSON_AddNumberToObject(j, "summary_alerts", s_alerts);
    cJSON_AddStringToObject(j, "summary_stop_reason", reason);
    char *p = cJSON_PrintUnformatted(j);
    cJSON_Delete(j);
    if (p) {
        kv_set_str("last_sum", p);
        kv_set_str("pend_sum", p);   // se borra cuando ThingsBoard confirma la recepcion (QoS 1)
        tb_publish_summary(p);
        cJSON_free(p);
    }
    char txt[200];
    snprintf(txt, sizeof(txt), "Sesion %s finalizada (%s): %.0f s, %lu repeticiones, nivel maximo %s%s.",
             s.session_id, reason, dur, (unsigned long)s.imu.reps, level_str(s_max_level),
             s.simulated ? " [EMG SIMULADO]" : "");
    telegram_notify(txt);
    tb_event("session_end", reason);

    buzzer_set_alarm(FatLevel::NONE);
    buzzer_play(Beep::END);
    emg_set_sim_origin(0);
    power_session_lock(false);
    s_active = false;
    snap_lock();
    g_snap.session_active = false;
    strlcpy(g_snap.stop_reason, reason, sizeof(g_snap.stop_reason));
    snap_unlock();
    set_state(SysState::IDLE);
    s_t_activity = now_us();
}

static void stop_any(const char *src)
{
    if (s_st == SysState::CALIBRATION) { imu_cancel_calibration(); abort_session("cancelada_por_usuario"); }
    else if (s_st == SysState::MONITORING || s_st == SysState::ALERT) finish(src);
}

static void handle_cmd(const CmdMsg &m)
{
    s_t_activity = now_us();
    switch (m.cmd) {
    case Cmd::START_DYNAMIC:
    case Cmd::START_ISOMETRIC:
        if (s_st == SysState::IDLE || s_st == SysState::SELECT)
            start_calibration(m.cmd == Cmd::START_ISOMETRIC ? ExMode::ISOMETRIC : ExMode::DYNAMIC, m.src);
        else
            ESP_LOGW(TAG, "Inicio ignorado en estado %s", state_str(s_st));
        break;
    case Cmd::STOP:
        stop_any(m.src);
        break;
    }
}

static void step_monitoring(const Snapshot &s, int64_t t)
{
    if (s.imu.rep_seq != s_rep_seq) {
        s_rep_seq = s.imu.rep_seq;
        fatigue_on_rep(s.imu, t);
    }
    if (s.emg.seq != s_emg_seq) {   // nueva evaluacion cada 2 s
        s_emg_seq = s.emg.seq;
        FatigueOut fo = {};
        const FatigueEvent ev = fatigue_update(s.emg, s.imu, t, &fo);
        snap_lock();
        g_snap.fat = fo;
        snap_unlock();
        if (fo.valid) s_last_fat = fo;
        if (s.emg.emg_ok) s_last_rms = s.emg.rms_mv;
        if (s.emg.mdf_valid) s_last_mdf = s.emg.mdf_hz;
        if ((int)fo.level > (int)s_max_level) s_max_level = fo.level;
        buzzer_set_alarm(fo.level);
        char txt[220];
        if (ev.entered_high) {
            s_alerts++;
            set_state(SysState::ALERT);
            snprintf(txt, sizeof(txt), "Aviso: nivel experimental ALTO (indice %.0f) en la sesion %s. "
                     "Indicador experimental, no diagnostico. Ante dolor o molestias, parar.", fo.score, s.session_id);
            notify(N_HIGH, "fatigue_high", txt);
        }
        if (ev.entered_extreme) {
            s_alerts++;
            snprintf(txt, sizeof(txt), "Aviso: nivel ALTO mantenido %.0f s (EXTREMO) en la sesion %s. "
                     "Se recomienda detener el ejercicio.", g_cfg.fat.extreme_s, s.session_id);
            notify(N_EXTREME, "fatigue_extreme", txt);
        }
        if (ev.recovered) {
            set_state(SysState::MONITORING);
            snprintf(txt, sizeof(txt), "Recuperacion: indice %.0f, nivel %s (sesion %s).", fo.score, level_str(fo.level), s.session_id);
            notify(N_RECOVER, "fatigue_recovered", txt);
        }
    }
    if (t - s_t_start >= (int64_t)g_cfg.max_session_s * 1000000) finish("tiempo_maximo");
}

static void session_task(void *)
{
    gpio_config_t io = {};
    io.pin_bit_mask = (1ULL << PIN_BTN_CTRL) | (1ULL << PIN_BTN_STOP);
    io.mode = GPIO_MODE_INPUT;
    io.pull_up_en = GPIO_PULLUP_ENABLE;
    io.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&io);
    s_t_state = s_t_activity = now_us();
    TickType_t wake = xTaskGetTickCount();

    while (true) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(LOOP_MS));
        const int64_t t = now_us();
        const int b1 = poll_button(s_b1);
        const int b2 = poll_button(s_b2);
        if (b1 || b2) s_t_activity = t;

        // La parada tiene prioridad sobre cualquier otra entrada
        if (s_active && (b2 != 0 || b1 == 2)) { stop_any(b2 ? "pulsador_parada" : "pulsador_largo"); continue; }

        CmdMsg m;
        while (xQueueReceive(s_q, &m, 0) == pdTRUE) handle_cmd(m);

        const Snapshot s = snap_copy();
        if (s_active) {
            snap_lock();
            g_snap.session_duration_s = (t - g_snap.session_start_us) / 1e6f;
            snap_unlock();
        }
        const float el = (t - s_t_state) / 1e6f;
        const bool may_sleep = g_cfg.idle_sleep_s > 0 && !ota_in_progress() &&
                               (t - s_t_activity) >= (int64_t)g_cfg.idle_sleep_s * 1000000;

        switch (s_st) {
        case SysState::INIT:
            if (s.imu.imu_ok) {
                set_state(SysState::IDLE);
            } else if (el >= INIT_WAIT_S) {
                set_state(SysState::ERROR);
                buzzer_play(Beep::ERROR);
                tb_event("sensor_error", "imu");
                telegram_notify("Error: MPU6050 no disponible (se reintenta).");
            }
            break;
        case SysState::ERROR:
            if (s.imu.imu_ok) { set_state(SysState::IDLE); tb_event("sensor_recovered", "imu"); }
            else if (may_sleep) power_deep_sleep("inactividad_en_error");
            break;
        case SysState::IDLE:
            if (b1 == 1) { set_state(SysState::SELECT); buzzer_play(s_mode == ExMode::DYNAMIC ? Beep::ACK : Beep::START); }
            else if (may_sleep) power_deep_sleep("inactividad");
            break;
        case SysState::SELECT:
            if (b1 == 1) {
                s_mode = (s_mode == ExMode::DYNAMIC) ? ExMode::ISOMETRIC : ExMode::DYNAMIC;
                snap_lock();
                g_snap.mode = s_mode;
                snap_unlock();
                buzzer_play(s_mode == ExMode::DYNAMIC ? Beep::ACK : Beep::START);   // 1 pitido dinamico, 2 isometrico
                ESP_LOGI(TAG, "Modo seleccionado: %s", mode_str(s_mode));
            } else if (b1 == 2) {
                start_calibration(s_mode, "pulsador");
            } else if (b2 != 0 || (t - s_t_activity) >= SELECT_TIMEOUT_S * 1000000LL) {
                set_state(SysState::IDLE);
            }
            break;
        case SysState::CALIBRATION:
            if (s.emg.seq != s_emg_seq) {
                s_emg_seq = s.emg.seq;
                s_cal_win++;
                if (s.emg.emg_ok) s_cal_ok_win++;
            }
            if (el >= g_cfg.calib_s) end_calibration();
            break;
        case SysState::MONITORING:
        case SysState::ALERT:
            step_monitoring(s, t);
            break;
        default:
            break;
        }
    }
}

esp_err_t session_start_task()
{
    s_q = xQueueCreate(8, sizeof(CmdMsg));
    if (!s_q) return ESP_ERR_NO_MEM;
    return xTaskCreate(session_task, "session", 6144, nullptr, 5, nullptr) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM;
}

void session_post(Cmd c, const char *src)
{
    if (!s_q) return;
    CmdMsg m = {};
    m.cmd = c;
    strlcpy(m.src, src, sizeof(m.src));
    xQueueSend(s_q, &m, 0);
}

bool session_is_active() { return s_active; }
