// fatigue.cpp - Pesos y escalas del fichero de configuracion: HIPOTESIS no validadas.
#include "fatigue.h"
#include <math.h>
#include "esp_log.h"
#include "app_config.h"

static const char *TAG = "FATIGA";
#define HIST 8

static ExMode s_mode;
static bool s_ready;
static int64_t s_t0, s_last_eval, s_last_rep_t;
static double a_rms, a_mdf, a_sd;
static int n_rms, n_mdf, n_sd;
static float s_rms0, s_mdf0, s_sd0, s_v0, s_cv0;
static float s_rms_ema;
static bool s_ema_init;
static float s_dur[HIST], s_v[HIST];
static int s_nrep;
static FatLevel s_lvl;
static int s_high_cnt;
static int64_t s_high_since, s_low_since;

static float clamp01(float x) { return x < 0 ? 0 : (x > 1 ? 1 : x); }

void fatigue_reset(ExMode m)
{
    s_mode = m;
    s_ready = false;
    s_t0 = now_us();
    s_last_eval = s_last_rep_t = 0;
    a_rms = a_mdf = a_sd = 0;
    n_rms = n_mdf = n_sd = 0;
    s_rms0 = s_mdf0 = s_sd0 = s_v0 = s_cv0 = 0;
    s_rms_ema = 0;
    s_ema_init = false;
    s_nrep = 0;
    s_lvl = FatLevel::NONE;
    s_high_cnt = 0;
    s_high_since = s_low_since = 0;
}

// Media de velocidad y coeficiente de variacion de la duracion de las ultimas n repeticiones
static void last_n_stats(int n, float *mean_v, float *cv_dur)
{
    double sv = 0, sd = 0, sd2 = 0;
    for (int i = 0; i < n; i++) {
        const int k = (s_nrep - 1 - i) % HIST;
        sv += s_v[k];
        sd += s_dur[k];
        sd2 += (double)s_dur[k] * s_dur[k];
    }
    const double md = sd / n;
    *mean_v = (float)(sv / n);
    *cv_dur = md > 0 ? (float)(sqrt(fmax(0.0, sd2 / n - md * md)) / md) : 0.0f;
}

void fatigue_on_rep(const ImuFeatures &im, int64_t t)
{
    if (s_mode != ExMode::DYNAMIC) return;
    const int k = s_nrep % HIST;
    s_dur[k] = im.last_rep_s;
    s_v[k] = im.last_rep_speed_dps;
    s_nrep++;
    s_last_rep_t = t;
    if (s_nrep == g_cfg.ref_reps) {
        last_n_stats(s_nrep, &s_v0, &s_cv0);
        ESP_LOGI(TAG, "Referencia de movimiento: v0=%.1f deg/s cv0=%.3f", s_v0, s_cv0);
    }
}

static FatigueEvent update_level(bool valid, float score, int64_t t)
{
    const FatigueCfg &c = g_cfg.fat;
    FatigueEvent ev = {};
    const bool alarm = (s_lvl == FatLevel::ALTO || s_lvl == FatLevel::EXTREMO);
    if (!valid) {
        // Evaluacion no valida: no confirma ni recupera, y su tiempo no cuenta para EXTREMO
        s_high_cnt = 0;
        s_low_since = 0;
        if (alarm && s_last_eval) s_high_since += t - s_last_eval;
        return ev;
    }
    if (!alarm) {
        if (score >= c.th_high) {
            if (++s_high_cnt >= c.high_confirm) {
                s_lvl = FatLevel::ALTO;
                s_high_since = t;
                s_low_since = 0;
                ev.entered_high = true;
            } else {
                s_lvl = FatLevel::MODERADO;
            }
        } else {
            s_high_cnt = 0;
            s_lvl = score < c.th_mod ? FatLevel::BAJO : FatLevel::MODERADO;
        }
        return ev;
    }
    if (score < c.th_recover) {
        if (!s_low_since) s_low_since = t;
        if (t - s_low_since >= (int64_t)(c.recover_s * 1e6f)) {
            s_lvl = score < c.th_mod ? FatLevel::BAJO : FatLevel::MODERADO;
            s_high_cnt = 0;
            s_low_since = 0;
            ev.recovered = true;
            return ev;
        }
    } else {
        s_low_since = 0;
    }
    if (s_lvl == FatLevel::ALTO && t - s_high_since >= (int64_t)(c.extreme_s * 1e6f)) {
        s_lvl = FatLevel::EXTREMO;
        ev.entered_extreme = true;
    }
    return ev;
}

FatigueEvent fatigue_update(const EmgFeatures &e, const ImuFeatures &im, int64_t t, FatigueOut *out)
{
    const FatigueCfg &c = g_cfg.fat;
    const bool emg_act = e.emg_ok && e.rms_mv >= g_cfg.emg_min_rms_mv;   // ventana valida y con actividad
    FatigueEvent ev = {};
    out->valid = false;
    out->score = 0;

    // Fase de referencia (no se evalua): referencias congeladas para el resto de la sesion
    if (!s_ready) {
        if (emg_act) { a_rms += e.rms_mv; n_rms++; }
        if (s_mode == ExMode::DYNAMIC) {
            if (s_nrep >= g_cfg.ref_reps && n_rms >= 1) { s_rms0 = a_rms / n_rms; s_ready = true; }
        } else {
            if (emg_act && e.mdf_valid) { a_mdf += e.mdf_hz; n_mdf++; }
            if (im.imu_ok) { a_sd += im.tilt_sd_deg; n_sd++; }
            if (t - s_t0 >= (int64_t)g_cfg.ref_iso_s * 1000000 && n_mdf >= 2 && n_sd >= 2) {
                s_rms0 = n_rms ? a_rms / n_rms : 0;
                s_mdf0 = a_mdf / n_mdf;
                s_sd0 = a_sd / n_sd;
                s_ready = true;
            }
        }
        if (s_ready)
            ESP_LOGI(TAG, "Referencias listas: rms0=%.1f mV mdf0=%.1f Hz sd0=%.2f deg v0=%.1f deg/s cv0=%.3f",
                     s_rms0, s_mdf0, s_sd0, s_v0, s_cv0);
        out->level = s_lvl;
        s_last_eval = t;
        return ev;
    }

    float score = 0;
    bool valid = false;
    if (s_mode == ExMode::DYNAMIC) {
        if (emg_act) {
            s_rms_ema = s_ema_init ? 0.7f * s_rms_ema + 0.3f * e.rms_mv : e.rms_mv;
            s_ema_init = true;
        }
        const bool reps_fresh = s_nrep > g_cfg.ref_reps && (t - s_last_rep_t) <= (int64_t)(c.stale_s * 1e6f);
        valid = emg_act && s_ema_init && im.imu_ok && reps_fresh && s_rms0 > 0 && s_v0 > 0;
        if (valid) {
            float v3, cv_unused, v_unused, cv5;
            last_n_stats(s_nrep < 3 ? s_nrep : 3, &v3, &cv_unused);
            last_n_stats(s_nrep < 5 ? s_nrep : 5, &v_unused, &cv5);
            const float c_rms = clamp01((s_rms_ema / s_rms0 - 1.0f) / c.k_rms);
            const float c_spd = clamp01((1.0f - v3 / s_v0) / c.k_speed);
            const float c_reg = clamp01((cv5 - s_cv0) / c.k_cv);
            score = 100.0f * (c.w_rms * c_rms + c.w_speed * c_spd + c.w_reg * c_reg);
            ESP_LOGI(TAG, "dinamico: c_rms=%.2f c_vel=%.2f c_reg=%.2f -> %.0f", c_rms, c_spd, c_reg, score);
        }
    } else {
        valid = emg_act && e.mdf_valid && im.imu_ok && s_mdf0 > 0;
        if (valid) {
            const float c_mdf = clamp01((1.0f - e.mdf_hz / s_mdf0) / c.k_mdf);
            const float c_st = clamp01((im.tilt_sd_deg - s_sd0) / c.k_sd_deg);
            score = 100.0f * (c.w_mdf * c_mdf + c.w_stab * c_st);
            ESP_LOGI(TAG, "isometrico: c_mdf=%.2f c_estab=%.2f -> %.0f", c_mdf, c_st, score);
        }
    }
    ev = update_level(valid, score, t);
    out->valid = valid;
    out->score = valid ? score : 0;
    out->level = s_lvl;
    s_last_eval = t;
    return ev;
}

FatigueRefs fatigue_refs()
{
    FatigueRefs r = {};
    r.ready = s_ready;
    r.rms0_mv = s_rms0;
    r.mdf0_hz = s_mdf0;
    r.sd0_deg = s_sd0;
    r.v0_dps = s_v0;
    r.cv0 = s_cv0;
    return r;
}
