// emg.cpp - Muestreo a 1 kHz (GPTimer), calibracion a mV, EMGFilters, calidad, RMS y MDF
// Base: proyecto test_sen0240 validado en banco (1 kHz, Line Fitting, EMGFilters, ventanas de 200 ms).
#include "emg.h"
#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gptimer.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "EMGFilters.h"
#include "app_config.h"
#include "shared.h"

static const char *TAG = "EMG";

#define EMG_CH         ADC_CHANNEL_6   // GPIO34
#define FS_HZ          1000
#define PERIOD_US      1000
#define SUBWIN         200             // 200 ms (como test_sen0240)
#define BLOCK_N        2000            // un analisis cada 2 s; RMS sobre 4 s (2 bloques)
#define WARMUP_SAMPLES 1000
#define LOW_RAW_LIMIT  10
#define LOW_MV_LIMIT   75
#define HIGH_MV_LIMIT  2900
#define HIGH_RAW_LIMIT 4085
#define MDF_N          2048            // ~2,05 s para la MDF
#define SEG_N          512             // Welch: segmentos de 512 con 50 % de solape
#define SEG_HOP        256

struct Block {
    double   ss_filt;    // suma de cuadrados de la senal filtrada
    double   ss_oob;     // energia eliminada por el filtrado (fuera de banda)
    double   sum_mv;
    uint32_t n, subwins, bad_sub, sat_sub, timing_err;
    int raw_min = 4095;
    int raw_max = 0;

    int mv_min = 32767;
    int mv_max = 0;

    uint32_t limit_samples = 0;
};

static adc_oneshot_unit_handle_t s_adc;
static adc_cali_handle_t s_cali;
static bool s_cali_ok;
static EMGFilters s_filter;
static TaskHandle_t s_analysis_task;
static volatile uint32_t s_sim_t0_ms;   // 0 = sin sesion
static volatile bool s_busy;
static Block s_pending;
static float s_ring[MDF_N];
static int s_ring_pos;
static float s_buf[MDF_N];
static float s_re[SEG_N], s_im[SEG_N], s_win[SEG_N], s_psd[SEG_N / 2 + 1];
static float s_ph[3], s_hum;

void emg_set_sim_origin(int64_t t_us) { s_sim_t0_ms = t_us ? (uint32_t)(t_us / 1000) : 0; }

static esp_err_t adc_init()
{
    adc_oneshot_unit_init_cfg_t ucfg = {};
    ucfg.unit_id = ADC_UNIT_1;
    ESP_RETURN_ON_ERROR(adc_oneshot_new_unit(&ucfg, &s_adc), TAG, "adc_oneshot_new_unit");
    adc_oneshot_chan_cfg_t ccfg = {};
    ccfg.bitwidth = ADC_BITWIDTH_12;
    ccfg.atten = ADC_ATTEN_DB_12;
    ESP_RETURN_ON_ERROR(adc_oneshot_config_channel(s_adc, EMG_CH, &ccfg), TAG, "adc canal");
    adc_cali_line_fitting_config_t kc = {};
    kc.unit_id = ADC_UNIT_1;
    kc.atten = ADC_ATTEN_DB_12;
    kc.bitwidth = ADC_BITWIDTH_12;
    kc.default_vref = 1100;
    s_cali_ok = adc_cali_create_scheme_line_fitting(&kc, &s_cali) == ESP_OK;
    if (!s_cali_ok) ESP_LOGE(TAG, "Sin calibracion ADC: emg_ok sera siempre false en modo real");
    return ESP_OK;
}

// ISR del GPTimer: solo despierta a la tarea de muestreo
static bool IRAM_ATTR on_alarm(gptimer_handle_t, const gptimer_alarm_event_data_t *, void *ctx)
{
    BaseType_t hp = pdFALSE;
    vTaskNotifyGiveFromISR((TaskHandle_t)ctx, &hp);
    return hp == pdTRUE;
}

// Se llama desde la tarea fijada al nucleo 1: la interrupcion queda en ese nucleo (lejos del WiFi)
static esp_err_t timer_start_here()
{
    gptimer_handle_t t = nullptr;
    gptimer_config_t tc = {};
    tc.clk_src = GPTIMER_CLK_SRC_DEFAULT;
    tc.direction = GPTIMER_COUNT_UP;
    tc.resolution_hz = 1000000;
    ESP_RETURN_ON_ERROR(gptimer_new_timer(&tc, &t), TAG, "gptimer_new_timer");
    gptimer_event_callbacks_t cb = {};
    cb.on_alarm = on_alarm;
    ESP_RETURN_ON_ERROR(gptimer_register_event_callbacks(t, &cb, xTaskGetCurrentTaskHandle()), TAG, "callbacks");
    gptimer_alarm_config_t ac = {};
    ac.alarm_count = PERIOD_US;
    ac.reload_count = 0;
    ac.flags.auto_reload_on_alarm = true;
    ESP_RETURN_ON_ERROR(gptimer_set_alarm_action(t, &ac), TAG, "alarma");
    ESP_RETURN_ON_ERROR(gptimer_enable(t), TAG, "enable");
    return gptimer_start(t);
}

// Senal SINTETICA para demostracion (NO es EMG real; se publica con simulated=true).
// Sin sesion: ruido de banco (~3 mV). En sesion: amplitud creciente y frecuencia dominante
// decreciente durante 3 min, para poder demostrar las transiciones del indicador.
static float sim_sample(int64_t t_us)
{
    const uint32_t t0 = s_sim_t0_ms;
    float amp = 3.0f, env = 1.0f, f0 = 120.0f;
    if (t0 != 0) {
        const float ts = (float)((uint32_t)(t_us / 1000) - t0) / 1000.0f;
        const float p = fminf(ts / 180.0f, 1.0f);
        amp = 120.0f + 200.0f * p;
        f0 = 130.0f - 50.0f * p;
        env = 0.6f + 0.4f * fabsf(sinf((float)M_PI * 0.25f * ts));
    }
    const float fr[3] = {0.7f * f0, f0, 1.4f * f0};
    float x = 0;
    for (int i = 0; i < 3; i++) {
        s_ph[i] += 2.0f * (float)M_PI * fr[i] / FS_HZ;
        if (s_ph[i] > 2.0f * (float)M_PI) s_ph[i] -= 2.0f * (float)M_PI;
        x += sinf(s_ph[i]);
    }
    s_hum += 2.0f * (float)M_PI * 50.0f / FS_HZ;
    if (s_hum > 2.0f * (float)M_PI) s_hum -= 2.0f * (float)M_PI;
    const float noise = (float)(esp_random() & 0xFFFF) / 32767.5f - 1.0f;
    const float mv = g_cfg.emg_ref_mv + amp * env * (0.35f * x + 0.3f * noise) + 5.0f * sinf(s_hum);
    return fminf(fmaxf(mv, 100.0f), 2800.0f);
}

static void fft(float *re, float *im, int n)
{
    for (int i = 1, j = 0; i < n; i++) {
        int bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) {
            float t = re[i]; re[i] = re[j]; re[j] = t;
            t = im[i]; im[i] = im[j]; im[j] = t;
        }
    }
    for (int len = 2; len <= n; len <<= 1) {
        const float ang = -2.0f * (float)M_PI / len;
        const float wr = cosf(ang), wi = sinf(ang);
        for (int i = 0; i < n; i += len) {
            float cr = 1.0f, ci = 0.0f;
            for (int k = 0; k < len / 2; k++) {
                const int a = i + k, b = a + len / 2;
                const float tr = re[b] * cr - im[b] * ci;
                const float ti = re[b] * ci + im[b] * cr;
                re[b] = re[a] - tr; im[b] = im[a] - ti;
                re[a] += tr;        im[a] += ti;
                const float ncr = cr * wr - ci * wi;
                ci = cr * wi + ci * wr;
                cr = ncr;
            }
        }
    }
}

// Banda util 20-450 Hz sin 50 Hz ni sus armonicos (+-3 Hz)
static bool in_band(float f)
{
    if (f < 20.0f || f > 450.0f) return false;
    for (int h = 1; h <= 9; h++)
        if (fabsf(f - 50.0f * h) < 3.0f) return false;
    return true;
}

// MDF por Welch (Hann, 512 puntos, 50 % de solape) sobre la senal centrada sin filtrar.
// Se usa la senal sin el paso bajo de 150 Hz de EMGFilters para no sesgar la MDF.
static bool compute_mdf(const float *x, float min_rms, float *mdf, float *band_rms)
{
    memset(s_psd, 0, sizeof(s_psd));
    int segs = 0;
    for (int st = 0; st + SEG_N <= MDF_N; st += SEG_HOP) {
        float m = 0;
        for (int i = 0; i < SEG_N; i++) m += x[st + i];
        m /= SEG_N;
        for (int i = 0; i < SEG_N; i++) { s_re[i] = (x[st + i] - m) * s_win[i]; s_im[i] = 0; }
        fft(s_re, s_im, SEG_N);
        for (int k = 0; k <= SEG_N / 2; k++) s_psd[k] += s_re[k] * s_re[k] + s_im[k] * s_im[k];
        segs++;
    }
    const float df = (float)FS_HZ / SEG_N;
    double total = 0;
    for (int k = 0; k <= SEG_N / 2; k++)
        if (in_band(k * df)) total += s_psd[k];
    float w2 = 0;
    for (int i = 0; i < SEG_N; i++) w2 += s_win[i] * s_win[i];
    *band_rms = segs ? sqrtf(2.0f * (float)total / (segs * SEG_N * w2)) : 0;
    if (segs == 0 || *band_rms < min_rms) return false;   // sin actividad suficiente
    const double half = total / 2.0;
    double acc = 0;
    for (int k = 0; k <= SEG_N / 2; k++) {
        if (!in_band(k * df)) continue;
        const double p = s_psd[k];
        if (acc + p >= half) {
            const float frac = p > 0 ? (float)((half - acc) / p) : 0.0f;
            *mdf = (k - 0.5f + frac) * df;
            return true;
        }
        acc += p;
    }
    return false;
}

static void analysis_task(void *)
{
    Block prev = {};
    bool have_prev = false;
    uint32_t seq = 0, terr_total = 0;
    while (true) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        const Block cur = s_pending;
        float mdf = 0, band_rms = 0;
        const bool mdf_ok = compute_mdf(s_buf, g_cfg.emg_min_rms_mv, &mdf, &band_rms);
        s_busy = false;   // s_buf y s_pending ya se pueden reutilizar

        ESP_LOGI(TAG,
            "DIAG MDF | band_rms=%.3f mV | umbral=%.3f mV "
            "| bad_sub=%lu/%lu | mdf_ok=%s",
            band_rms,
            g_cfg.emg_min_rms_mv,
            (unsigned long)cur.bad_sub,
            (unsigned long)cur.subwins,
            mdf_ok ? "SI" : "NO"
        );

        if (band_rms < g_cfg.emg_min_rms_mv) {
            ESP_LOGW(TAG,
                "MDF descartada: amplitud insuficiente "
                "(%.3f < %.3f mV)",
                band_rms,
                g_cfg.emg_min_rms_mv
            );
        }
        else if (cur.bad_sub > 0) {
            ESP_LOGW(TAG,
                "MDF descartada: subventanas incorrectas (%lu)",
                (unsigned long)cur.bad_sub
            );
        }
        else if (!mdf_ok) {
            ESP_LOGW(TAG,
                "MDF descartada: fallo del calculo espectral"
            );
        }
        else {
            ESP_LOGI(TAG,
                "MDF VALIDA: %.2f Hz",
                mdf
            );
        }

        ESP_LOGI(TAG,
            "DIAG ADC | RAW=[%d,%d] "
            "| MV=[%d,%d] "
            "| muestras_limite=%lu/%lu",
            cur.raw_min,
            cur.raw_max,
            cur.mv_min,
            cur.mv_max,
            (unsigned long)cur.limit_samples,
            (unsigned long)cur.n
        );

        terr_total += cur.timing_err;
        const uint32_t n = cur.n + (have_prev ? prev.n : 0);
        const uint32_t subs = cur.subwins + (have_prev ? prev.subwins : 0);
        const uint32_t bad = cur.bad_sub + (have_prev ? prev.bad_sub : 0);
        EmgFeatures f = {};
        f.seq = ++seq;
        f.rms_mv = (float)sqrt((cur.ss_filt + (have_prev ? prev.ss_filt : 0.0)) / n);
        f.mean_mv = (float)(cur.sum_mv / cur.n);
        f.oob_rms_mv = (float)sqrt(cur.ss_oob / cur.n);

        if (f.oob_rms_mv > g_cfg.emg_oob_max_mv) {

            ESP_LOGW(TAG,
                "Energia residual elevada: %.2f mV "
                "(referencia: %.2f mV)",
                f.oob_rms_mv,
                g_cfg.emg_oob_max_mv
            );
        }

        f.quality = subs ? 1.0f - (float)bad / subs : 0.0f;
        f.sat_subwin = cur.sat_sub;
        f.emg_ok = have_prev && bad == 0;
        f.mdf_valid = mdf_ok && cur.bad_sub == 0;
        f.mdf_hz = f.mdf_valid ? mdf : 0;
        f.timing_errors = terr_total;
        snap_lock();
        g_snap.emg = f;
        snap_unlock();
        ESP_LOGI(TAG, "%srms=%.1f mV mdf=%.0f Hz%s media=%.0f mV oob=%.1f mV calidad=%.2f sat=%lu terr=%lu",
                 g_cfg.simulate_emg ? "[SIM] " : "", f.rms_mv, mdf, f.mdf_valid ? "" : "(no valida)",
                 f.mean_mv, f.oob_rms_mv, f.quality, (unsigned long)f.sat_subwin, (unsigned long)terr_total);
        prev = cur;
        have_prev = true;
    }
}

static void sample_task(void *)
{
    s_filter.init(SAMPLE_FREQ_1000HZ, NOTCH_FREQ_50HZ, true, true, true);
    if (timer_start_here() != ESP_OK) {
        ESP_LOGE(TAG, "No se pudo iniciar el GPTimer");
        vTaskDelete(nullptr);
    }
    int warmup = WARMUP_SAMPLES;
    int64_t last = 0;
    double s_mv = 0, s_mv2 = 0, s_f2 = 0;
    int sub_n = 0, n_lim = 0, terr = 0;
    bool settling = false;
    Block blk = {};

    while (true) {
        const uint32_t nt = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));
        if (nt == 0) { ESP_LOGE(TAG, "El temporizador no dispara"); continue; }
        const int64_t t = esp_timer_get_time();
        const int64_t dt = t - last;
        if (nt > 1 || (last != 0 && (dt < 500 || dt > 1500))) {
            terr++;   // muestras perdidas o jitter: se reinicia el filtro como en test_sen0240
            s_filter.init(SAMPLE_FREQ_1000HZ, NOTCH_FREQ_50HZ, true, true, true);
            warmup = WARMUP_SAMPLES;
        }
        last = t;

        const bool sim = g_cfg.simulate_emg;
        int raw = -1, mv = 0;
        if (sim) {
            mv = (int)lroundf(sim_sample(t));
        } else {
            if (adc_oneshot_read(s_adc, EMG_CH, &raw) != ESP_OK) { terr++; continue; }
            if (s_cali_ok) adc_cali_raw_to_voltage(s_cali, raw, &mv);
        }

        if (raw >= 0) {

            if (raw < blk.raw_min)
                blk.raw_min = raw;

            if (raw > blk.raw_max)
                blk.raw_max = raw;
        }

        if (mv < blk.mv_min)
            blk.mv_min = mv;

        if (mv > blk.mv_max)
            blk.mv_max = mv;

        const int centered = mv - g_cfg.emg_ref_mv;
        const int filt = s_filter.update(centered);
        // Comprobacion de los limites del ADC.
        const bool low = (raw >= 0)
            ? (raw <= LOW_RAW_LIMIT)
            : (mv <= LOW_MV_LIMIT);

        const bool high_raw =
            (raw >= 0 && raw >= HIGH_RAW_LIMIT);

        const bool high_mv =
            (mv >= HIGH_MV_LIMIT);

        if (low || high_raw || high_mv) {
            n_lim++;
            blk.limit_samples++;

        }
        if (warmup > 0) { warmup--; settling = true; }

        s_mv += mv;
        s_mv2 += (double)mv * mv;
        s_f2 += (double)filt * filt;
        sub_n++;
        s_ring[s_ring_pos] = (float)centered;
        s_ring_pos = (s_ring_pos + 1) % MDF_N;
        if (sub_n < SUBWIN) continue;

        // Cierre de subventana de 200 ms: criterio de calidad
        const double mean = s_mv / sub_n;
        const double var = fmax(0.0, s_mv2 / sub_n - mean * mean);
        const double oob2 = fmax(0.0, var - s_f2 / sub_n);
        // Energia eliminada por los filtros.
        // No debe interpretarse directamente
        // como ruido electrico real.

        const double residual_rms = sqrt(oob2);

        // Criterios de integridad de la adquisicion.

        const bool bad = settling ||
                         n_lim > 0 ||
                         terr > 0 ||
                         (!sim && !s_cali_ok);
        blk.ss_filt += s_f2;
        blk.ss_oob += residual_rms *
                      residual_rms * sub_n;
        blk.sum_mv += s_mv;
        blk.n += sub_n;
        blk.subwins++;
        if (bad) blk.bad_sub++;
        if (n_lim > 0) blk.sat_sub++;
        blk.timing_err += terr;
        s_mv = s_mv2 = s_f2 = 0;
        sub_n = n_lim = terr = 0;
        settling = false;
        if (blk.n < BLOCK_N) continue;

        // Cada 2 s: entrega al analisis (fuera de esta tarea para no perder muestras)
        if (!s_busy) {
            for (int i = 0; i < MDF_N; i++) s_buf[i] = s_ring[(s_ring_pos + i) % MDF_N];
            s_pending = blk;
            s_busy = true;
            xTaskNotifyGive(s_analysis_task);
        } else {
            ESP_LOGW(TAG, "Analisis ocupado: bloque descartado");
        }
        blk = Block{};
    }
}

esp_err_t emg_start()
{
    for (int i = 0; i < SEG_N; i++) s_win[i] = 0.5f - 0.5f * cosf(2.0f * (float)M_PI * i / (SEG_N - 1));
    ESP_RETURN_ON_ERROR(adc_init(), TAG, "ADC");
    if (xTaskCreatePinnedToCore(analysis_task, "emg_anal", 4096, nullptr, 5, &s_analysis_task, 1) != pdPASS)
        return ESP_ERR_NO_MEM;
    if (xTaskCreatePinnedToCore(sample_task, "emg_sample", 4096, nullptr, configMAX_PRIORITIES - 2, nullptr, 1) != pdPASS)
        return ESP_ERR_NO_MEM;
    ESP_LOGI(TAG, "EMG %s | GPIO34/ADC1_CH6 | 1 kHz | notch 50 Hz, HP 20 Hz, LP 150 Hz",
             g_cfg.simulate_emg ? "SIMULADO" : "real");
    return ESP_OK;
}
