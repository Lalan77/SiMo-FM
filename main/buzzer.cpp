// buzzer.cpp - Patrones sonoros no bloqueantes (tarea propia).
// buzzer_passive=false: buzzer activo, GPIO a nivel. true: buzzer pasivo, tono PWM (LEDC).
#include "buzzer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_check.h"
#include "esp_log.h"
#include "app_config.h"

static const char *TAG = "BUZZER";

#define PIN_BUZZER GPIO_NUM_25
#define TONE_HZ    2700           // solo buzzer pasivo; ajustar a la resonancia del modelo

struct Step { uint16_t on_ms, off_ms; };
struct Pattern { const Step *steps; int n; };

static const Step K_ACK[]     = {{60, 0}};
static const Step K_START[]   = {{100, 100}, {100, 0}};
static const Step K_END[]     = {{600, 0}};
static const Step K_ERROR[]   = {{300, 200}, {300, 200}, {300, 0}};
static const Step K_HIGH[]    = {{150, 150}, {150, 150}, {150, 0}};
static const Step K_EXTREME[] = {{500, 150}, {150, 150}, {500, 150}, {150, 0}};

#define PAT(a) Pattern{a, (int)(sizeof(a) / sizeof((a)[0]))}

static QueueHandle_t s_q;
static volatile FatLevel s_alarm = FatLevel::NONE;

static bool alarm_on()
{
    const FatLevel a = s_alarm;
    return a == FatLevel::ALTO || a == FatLevel::EXTREMO;
}

static void set_active(bool on)
{
    snap_lock();
    g_snap.buzzer_active = on;
    snap_unlock();
}

static void drive(bool on)
{
    if (g_cfg.buzzer_passive) {
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, on ? 512 : 0);   // 50 % con 10 bits
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
    } else {
        gpio_set_level(PIN_BUZZER, on ? 1 : 0);
    }
}

static void play(const Pattern &p)
{
    set_active(true);
    for (int i = 0; i < p.n; i++) {
        drive(true);
        vTaskDelay(pdMS_TO_TICKS(p.steps[i].on_ms));
        drive(false);
        if (p.steps[i].off_ms) vTaskDelay(pdMS_TO_TICKS(p.steps[i].off_ms));
    }
    set_active(alarm_on());   // buzzer_active = aviso local en curso
}

static Pattern pattern_of(Beep b)
{
    switch (b) {
    case Beep::START: return PAT(K_START);
    case Beep::END:   return PAT(K_END);
    case Beep::ERROR: return PAT(K_ERROR);
    default:          return PAT(K_ACK);
    }
}

static void buzzer_task(void *)
{
    int64_t next = 0;
    FatLevel last = FatLevel::NONE;
    while (true) {
        Beep b;
        if (xQueueReceive(s_q, &b, pdMS_TO_TICKS(200)) == pdTRUE) play(pattern_of(b));
        const FatLevel a = s_alarm;
        if (a != last) { next = 0; last = a; }   // escalado o fin: actuar ya
        if (!alarm_on()) continue;
        const int64_t t = now_us();
        if (t >= next) {
            const bool ext = (a == FatLevel::EXTREMO);
            play(ext ? PAT(K_EXTREME) : PAT(K_HIGH));
            next = t + (ext ? 10 : 15) * 1000000LL;   // repeticion mientras dure el aviso
        }
    }
}

esp_err_t buzzer_start()
{
    if (g_cfg.buzzer_passive) {
        ledc_timer_config_t tc = {};
        tc.speed_mode = LEDC_LOW_SPEED_MODE;
        tc.duty_resolution = LEDC_TIMER_10_BIT;
        tc.timer_num = LEDC_TIMER_0;
        tc.freq_hz = TONE_HZ;
        tc.clk_cfg = LEDC_AUTO_CLK;
        ESP_RETURN_ON_ERROR(ledc_timer_config(&tc), TAG, "ledc timer");
        ledc_channel_config_t cc = {};
        cc.gpio_num = PIN_BUZZER;
        cc.speed_mode = LEDC_LOW_SPEED_MODE;
        cc.channel = LEDC_CHANNEL_0;
        cc.timer_sel = LEDC_TIMER_0;
        cc.duty = 0;
        cc.hpoint = 0;
        ESP_RETURN_ON_ERROR(ledc_channel_config(&cc), TAG, "ledc canal");
    } else {
        gpio_reset_pin(PIN_BUZZER);
        gpio_set_direction(PIN_BUZZER, GPIO_MODE_OUTPUT);
        gpio_set_level(PIN_BUZZER, 0);
    }
    s_q = xQueueCreate(4, sizeof(Beep));
    if (!s_q) return ESP_ERR_NO_MEM;
    return xTaskCreate(buzzer_task, "buzzer", 2560, nullptr, 4, nullptr) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM;
}

void buzzer_play(Beep b)
{
    if (s_q) xQueueSend(s_q, &b, 0);
}

void buzzer_set_alarm(FatLevel l) { s_alarm = l; }

void buzzer_off()
{
    s_alarm = FatLevel::NONE;
    if (s_q) xQueueReset(s_q);
    drive(false);
    set_active(false);
}
