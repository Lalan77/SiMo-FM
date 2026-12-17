// power.cpp
//  - Activo (sesion): CPU fija a 160 MHz (lock de PM) para un muestreo estable.
//  - Espera: DFS 80-160 MHz + WiFi en modem-sleep (WIFI_PS_MIN_MODEM, en net.cpp).
//  - Light-sleep automatico DESACTIVADO: interrumpiria el muestreo a 1 kHz.
//  - Deep-sleep tras inactividad; despierta con GPIO33 a nivel bajo (ext0) o por temporizador.
#include "power.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/rtc_io.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_pm.h"
#include "esp_sleep.h"
#include "app_config.h"
#include "buzzer.h"
#include "imu.h"
#include "net.h"
#include "tb_mqtt.h"

static const char *TAG = "POWER";
static RTC_DATA_ATTR uint32_t s_boot_count;   // se conserva durante el Deep-sleep
static bool s_counted;
static esp_pm_lock_handle_t s_lock;
static bool s_lock_held;

uint32_t power_boot_count()
{
    if (!s_counted) { s_boot_count++; s_counted = true; }
    return s_boot_count;
}

// ESP-IDF 6: esp_sleep_get_wakeup_causes() devuelve un bitmap (1 << causa)
static bool woke_by(esp_sleep_source_t src)
{
    return (esp_sleep_get_wakeup_causes() & (1UL << src)) != 0;
}

const char *power_wake_cause()
{
    if (woke_by(ESP_SLEEP_WAKEUP_EXT0))  return "pulsador_gpio33";
    if (woke_by(ESP_SLEEP_WAKEUP_TIMER)) return "temporizador";
    if (esp_sleep_get_wakeup_causes() == 0 || woke_by(ESP_SLEEP_WAKEUP_UNDEFINED)) return "encendido_o_reset";
    return "otro";
}

void power_init()
{
    // Tras despertar por ext0, GPIO33 sigue en modo RTC: devolverlo a GPIO digital
    if (woke_by(ESP_SLEEP_WAKEUP_EXT0)) rtc_gpio_deinit(GPIO_NUM_33);
    esp_pm_config_t pm = {};
    pm.max_freq_mhz = 160;
    pm.min_freq_mhz = 80;
    pm.light_sleep_enable = false;
    const esp_err_t r = esp_pm_configure(&pm);
    ESP_LOGI(TAG, "DFS 80-160 MHz: %s", esp_err_to_name(r));
    if (esp_pm_lock_create(ESP_PM_CPU_FREQ_MAX, 0, "session", &s_lock) != ESP_OK) s_lock = nullptr;
}

void power_session_lock(bool on)
{
    if (!s_lock || on == s_lock_held) return;
    if (on) esp_pm_lock_acquire(s_lock);
    else esp_pm_lock_release(s_lock);
    s_lock_held = on;
}

void power_deep_sleep(const char *reason)
{
    ESP_LOGW(TAG, "Entrando en Deep-sleep: %s", reason);
    tb_notify_sleep(reason);              // ThingsBoard distingue reposo planificado de desconexion
    vTaskDelay(pdMS_TO_TICKS(1500));
    buzzer_off();
    imu_sleep();
    net_stop();
    esp_sleep_enable_ext0_wakeup(GPIO_NUM_33, 0);
    rtc_gpio_pullup_en(GPIO_NUM_33);      // recomendable ademas un pull-up externo de 10 k
    rtc_gpio_pulldown_dis(GPIO_NUM_33);
    if (g_cfg.sleep_timer_wakeup_s > 0)
        esp_sleep_enable_timer_wakeup((uint64_t)g_cfg.sleep_timer_wakeup_s * 1000000ULL);
    esp_deep_sleep_start();
}
