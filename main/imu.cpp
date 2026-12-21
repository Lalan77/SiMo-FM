// imu.cpp - Inclinacion (filtro complementario), velocidad angular y conteo de repeticiones
#include "imu.h"
#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "esp_check.h"
#include "esp_log.h"
#include "app_config.h"
#include "shared.h"

static const char *TAG = "IMU";

#define PIN_SDA   GPIO_NUM_21
#define PIN_SCL   GPIO_NUM_22
#define I2C_HZ    400000
#define PERIOD_MS 10            // 100 Hz
#define ACC_LSB   8192.0f       // +-4 g
#define GYR_LSB   65.5f         // +-500 dps
#define ALPHA     0.98f         // peso del giroscopio en el filtro complementario
#define SD_WIN    200           // 2 s
#define RAD2DEG   57.2957795f

#define REG_SMPLRT_DIV   0x19
#define REG_CONFIG       0x1A
#define REG_GYRO_CONFIG  0x1B
#define REG_ACCEL_CONFIG 0x1C
#define REG_ACCEL_XOUT_H 0x3B
#define REG_PWR_MGMT_1   0x6B
#define REG_WHO_AM_I     0x75

static i2c_master_bus_handle_t s_bus;
static i2c_master_dev_handle_t s_dev;
static bool s_present;
static float s_bias[3];                 // ajuste fino de sesion (se suma al 	offset del fichero)
static volatile bool s_cal_active;
static double s_cal_g[3], s_cal_t, s_cal_t2;
static int s_cal_n;
static volatile float s_base_tilt;
static volatile bool s_reset_req;

static esp_err_t wr(uint8_t reg, uint8_t val)
{
    const uint8_t b[2] = {reg, val};
    return i2c_master_transmit(s_dev, b, 2, 50);
}

static esp_err_t rd(uint8_t reg, uint8_t *buf, size_t n)
{
    return i2c_master_transmit_receive(s_dev, &reg, 1, buf, n, 50);
}

static esp_err_t mpu_init()
{
    if (s_dev) { i2c_master_bus_rm_device(s_dev); s_dev = nullptr; }
    uint16_t addr = (uint16_t)g_cfg.imu_addr;
    if (i2c_master_probe(s_bus, addr, 50) != ESP_OK) {
        const uint16_t alt = (addr == 0x68) ? 0x69 : 0x68;
        if (i2c_master_probe(s_bus, alt, 50) != ESP_OK) return ESP_ERR_NOT_FOUND;
        ESP_LOGW(TAG, "MPU6050 en 0x%02X (configurado 0x%02X)", alt, addr);
        addr = alt;
    }
    i2c_device_config_t dc = {};
    dc.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dc.device_address = addr;
    dc.scl_speed_hz = I2C_HZ;
    ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(s_bus, &dc, &s_dev), TAG, "add_device");
    uint8_t who = 0;
    ESP_RETURN_ON_ERROR(rd(REG_WHO_AM_I, &who, 1), TAG, "WHO_AM_I");
    if (who != 0x68) ESP_LOGW(TAG, "WHO_AM_I=0x%02X (esperado 0x68; posible clon)", who);
    ESP_RETURN_ON_ERROR(wr(REG_PWR_MGMT_1, 0x80), TAG, "reset");
    vTaskDelay(pdMS_TO_TICKS(100));
    ESP_RETURN_ON_ERROR(wr(REG_PWR_MGMT_1, 0x01), TAG, "reloj PLL");
    ESP_RETURN_ON_ERROR(wr(REG_CONFIG, 0x03), TAG, "DLPF ~44 Hz");
    ESP_RETURN_ON_ERROR(wr(REG_SMPLRT_DIV, 9), TAG, "100 Hz");
    ESP_RETURN_ON_ERROR(wr(REG_GYRO_CONFIG, 0x08), TAG, "+-500 dps");
    ESP_RETURN_ON_ERROR(wr(REG_ACCEL_CONFIG, 0x08), TAG, "+-4 g");
    ESP_LOGI(TAG, "MPU6050 listo en 0x%02X", addr);
    return ESP_OK;
}

static void publish(const ImuFeatures &f)
{
    snap_lock();
    g_snap.imu = f;
    snap_unlock();
}

static void imu_task(void *)
{
    static float hist[SD_WIN];
    ImuFeatures f = {};
    int hpos = 0, hn = 0, err_streak = 0;
    bool tilt_init = false, armed = false;
    int64_t last_t = 0, next_retry = 0, t_start = 0, t_up = 0;
    float rmin = 0, rmax = 0;
    enum { R_DOWN, R_UP } rs = R_DOWN;
    TickType_t wake = xTaskGetTickCount();

	uint8_t prev[14] = {0};
	int same_cnt = 0;
	
    while (true) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(PERIOD_MS));
        const int64_t t = now_us();
        if (!s_present) {
            if (t >= next_retry) {
                s_present = (mpu_init() == ESP_OK);
                next_retry = t + 2000000;
                tilt_init = false;
                if (!s_present) ESP_LOGW(TAG, "MPU6050 no responde; reintento en 2 s");
            }
            if (f.imu_ok) { f.imu_ok = false; publish(f); }
            continue;
        }
        uint8_t b[14];
        if (rd(REG_ACCEL_XOUT_H, b, sizeof(b)) != ESP_OK) {
            if (++err_streak >= 5) {
                s_present = false;
                f.imu_ok = false;
                publish(f);
                ESP_LOGE(TAG, "Fallo de lectura I2C repetido");
            }
            continue;
        }
        err_streak = 0;
		// Datos congelados: la MPU6050 se ha reiniciado (sleep) o no actualiza. Con ruido real
		// es imposible leer 14 bytes identicos 50 veces seguidas (0,5 s).
		if (memcmp(b, prev, sizeof(b)) == 0) {
		    if (++same_cnt >= 50) {
		        ESP_LOGE(TAG, "Datos congelados; reinicializando MPU6050");
		        same_cnt = 0;
		        s_present = false;          // el bloque !s_present llama a mpu_init()
		        f.imu_ok = false;
		        publish(f);
		        continue;
		    }
		} else {
		    same_cnt = 0;
		    memcpy(prev, b, sizeof(b));
		}

        float a[3], g[3];
        for (int i = 0; i < 3; i++) {
            const int16_t ra = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]);
            const int16_t rg = (int16_t)((b[8 + 2 * i] << 8) | b[9 + 2 * i]);
            a[i] = ra / ACC_LSB - g_cfg.acc_off_g[i];
            g[i] = rg / GYR_LSB - g_cfg.gyro_off_dps[i] - s_bias[i];
        }
        // Eje de flexion configurable segun el montaje
        float acc_angle, rate;
        if (g_cfg.imu_axis == 'x') { acc_angle = atan2f(a[1], a[2]) * RAD2DEG;  rate = g[0]; }
        else                       { acc_angle = atan2f(-a[0], a[2]) * RAD2DEG; rate = g[1]; }
        acc_angle *= g_cfg.imu_sign;
		// Desenrollado: mantiene acc_angle continuo respecto a la inclinacion filtrada
		if (tilt_init) {
		    while (acc_angle - f.tilt_deg > 180.0f)  acc_angle -= 360.0f;
		    while (acc_angle - f.tilt_deg < -180.0f) acc_angle += 360.0f;
		}
        rate *= g_cfg.imu_sign;
        float dt = last_t ? (t - last_t) / 1e6f : PERIOD_MS / 1000.0f;
        if (dt < 0.002f || dt > 0.1f) dt = PERIOD_MS / 1000.0f;
        last_t = t;
        f.tilt_deg = tilt_init ? ALPHA * (f.tilt_deg + rate * dt) + (1.0f - ALPHA) * acc_angle : acc_angle;
        tilt_init = true;
        f.rate_dps = rate;
        memcpy(f.gyro_dps, g, sizeof(g));
        f.imu_ok = true;

        if (s_cal_active) {
            for (int i = 0; i < 3; i++) s_cal_g[i] += g[i];
            s_cal_t += f.tilt_deg;
            s_cal_t2 += (double)f.tilt_deg * f.tilt_deg;
            s_cal_n++;
        }

        hist[hpos] = f.tilt_deg;
        hpos = (hpos + 1) % SD_WIN;
        if (hn < SD_WIN) hn++;
        double m = 0, m2 = 0;
        for (int i = 0; i < hn; i++) { m += hist[i]; m2 += (double)hist[i] * hist[i]; }
        m /= hn;
        f.tilt_sd_deg = (float)sqrt(fmax(0.0, m2 / hn - m * m));

        if (s_reset_req) { f.reps = 0; rs = R_DOWN; armed = false; s_reset_req = false; }

        // Repeticion valida: abajo -> supera el umbral alto -> vuelve abajo, con duracion acotada.
        // Angulos relativos a la referencia de calibracion; histeresis para evitar rebotes.
        const float rel = f.tilt_deg - s_base_tilt;
        const float lo = g_cfg.rep_low_deg - g_cfg.rep_hyst_deg;
        const float hi = g_cfg.rep_high_deg + g_cfg.rep_hyst_deg;
        if (armed) { rmin = fminf(rmin, rel); rmax = fmaxf(rmax, rel); }
        if (rs == R_DOWN) {
            if (rel < lo) { armed = true; t_start = t; rmin = rmax = rel; }
            else if (armed && rel > hi) { rs = R_UP; t_up = t; }
        } else {
            if (rel < lo) {
                const float dur = (t - t_start) / 1e6f;
                if (dur >= g_cfg.rep_min_s && dur <= g_cfg.rep_max_s) {
                    f.reps++;
                    f.rep_seq++;
                    f.last_rep_s = dur;
                    f.last_rep_rom_deg = rmax - rmin;
                    f.last_rep_speed_dps = 2.0f * f.last_rep_rom_deg / dur;   // subida + bajada
                    ESP_LOGI(TAG, "Repeticion %lu: %.2f s, recorrido %.0f deg, %.0f deg/s",
                             (unsigned long)f.reps, dur, f.last_rep_rom_deg, f.last_rep_speed_dps);
                } else {
                    ESP_LOGW(TAG, "Ciclo descartado: %.2f s fuera de [%.1f, %.1f]", dur, g_cfg.rep_min_s, g_cfg.rep_max_s);
                }
                rs = R_DOWN;
                armed = true;
                t_start = t;
                rmin = rmax = rel;
            } else if ((t - t_up) / 1e6f > g_cfg.rep_max_s) {
                rs = R_DOWN;
                armed = false;
                ESP_LOGW(TAG, "Ciclo incompleto descartado");
            }
        }
        publish(f);
    }
}

esp_err_t imu_start()
{
    i2c_master_bus_config_t bc = {};
    bc.i2c_port = I2C_NUM_0;
    bc.sda_io_num = PIN_SDA;
    bc.scl_io_num = PIN_SCL;
    bc.clk_source = I2C_CLK_SRC_DEFAULT;
    bc.glitch_ignore_cnt = 7;
    bc.flags.enable_internal_pullup = true;   // el GY-521 suele llevar pull-ups propios
    ESP_RETURN_ON_ERROR(i2c_new_master_bus(&bc, &s_bus), TAG, "bus I2C");
    s_present = (mpu_init() == ESP_OK);
    if (!s_present) ESP_LOGE(TAG, "MPU6050 no encontrado (se reintentara)");
    return xTaskCreatePinnedToCore(imu_task, "imu", 4096, nullptr, 6, nullptr, 1) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM;
}

void imu_begin_calibration()
{
    s_cal_active = false;
    memset(s_cal_g, 0, sizeof(s_cal_g));
    s_cal_t = s_cal_t2 = 0;
    s_cal_n = 0;
    s_cal_active = true;
}

void imu_cancel_calibration() { s_cal_active = false; }

bool imu_end_calibration(float *base)
{
    s_cal_active = false;
    vTaskDelay(pdMS_TO_TICKS(2 * PERIOD_MS));
    if (s_cal_n < 100) { ESP_LOGW(TAG, "Calibracion: pocas muestras (%d)", s_cal_n); return false; }
    const double mt = s_cal_t / s_cal_n;
    const double sd = sqrt(fmax(0.0, s_cal_t2 / s_cal_n - mt * mt));
    double gm[3];
    for (int i = 0; i < 3; i++) gm[i] = s_cal_g[i] / s_cal_n;
    const double gmag = sqrt(gm[0] * gm[0] + gm[1] * gm[1] + gm[2] * gm[2]);
    if (sd > 3.0 || gmag > 10.0) {
        ESP_LOGW(TAG, "Calibracion rechazada: hay movimiento (sd=%.1f deg, giro medio=%.1f dps)", sd, gmag);
        return false;
    }
    for (int i = 0; i < 3; i++) s_bias[i] += (float)gm[i];
    s_base_tilt = (float)mt;
    *base = (float)mt;
    ESP_LOGI(TAG, "Calibracion OK: inclinacion base %.1f deg, sd %.2f deg", mt, sd);
    return true;
}

void imu_reset_session() { s_reset_req = true; }

void imu_sleep()
{
    if (s_present && s_dev) wr(REG_PWR_MGMT_1, 0x40);
}
