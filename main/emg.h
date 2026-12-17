// emg.h - Adquisicion EMG (SEN0240 -> GPIO34 / ADC1_CH6) a 1 kHz
#pragma once
#include <stdint.h>
#include "esp_err.h"

esp_err_t emg_start();
// Origen temporal de la senal SIMULADA (0 = linea base de reposo). No afecta al modo real.
void emg_set_sim_origin(int64_t t_us);
