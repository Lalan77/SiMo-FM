// imu.h - MPU6050 (GY-521) por I2C
#pragma once
#include "esp_err.h"

esp_err_t imu_start();                      // bus I2C + tarea a 100 Hz (no aborta si falta el sensor)
void      imu_begin_calibration();          // brazo quieto: ajuste fino del giroscopio y referencia
bool      imu_end_calibration(float *base_tilt_deg);
void      imu_cancel_calibration();
void      imu_reset_session();              // pone a cero las repeticiones
void      imu_sleep();                      // MPU6050 en SLEEP antes del Deep-sleep
