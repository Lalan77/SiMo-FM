// buzzer.h - Avisador acustico en GPIO25 (via transistor)
#pragma once
#include "esp_err.h"
#include "shared.h"

enum class Beep : uint8_t { ACK, START, END, ERROR };

esp_err_t buzzer_start();
void      buzzer_play(Beep b);
void      buzzer_set_alarm(FatLevel level);   // ALTO/EXTREMO -> patron repetido; otro -> silencio
void      buzzer_off();
