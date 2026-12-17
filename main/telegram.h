// telegram.h - Bot de Telegram (interfaz movil): avisos y consultas
#pragma once
#include "esp_err.h"

esp_err_t telegram_start();
void      telegram_notify(const char *text);   // en cola; nunca bloquea a quien llama
