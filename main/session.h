// session.h - Maquina de estados, pulsadores y gestion de sesiones
#pragma once
#include <stdint.h>
#include "esp_err.h"

enum class Cmd : uint8_t { START_DYNAMIC, START_ISOMETRIC, STOP };

esp_err_t session_start_task();
void      session_post(Cmd c, const char *source);   // desde ThingsBoard RPC / Telegram
bool      session_is_active();
