// net.h - WiFi STA con reconexion, SNTP y portal de configuracion por AP
#pragma once
#include "esp_err.h"

esp_err_t net_init(bool ap_mode);
void      net_start_sta();
void      net_start_portal();
void      net_stop();
