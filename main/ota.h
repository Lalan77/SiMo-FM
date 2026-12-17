// ota.h - Actualizacion por HTTPS con rollback
#pragma once
#include <stddef.h>
#include "esp_err.h"

void      ota_boot_check();
void      ota_mark_valid_if_pending();
bool      ota_in_progress();
esp_err_t ota_request(const char *url, char *msg, size_t msglen);
