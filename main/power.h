// power.h - Politicas de consumo: DFS, modem-sleep y Deep-sleep
#pragma once
#include <stdint.h>

void        power_init();
void        power_session_lock(bool on);       // CPU a 160 MHz fija durante la sesion
void        power_deep_sleep(const char *reason);   // no retorna
const char *power_wake_cause();
uint32_t    power_boot_count();
