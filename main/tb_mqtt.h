// tb_mqtt.h - ThingsBoard Cloud por MQTT sobre TLS (puerto 8883)
#pragma once
#include "esp_err.h"
#include "cJSON.h"

esp_err_t tb_start();
void      tb_event(const char *event, const char *detail);   // telemetria de evento inmediata (QoS 1)
void      tb_publish_summary(const char *summary_json);      // resumen de sesion (QoS 1, con reintento)
void      tb_notify_sleep(const char *reason);               // atributo sleeping=true antes del Deep-sleep
void tb_set_auto_publish(bool on);       // false = no publica la telemetria periodica propia
bool tb_publish_values(cJSON *values);   // publica un objeto JSON (se queda con el y lo libera)