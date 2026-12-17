idf_component_register(
    SRCS "main.cpp" "EMGFilters.cpp" "shared.cpp" "app_config.cpp" "emg.cpp"
         "imu.cpp" "fatigue.cpp" "session.cpp" "buzzer.cpp" "power.cpp"
         "net.cpp" "tb_mqtt.cpp" "ota.cpp" "telegram.cpp"
    INCLUDE_DIRS "."
    EMBED_TXTFILES "../data/config.example.json"
    PRIV_REQUIRES esp_adc esp_timer esp_driver_gpio esp_driver_gptimer esp_driver_i2c
                  esp_driver_ledc esp_wifi esp_netif esp_event esp_pm esp_app_format
                  app_update esp_https_ota esp_http_client esp_http_server
                  mbedtls nvs_flash spiffs
)

# Imagen SPIFFS con el contenido de data/ (fichero de configuracion externo)
spiffs_create_partition_image(storage ../data FLASH_IN_PROJECT)
