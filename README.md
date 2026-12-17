# SiMo-FM — firmware ESP32 (ESP-IDF 6.1.1)

Prototipo IoT experimental de monitorización EMG (SEN0240) + IMU (MPU6050) del bíceps.
**No es un dispositivo médico.** El índice 0-100 es un indicador experimental, no una probabilidad de lesión.

> Estado: compila sin errores ni avisos propios con ESP-IDF 6.1.1 (target esp32); **no probado en hardware**. Umbrales, pesos y escalas son provisionales.
>
> `mqtt` y `cJSON` ya no vienen en el núcleo de IDF 6: se descargan del IDF Component Manager (`main/idf_component.yml`) en el primer build, con conexión a internet.
> `simulate_emg` viene a `true`: la adquisición con personas no está autorizada con este montaje.

## Puesta en marcha
1. Copiar `data/config.example.json` a `data/config.json` y rellenar credenciales (o usar el portal AP).
   `data/config.json` está en `.gitignore`.
2. Si existe un `sdkconfig` antiguo, renombrarlo (p. ej. `sdkconfig.bak`) para que se apliquen los defaults.
3. `idf.py set-target esp32` (si hace falta), `idf.py fullclean`, `idf.py build`, `idf.py -p COM3 flash monitor`.
4. `idf.py flash` también escribe la partición de configuración; para actualizar solo el firmware: `idf.py app-flash` u OTA.

## Pines
| Función | GPIO |
|---|---|
| EMG SEN0240 (salida A) | 34 (ADC1_CH6) |
| MPU6050 SDA / SCL | 21 / 22 |
| Buzzer (vía NPN + 1 k) | 25 |
| Pulsador control (a GND) | 32 |
| Pulsador parada / despertar (a GND, pull-up externo 10 k recomendado) | 33 |

## Portal de configuración
Sin `config.json` válido, o con GPIO32 pulsado 3 s al arrancar: AP `SiMo-FM-XXXX`, abrir `192.168.4.1`.

## ThingsBoard RPC
`startSession {"mode":"dynamic"|"isometric"}`, `stopSession`, `getState`, `otaUpdate {"url":"https://..."}`.

## Telegram
`/estado`, `/ultima_sesion`, `/parar` (solo desde `tg_chat_id`).

`main/EMGFilters.*`: OYMotion (licencia en `main/LICENSE.md.txt`), sin cambios.
