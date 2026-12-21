// net.cpp
#include "net.h"
#include <stdlib.h>
#include <string.h>
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_netif_sntp.h"
#include "esp_random.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "app_config.h"
#include "shared.h"

static const char *TAG = "NET";
static esp_timer_handle_t s_retry_timer;
static int s_retry;
static bool s_stopping;
static bool s_sntp;
static httpd_handle_t s_httpd;

#define T(x) "<" x ">"   // etiqueta HTML
static const char PAGE_HEAD[] =
    T("!DOCTYPE html") T("html lang=\"es\"") T("head") T("meta charset=\"utf-8\"")
    T("meta name=\"viewport\" content=\"width=device-width,initial-scale=1\"")
    T("title") "SiMo-FM - Configuracion" T("/title")
    T("style") "body{font-family:sans-serif;max-width:780px;margin:auto;padding:12px}"
    "textarea{width:100%;height:60vh;font-family:monospace;font-size:13px}"
    "button{margin:6px 6px 0 0;padding:8px 14px}" T("/style") T("/head") T("body")
    T("h2") "SiMo-FM - fichero de configuracion" T("/h2")
    T("p") "Edita config.json. Los secretos se muestran como *** y, si no los cambias, se conservan. "
    "Los cambios se aplican al reiniciar." T("/p")
    T("form method=\"post\" action=\"/save\"") T("textarea name=\"c\"");
static const char PAGE_TAIL[] =
    T("/textarea") T("br") T("button type=\"submit\"") "Guardar y reiniciar" T("/button") T("/form")
    T("form method=\"post\" action=\"/reboot\"") T("button type=\"submit\"") "Reiniciar sin cambios"
    T("/button") T("/form") T("p") "Exportar (sin secretos): GET /config.json" T("/p") T("/body") T("/html");

static void retry_cb(void *)
{
    if (!s_stopping) esp_wifi_connect();
}

static void restart_cb(void *) { esp_restart(); }

static void restart_in(uint64_t us)
{
    esp_timer_create_args_t a = {};
    a.callback = restart_cb;
    a.name = "restart";
    esp_timer_handle_t t;
    if (esp_timer_create(&a, &t) == ESP_OK) esp_timer_start_once(t, us);
}

static void on_time_sync(struct timeval *)
{
    xEventGroupSetBits(g_evt, EVT_TIME_SYNC);
    ESP_LOGI(TAG, "Hora sincronizada por SNTP");
}

static void start_sntp()
{
    if (s_sntp) return;
    s_sntp = true;
    setenv("TZ", "CET-1CEST,M3.5.0,M10.5.0/3", 1);   // hora peninsular espanola
    tzset();
    esp_sntp_config_t c = {};
    c.start = true;
    c.wait_for_sync = true;
    c.sync_cb = on_time_sync;
    c.ip_event_to_renew = IP_EVENT_STA_GOT_IP;
    c.num_of_servers = 1;
    c.servers[0] = "pool.ntp.org";
    esp_netif_sntp_init(&c);
}

static void on_event(void *, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        xEventGroupClearBits(g_evt, EVT_WIFI_UP);
        if (s_stopping) return;
        const int delay_s = 1 << (s_retry < 6 ? s_retry : 6);   // 1, 2, 4 ... 64 s
        s_retry++;
		auto *d = (wifi_event_sta_disconnected_t *) data;
		ESP_LOGW(TAG, "motivo %d", d->reason);
        ESP_LOGW(TAG, "WiFi desconectada; reintento %d en %d s", s_retry, delay_s);
        esp_timer_stop(s_retry_timer);
        esp_timer_start_once(s_retry_timer, (uint64_t)delay_s * 1000000ULL);
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        const ip_event_got_ip_t *e = (const ip_event_got_ip_t *)data;
        ESP_LOGI(TAG, "Conectado, IP " IPSTR, IP2STR(&e->ip_info.ip));
        s_retry = 0;
        xEventGroupSetBits(g_evt, EVT_WIFI_UP);
        start_sntp();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_AP_STACONNECTED) {
        ESP_LOGI(TAG, "Cliente conectado al AP de configuracion");
    }
}

esp_err_t net_init(bool ap_mode)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    if (ap_mode) esp_netif_create_default_wifi_ap();
    else esp_netif_create_default_wifi_sta();
    wifi_init_config_t wc = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&wc));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));   // el fichero de configuracion es la unica fuente
    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_event, nullptr, nullptr));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_event, nullptr, nullptr));
    esp_timer_create_args_t a = {};
    a.callback = retry_cb;
    a.name = "wifi_retry";
    return esp_timer_create(&a, &s_retry_timer);
}

void net_start_sta()
{
    wifi_config_t w = {};
    strlcpy((char *)w.sta.ssid, g_cfg.wifi_ssid, sizeof(w.sta.ssid));
    const bool has_pass = cfg_is_set(g_cfg.wifi_pass);
    if (has_pass) strlcpy((char *)w.sta.password, g_cfg.wifi_pass, sizeof(w.sta.password));
    w.sta.threshold.authmode = has_pass ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &w));
    ESP_ERROR_CHECK(esp_wifi_start());
		esp_wifi_set_max_tx_power(44); // 11 dBm (unidades de 0,25 dBm)
    esp_wifi_set_ps(WIFI_PS_MIN_MODEM);   // modem-sleep entre balizas
    ESP_LOGI(TAG, "Conectando a la red configurada...");
}

// ---------- Portal de configuracion ----------

static int hexval(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    c |= 0x20;
    return (c >= 'a' && c <= 'f') ? c - 'a' + 10 : -1;
}

static void url_decode(char *s)
{
    char *o = s;
    for (char *p = s; *p; p++) {
        if (*p == '+') {
            *o++ = ' ';
        } else if (*p == '%' && hexval(p[1]) >= 0 && hexval(p[2]) >= 0) {
            *o++ = (char)(hexval(p[1]) * 16 + hexval(p[2]));
            p += 2;
        } else {
            *o++ = *p;
        }
    }
    *o = '\0';
}

static esp_err_t h_root(httpd_req_t *r)
{
    httpd_resp_set_type(r, "text/html");
    httpd_resp_send_chunk(r, PAGE_HEAD, HTTPD_RESP_USE_STRLEN);
    char *j = config_get_masked_json();
    char buf[128];
    int n = 0;
    for (const char *p = j ? j : ""; *p; p++) {   // escape HTML del contenido del textarea
        const char *rep = (*p == '&') ? "&amp;" : (*p == '<') ? "&lt;" : (*p == '>') ? "&gt;" : nullptr;
        if (n > (int)sizeof(buf) - 8) { httpd_resp_send_chunk(r, buf, n); n = 0; }
        if (rep) { const size_t l = strlen(rep); memcpy(buf + n, rep, l); n += l; }
        else buf[n++] = *p;
    }
    if (n) httpd_resp_send_chunk(r, buf, n);
    free(j);
    httpd_resp_send_chunk(r, PAGE_TAIL, HTTPD_RESP_USE_STRLEN);
    return httpd_resp_send_chunk(r, nullptr, 0);
}

static esp_err_t h_get_cfg(httpd_req_t *r)
{
    char *j = config_get_masked_json();
    httpd_resp_set_type(r, "application/json");
    httpd_resp_set_hdr(r, "Content-Disposition", "attachment; filename=config.json");
    const esp_err_t e = httpd_resp_send(r, j ? j : "{}", HTTPD_RESP_USE_STRLEN);
    free(j);
    return e;
}

static esp_err_t h_save(httpd_req_t *r)
{
    if (r->content_len <= 0 || r->content_len > 16384) {
        httpd_resp_send_err(r, HTTPD_400_BAD_REQUEST, "Tamano no valido");
        return ESP_FAIL;
    }
    char *b = (char *)malloc(r->content_len + 1);
    if (!b) {
        httpd_resp_send_err(r, HTTPD_500_INTERNAL_SERVER_ERROR, "Sin memoria");
        return ESP_FAIL;
    }
    int got = 0;
    while (got < (int)r->content_len) {
        const int n = httpd_req_recv(r, b + got, r->content_len - got);
        if (n == HTTPD_SOCK_ERR_TIMEOUT) continue;
        if (n <= 0) { free(b); return ESP_FAIL; }
        got += n;
    }
    b[got] = '\0';
    char *val = (strncmp(b, "c=", 2) == 0) ? b + 2 : b;
    url_decode(val);
    char err[96] = "";
    const esp_err_t e = config_save_json(val, err, sizeof(err));
    free(b);
    httpd_resp_set_type(r, "text/plain");
    if (e != ESP_OK) {
        httpd_resp_set_status(r, "400 Bad Request");
        return httpd_resp_sendstr(r, err);
    }
    httpd_resp_sendstr(r, "Guardado. Reiniciando...");
    restart_in(1500000);
    return ESP_OK;
}

static esp_err_t h_reboot(httpd_req_t *r)
{
    httpd_resp_set_type(r, "text/plain");
    httpd_resp_sendstr(r, "Reiniciando...");
    restart_in(1000000);
    return ESP_OK;
}

static void add_uri(const char *uri, httpd_method_t method, esp_err_t (*fn)(httpd_req_t *))
{
    httpd_uri_t u = {};
    u.uri = uri;
    u.method = method;
    u.handler = fn;
    httpd_register_uri_handler(s_httpd, &u);
}

void net_start_portal()
{
    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP);
    char ssid[32];
    snprintf(ssid, sizeof(ssid), "SiMo-FM-%02X%02X", mac[4], mac[5]);
    char pass[65];
    if (cfg_is_set(g_cfg.ap_pass)) {
        strlcpy(pass, g_cfg.ap_pass, sizeof(pass));
    } else {
        // Sin ap_pass: contrasena aleatoria de un solo uso, visible solo por el puerto serie
        static const char al[] = "abcdefghjkmnpqrstuvwxyz23456789";
        for (int i = 0; i < 10; i++) pass[i] = al[esp_random() % (sizeof(al) - 1)];
        pass[10] = '\0';
        ESP_LOGW(TAG, "Contrasena temporal del AP: %s", pass);
    }
    wifi_config_t w = {};
    strlcpy((char *)w.ap.ssid, ssid, sizeof(w.ap.ssid));
    w.ap.ssid_len = strlen(ssid);
    strlcpy((char *)w.ap.password, pass, sizeof(w.ap.password));
    w.ap.channel = 6;
    w.ap.max_connection = 2;
    w.ap.authmode = WIFI_AUTH_WPA2_PSK;
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &w));
    ESP_ERROR_CHECK(esp_wifi_start());
		esp_wifi_set_max_tx_power(44); // 11 dBm (unidades de 0,25 dBm)

    httpd_config_t hc = HTTPD_DEFAULT_CONFIG();
    hc.stack_size = 6144;
    if (httpd_start(&s_httpd, &hc) == ESP_OK) {
        add_uri("/", HTTP_GET, h_root);
        add_uri("/config.json", HTTP_GET, h_get_cfg);
        add_uri("/save", HTTP_POST, h_save);
        add_uri("/reboot", HTTP_POST, h_reboot);
    } else {
        ESP_LOGE(TAG, "No se pudo iniciar el servidor HTTP");
    }
    snap_lock();
    g_snap.state = SysState::PORTAL;
    snap_unlock();
    xEventGroupSetBits(g_evt, EVT_PORTAL);
    ESP_LOGW(TAG, "AP '%s' activo: abrir 192.168.4.1 en el navegador (reinicio automatico a los 10 min)", ssid);
    restart_in(600ULL * 1000000ULL);
}

void net_stop()
{
    s_stopping = true;
    if (s_retry_timer) esp_timer_stop(s_retry_timer);
    esp_wifi_disconnect();
    esp_wifi_stop();
}
