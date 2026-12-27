#include "wifi_mgr.h"
#include "eth_mgr.h"

#include <stdio.h>
#include <string.h>

#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/inet.h"
#include "lwip/netdb.h"
#include "lwip/sockets.h"
#include "nvs.h"
#include "ping/ping_sock.h"

static const char *TAG = "WIFI_MGR";
#define WIFI_NVS_NAMESPACE "wifi_cfg"

static wifi_mgr_status_cb_t s_status_cb = NULL;
static wifi_mgr_scan_cb_t s_scan_cb = NULL;
static esp_netif_t *s_sta_netif = NULL;
static volatile bool s_initialized = false;
static volatile bool s_scanning = false;
static volatile bool s_pinging = false;
static volatile bool s_connected = false;
static char s_ip_str[16] = {0};
static char s_ssid[33] = {0};
static char s_last_pass[65] = {0};
static char s_scan_ssids[WIFI_MGR_MAX_SCAN_RESULTS][33] = {0};
static uint16_t s_scan_count = 0;

static void save_creds_nvs(const char *ssid, const char *pass)
{
    nvs_handle_t h;
    if (nvs_open(WIFI_NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    nvs_set_str(h, "ssid", ssid ? ssid : "");
    nvs_set_str(h, "pass", pass ? pass : "");
    nvs_commit(h);
    nvs_close(h);
}

static bool load_creds_nvs(char *ssid, size_t ssid_cap, char *pass, size_t pass_cap)
{
    nvs_handle_t h;
    if (nvs_open(WIFI_NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK) {
        return false;
    }
    esp_err_t r1 = nvs_get_str(h, "ssid", ssid, &ssid_cap);
    esp_err_t r2 = nvs_get_str(h, "pass", pass, &pass_cap);
    nvs_close(h);
    return (r1 == ESP_OK && r2 == ESP_OK && ssid[0] != '\0');
}

static void notify(bool connected, const char *msg)
{
    if (s_status_cb != NULL) {
        s_status_cb(connected, msg ? msg : "");
    }
}

static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data)
{
    (void)arg;
    if (event_base == WIFI_EVENT) {
        switch (event_id) {
        case WIFI_EVENT_STA_DISCONNECTED: {
            wifi_event_sta_disconnected_t *disc = (wifi_event_sta_disconnected_t *)event_data;
            s_connected = false;
            s_ip_str[0] = '\0';
            char msg[64];
            snprintf(msg, sizeof(msg), "Disconnected (reason=%d)", disc ? disc->reason : -1);
            ESP_LOGW(TAG, "%s", msg);
            notify(false, msg);
            break;
        }
        default:
            break;
        }
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        snprintf(s_ip_str, sizeof(s_ip_str), IPSTR, IP2STR(&event->ip_info.ip));
        s_connected = true;
        esp_err_t ps_ret = esp_wifi_set_ps(WIFI_PS_NONE);
        ESP_LOGI(TAG, "esp_wifi_set_ps(NONE): %s", esp_err_to_name(ps_ret));
        if (s_ssid[0] != '\0') {
            save_creds_nvs(s_ssid, s_last_pass);
        }
        char msg[96];
        snprintf(msg, sizeof(msg), "Connected: %s (IP %s)", s_ssid, s_ip_str);
        ESP_LOGI(TAG, "%s", msg);
        notify(true, msg);
    }
}

static void scan_task(void *param)
{
    (void)param;
    s_scanning = true;
    notify(s_connected, "Scanning Wi-Fi APs...");

    wifi_scan_config_t scan_cfg = {
        .show_hidden = false,
    };
    esp_err_t ret = esp_wifi_scan_start(&scan_cfg, true);
    if (ret != ESP_OK) {
        char msg[64];
        snprintf(msg, sizeof(msg), "Scan failed: %s", esp_err_to_name(ret));
        notify(s_connected, msg);
        s_scanning = false;
        vTaskDelete(NULL);
        return;
    }

    uint16_t ap_num = WIFI_MGR_MAX_SCAN_RESULTS;
    wifi_ap_record_t ap_list[WIFI_MGR_MAX_SCAN_RESULTS];
    wifi_mgr_ap_t out_list[WIFI_MGR_MAX_SCAN_RESULTS];
    int out_count = 0;

    ret = esp_wifi_scan_get_ap_records(&ap_num, ap_list);
    if (ret != ESP_OK) {
        char msg[64];
        snprintf(msg, sizeof(msg), "Get AP records failed: %s", esp_err_to_name(ret));
        notify(s_connected, msg);
    } else if (ap_num == 0) {
        s_scan_count = 0;
        if (s_scan_cb == NULL) {
            notify(s_connected, "No Wi-Fi AP found");
        }
    } else {
        s_scan_count = ap_num;
        out_count = ap_num;
        char line[96];
        for (int i = 0; i < ap_num; i++) {
            snprintf(s_scan_ssids[i], sizeof(s_scan_ssids[i]), "%s", (const char *)ap_list[i].ssid);
            snprintf(out_list[i].ssid, sizeof(out_list[i].ssid), "%.32s", s_scan_ssids[i]);
            out_list[i].channel = ap_list[i].primary;
            out_list[i].rssi = ap_list[i].rssi;
            if (s_scan_cb == NULL) {
                snprintf(line, sizeof(line), "  [%2d] %-24.24s  ch=%2u  rssi=%d",
                         i + 1, s_scan_ssids[i],
                         (unsigned)ap_list[i].primary, ap_list[i].rssi);
                notify(s_connected, line);
            }
        }
    }

    if (s_scan_cb != NULL) {
        wifi_mgr_scan_cb_t cb = s_scan_cb;
        s_scan_cb = NULL;
        cb(out_list, out_count);
    }

    s_scanning = false;
    vTaskDelete(NULL);
}

esp_err_t wifi_mgr_init(wifi_mgr_status_cb_t status_cb)
{
    if (s_initialized) {
        return ESP_OK;
    }
    s_status_cb = status_cb;

    esp_err_t ret = esp_netif_init();
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "esp_netif_init failed: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = esp_event_loop_create_default();
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "esp_event_loop_create_default failed: %s", esp_err_to_name(ret));
        return ret;
    }

    if (s_sta_netif == NULL) {
        s_sta_netif = esp_netif_create_default_wifi_sta();
        if (s_sta_netif == NULL) {
            return ESP_FAIL;
        }
    }

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ret = esp_wifi_init(&cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_wifi_init failed: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, NULL);
    if (ret != ESP_OK) {
        return ret;
    }

    ret = esp_wifi_set_mode(WIFI_MODE_STA);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = esp_wifi_start();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_wifi_start failed: %s", esp_err_to_name(ret));
        return ret;
    }

    s_initialized = true;
    ESP_LOGI(TAG, "Wi-Fi STA initialized.");

    char saved_ssid[33] = {0};
    char saved_pass[65] = {0};
    if (load_creds_nvs(saved_ssid, sizeof(saved_ssid), saved_pass, sizeof(saved_pass))) {
        ESP_LOGI(TAG, "Auto-connecting saved Wi-Fi: %s", saved_ssid);
        wifi_mgr_connect(saved_ssid, saved_pass);
    }
    return ESP_OK;
}

esp_err_t wifi_mgr_scan(void)
{
    if (!s_initialized || s_scanning) {
        return ESP_ERR_INVALID_STATE;
    }
    s_scan_cb = NULL;
    BaseType_t ok = xTaskCreate(scan_task, "wifi_scan", 4 * 1024, NULL, 3, NULL);
    return (ok == pdPASS) ? ESP_OK : ESP_ERR_NO_MEM;
}

esp_err_t wifi_mgr_scan_list(wifi_mgr_scan_cb_t cb)
{
    if (!s_initialized || s_scanning) {
        return ESP_ERR_INVALID_STATE;
    }
    s_scan_cb = cb;
    BaseType_t ok = xTaskCreate(scan_task, "wifi_scan", 4 * 1024, NULL, 3, NULL);
    return (ok == pdPASS) ? ESP_OK : ESP_ERR_NO_MEM;
}

esp_err_t wifi_mgr_connect(const char *ssid, const char *password)
{
    if (!s_initialized || ssid == NULL || ssid[0] == '\0') {
        return ESP_ERR_INVALID_ARG;
    }

    wifi_config_t wifi_cfg = {0};
    snprintf((char *)wifi_cfg.sta.ssid, sizeof(wifi_cfg.sta.ssid), "%s", ssid);
    snprintf(s_last_pass, sizeof(s_last_pass), "%s", password ? password : "");
    if (password != NULL) {
        snprintf((char *)wifi_cfg.sta.password, sizeof(wifi_cfg.sta.password), "%s", password);
    }
    snprintf(s_ssid, sizeof(s_ssid), "%s", ssid);

    esp_wifi_disconnect();
    esp_err_t ret = esp_wifi_set_config(WIFI_IF_STA, &wifi_cfg);
    if (ret != ESP_OK) {
        return ret;
    }
    char msg[64];
    snprintf(msg, sizeof(msg), "Connecting to '%s'...", s_ssid);
    notify(false, msg);
    return esp_wifi_connect();
}

esp_err_t wifi_mgr_disconnect(void)
{
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    return esp_wifi_disconnect();
}

esp_err_t wifi_mgr_connect_index(int index_1based, const char *password)
{
    if (index_1based < 1 || index_1based > (int)s_scan_count) {
        return ESP_ERR_INVALID_ARG;
    }
    return wifi_mgr_connect(s_scan_ssids[index_1based - 1], password);
}

static void on_ping_success(esp_ping_handle_t hdl, void *args)
{
    (void)args;
    uint8_t ttl = 0;
    uint16_t seqno = 0;
    uint32_t elapsed_time = 0;
    uint32_t recv_len = 0;
    ip_addr_t target_addr;
    esp_ping_get_profile(hdl, ESP_PING_PROF_SEQNO, &seqno, sizeof(seqno));
    esp_ping_get_profile(hdl, ESP_PING_PROF_TTL, &ttl, sizeof(ttl));
    esp_ping_get_profile(hdl, ESP_PING_PROF_IPADDR, &target_addr, sizeof(target_addr));
    esp_ping_get_profile(hdl, ESP_PING_PROF_SIZE, &recv_len, sizeof(recv_len));
    esp_ping_get_profile(hdl, ESP_PING_PROF_TIMEGAP, &elapsed_time, sizeof(elapsed_time));

    char line[96];
    snprintf(line, sizeof(line), "%lu bytes from %s: seq=%u ttl=%u time=%lums",
             (unsigned long)recv_len, ipaddr_ntoa(&target_addr),
             (unsigned)seqno, (unsigned)ttl, (unsigned long)elapsed_time);
    notify(s_connected, line);
}

static void on_ping_timeout(esp_ping_handle_t hdl, void *args)
{
    (void)args;
    uint16_t seqno = 0;
    esp_ping_get_profile(hdl, ESP_PING_PROF_SEQNO, &seqno, sizeof(seqno));
    char line[64];
    snprintf(line, sizeof(line), "Request timeout for seq=%u", (unsigned)seqno);
    notify(s_connected, line);
}

static void on_ping_end(esp_ping_handle_t hdl, void *args)
{
    (void)args;
    uint32_t transmitted = 0;
    uint32_t received = 0;
    uint32_t total_time_ms = 0;
    esp_ping_get_profile(hdl, ESP_PING_PROF_REQUEST, &transmitted, sizeof(transmitted));
    esp_ping_get_profile(hdl, ESP_PING_PROF_REPLY, &received, sizeof(received));
    esp_ping_get_profile(hdl, ESP_PING_PROF_DURATION, &total_time_ms, sizeof(total_time_ms));
    char line[96];
    snprintf(line, sizeof(line), "--- %lu tx, %lu rx, time %lums ---",
             (unsigned long)transmitted, (unsigned long)received, (unsigned long)total_time_ms);
    notify(s_connected, line);
    esp_ping_delete_session(hdl);
    s_pinging = false;
}

static void ping_task(void *param)
{
    char host[64];
    snprintf(host, sizeof(host), "%s", (const char *)param);
    free(param);

    struct addrinfo hint = {
        .ai_family = AF_INET,
    };
    struct addrinfo *res = NULL;
    int err = getaddrinfo(host, NULL, &hint, &res);
    if (err != 0 || res == NULL) {
        char line[96];
        snprintf(line, sizeof(line), "ping: cannot resolve '%s'", host);
        notify(s_connected, line);
        s_pinging = false;
        vTaskDelete(NULL);
        return;
    }

    ip_addr_t target_addr = {0};
    struct sockaddr_in *in = (struct sockaddr_in *)res->ai_addr;
    target_addr.type = IPADDR_TYPE_V4;
    target_addr.u_addr.ip4.addr = in->sin_addr.s_addr;
    freeaddrinfo(res);

    char start_msg[96];
    snprintf(start_msg, sizeof(start_msg), "PING %s (%s) 4 packets:", host, ipaddr_ntoa(&target_addr));
    notify(s_connected, start_msg);

    esp_ping_config_t ping_cfg = ESP_PING_DEFAULT_CONFIG();
    ping_cfg.target_addr = target_addr;
    ping_cfg.count = 4;

    esp_ping_callbacks_t cbs = {
        .on_ping_success = on_ping_success,
        .on_ping_timeout = on_ping_timeout,
        .on_ping_end = on_ping_end,
        .cb_args = NULL,
    };

    esp_ping_handle_t ping_hdl = NULL;
    esp_err_t ret = esp_ping_new_session(&ping_cfg, &cbs, &ping_hdl);
    if (ret != ESP_OK) {
        char line[64];
        snprintf(line, sizeof(line), "ping init failed: %s", esp_err_to_name(ret));
        notify(s_connected, line);
        s_pinging = false;
        vTaskDelete(NULL);
        return;
    }
    ret = esp_ping_start(ping_hdl);
    if (ret != ESP_OK) {
        esp_ping_delete_session(ping_hdl);
        s_pinging = false;
    }
    vTaskDelete(NULL);
}

esp_err_t wifi_mgr_ping(const char *host)
{
    if (!s_initialized || (!s_connected && !eth_mgr_is_connected())) {
        return ESP_ERR_INVALID_STATE;
    }
    if (s_pinging || host == NULL || host[0] == '\0') {
        return ESP_ERR_INVALID_ARG;
    }
    char *copy = strdup(host);
    if (copy == NULL) {
        return ESP_ERR_NO_MEM;
    }
    s_pinging = true;
    BaseType_t ok = xTaskCreate(ping_task, "wifi_ping", 4 * 1024, copy, 3, NULL);
    if (ok != pdPASS) {
        free(copy);
        s_pinging = false;
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

bool wifi_mgr_is_connected(void)
{
    return s_connected;
}

bool wifi_mgr_set_default(void)
{
    if (!s_connected || s_sta_netif == NULL) {
        return false;
    }
    esp_netif_set_default_netif(s_sta_netif);
    return true;
}

const char *wifi_mgr_get_ip(void)
{
    return s_ip_str;
}

const char *wifi_mgr_get_ssid(void)
{
    return s_ssid;
}
