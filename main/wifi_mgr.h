#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define WIFI_MGR_MAX_SCAN_RESULTS 12

typedef struct {
    char ssid[33];
    uint8_t channel;
    int8_t rssi;
} wifi_mgr_ap_t;

typedef void (*wifi_mgr_status_cb_t)(bool connected, const char *msg);
typedef void (*wifi_mgr_scan_cb_t)(const wifi_mgr_ap_t *list, int count);

esp_err_t wifi_mgr_init(wifi_mgr_status_cb_t status_cb);
esp_err_t wifi_mgr_scan(void);
esp_err_t wifi_mgr_scan_list(wifi_mgr_scan_cb_t cb);
esp_err_t wifi_mgr_connect(const char *ssid, const char *password);
esp_err_t wifi_mgr_connect_index(int index_1based, const char *password);
esp_err_t wifi_mgr_disconnect(void);
esp_err_t wifi_mgr_ping(const char *host);

bool wifi_mgr_is_connected(void);
bool wifi_mgr_set_default(void);
const char *wifi_mgr_get_ip(void);
const char *wifi_mgr_get_ssid(void);

#ifdef __cplusplus
}
#endif
