#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BLE_KBD_MAX_RESULTS 12

typedef enum {
    BLE_KBD_LAYOUT_JIS = 0,
    BLE_KBD_LAYOUT_US  = 1,
} ble_kbd_layout_t;

typedef struct {
    uint8_t bda[6];
    uint8_t addr_type;
    int rssi;
    uint16_t appearance;
    bool is_keyboard;
    char name[48];
} ble_kbd_device_t;

/* Receives raw byte sequences (ASCII, Ctrl codes, ESC, VT100 arrow sequences). */
typedef void (*ble_kbd_data_cb_t)(const char *data, size_t len);
typedef void (*ble_kbd_status_cb_t)(bool connected, const char *info);
typedef void (*ble_kbd_scan_cb_t)(const ble_kbd_device_t *list, int count);

esp_err_t ble_kbd_init(ble_kbd_data_cb_t data_cb, ble_kbd_status_cb_t status_cb);
esp_err_t ble_kbd_scan_and_connect(void);
esp_err_t ble_kbd_scan_list(ble_kbd_scan_cb_t cb);
esp_err_t ble_kbd_connect_device(const ble_kbd_device_t *dev);
bool ble_kbd_is_connected(void);
const char *ble_kbd_get_device_name(void);
void ble_kbd_set_layout(ble_kbd_layout_t layout);
ble_kbd_layout_t ble_kbd_get_layout(void);
const char *ble_kbd_get_layout_name(void);

#ifdef __cplusplus
}
#endif
