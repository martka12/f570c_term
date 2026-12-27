#include "ble_kbd.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "esp_bt.h"
#include "esp_hid_gap.h"
#include "esp_hidh.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "host/ble_gap.h"
#include "host/ble_hs.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "nvs.h"
#include "nvs_flash.h"

static const char *TAG = "BLE_KBD";

#define BLE_NVS_NAMESPACE     "ble_cfg"
#define SCAN_DURATION_SECONDS 5
#define KEY_REPEAT_DELAY_MS   400
#define KEY_REPEAT_RATE_MS    45
#define ESP_BD_ADDR_STR       "%02x:%02x:%02x:%02x:%02x:%02x"
#define ESP_BD_ADDR_HEX(addr) addr[0], addr[1], addr[2], addr[3], addr[4], addr[5]

static ble_kbd_data_cb_t s_data_cb = NULL;
static ble_kbd_status_cb_t s_status_cb = NULL;
static ble_kbd_scan_cb_t s_scan_cb = NULL;
static bool s_auto_connect_on_scan = true;
static volatile bool s_initialized = false;
static volatile bool s_scanning = false;
static volatile bool s_direct_connecting = false;
static volatile bool s_connected = false;
static char s_dev_name[64] = {0};
static uint8_t s_prev_keys[6] = {0};
static uint8_t s_pending_addr_type = 0;
static volatile ble_kbd_layout_t s_layout = BLE_KBD_LAYOUT_US;

/* Key repeat state */
static portMUX_TYPE s_repeat_mux = portMUX_INITIALIZER_UNLOCKED;
static char s_repeat_seq[8] = {0};
static size_t s_repeat_len = 0;
static uint8_t s_repeat_keycode = 0;
static uint32_t s_repeat_gen = 0;
static TaskHandle_t s_repeat_task = NULL;

void ble_store_config_init(void);

/* Japanese (JIS 106/109) layout USB HID keycode -> ASCII/control byte */
static char hid_usage_to_ascii(uint8_t keycode, bool shift, bool ctrl)
{
    if (ctrl) {
        if (keycode >= 0x04 && keycode <= 0x1D) {
            return (char)(keycode - 0x03); /* Ctrl+A..Z -> 0x01..0x1A */
        }
        if (keycode == 0x30) {
            return 0x1B; /* Ctrl+[ -> ESC */
        }
        if (keycode == 0x89 || keycode == 0x87) {
            return 0x1C; /* Ctrl+\ -> FS */
        }
        if (keycode == 0x31 || keycode == 0x32) {
            return 0x1D; /* Ctrl+] -> GS */
        }
    }
    if (keycode >= 0x04 && keycode <= 0x1D) {
        char base = (char)('a' + (keycode - 0x04));
        return shift ? (char)(base - ('a' - 'A')) : base;
    }
    switch (keycode) {
    case 0x1E: return shift ? '!' : '1';
    case 0x1F: return shift ? '"' : '2';
    case 0x20: return shift ? '#' : '3';
    case 0x21: return shift ? '$' : '4';
    case 0x22: return shift ? '%' : '5';
    case 0x23: return shift ? '&' : '6';
    case 0x24: return shift ? '\'' : '7';
    case 0x25: return shift ? '(' : '8';
    case 0x26: return shift ? ')' : '9';
    case 0x27: return shift ? 0 : '0';
    case 0x28: return '\n'; /* Enter */
    case 0x29: return 0x1B; /* Escape */
    case 0x2A: return '\b'; /* Backspace */
    case 0x2B: return '\t'; /* Tab */
    case 0x2C: return ' ';  /* Space */
    case 0x2D: return shift ? '=' : '-';
    case 0x2E: return shift ? '~' : '^';
    case 0x2F: return shift ? '`' : '@';
    case 0x30: return shift ? '{' : '[';
    case 0x31:
    case 0x32: return shift ? '}' : ']'; /* JIS closing bracket (Non-US #/~) */
    case 0x33: return shift ? '+' : ';';
    case 0x34: return shift ? '*' : ':';
    case 0x36: return shift ? '<' : ',';
    case 0x37: return shift ? '>' : '.';
    case 0x38: return shift ? '?' : '/';
    case 0x87: return shift ? '_' : '\\'; /* JIS Ro key (\ / _) */
    case 0x89: return shift ? '|' : '\\'; /* JIS Yen key (\ / |) */
    default:   return 0;
    }
}

/* US ANSI 104 layout USB HID keycode -> ASCII/control byte */
static char hid_usage_to_ascii_us(uint8_t keycode, bool shift, bool ctrl)
{
    if (ctrl) {
        if (keycode >= 0x04 && keycode <= 0x1D) {
            return (char)(keycode - 0x03); /* Ctrl+A..Z -> 0x01..0x1A */
        }
        if (keycode == 0x2F) {
            return 0x1B; /* Ctrl+[ -> ESC */
        }
        if (keycode == 0x31) {
            return 0x1C; /* Ctrl+\ -> FS */
        }
        if (keycode == 0x30) {
            return 0x1D; /* Ctrl+] -> GS */
        }
    }
    if (keycode >= 0x04 && keycode <= 0x1D) {
        char base = (char)('a' + (keycode - 0x04));
        return shift ? (char)(base - ('a' - 'A')) : base;
    }
    switch (keycode) {
    case 0x1E: return shift ? '!' : '1';
    case 0x1F: return shift ? '@' : '2';
    case 0x20: return shift ? '#' : '3';
    case 0x21: return shift ? '$' : '4';
    case 0x22: return shift ? '%' : '5';
    case 0x23: return shift ? '^' : '6';
    case 0x24: return shift ? '&' : '7';
    case 0x25: return shift ? '*' : '8';
    case 0x26: return shift ? '(' : '9';
    case 0x27: return shift ? ')' : '0';
    case 0x28: return '\n'; /* Enter */
    case 0x29: return 0x1B; /* Escape */
    case 0x2A: return '\b'; /* Backspace */
    case 0x2B: return '\t'; /* Tab */
    case 0x2C: return ' ';  /* Space */
    case 0x2D: return shift ? '_' : '-';
    case 0x2E: return shift ? '+' : '=';
    case 0x2F: return shift ? '{' : '[';
    case 0x30: return shift ? '}' : ']';
    case 0x31: return shift ? '|' : '\\';
    case 0x33: return shift ? ':' : ';';
    case 0x34: return shift ? '"' : '\'';
    case 0x35: return shift ? '~' : '`';
    case 0x36: return shift ? '<' : ',';
    case 0x37: return shift ? '>' : '.';
    case 0x38: return shift ? '?' : '/';
    default:   return 0;
    }
}

/* Map USB HID keycode + modifiers to ASCII, Ctrl byte, or VT100 escape sequence. */
static size_t hid_usage_to_seq(uint8_t keycode, bool shift, bool ctrl, char out[8], bool *repeatable)
{
    *repeatable = false;
    switch (keycode) {
    case 0x4F: memcpy(out, "\x1b[C", 3); *repeatable = true; return 3; /* Right */
    case 0x50: memcpy(out, "\x1b[D", 3); *repeatable = true; return 3; /* Left */
    case 0x51: memcpy(out, "\x1b[B", 3); *repeatable = true; return 3; /* Down */
    case 0x52: memcpy(out, "\x1b[A", 3); *repeatable = true; return 3; /* Up */
    case 0x4C: memcpy(out, "\x1b[3~", 4); *repeatable = true; return 4; /* Delete */
    case 0x4A: memcpy(out, "\x1b[H", 3); return 3; /* Home */
    case 0x4D: memcpy(out, "\x1b[F", 3); return 3; /* End */
    case 0x4B: memcpy(out, "\x1b[5~", 4); return 4; /* PageUp */
    case 0x4E: memcpy(out, "\x1b[6~", 4); return 4; /* PageDown */
    default: break;
    }

    char ch = (s_layout == BLE_KBD_LAYOUT_US)
                  ? hid_usage_to_ascii_us(keycode, shift, ctrl)
                  : hid_usage_to_ascii(keycode, shift, ctrl);
    if (ch == 0) {
        return 0;
    }
    out[0] = ch;
    *repeatable = (ch == '\b' || ch == '\t' || (ch >= 0x20 && ch <= 0x7E));
    return 1;
}

static bool key_in_list(uint8_t key, const uint8_t *list)
{
    for (int i = 0; i < 6; i++) {
        if (list[i] == key) {
            return true;
        }
    }
    return false;
}

static void repeat_task(void *param)
{
    (void)param;
    uint32_t last_gen = 0;
    while (1) {
        char seq_copy[8];
        size_t len = 0;
        uint32_t gen = 0;
        portENTER_CRITICAL(&s_repeat_mux);
        len = s_repeat_len;
        gen = s_repeat_gen;
        if (len > 0 && len <= sizeof(seq_copy)) {
            memcpy(seq_copy, s_repeat_seq, len);
        }
        portEXIT_CRITICAL(&s_repeat_mux);

        if (len == 0) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        if (gen != last_gen) {
            last_gen = gen;
            vTaskDelay(pdMS_TO_TICKS(KEY_REPEAT_DELAY_MS));
            portENTER_CRITICAL(&s_repeat_mux);
            len = (s_repeat_gen == gen) ? s_repeat_len : 0;
            if (len > 0 && len <= sizeof(seq_copy)) {
                memcpy(seq_copy, s_repeat_seq, len);
            }
            portEXIT_CRITICAL(&s_repeat_mux);
            if (len == 0) {
                continue;
            }
        }
        if (s_data_cb != NULL && len > 0) {
            s_data_cb(seq_copy, len);
        }
        vTaskDelay(pdMS_TO_TICKS(KEY_REPEAT_RATE_MS));
    }
}

static void handle_keyboard_report(const uint8_t *data, size_t len)
{
    if (data == NULL || len < 8) {
        ESP_LOGW(TAG, "HID kbd short report len=%u", (unsigned)len);
        return;
    }

    uint8_t mod = data[0];
    bool ctrl = (mod & (0x01 | 0x10)) != 0;  /* Left/Right Ctrl */
    bool shift = (mod & (0x02 | 0x20)) != 0; /* Left/Right Shift */
    const uint8_t *keys = &data[2];

    for (int i = 0; i < 6; i++) {
        uint8_t k = keys[i];
        if (k == 0) {
            continue;
        }
        if (!key_in_list(k, s_prev_keys)) {
            char seq[8];
            bool rep = false;
            size_t seq_len = hid_usage_to_seq(k, shift, ctrl, seq, &rep);
            if (seq_len > 0) {
                if (s_data_cb != NULL) {
                    s_data_cb(seq, seq_len);
                }
                if (rep) {
                    portENTER_CRITICAL(&s_repeat_mux);
                    s_repeat_keycode = k;
                    memcpy(s_repeat_seq, seq, seq_len);
                    s_repeat_len = seq_len;
                    s_repeat_gen++;
                    portEXIT_CRITICAL(&s_repeat_mux);
                } else {
                    portENTER_CRITICAL(&s_repeat_mux);
                    s_repeat_len = 0;
                    s_repeat_keycode = 0;
                    portEXIT_CRITICAL(&s_repeat_mux);
                }
            }
        }
    }

    /* Stop repeat once the repeating key is released */
    portENTER_CRITICAL(&s_repeat_mux);
    if (s_repeat_keycode != 0 && !key_in_list(s_repeat_keycode, keys)) {
        s_repeat_len = 0;
        s_repeat_keycode = 0;
    }
    portEXIT_CRITICAL(&s_repeat_mux);

    memcpy(s_prev_keys, keys, 6);
}

static void notify_status(bool connected, const char *info)
{
    if (s_status_cb != NULL) {
        s_status_cb(connected, info ? info : "");
    }
}

static void save_last_dev_nvs(const uint8_t bda[6], uint8_t addr_type, const char *name)
{
    if (bda == NULL) {
        return;
    }
    nvs_handle_t h;
    if (nvs_open(BLE_NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    nvs_set_blob(h, "bda", bda, 6);
    nvs_set_u8(h, "addr_type", addr_type);
    nvs_set_str(h, "name", (name && name[0] != '\0') ? name : "BLE HID");
    nvs_commit(h);
    nvs_close(h);
}

static bool load_last_dev_nvs(ble_kbd_device_t *out)
{
    if (out == NULL) {
        return false;
    }
    memset(out, 0, sizeof(*out));
    nvs_handle_t h;
    if (nvs_open(BLE_NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK) {
        return false;
    }
    size_t bda_len = 6;
    esp_err_t ret = nvs_get_blob(h, "bda", out->bda, &bda_len);
    if (ret != ESP_OK || bda_len != 6) {
        nvs_close(h);
        return false;
    }
    if (nvs_get_u8(h, "addr_type", &out->addr_type) != ESP_OK) {
        nvs_close(h);
        return false;
    }
    size_t name_len = sizeof(out->name);
    if (nvs_get_str(h, "name", out->name, &name_len) != ESP_OK || out->name[0] == '\0') {
        snprintf(out->name, sizeof(out->name), ESP_BD_ADDR_STR, ESP_BD_ADDR_HEX(out->bda));
    }
    nvs_close(h);
    return true;
}

static void auto_conn_task(void *param)
{
    (void)param;
    ble_kbd_device_t saved;
    if (!load_last_dev_nvs(&saved)) {
        vTaskDelete(NULL);
        return;
    }

    /* Wait for NimBLE host stack to sync before opening a connection. */
    for (int i = 0; i < 40 && !ble_hs_is_enabled(); i++) {
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    vTaskDelay(pdMS_TO_TICKS(500));

    if (s_connected || s_scanning) {
        vTaskDelete(NULL);
        return;
    }

    char msg[96];
    snprintf(msg, sizeof(msg), "Auto-connecting: %s", saved.name);
    ESP_LOGI(TAG, "Auto-connecting saved BLE HID: " ESP_BD_ADDR_STR " (type=%u) %s",
             ESP_BD_ADDR_HEX(saved.bda), saved.addr_type, saved.name);
    notify_status(false, msg);
    s_pending_addr_type = saved.addr_type;
    s_direct_connecting = true;
    esp_hidh_dev_open(saved.bda, ESP_HID_TRANSPORT_BLE, saved.addr_type);

    /* Wait up to 4s for direct reconnect */
    for (int i = 0; i < 40 && !s_connected && !s_scanning; i++) {
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    if (s_connected || s_scanning) {
        s_direct_connecting = false;
        vTaskDelete(NULL);
        return;
    }

    /* Fallback: keyboard may have rotated its random static address.
     * Cancel pending direct connect and scan for matching suffix / name / keyboard. */
    ble_gap_conn_cancel();
    s_direct_connecting = false;
    vTaskDelay(pdMS_TO_TICKS(200));
    if (s_connected || s_scanning) {
        vTaskDelete(NULL);
        return;
    }

    s_scanning = true;
    ESP_LOGI(TAG, "Direct reconnect timed out; scanning for BLE HID...");
    size_t results_len = 0;
    esp_hid_scan_result_t *results = NULL;
    esp_hid_scan(SCAN_DURATION_SECONDS, &results_len, &results);
    esp_hid_scan_result_t *chosen = NULL;
    ble_kbd_device_t list[BLE_KBD_MAX_RESULTS];
    int count = 0;

    for (esp_hid_scan_result_t *r = results; r != NULL; r = r->next) {
        if (r->transport != ESP_HID_TRANSPORT_BLE) {
            continue;
        }
        if (count < BLE_KBD_MAX_RESULTS) {
            ble_kbd_device_t *d = &list[count++];
            memcpy(d->bda, r->bda, 6);
            d->addr_type = r->ble.addr_type;
            d->rssi = r->rssi;
            d->appearance = r->ble.appearance;
            d->is_keyboard = (r->usage == ESP_HID_USAGE_KEYBOARD);
            if (r->name && r->name[0] != '\0') {
                snprintf(d->name, sizeof(d->name), "%s", r->name);
            } else {
                snprintf(d->name, sizeof(d->name), ESP_BD_ADDR_STR, ESP_BD_ADDR_HEX(r->bda));
            }
        }
        bool exact = (memcmp(r->bda, saved.bda, 6) == 0);
        bool suffix_match = (memcmp(&r->bda[2], &saved.bda[2], 4) == 0);
        bool name_match = (r->name && r->name[0] != '\0' && strcmp(r->name, saved.name) == 0);
        if (exact || suffix_match || name_match) {
            chosen = r;
        } else if (chosen == NULL && r->usage == ESP_HID_USAGE_KEYBOARD) {
            chosen = r;
        }
    }

    if (s_scan_cb != NULL) {
        ble_kbd_scan_cb_t cb = s_scan_cb;
        s_scan_cb = NULL;
        cb(list, count);
    } else if (chosen != NULL && !s_connected) {
        snprintf(msg, sizeof(msg), "Connecting: %s",
                 (chosen->name && chosen->name[0] != '\0') ? chosen->name : saved.name);
        ESP_LOGI(TAG, "Fallback auto-connect: " ESP_BD_ADDR_STR " (type=%u)",
                 ESP_BD_ADDR_HEX(chosen->bda), chosen->ble.addr_type);
        notify_status(false, msg);
        s_pending_addr_type = chosen->ble.addr_type;
        esp_hidh_dev_open(chosen->bda, chosen->transport, chosen->ble.addr_type);
    }
    if (results != NULL) {
        esp_hid_scan_results_free(results);
    }
    s_scanning = false;
    vTaskDelete(NULL);
}

static void hidh_callback(void *handler_args, esp_event_base_t base, int32_t id, void *event_data)
{
    (void)handler_args;
    (void)base;
    esp_hidh_event_t event = (esp_hidh_event_t)id;
    esp_hidh_event_data_t *param = (esp_hidh_event_data_t *)event_data;

    switch (event) {
    case ESP_HIDH_OPEN_EVENT: {
        s_direct_connecting = false;
        if (param->open.status == ESP_OK) {
            const uint8_t *bda = esp_hidh_dev_bda_get(param->open.dev);
            const char *name = esp_hidh_dev_name_get(param->open.dev);
            s_connected = true;
            memset(s_prev_keys, 0, sizeof(s_prev_keys));
            snprintf(s_dev_name, sizeof(s_dev_name), "%s", name ? name : "BLE HID");
            if (bda) {
                ESP_LOGI(TAG, ESP_BD_ADDR_STR " OPEN: %s", ESP_BD_ADDR_HEX(bda), s_dev_name);
                save_last_dev_nvs(bda, s_pending_addr_type, s_dev_name);
            }
            notify_status(true, s_dev_name);
        } else {
            ESP_LOGE(TAG, "HIDH OPEN failed (status=%d)", param->open.status);
            s_connected = false;
            s_dev_name[0] = '\0';
            notify_status(false, "BLE open failed");
        }
        break;
    }
    case ESP_HIDH_INPUT_EVENT: {
        if (param->input.usage == ESP_HID_USAGE_KEYBOARD) {
            handle_keyboard_report(param->input.data, param->input.length);
        }
        break;
    }
    case ESP_HIDH_BATTERY_EVENT: {
        ESP_LOGI(TAG, "Battery: %d%%", param->battery.level);
        break;
    }
    case ESP_HIDH_CLOSE_EVENT: {
        ESP_LOGI(TAG, "HIDH CLOSE: %s", s_dev_name);
        s_connected = false;
        s_dev_name[0] = '\0';
        s_repeat_len = 0;
        s_repeat_keycode = 0;
        memset(s_prev_keys, 0, sizeof(s_prev_keys));
        notify_status(false, "BLE disconnected");
        break;
    }
    default:
        break;
    }
}

static void ble_hid_host_task(void *param)
{
    (void)param;
    ESP_LOGI(TAG, "NimBLE host task started");
    nimble_port_run();
    nimble_port_freertos_deinit();
}

static void scan_task(void *param)
{
    (void)param;
    s_scanning = true;
    notify_status(s_connected, "Scanning BLE HID (5s)...");

    size_t results_len = 0;
    esp_hid_scan_result_t *results = NULL;
    esp_hid_scan(SCAN_DURATION_SECONDS, &results_len, &results);
    ESP_LOGI(TAG, "BLE HID scan done: %u result(s)", (unsigned)results_len);

    ble_kbd_device_t list[BLE_KBD_MAX_RESULTS];
    int count = 0;
    esp_hid_scan_result_t *chosen = NULL;

    for (esp_hid_scan_result_t *r = results; r != NULL; r = r->next) {
        if (r->transport != ESP_HID_TRANSPORT_BLE) {
            continue;
        }
        ESP_LOGI(TAG, "Found BLE HID: " ESP_BD_ADDR_STR " RSSI=%d usage=%s app=0x%04x name='%s'",
                 ESP_BD_ADDR_HEX(r->bda), r->rssi, esp_hid_usage_str(r->usage),
                 r->ble.appearance, r->name ? r->name : "");
        if (count < BLE_KBD_MAX_RESULTS) {
            ble_kbd_device_t *d = &list[count++];
            memcpy(d->bda, r->bda, 6);
            d->addr_type = r->ble.addr_type;
            d->rssi = r->rssi;
            d->appearance = r->ble.appearance;
            d->is_keyboard = (r->usage == ESP_HID_USAGE_KEYBOARD);
            if (r->name && r->name[0] != '\0') {
                snprintf(d->name, sizeof(d->name), "%s", r->name);
            } else {
                snprintf(d->name, sizeof(d->name), ESP_BD_ADDR_STR, ESP_BD_ADDR_HEX(r->bda));
            }
        }
        if (r->usage == ESP_HID_USAGE_KEYBOARD && chosen == NULL) {
            chosen = r;
        } else if (chosen == NULL) {
            chosen = r;
        }
    }

    if (s_auto_connect_on_scan) {
        if (chosen != NULL) {
            char msg[96];
            snprintf(msg, sizeof(msg), "Connecting: %s", chosen->name ? chosen->name : "BLE HID");
            notify_status(false, msg);
            s_pending_addr_type = chosen->ble.addr_type;
            esp_hidh_dev_open(chosen->bda, chosen->transport, chosen->ble.addr_type);
        } else {
            notify_status(s_connected, "No BLE HID device found");
        }
    } else if (s_scan_cb != NULL) {
        ble_kbd_scan_cb_t cb = s_scan_cb;
        s_scan_cb = NULL;
        cb(list, count);
    }

    if (results != NULL) {
        esp_hid_scan_results_free(results);
    }
    s_scanning = false;
    vTaskDelete(NULL);
}

esp_err_t ble_kbd_init(ble_kbd_data_cb_t data_cb, ble_kbd_status_cb_t status_cb)
{
    if (s_initialized) {
        return ESP_OK;
    }
    s_data_cb = data_cb;
    s_status_cb = status_cb;

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "nvs_flash_init failed: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = esp_hid_gap_init(HID_HOST_MODE);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_hid_gap_init failed: %s", esp_err_to_name(ret));
        return ret;
    }

    const esp_hidh_config_t config = {
        .callback = hidh_callback,
        .event_stack_size = 4096,
        .callback_arg = NULL,
    };
    ret = esp_hidh_init(&config);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_hidh_init failed: %s", esp_err_to_name(ret));
        return ret;
    }

    ble_store_config_init();
    ble_hs_cfg.store_status_cb = ble_store_util_status_rr;
    ble_hs_cfg.sm_io_cap = BLE_HS_IO_NO_INPUT_OUTPUT;
    ble_hs_cfg.sm_bonding = 1;
    ble_hs_cfg.sm_mitm = 0;
    ble_hs_cfg.sm_sc = 1;
    ble_hs_cfg.sm_our_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    nimble_port_freertos_init(ble_hid_host_task);

    if (s_repeat_task == NULL) {
        xTaskCreate(repeat_task, "ble_kbd_rep", 3 * 1024, NULL, 3, &s_repeat_task);
    }

    s_initialized = true;
    {
        nvs_handle_t h;
        if (nvs_open(BLE_NVS_NAMESPACE, NVS_READONLY, &h) == ESP_OK) {
            uint8_t lay = 0;
            if (nvs_get_u8(h, "layout", &lay) == ESP_OK && lay <= BLE_KBD_LAYOUT_US) {
                s_layout = (ble_kbd_layout_t)lay;
            }
            nvs_close(h);
        }
    }
    ESP_LOGI(TAG, "BLE HID keyboard host initialized (layout=%s).", ble_kbd_get_layout_name());
    xTaskCreate(auto_conn_task, "ble_kbd_auto", 4 * 1024, NULL, 3, NULL);
    return ESP_OK;
}

esp_err_t ble_kbd_scan_and_connect(void)
{
    if (!s_initialized || s_scanning) {
        return ESP_ERR_INVALID_STATE;
    }
    s_auto_connect_on_scan = true;
    s_scan_cb = NULL;
    BaseType_t ok = xTaskCreate(scan_task, "ble_kbd_scan", 6 * 1024, NULL, 3, NULL);
    return (ok == pdPASS) ? ESP_OK : ESP_ERR_NO_MEM;
}

esp_err_t ble_kbd_scan_list(ble_kbd_scan_cb_t cb)
{
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    if (s_scanning) {
        /* Attach callback to the already-running scan so the modal receives its results. */
        s_auto_connect_on_scan = false;
        s_scan_cb = cb;
        return ESP_OK;
    }
    if (s_direct_connecting) {
        ble_gap_conn_cancel();
        s_direct_connecting = false;
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    s_auto_connect_on_scan = false;
    s_scan_cb = cb;
    BaseType_t ok = xTaskCreate(scan_task, "ble_kbd_scan", 6 * 1024, NULL, 3, NULL);
    return (ok == pdPASS) ? ESP_OK : ESP_ERR_NO_MEM;
}

esp_err_t ble_kbd_connect_device(const ble_kbd_device_t *dev)
{
    if (!s_initialized || dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    char msg[96];
    snprintf(msg, sizeof(msg), "Connecting: %s", dev->name);
    notify_status(false, msg);
    s_pending_addr_type = dev->addr_type;
    esp_hidh_dev_t *h = esp_hidh_dev_open((uint8_t *)dev->bda, ESP_HID_TRANSPORT_BLE, dev->addr_type);
    return (h != NULL) ? ESP_OK : ESP_FAIL;
}

bool ble_kbd_is_connected(void)
{
    return s_connected;
}

const char *ble_kbd_get_device_name(void)
{
    return s_dev_name;
}

void ble_kbd_set_layout(ble_kbd_layout_t layout)
{
    if (layout != BLE_KBD_LAYOUT_JIS && layout != BLE_KBD_LAYOUT_US) {
        return;
    }
    s_layout = layout;
    nvs_handle_t h;
    if (nvs_open(BLE_NVS_NAMESPACE, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, "layout", (uint8_t)layout);
        nvs_commit(h);
        nvs_close(h);
    }
}

ble_kbd_layout_t ble_kbd_get_layout(void)
{
    return s_layout;
}

const char *ble_kbd_get_layout_name(void)
{
    return (s_layout == BLE_KBD_LAYOUT_US) ? "US" : "JIS";
}
