#include <ctype.h>
#include <dirent.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_app_desc.h"
#include "esp_board_manager.h"
#include "esp_chip_info.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_lvgl_port.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lvgl.h"
#include "nvs.h"

#include "ble_kbd.h"
#include "dev_display_lcd.h"
#include "dev_lcd_touch.h"
#include "eth_mgr.h"
#include "ssh_cli.h"
#include "vt100.h"
#include "wifi_mgr.h"

LV_FONT_DECLARE(font_cjk_mono_12);

static const char *TAG = "TERMINAL";

#define BOARD_LCD_DEV_NAME   "display_lcd"
#define BOARD_TOUCH_DEV_NAME "lcd_touch"

/* guition_boards 0.1.4 misconfigures jc1060f570c backlight as GPIO 17; actual backlight pin is GPIO 52. */
#define REAL_BACKLIGHT_GPIO  GPIO_NUM_52
#define BL_LEDC_MODE         LEDC_LOW_SPEED_MODE
#define BL_LEDC_TIMER        LEDC_TIMER_2
#define BL_LEDC_CHANNEL      LEDC_CHANNEL_2
#define BL_LEDC_DUTY_RES     LEDC_TIMER_10_BIT
#define BL_LEDC_FREQ_HZ      20000
#define INITIAL_BL_PERCENT   60

#define LVGL_TICK_PERIOD_MS    5
#define LVGL_TASK_MAX_SLEEP_MS 500
#define LVGL_TASK_STACK_SIZE   (10 * 1024)
#define LVGL_TASK_PRIORITY     5

#define TERM_BUF_SIZE   8192
#define LINE_BUF_SIZE   256
#define TERM_PROMPT     "esp32-s31:/$ "
#define TERM_H_FULL     520
#define TERM_H_WITH_KB  270

static lv_display_t *s_disp = NULL;
static lv_indev_t *s_touch_indev = NULL;

static lv_obj_t *s_term_box = NULL;
static lv_obj_t *s_term_lbl = NULL;
static lv_obj_t *s_kb = NULL;
static lv_obj_t *s_bl_btn = NULL;
static lv_obj_t *s_bl_label = NULL;
static lv_obj_t *s_bl_popup = NULL;
static lv_obj_t *s_bl_slider = NULL;
static lv_obj_t *s_bl_val_lbl = NULL;
static lv_obj_t *s_bt_label = NULL;
static lv_obj_t *s_wf_group = NULL;
static lv_obj_t *s_wf_btn = NULL;
static lv_obj_t *s_wf_label = NULL;
static lv_obj_t *s_wf_div = NULL;
static lv_obj_t *s_eth_btn = NULL;
static lv_obj_t *s_eth_icon = NULL;
static lv_obj_t *s_eth_label = NULL;
static lv_obj_t *s_ssh_label = NULL;
static bool s_prefer_eth = true;

/* Hidden textarea used only to bridge LVGL on-screen keyboard events */
static lv_obj_t *s_kb_ta = NULL;
static size_t s_kb_prev_len = 0;
static bool s_kb_resetting = false;
static volatile bool s_net_ui_dirty = false;

/* Selector modal state */
static lv_obj_t *s_modal = NULL;
static lv_obj_t *s_modal_list = NULL;
static lv_obj_t *s_modal_title = NULL;
static lv_obj_t *s_modal_pass_row = NULL;
static lv_obj_t *s_modal_pass_ta = NULL;
static lv_obj_t *s_modal_kb = NULL;
static bool s_ssh_pass_modal_active = false;
static bool s_ssh_pass_from_modal = false;
static void close_modal(void);
static void open_modal_base(const char *title);
static void on_ssh_pass_connect_clicked(lv_event_t *e);
static void open_ssh_passphrase_modal(const char *err_msg);
static char s_selected_ssid[33] = {0};
static ble_kbd_device_t s_bt_results[BLE_KBD_MAX_RESULTS];
static wifi_mgr_ap_t s_wf_results[WIFI_MGR_MAX_SCAN_RESULTS];
static ssh_cli_profile_t s_ssh_profiles[SSH_MAX_PROFILES];

/* Terminal VT100 render buffer + local input line buffer & history */
#define CMD_HISTORY_MAX 16
#define RENDER_BUF_SIZE 98304
static char *s_render_buf = NULL;
static char s_line_buf[LINE_BUF_SIZE];
static size_t s_line_len = 0;
static size_t s_line_pos = 0;
static char s_history[CMD_HISTORY_MAX][LINE_BUF_SIZE];
static int s_hist_count = 0;
static int s_hist_idx = -1; /* -1 = editing current line */
static char s_hist_draft[LINE_BUF_SIZE];
static int s_local_esc = 0; /* 0=normal, 1=ESC, 2=CSI */
static char s_local_csi[16];
static size_t s_local_csi_len = 0;
static int s_bl_percent = INITIAL_BL_PERCENT;

/* Interactive hidden password prompt state for `ssh [-v] user@host [port]` */
static bool s_pw_prompt_active = false;
static bool s_pw_is_key_passphrase = false;
static char s_pw_user[32] = {0};
static char s_pw_host[64] = {0};
static char s_pw_key_path[64] = {0};
static int s_pw_port = 22;
static char s_pw_buf[64] = {0};
static size_t s_pw_len = 0;

/* Lock-free single-producer/single-consumer ring buffer for SSH RX -> LVGL timer */
#define SSH_RX_RING_SIZE 8192
static char *s_ssh_rx_ring = NULL;
static volatile size_t s_rx_head = 0;
static volatile size_t s_rx_tail = 0;
static volatile bool s_ssh_ui_dirty = false;
#define SSH_STATUS_Q_SIZE 12
typedef struct {
    bool connected;
    char msg[128];
} ssh_status_item_t;
static ssh_status_item_t s_ssh_status_q[SSH_STATUS_Q_SIZE];
static volatile size_t s_ssh_sq_head = 0;
static volatile size_t s_ssh_sq_tail = 0;
static volatile bool s_ssh_ui_connected = false;

static esp_err_t backlight_pwm_init(int initial_percent)
{
    if (initial_percent < 0) {
        initial_percent = 0;
    } else if (initial_percent > 100) {
        initial_percent = 100;
    }

    const ledc_timer_config_t timer_cfg = {
        .speed_mode = BL_LEDC_MODE,
        .duty_resolution = BL_LEDC_DUTY_RES,
        .timer_num = BL_LEDC_TIMER,
        .freq_hz = BL_LEDC_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    esp_err_t ret = ledc_timer_config(&timer_cfg);
    if (ret != ESP_OK) {
        return ret;
    }

    uint32_t max_duty = (1U << (uint32_t)BL_LEDC_DUTY_RES) - 1U;
    uint32_t duty = ((uint32_t)initial_percent * max_duty) / 100U;

    const ledc_channel_config_t ch_cfg = {
        .gpio_num = REAL_BACKLIGHT_GPIO,
        .speed_mode = BL_LEDC_MODE,
        .channel = BL_LEDC_CHANNEL,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = BL_LEDC_TIMER,
        .duty = duty,
        .hpoint = 0,
    };
    ret = ledc_channel_config(&ch_cfg);
    if (ret == ESP_OK) {
        s_bl_percent = initial_percent;
    }
    return ret;
}

static esp_err_t backlight_pwm_set(int percent)
{
    if (percent < 0) {
        percent = 0;
    } else if (percent > 100) {
        percent = 100;
    }
    uint32_t max_duty = (1U << (uint32_t)BL_LEDC_DUTY_RES) - 1U;
    uint32_t duty = ((uint32_t)percent * max_duty) / 100U;

    esp_err_t ret = ledc_set_duty(BL_LEDC_MODE, BL_LEDC_CHANNEL, duty);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = ledc_update_duty(BL_LEDC_MODE, BL_LEDC_CHANNEL);
    if (ret == ESP_OK) {
        s_bl_percent = percent;
        if (s_bl_val_lbl != NULL) {
            lv_label_set_text_fmt(s_bl_val_lbl, "Brightness: %d%%", s_bl_percent);
        }
        if (s_bl_slider != NULL && lv_slider_get_value(s_bl_slider) != s_bl_percent) {
            lv_slider_set_value(s_bl_slider, s_bl_percent, LV_ANIM_OFF);
        }
    }
    return ret;
}

static void term_scroll_bottom(void)
{
    if (s_term_box != NULL) {
        lv_obj_update_layout(s_term_box);
        lv_obj_scroll_to_y(s_term_box, LV_COORD_MAX, LV_ANIM_OFF);
    }
}

static void term_render(void)
{
    if (s_term_lbl == NULL) {
        return;
    }
    bool stick_bottom = true;
    if (s_term_box != NULL) {
        stick_bottom = (lv_obj_get_scroll_bottom(s_term_box) <= 24);
    }
    int total_rows = vt100_get_display_rows();
    int target_h = total_rows * 16;
    if (lv_obj_get_height(s_term_lbl) != target_h) {
        lv_obj_set_height(s_term_lbl, target_h);
    }
    lv_obj_invalidate(s_term_lbl);
    if (stick_bottom) {
        term_scroll_bottom();
    }
}

static void term_clear_history(void)
{
    vt100_clear();
    term_render();
}

static void term_feed_raw(const char *data, size_t len)
{
    vt100_feed(data, len);
}

static void term_append_str(const char *str)
{
    if (str == NULL) {
        return;
    }
    for (const char *p = str; *p != '\0'; p++) {
        if (*p == '\n') {
            vt100_feed("\r\n", 2);
        } else {
            vt100_feed(p, 1);
        }
    }
    term_render();
}

static void term_printf(const char *fmt, ...)
{
    char tmp[256];
    va_list args;
    va_start(args, fmt);
    vsnprintf(tmp, sizeof(tmp), fmt, args);
    va_end(args);
    term_append_str(tmp);
}

static void resolve_sdcard_path(const char *arg, char *out, size_t out_size)
{
    while (arg != NULL && *arg != '\0' && isspace((unsigned char)*arg)) {
        arg++;
    }
    if (arg == NULL || arg[0] == '\0') {
        snprintf(out, out_size, "/sdcard");
    } else if (strncmp(arg, "/sdcard", 7) == 0 && (arg[7] == '\0' || arg[7] == '/')) {
        snprintf(out, out_size, "%s", arg);
    } else if (arg[0] == '/') {
        snprintf(out, out_size, "/sdcard%s", arg);
    } else {
        snprintf(out, out_size, "/sdcard/%s", arg);
    }

    size_t plen = strlen(out);
    while (plen > 7 && (isspace((unsigned char)out[plen - 1]) || out[plen - 1] == '/')) {
        out[--plen] = '\0';
    }
}

static void cmd_ls_sdcard(const char *arg)
{
    bool long_fmt = false;
    const char *dir_arg = "";
    char tmp[160] = {0};

    if (arg != NULL) {
        snprintf(tmp, sizeof(tmp), "%.159s", arg);
        char *p = tmp;
        while (*p != '\0') {
            while (*p != '\0' && isspace((unsigned char)*p)) p++;
            if (*p == '\0') break;
            if (strncmp(p, "-l", 2) == 0 && (p[2] == '\0' || isspace((unsigned char)p[2]))) {
                long_fmt = true;
                p += 2;
            } else {
                dir_arg = p;
                break;
            }
        }
    }

    char path[160];
    resolve_sdcard_path(dir_arg, path, sizeof(path));

    DIR *dir = opendir(path);
    if (dir == NULL) {
        term_printf("ls: cannot open %s (not found or not mounted)\n", path);
        return;
    }
    int count = 0;
    struct dirent *ent;
    while ((ent = readdir(dir)) != NULL) {
        bool is_dir = (ent->d_type == DT_DIR);
        if (long_fmt) {
            char full[256];
            struct stat st;
            unsigned long fsz = 0;
            int n = snprintf(full, sizeof(full), "%s/%s", path, ent->d_name);
            if (n > 0 && (size_t)n < sizeof(full) && stat(full, &st) == 0) {
                is_dir = S_ISDIR(st.st_mode);
                fsz = (unsigned long)st.st_size;
            }
            if (is_dir) {
                term_printf("  drwxr-xr-x         - %s/\n", ent->d_name);
            } else {
                term_printf("  -rw-r--r-- %9lu %s\n", fsz, ent->d_name);
            }
        } else {
            term_printf("  %s%s\n", ent->d_name, is_dir ? "/" : "");
        }
        count++;
        if (count >= 40) {
            term_append_str("  ... (truncated)\n");
            break;
        }
    }
    closedir(dir);
    if (count == 0) {
        term_append_str("  (empty)\n");
    }
}

static void cmd_cat_sdcard(const char *arg)
{
    while (arg != NULL && *arg != '\0' && isspace((unsigned char)*arg)) {
        arg++;
    }
    if (arg == NULL || arg[0] == '\0') {
        term_append_str("Usage: cat <file>\n");
        return;
    }
    char path[160];
    resolve_sdcard_path(arg, path, sizeof(path));
    FILE *f = fopen(path, "rb");
    if (f == NULL) {
        term_printf("cat: cannot open %s\n", path);
        return;
    }
    char buf[256];
    size_t total = 0;
    const size_t max_bytes = 4096;
    while (total < max_bytes) {
        size_t want = max_bytes - total;
        if (want > sizeof(buf) - 1) {
            want = sizeof(buf) - 1;
        }
        size_t n = fread(buf, 1, want, f);
        if (n == 0) {
            break;
        }
        for (size_t i = 0; i < n; i++) {
            unsigned char ch = (unsigned char)buf[i];
            if (ch == '\0') {
                buf[i] = '.';
            }
        }
        buf[n] = '\0';
        term_append_str(buf);
        total += n;
    }
    bool truncated = (total >= max_bytes && fgetc(f) != EOF);
    fclose(f);
    if (truncated) {
        term_append_str("\n... (truncated at 4096 bytes)\n");
    } else if (total > 0) {
        term_append_str("\n");
    }
}

static char s_ext_font_path[128] = {0};
static lv_font_t *s_ext_font = NULL;
static void *s_ext_font_buf = NULL;
static size_t s_ext_font_buf_sz = 0;
static bool s_memfs_inited = false;
static lv_obj_t *s_kbd_label = NULL;
static lv_obj_t *s_toast_obj = NULL;
static lv_obj_t *s_toast_lbl = NULL;
static portMUX_TYPE s_toast_mux = portMUX_INITIALIZER_UNLOCKED;
static char s_toast_msg[192] = {0};
static int64_t s_toast_deadline_us = 0;
static bool s_toast_dirty = false;
static bool s_toast_is_err = false;

#define MSG_HIST_MAX 32
typedef struct {
    char msg[192];
    uint32_t ts_sec;
    bool is_err;
} msg_hist_entry_t;

static msg_hist_entry_t *s_msg_hist = NULL;
static int s_msg_hist_head = 0;
static int s_msg_hist_count = 0;

static void toast_post(bool is_err, uint32_t duration_ms, const char *fmt, ...)
{
    char buf[192];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);

    portENTER_CRITICAL(&s_toast_mux);
    snprintf(s_toast_msg, sizeof(s_toast_msg), "%.191s", buf);
    s_toast_is_err = is_err;
    s_toast_deadline_us = esp_timer_get_time() + ((int64_t)duration_ms * 1000LL);
    s_toast_dirty = true;
    if (s_msg_hist != NULL) {
        snprintf(s_msg_hist[s_msg_hist_head].msg, sizeof(s_msg_hist[0].msg), "%.191s", buf);
        s_msg_hist[s_msg_hist_head].ts_sec = (uint32_t)(esp_timer_get_time() / 1000000ULL);
        s_msg_hist[s_msg_hist_head].is_err = is_err;
        s_msg_hist_head = (s_msg_hist_head + 1) % MSG_HIST_MAX;
        if (s_msg_hist_count < MSG_HIST_MAX) {
            s_msg_hist_count++;
        }
    }
    portEXIT_CRITICAL(&s_toast_mux);
}

static void on_toast_clicked(lv_event_t *e)
{
    (void)e;
    portENTER_CRITICAL(&s_toast_mux);
    s_toast_deadline_us = 0;
    s_toast_dirty = false;
    portEXIT_CRITICAL(&s_toast_mux);
    if (s_toast_obj != NULL) {
        lv_obj_add_flag(s_toast_obj, LV_OBJ_FLAG_HIDDEN);
    }
}

static void update_kbd_layout_ui(void)
{
    if (s_kbd_label != NULL) {
        lv_label_set_text(s_kbd_label, ble_kbd_get_layout_name());
    }
}

typedef struct {
    size_t pos;
} memfs_file_t;

static void *memfs_open_cb(lv_fs_drv_t *drv, const char *path, lv_fs_mode_t mode)
{
    (void)drv;
    (void)path;
    if (mode != LV_FS_MODE_RD || s_ext_font_buf == NULL || s_ext_font_buf_sz == 0) {
        return NULL;
    }
    memfs_file_t *mf = malloc(sizeof(memfs_file_t));
    if (mf != NULL) {
        mf->pos = 0;
    }
    return mf;
}

static lv_fs_res_t memfs_close_cb(lv_fs_drv_t *drv, void *file_p)
{
    (void)drv;
    free(file_p);
    return LV_FS_RES_OK;
}

static lv_fs_res_t memfs_read_cb(lv_fs_drv_t *drv, void *file_p, void *buf, uint32_t btr, uint32_t *br)
{
    (void)drv;
    memfs_file_t *mf = (memfs_file_t *)file_p;
    if (mf == NULL || s_ext_font_buf == NULL) {
        return LV_FS_RES_UNKNOWN;
    }
    size_t avail = (mf->pos < s_ext_font_buf_sz) ? (s_ext_font_buf_sz - mf->pos) : 0;
    size_t n = (btr < avail) ? (size_t)btr : avail;
    if (n > 0) {
        memcpy(buf, (const uint8_t *)s_ext_font_buf + mf->pos, n);
        mf->pos += n;
    }
    if (br != NULL) {
        *br = (uint32_t)n;
    }
    return LV_FS_RES_OK;
}

static lv_fs_res_t memfs_seek_cb(lv_fs_drv_t *drv, void *file_p, uint32_t pos, lv_fs_whence_t whence)
{
    (void)drv;
    memfs_file_t *mf = (memfs_file_t *)file_p;
    if (mf == NULL) {
        return LV_FS_RES_UNKNOWN;
    }
    int64_t new_pos = (int64_t)mf->pos;
    if (whence == LV_FS_SEEK_SET) {
        new_pos = (int64_t)pos;
    } else if (whence == LV_FS_SEEK_CUR) {
        new_pos += (int64_t)pos;
    } else if (whence == LV_FS_SEEK_END) {
        new_pos = (int64_t)s_ext_font_buf_sz + (int64_t)pos;
    }
    if (new_pos < 0) new_pos = 0;
    if ((size_t)new_pos > s_ext_font_buf_sz) new_pos = (int64_t)s_ext_font_buf_sz;
    mf->pos = (size_t)new_pos;
    return LV_FS_RES_OK;
}

static lv_fs_res_t memfs_tell_cb(lv_fs_drv_t *drv, void *file_p, uint32_t *pos_p)
{
    (void)drv;
    memfs_file_t *mf = (memfs_file_t *)file_p;
    if (mf == NULL || pos_p == NULL) {
        return LV_FS_RES_UNKNOWN;
    }
    *pos_p = (uint32_t)mf->pos;
    return LV_FS_RES_OK;
}

static void memfs_ensure_init(void)
{
    if (s_memfs_inited) {
        return;
    }
    static lv_fs_drv_t drv;
    lv_fs_drv_init(&drv);
    drv.letter = 'M';
    drv.open_cb = memfs_open_cb;
    drv.close_cb = memfs_close_cb;
    drv.read_cb = memfs_read_cb;
    drv.seek_cb = memfs_seek_cb;
    drv.tell_cb = memfs_tell_cb;
    lv_fs_drv_register(&drv);
    s_memfs_inited = true;
}

static void term_save_font_nvs(const char *path)
{
    nvs_handle_t h;
    if (nvs_open("term_cfg", NVS_READWRITE, &h) == ESP_OK) {
        if (path != NULL && path[0] != '\0') {
            nvs_set_str(h, "font_path", path);
        } else {
            nvs_erase_key(h, "font_path");
        }
        nvs_commit(h);
        nvs_close(h);
    }
}

static bool term_load_ext_font(const char *arg, bool save_nvs)
{
    char path[160];
    resolve_sdcard_path(arg, path, sizeof(path));

    FILE *f = fopen(path, "rb");
    if (f == NULL) {
        ESP_LOGW(TAG, "font open failed: %s", path);
        return false;
    }
    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (sz <= 0 || sz > 10 * 1024 * 1024) {
        fclose(f);
        ESP_LOGW(TAG, "font invalid size: %ld", sz);
        return false;
    }
    void *buf = heap_caps_malloc((size_t)sz, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (buf == NULL) {
        fclose(f);
        ESP_LOGE(TAG, "font PSRAM alloc failed (%ld B)", sz);
        return false;
    }
    size_t n = fread(buf, 1, (size_t)sz, f);
    fclose(f);
    if (n != (size_t)sz) {
        free(buf);
        return false;
    }

    memfs_ensure_init();
    void *old_buf = s_ext_font_buf;
    size_t old_sz = s_ext_font_buf_sz;
    s_ext_font_buf = buf;
    s_ext_font_buf_sz = (size_t)sz;

    lv_font_t *new_font = lv_binfont_create("M:font.bin");
    if (new_font == NULL) {
        s_ext_font_buf = old_buf;
        s_ext_font_buf_sz = old_sz;
        free(buf);
        ESP_LOGW(TAG, "lv_binfont_create failed: %s", path);
        return false;
    }

    lv_font_t *old_font = s_ext_font;
    s_ext_font = new_font;
    snprintf(s_ext_font_path, sizeof(s_ext_font_path), "%.127s", path);

    if (s_term_lbl != NULL) {
        lv_obj_set_style_text_font(s_term_lbl, s_ext_font, LV_PART_MAIN);
    }
    if (old_font != NULL) {
        lv_binfont_destroy(old_font);
    }
    if (old_buf != NULL) {
        free(old_buf);
    }
    if (save_nvs) {
        term_save_font_nvs(s_ext_font_path);
    }
    return true;
}

static void term_reset_font(bool save_nvs)
{
    if (s_term_lbl != NULL) {
        lv_obj_set_style_text_font(s_term_lbl, &font_cjk_mono_12, LV_PART_MAIN);
    }
    if (s_ext_font != NULL) {
        lv_binfont_destroy(s_ext_font);
        s_ext_font = NULL;
    }
    if (s_ext_font_buf != NULL) {
        free(s_ext_font_buf);
        s_ext_font_buf = NULL;
    }
    s_ext_font_path[0] = '\0';
    if (save_nvs) {
        term_save_font_nvs("");
    }
}

static void term_autoload_font_nvs(void)
{
    nvs_handle_t h;
    if (nvs_open("term_cfg", NVS_READONLY, &h) != ESP_OK) {
        return;
    }
    char path[128] = {0};
    size_t len = sizeof(path);
    esp_err_t ret = nvs_get_str(h, "font_path", path, &len);
    nvs_close(h);
    if (ret == ESP_OK && path[0] != '\0') {
        if (lvgl_port_lock(200)) {
            if (term_load_ext_font(path, false)) {
                ESP_LOGI(TAG, "Auto-loaded font: %s", path);
            }
            lvgl_port_unlock();
        }
    }
}

static void cmd_info(void)
{
    esp_chip_info_t ci;
    esp_chip_info(&ci);
    uint32_t psram_free = (uint32_t)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024);
    uint32_t int_free = (uint32_t)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024);
    uint32_t up_s = (uint32_t)(esp_timer_get_time() / 1000000ULL);
    term_printf("Version: v%s\n", esp_app_get_description()->version);
    term_printf("Chip: ESP32-S31 rev %d.%d (%d cores)\n", ci.revision / 100, ci.revision % 100, ci.cores);
    term_printf("Free RAM: internal=%lu KiB, PSRAM=%lu KiB\n", (unsigned long)int_free, (unsigned long)psram_free);
    term_printf("Display: 1024x600 RGB565  LVGL %d.%d.%d\n", LVGL_VERSION_MAJOR, LVGL_VERSION_MINOR, LVGL_VERSION_PATCH);
    term_printf("Backlight: GPIO %d = %d%% (PWM %d Hz)\n", REAL_BACKLIGHT_GPIO, s_bl_percent, BL_LEDC_FREQ_HZ);
    term_printf("Uptime: %lu s\n", (unsigned long)up_s);
}

static void exec_command(const char *raw_line)
{
    while (*raw_line && isspace((unsigned char)*raw_line)) {
        raw_line++;
    }
    if (raw_line[0] == '\0') {
        term_append_str("\r\n" TERM_PROMPT);
        return;
    }
    term_append_str("\r\n");

    if (strcmp(raw_line, "help") == 0) {
        term_append_str(
            "Commands:\n"
            "  help                      Show this help\n"
            "  clear                     Clear terminal output\n"
            "  info                      Show chip/memory/display info\n"
            "  bl <0-100>                Set backlight brightness (%)\n"
            "  ls [-l] [dir]             List files in /sdcard or /sdcard/<dir>\n"
            "  cat <file>                Print file from /sdcard\n"
            "  kbd [jis|us]              Show or switch BLE keyboard layout\n"
            "  font [list|load <f>|reset] Manage SD card .bin font\n"
            "  bt scan / bt status       BLE keyboard control\n"
            "  wifi scan / wifi status   Wi-Fi control\n"
            "  eth status                Ethernet status\n"
            "  wifi connect <#|s> <p>    Connect Wi-Fi by scan # or SSID\n"
            "  wifi disconnect           Disconnect Wi-Fi\n"
            "  ping <host|ip>            Send 4 ICMP echo requests\n"
            "  ssh [-v] <u@host[:port]> [pw]  SSH login (auto uses .ssh/id_*)\n"
            "  sshkey <u@host[:port]> [key]   SSH key login (/sdcard/.ssh/id_*)\n"
        );
    } else if (strcmp(raw_line, "clear") == 0) {
        term_clear_history();
    } else if (strcmp(raw_line, "info") == 0) {
        cmd_info();
    } else if (strcmp(raw_line, "ls") == 0 || strncmp(raw_line, "ls ", 3) == 0) {
        cmd_ls_sdcard((raw_line[2] == ' ') ? (raw_line + 3) : "");
    } else if (strcmp(raw_line, "cat") == 0 || strncmp(raw_line, "cat ", 4) == 0) {
        cmd_cat_sdcard((raw_line[3] == ' ') ? (raw_line + 4) : "");
    } else if (strcmp(raw_line, "bt scan") == 0) {
        esp_err_t ret = ble_kbd_scan_and_connect();
        if (ret != ESP_OK) {
            term_printf("BLE scan failed: %s\n", esp_err_to_name(ret));
        }
    } else if (strcmp(raw_line, "bt status") == 0) {
        if (ble_kbd_is_connected()) {
            term_printf("BLE Keyboard: connected (%s, %s)\n", ble_kbd_get_device_name(), ble_kbd_get_layout_name());
        } else {
            term_printf("BLE Keyboard: disconnected (layout=%s)\n", ble_kbd_get_layout_name());
        }
    } else if (strcmp(raw_line, "kbd") == 0) {
        term_printf("Keyboard layout: %s (usage: kbd jis | kbd us)\n", ble_kbd_get_layout_name());
    } else if (strcmp(raw_line, "kbd jis") == 0 || strcmp(raw_line, "kbd JIS") == 0) {
        ble_kbd_set_layout(BLE_KBD_LAYOUT_JIS);
        update_kbd_layout_ui();
        term_append_str("Keyboard layout set to JIS (saved).\n");
    } else if (strcmp(raw_line, "kbd us") == 0 || strcmp(raw_line, "kbd US") == 0) {
        ble_kbd_set_layout(BLE_KBD_LAYOUT_US);
        update_kbd_layout_ui();
        term_append_str("Keyboard layout set to US (saved).\n");
    } else if (strcmp(raw_line, "font") == 0 || strcmp(raw_line, "font status") == 0) {
        if (s_ext_font != NULL) {
            term_printf("Font: %s\n", s_ext_font_path);
        } else {
            term_append_str("Font: built-in (font_cjk_mono_12)\n");
        }
    } else if (strcmp(raw_line, "font list") == 0) {
        cmd_ls_sdcard("/sdcard/fonts");
    } else if (strcmp(raw_line, "font reset") == 0) {
        term_reset_font(true);
        term_append_str("Font reset to built-in (font_cjk_mono_12).\n");
    } else if (strncmp(raw_line, "font load ", 10) == 0) {
        const char *fpath = raw_line + 10;
        if (term_load_ext_font(fpath, true)) {
            term_printf("Font loaded: %s (saved)\n", s_ext_font_path);
        } else {
            term_printf("Font load failed: %s (expect LVGL .bin font in /sdcard)\n", fpath);
        }
    } else if (strcmp(raw_line, "wifi scan") == 0) {
        esp_err_t ret = wifi_mgr_scan();
        if (ret != ESP_OK) {
            term_printf("Wi-Fi scan failed: %s\n", esp_err_to_name(ret));
        }
    } else if (strncmp(raw_line, "wifi connect ", 13) == 0) {
        char buf[128];
        snprintf(buf, sizeof(buf), "%s", raw_line + 13);
        char *sp = strchr(buf, ' ');
        const char *target = buf;
        const char *pass = "";
        if (sp != NULL) {
            *sp = '\0';
            pass = sp + 1;
        }
        char *endp = NULL;
        long idx = strtol(target, &endp, 10);
        esp_err_t ret;
        if (target[0] != '\0' && endp != NULL && *endp == '\0' && idx >= 1 && idx <= WIFI_MGR_MAX_SCAN_RESULTS) {
            ret = wifi_mgr_connect_index((int)idx, pass);
        } else {
            ret = wifi_mgr_connect(target, pass);
        }
        if (ret != ESP_OK) {
            term_printf("Wi-Fi connect failed: %s\n", esp_err_to_name(ret));
        }
    } else if (strcmp(raw_line, "wifi disconnect") == 0) {
        esp_err_t ret = wifi_mgr_disconnect();
        if (ret != ESP_OK) {
            term_printf("Wi-Fi disconnect failed: %s\n", esp_err_to_name(ret));
        }
    } else if (strcmp(raw_line, "wifi status") == 0) {
        if (wifi_mgr_is_connected()) {
            term_printf("Wi-Fi: connected (%s, IP %s)\n", wifi_mgr_get_ssid(), wifi_mgr_get_ip());
        } else {
            term_append_str("Wi-Fi: disconnected\n");
        }
    } else if (strcmp(raw_line, "eth status") == 0) {
        if (eth_mgr_is_connected()) {
            term_printf("Ethernet: connected (IP %s)\n", eth_mgr_get_ip());
        } else {
            term_append_str("Ethernet: disconnected\n");
        }
    } else if (strncmp(raw_line, "ping ", 5) == 0) {
        esp_err_t ret = wifi_mgr_ping(raw_line + 5);
        if (ret != ESP_OK) {
            term_printf("ping failed: %s\n", esp_err_to_name(ret));
        }
    } else if (strcmp(raw_line, "ssh_exit") == 0) {
        ssh_cli_disconnect();
    } else if (strncmp(raw_line, "sshkey ", 7) == 0) {
        if (!wifi_mgr_is_connected() && !eth_mgr_is_connected()) {
            term_append_str("Connect network first (ETH cable or tap WF button).\n\r" TERM_PROMPT);
            return;
        }
        char buf[192];
        snprintf(buf, sizeof(buf), "%s", raw_line + 7);
        char *at = strchr(buf, '@');
        if (at == NULL) {
            term_append_str("Usage: sshkey <user>@<host> [key_path] [port]\n\r" TERM_PROMPT);
            return;
        }
        *at = '\0';
        const char *user = buf;
        char *rest = at + 1;
        const char *key_path = "";
        int port = 22;
        char *sp1 = strchr(rest, ' ');
        if (sp1 != NULL) {
            *sp1 = '\0';
            char *arg1 = sp1 + 1;
            char *sp2 = strchr(arg1, ' ');
            if (sp2 != NULL) {
                *sp2 = '\0';
                key_path = arg1;
                port = (int)strtol(sp2 + 1, NULL, 10);
            } else {
                char *endp = NULL;
                long maybe_port = strtol(arg1, &endp, 10);
                if (arg1[0] != '\0' && endp != NULL && *endp == '\0' && maybe_port > 0) {
                    port = (int)maybe_port;
                } else {
                    key_path = arg1;
                }
            }
            if (port <= 0) {
                port = 22;
            }
        }
        char *colon = strrchr(rest, ':');
        if (colon != NULL) {
            char *endp = NULL;
            long cp = strtol(colon + 1, &endp, 10);
            if (colon[1] != '\0' && endp != NULL && *endp == '\0' && cp > 0 && cp <= 65535) {
                *colon = '\0';
                port = (int)cp;
            }
        }
        const char *resolved_key = (key_path[0] != '\0') ? key_path : ssh_cli_find_default_key();
        if (resolved_key != NULL && ssh_cli_needs_passphrase(resolved_key)) {
            int probe_err = 0;
            ssh_probe_result_t pr = ssh_cli_probe_host(rest, port, NULL, 0, &probe_err);
            if (pr != SSH_PROBE_OK) {
                char emsg[160];
                ssh_cli_format_probe_error(pr, rest, port, probe_err, emsg, sizeof(emsg));
                term_printf("%s\n\r" TERM_PROMPT, emsg);
                return;
            }
            snprintf(s_pw_user, sizeof(s_pw_user), "%.31s", user);
            snprintf(s_pw_host, sizeof(s_pw_host), "%.63s", rest);
            snprintf(s_pw_key_path, sizeof(s_pw_key_path), "%.63s", resolved_key);
            s_pw_port = port;
            s_pw_is_key_passphrase = true;
            memset(s_pw_buf, 0, sizeof(s_pw_buf));
            s_pw_len = 0;
            s_pw_prompt_active = true;
            term_printf("Enter passphrase for key '%s': ", s_pw_key_path);
            return;
        }
        esp_err_t ret = ssh_cli_connect_key(rest, port, user, key_path, "");
        if (ret != ESP_OK) {
            term_printf("sshkey start failed: %s\n", esp_err_to_name(ret));
        }
    } else if (strncmp(raw_line, "ssh ", 4) == 0) {
        if (!wifi_mgr_is_connected() && !eth_mgr_is_connected()) {
            term_append_str("Connect network first (ETH cable or tap WF button).\n\r" TERM_PROMPT);
            return;
        }
        char buf[160];
        const char *args = raw_line + 4;
        bool verbose = false;
        while (*args == ' ') args++;
        if (strncmp(args, "-v ", 3) == 0) {
            verbose = true;
            args += 3;
            while (*args == ' ') args++;
        }
        ssh_cli_set_verbose(verbose);
        snprintf(buf, sizeof(buf), "%s", args);
        char *at = strchr(buf, '@');
        if (at == NULL) {
            term_append_str("Usage: ssh [-v] <user>@<host[:port]> [password]\n\r" TERM_PROMPT);
            return;
        }
        *at = '\0';
        const char *user = buf;
        char *rest = at + 1;
        char *sp1 = strchr(rest, ' ');
        int port = 22;
        bool need_pw_prompt = false;
        const char *pass = "";

        if (sp1 == NULL) {
            need_pw_prompt = true;
        } else {
            *sp1 = '\0';
            char *arg1 = sp1 + 1;
            while (*arg1 == ' ') arg1++;
            char *sp2 = strchr(arg1, ' ');
            if (sp2 != NULL) {
                *sp2 = '\0';
                pass = arg1;
                port = (int)strtol(sp2 + 1, NULL, 10);
                if (port <= 0) {
                    port = 22;
                }
            } else if (arg1[0] == '\0') {
                need_pw_prompt = true;
            } else {
                char *endp = NULL;
                long maybe_port = strtol(arg1, &endp, 10);
                if (endp != NULL && *endp == '\0' && maybe_port > 0 && maybe_port <= 65535) {
                    port = (int)maybe_port;
                    need_pw_prompt = true;
                } else {
                    pass = arg1;
                }
            }
        }
        char *colon = strrchr(rest, ':');
        if (colon != NULL) {
            char *endp = NULL;
            long cp = strtol(colon + 1, &endp, 10);
            if (colon[1] != '\0' && endp != NULL && *endp == '\0' && cp > 0 && cp <= 65535) {
                *colon = '\0';
                port = (int)cp;
            }
        }
        const char *host = rest;

        if (need_pw_prompt) {
            int probe_err = 0;
            ssh_probe_result_t pr = ssh_cli_probe_host(host, port, NULL, 0, &probe_err);
            if (pr != SSH_PROBE_OK) {
                char emsg[160];
                ssh_cli_format_probe_error(pr, host, port, probe_err, emsg, sizeof(emsg));
                term_printf("%s\n\r" TERM_PROMPT, emsg);
                return;
            }
            const char *def_key = ssh_cli_find_default_key();
            if (def_key != NULL) {
                toast_post(false, 3500, "[SSH] Using key: %s", def_key);
                if (ssh_cli_needs_passphrase(def_key)) {
                    snprintf(s_pw_user, sizeof(s_pw_user), "%.31s", user);
                    snprintf(s_pw_host, sizeof(s_pw_host), "%.63s", host);
                    snprintf(s_pw_key_path, sizeof(s_pw_key_path), "%.63s", def_key);
                    s_pw_port = port;
                    s_pw_is_key_passphrase = true;
                    memset(s_pw_buf, 0, sizeof(s_pw_buf));
                    s_pw_len = 0;
                    s_pw_prompt_active = true;
                    term_printf("Enter passphrase for key '%s': ", s_pw_key_path);
                    return;
                }
                esp_err_t ret = ssh_cli_connect_key(host, port, user, def_key, "");
                if (ret != ESP_OK) {
                    term_printf("ssh start failed: %s\n", esp_err_to_name(ret));
                }
                return;
            }
            snprintf(s_pw_user, sizeof(s_pw_user), "%.31s", user);
            snprintf(s_pw_host, sizeof(s_pw_host), "%.63s", host);
            s_pw_port = port;
            s_pw_is_key_passphrase = false;
            s_pw_key_path[0] = '\0';
            memset(s_pw_buf, 0, sizeof(s_pw_buf));
            s_pw_len = 0;
            s_pw_prompt_active = true;
            term_printf("%s@%s's password: ", s_pw_user, s_pw_host);
            return;
        }
        esp_err_t ret = ssh_cli_connect(host, port, user, pass);
        if (ret != ESP_OK) {
            term_printf("ssh start failed: %s\n", esp_err_to_name(ret));
        }
    } else if (strncmp(raw_line, "bl ", 3) == 0) {
        char *endp = NULL;
        long val = strtol(raw_line + 3, &endp, 10);
        if (endp == raw_line + 3 || val < 0 || val > 100) {
            term_append_str("Usage: bl <0-100>\n");
        } else {
            esp_err_t ret = backlight_pwm_set((int)val);
            if (ret == ESP_OK) {
                term_printf("Backlight set to %d%%\n", (int)val);
            } else {
                term_printf("Backlight error: %s\n", esp_err_to_name(ret));
            }
        }
    } else {
        term_printf("Unknown command: %s (try 'help')\n", raw_line);
    }
    term_append_str("\r" TERM_PROMPT);
}

static void local_history_push(const char *cmd)
{
    if (cmd == NULL || cmd[0] == '\0') {
        return;
    }
    if (s_hist_count > 0 && strcmp(s_history[0], cmd) == 0) {
        return;
    }
    int new_count = (s_hist_count < CMD_HISTORY_MAX) ? (s_hist_count + 1) : CMD_HISTORY_MAX;
    for (int i = new_count - 1; i > 0; i--) {
        memcpy(s_history[i], s_history[i - 1], LINE_BUF_SIZE);
    }
    snprintf(s_history[0], LINE_BUF_SIZE, "%s", cmd);
    s_hist_count = new_count;
}

static void local_redraw_line(size_t old_pos)
{
    char seq[24];
    if (old_pos > 0) {
        int n = snprintf(seq, sizeof(seq), "\x1b[%uD", (unsigned)old_pos);
        if (n > 0) vt100_feed(seq, (size_t)n);
    }
    if (s_line_len > 0) {
        vt100_feed(s_line_buf, s_line_len);
    }
    vt100_feed("\x1b[K", 3);
    if (s_line_pos < s_line_len) {
        int n = snprintf(seq, sizeof(seq), "\x1b[%uD", (unsigned)(s_line_len - s_line_pos));
        if (n > 0) vt100_feed(seq, (size_t)n);
    }
}

static void local_replace_line(const char *text)
{
    size_t old_pos = s_line_pos;
    snprintf(s_line_buf, sizeof(s_line_buf), "%.255s", text ? text : "");
    s_line_len = strlen(s_line_buf);
    s_line_pos = s_line_len;
    local_redraw_line(old_pos);
}

static void local_handle_csi(char final)
{
    if (final == 'A') { /* Up: older history */
        if (s_hist_count == 0) return;
        if (s_hist_idx == -1) {
            snprintf(s_hist_draft, sizeof(s_hist_draft), "%s", s_line_buf);
            s_hist_idx = 0;
        } else if (s_hist_idx + 1 < s_hist_count) {
            s_hist_idx++;
        } else {
            return;
        }
        local_replace_line(s_history[s_hist_idx]);
    } else if (final == 'B') { /* Down: newer history */
        if (s_hist_idx == -1) return;
        if (s_hist_idx > 0) {
            s_hist_idx--;
            local_replace_line(s_history[s_hist_idx]);
        } else {
            s_hist_idx = -1;
            local_replace_line(s_hist_draft);
        }
    } else if (final == 'C') { /* Right */
        if (s_line_pos < s_line_len) {
            s_line_pos++;
            vt100_feed("\x1b[C", 3);
        }
    } else if (final == 'D') { /* Left */
        if (s_line_pos > 0) {
            s_line_pos--;
            vt100_feed("\x1b[D", 3);
        }
    } else if (final == 'H') { /* Home */
        if (s_line_pos > 0) {
            char seq[16];
            int n = snprintf(seq, sizeof(seq), "\x1b[%uD", (unsigned)s_line_pos);
            if (n > 0) vt100_feed(seq, (size_t)n);
            s_line_pos = 0;
        }
    } else if (final == 'F') { /* End */
        if (s_line_pos < s_line_len) {
            char seq[16];
            int n = snprintf(seq, sizeof(seq), "\x1b[%uC", (unsigned)(s_line_len - s_line_pos));
            if (n > 0) vt100_feed(seq, (size_t)n);
            s_line_pos = s_line_len;
        }
    } else if (final == '~' && s_local_csi_len == 1 && s_local_csi[0] == '3') { /* Delete */
        if (s_line_pos < s_line_len) {
            size_t old_pos = s_line_pos;
            memmove(&s_line_buf[s_line_pos], &s_line_buf[s_line_pos + 1],
                    s_line_len - s_line_pos);
            s_line_len--;
            local_redraw_line(old_pos);
        }
    }
}

static void local_tab_complete(void)
{
    /* Find start of current token (bounded by space) up to cursor */
    size_t tok_start = s_line_pos;
    while (tok_start > 0 && s_line_buf[tok_start - 1] != ' ') {
        tok_start--;
    }
    size_t tok_len = s_line_pos - tok_start;
    char token[128];
    if (tok_len >= sizeof(token)) {
        return;
    }
    memcpy(token, &s_line_buf[tok_start], tok_len);
    token[tok_len] = '\0';

    /* Split token into dir prefix and filename prefix */
    char dir_part[128] = "";
    const char *base_prefix = token;
    const char *slash = strrchr(token, '/');
    if (slash != NULL) {
        size_t dlen = (size_t)(slash - token + 1);
        if (dlen >= sizeof(dir_part)) {
            return;
        }
        memcpy(dir_part, token, dlen);
        dir_part[dlen] = '\0';
        base_prefix = slash + 1;
    }
    size_t bp_len = strlen(base_prefix);

    char fs_dir[160];
    resolve_sdcard_path(dir_part, fs_dir, sizeof(fs_dir));
    DIR *dir = opendir(fs_dir);
    if (dir == NULL) {
        return;
    }

    int matches = 0;
    char common[128] = "";
    bool single_is_dir = false;
    char list_buf[512];
    size_t list_len = 0;
    list_buf[0] = '\0';

    struct dirent *ent;
    while ((ent = readdir(dir)) != NULL) {
        const char *name = ent->d_name;
        if (strncmp(name, base_prefix, bp_len) != 0) {
            continue;
        }
        bool is_dir = (ent->d_type == DT_DIR);
        if (matches == 0) {
            snprintf(common, sizeof(common), "%.127s", name);
            single_is_dir = is_dir;
        } else {
            size_t k = 0;
            while (common[k] != '\0' && name[k] != '\0' && common[k] == name[k]) {
                k++;
            }
            common[k] = '\0';
        }
        if (list_len + strlen(name) + 4 < sizeof(list_buf)) {
            int n = snprintf(list_buf + list_len, sizeof(list_buf) - list_len,
                             "%s%s  ", name, is_dir ? "/" : "");
            if (n > 0) {
                list_len += (size_t)n;
            }
        }
        matches++;
    }
    closedir(dir);

    if (matches == 0) {
        return;
    }

    size_t common_len = strlen(common);
    if (common_len > bp_len) {
        char insert[160];
        snprintf(insert, sizeof(insert), "%s%s",
                 common + bp_len,
                 (matches == 1 && single_is_dir) ? "/" : "");
        size_t ins_len = strlen(insert);
        if (s_line_len + ins_len < LINE_BUF_SIZE) {
            size_t old_pos = s_line_pos;
            memmove(&s_line_buf[s_line_pos + ins_len], &s_line_buf[s_line_pos],
                    s_line_len - s_line_pos + 1);
            memcpy(&s_line_buf[s_line_pos], insert, ins_len);
            s_line_pos += ins_len;
            s_line_len += ins_len;
            local_redraw_line(old_pos);
        }
    } else if (matches > 1) {
        vt100_feed("\r\n", 2);
        vt100_feed(list_buf, list_len);
        vt100_feed("\r\n" TERM_PROMPT, 2 + strlen(TERM_PROMPT));
        if (s_line_len > 0) {
            vt100_feed(s_line_buf, s_line_len);
            if (s_line_pos < s_line_len) {
                char seq[16];
                int n = snprintf(seq, sizeof(seq), "\x1b[%uD", (unsigned)(s_line_len - s_line_pos));
                if (n > 0) vt100_feed(seq, (size_t)n);
            }
        }
    } else if (matches == 1 && single_is_dir) {
        if (s_line_len + 1 < LINE_BUF_SIZE) {
            size_t old_pos = s_line_pos;
            memmove(&s_line_buf[s_line_pos + 1], &s_line_buf[s_line_pos],
                    s_line_len - s_line_pos + 1);
            s_line_buf[s_line_pos++] = '/';
            s_line_len++;
            local_redraw_line(old_pos);
        }
    }
}

/* Unified raw input handler (from BLE keyboard or on-screen keyboard). */
static void handle_terminal_input(const char *data, size_t len)
{
    if (data == NULL || len == 0) {
        return;
    }

    /* Raw SSH passthrough: send every keystroke directly to PTY (no local buffering). */
    if (ssh_cli_is_connected()) {
        for (size_t i = 0; i < len; i++) {
            char c = data[i];
            if (c == '\n') {
                char cr = '\r';
                ssh_cli_send(&cr, 1);
            } else if (c == '\b') {
                char del = 0x7F;
                ssh_cli_send(&del, 1);
            } else {
                ssh_cli_send(&c, 1);
            }
        }
        return;
    }

    /* Local shell mode: edit integrated line directly inside the VT100 screen. */
    if (!lvgl_port_lock(500)) {
        return;
    }
    for (size_t i = 0; i < len; i++) {
        unsigned char c = (unsigned char)data[i];

        if (s_ssh_pass_modal_active && s_modal_pass_ta != NULL) {
            if (c == '\n' || c == '\r') {
                on_ssh_pass_connect_clicked(NULL);
                break;
            } else if (c == '\b' || c == 0x7F) {
                lv_textarea_delete_char(s_modal_pass_ta);
            } else if (c == 0x03) { /* Ctrl+C: cancel */
                s_ssh_pass_from_modal = false;
                close_modal();
                break;
            } else if (c >= 0x20 && c <= 0x7E) {
                lv_textarea_add_char(s_modal_pass_ta, (uint32_t)c);
            }
            continue;
        }

        if (s_pw_prompt_active) {
            if (c == '\n' || c == '\r') {
                char pw_copy[sizeof(s_pw_buf)];
                memcpy(pw_copy, s_pw_buf, sizeof(pw_copy));
                memset(s_pw_buf, 0, sizeof(s_pw_buf));
                s_pw_len = 0;
                s_pw_prompt_active = false;
                vt100_feed("\r\n", 2);
                esp_err_t ret;
                if (s_pw_is_key_passphrase) {
                    ret = ssh_cli_connect_key(s_pw_host, s_pw_port, s_pw_user, s_pw_key_path, pw_copy);
                } else {
                    ret = ssh_cli_connect(s_pw_host, s_pw_port, s_pw_user, pw_copy);
                }
                s_pw_is_key_passphrase = false;
                memset(pw_copy, 0, sizeof(pw_copy));
                if (ret != ESP_OK) {
                    term_printf("ssh start failed: %s\r\n" TERM_PROMPT, esp_err_to_name(ret));
                }
            } else if (c == '\b' || c == 0x7F) {
                if (s_pw_len > 0) {
                    s_pw_buf[--s_pw_len] = '\0';
                }
            } else if (c == 0x03) { /* Ctrl+C: cancel */
                memset(s_pw_buf, 0, sizeof(s_pw_buf));
                s_pw_len = 0;
                s_pw_prompt_active = false;
                vt100_feed("^C\r\n" TERM_PROMPT, 4 + strlen(TERM_PROMPT));
            } else if (c >= 0x20 && c <= 0x7E) {
                if (s_pw_len + 1 < sizeof(s_pw_buf)) {
                    s_pw_buf[s_pw_len++] = (char)c;
                    s_pw_buf[s_pw_len] = '\0';
                }
            }
            continue;
        }

        if (s_local_esc == 1) {
            if (c == '[') {
                s_local_esc = 2;
                s_local_csi_len = 0;
            } else {
                s_local_esc = 0;
            }
            continue;
        } else if (s_local_esc == 2) {
            if (c >= 0x40 && c <= 0x7E) {
                s_local_csi[s_local_csi_len] = '\0';
                local_handle_csi((char)c);
                s_local_esc = 0;
            } else if (s_local_csi_len + 1 < sizeof(s_local_csi)) {
                s_local_csi[s_local_csi_len++] = (char)c;
            }
            continue;
        }

        if (c == 0x1B) {
            s_local_esc = 1;
        } else if (c == '\n' || c == '\r') {
            char cmd[LINE_BUF_SIZE];
            memcpy(cmd, s_line_buf, s_line_len);
            cmd[s_line_len] = '\0';
            local_history_push(cmd);
            s_hist_idx = -1;
            s_hist_draft[0] = '\0';
            s_line_len = 0;
            s_line_pos = 0;
            s_line_buf[0] = '\0';
            exec_command(cmd);
        } else if (c == '\b' || c == 0x7F) {
            if (s_line_pos > 0) {
                size_t old_pos = s_line_pos;
                memmove(&s_line_buf[s_line_pos - 1], &s_line_buf[s_line_pos],
                        s_line_len - s_line_pos + 1);
                s_line_len--;
                s_line_pos--;
                local_redraw_line(old_pos);
            }
        } else if (c == '\t') {
            local_tab_complete();
        } else if (c == 0x01) { /* Ctrl+A: Home */
            local_handle_csi('H');
        } else if (c == 0x05) { /* Ctrl+E: End */
            local_handle_csi('F');
        } else if (c == 0x0C) { /* Ctrl+L */
            vt100_clear();
            vt100_feed(TERM_PROMPT, strlen(TERM_PROMPT));
            if (s_line_len > 0) {
                vt100_feed(s_line_buf, s_line_len);
                if (s_line_pos < s_line_len) {
                    char seq[16];
                    int n = snprintf(seq, sizeof(seq), "\x1b[%uD", (unsigned)(s_line_len - s_line_pos));
                    if (n > 0) vt100_feed(seq, (size_t)n);
                }
            }
        } else if (c == 0x03) { /* Ctrl+C */
            vt100_feed("^C\r\n" TERM_PROMPT, 4 + strlen(TERM_PROMPT));
            s_line_len = 0;
            s_line_pos = 0;
            s_line_buf[0] = '\0';
            s_hist_idx = -1;
            s_hist_draft[0] = '\0';
        } else if (c >= 0x20 && c <= 0x7E) {
            if (s_line_len + 1 < LINE_BUF_SIZE) {
                size_t old_pos = s_line_pos;
                if (s_line_pos < s_line_len) {
                    memmove(&s_line_buf[s_line_pos + 1], &s_line_buf[s_line_pos],
                            s_line_len - s_line_pos);
                }
                s_line_buf[s_line_pos++] = (char)c;
                s_line_len++;
                s_line_buf[s_line_len] = '\0';
                if (s_line_pos == s_line_len) {
                    vt100_feed((const char *)&c, 1);
                } else {
                    local_redraw_line(old_pos);
                }
            }
        }
    }
    term_render();
    lvgl_port_unlock();
}

static void on_ble_data(const char *data, size_t len)
{
    handle_terminal_input(data, len);
}

static void on_ble_status(bool connected, const char *info)
{
    (void)connected;
    if (info != NULL && info[0] != '\0') {
        toast_post(false, 3500, "[BLE] %s", info);
    }
}

static void on_bl_icon_draw(lv_event_t *e)
{
    lv_obj_t *obj = lv_event_get_target_obj(e);
    lv_layer_t *layer = lv_event_get_layer(e);
    if (obj == NULL || layer == NULL) {
        return;
    }
    lv_area_t a;
    lv_obj_get_coords(obj, &a);

    lv_draw_rect_dsc_t dsc;
    lv_draw_rect_dsc_init(&dsc);
    dsc.bg_color = lv_color_hex(0xFFFFFF);
    dsc.bg_opa = LV_OPA_COVER;
    dsc.border_width = 0;
    dsc.radius = LV_RADIUS_CIRCLE;

    /* 21x21 sun icon: clear center circle (9x9) + 8 spaced 2x2 dots */
    int cx = a.x1 + 10;
    int cy = a.y1 + 10;
    lv_area_t core = { cx - 4, cy - 4, cx + 4, cy + 4 };
    lv_draw_rect(layer, &dsc, &core);

    static const int8_t dirs[8][2] = {
        { 0, -8}, { 6, -6}, { 8,  0}, { 6,  6},
        { 0,  8}, {-6,  6}, {-8,  0}, {-6, -6},
    };
    for (int i = 0; i < 8; i++) {
        int px = cx + dirs[i][0];
        int py = cy + dirs[i][1];
        lv_area_t dot = { px - 1, py - 1, px, py };
        lv_draw_rect(layer, &dsc, &dot);
    }
}

static void on_eth_icon_draw(lv_event_t *e)
{
    lv_obj_t *obj = lv_event_get_target_obj(e);
    lv_layer_t *layer = lv_event_get_layer(e);
    if (obj == NULL || layer == NULL) {
        return;
    }
    lv_area_t a;
    lv_obj_get_coords(obj, &a);

    lv_color_t col = (s_eth_label != NULL)
                         ? lv_obj_get_style_text_color(s_eth_label, LV_PART_MAIN)
                         : lv_color_hex(0x6E8090);

    lv_draw_rect_dsc_t dsc;
    lv_draw_rect_dsc_init(&dsc);
    dsc.bg_color = col;
    dsc.bg_opa = LV_OPA_COVER;
    dsc.border_width = 0;
    dsc.radius = 1;

    /* Crisp 16x14 LAN topology icon: top node -> bus -> two bottom nodes */
    lv_area_t top = { a.x1 + 5, a.y1 + 0, a.x1 + 10, a.y1 + 4 };
    lv_area_t vtop = { a.x1 + 7, a.y1 + 4, a.x1 + 8, a.y1 + 7 };
    lv_area_t bus = { a.x1 + 2, a.y1 + 7, a.x1 + 13, a.y1 + 8 };
    lv_area_t vl = { a.x1 + 2, a.y1 + 8, a.x1 + 3, a.y1 + 10 };
    lv_area_t vr = { a.x1 + 12, a.y1 + 8, a.x1 + 13, a.y1 + 10 };
    lv_area_t bl = { a.x1 + 0, a.y1 + 10, a.x1 + 5, a.y1 + 14 };
    lv_area_t br = { a.x1 + 10, a.y1 + 10, a.x1 + 15, a.y1 + 14 };
    lv_draw_rect(layer, &dsc, &top);
    lv_draw_rect(layer, &dsc, &vtop);
    lv_draw_rect(layer, &dsc, &bus);
    lv_draw_rect(layer, &dsc, &vl);
    lv_draw_rect(layer, &dsc, &vr);
    lv_draw_rect(layer, &dsc, &bl);
    lv_draw_rect(layer, &dsc, &br);
}

static void on_bl_slider_changed(lv_event_t *e)
{
    lv_obj_t *sl = lv_event_get_target_obj(e);
    if (sl == NULL) {
        return;
    }
    int val = (int)lv_slider_get_value(sl);
    backlight_pwm_set(val);
}

static void on_bl_btn_clicked(lv_event_t *e)
{
    (void)e;
    if (s_bl_popup == NULL) {
        return;
    }
    if (lv_obj_has_flag(s_bl_popup, LV_OBJ_FLAG_HIDDEN)) {
        if (s_bl_slider != NULL) {
            lv_slider_set_value(s_bl_slider, s_bl_percent, LV_ANIM_OFF);
        }
        if (s_bl_val_lbl != NULL) {
            lv_label_set_text_fmt(s_bl_val_lbl, "Brightness: %d%%", s_bl_percent);
        }
        lv_obj_clear_flag(s_bl_popup, LV_OBJ_FLAG_HIDDEN);
        lv_obj_move_foreground(s_bl_popup);
    } else {
        lv_obj_add_flag(s_bl_popup, LV_OBJ_FLAG_HIDDEN);
    }
}

static void style_net_btn(lv_obj_t *btn, lv_obj_t *lbl, bool connected, bool active)
{
    if (btn == NULL || lbl == NULL) {
        return;
    }
    if (!connected) {
        lv_obj_set_style_bg_color(btn, lv_color_hex(0x182530), LV_PART_MAIN);
        lv_obj_set_style_border_width(btn, 0, LV_PART_MAIN);
        lv_obj_set_style_text_color(lbl, lv_color_hex(0x6E8090), LV_PART_MAIN);
    } else if (active) {
        lv_obj_set_style_bg_color(btn, lv_color_hex(0x174432), LV_PART_MAIN);
        lv_obj_set_style_border_width(btn, 2, LV_PART_MAIN);
        lv_obj_set_style_border_color(btn, lv_color_hex(0x4CFF9E), LV_PART_MAIN);
        lv_obj_set_style_text_color(lbl, lv_color_hex(0x4CFF9E), LV_PART_MAIN);
    } else {
        lv_obj_set_style_bg_color(btn, lv_color_hex(0x22384A), LV_PART_MAIN);
        lv_obj_set_style_border_width(btn, 1, LV_PART_MAIN);
        lv_obj_set_style_border_color(btn, lv_color_hex(0x4F7A94), LV_PART_MAIN);
        lv_obj_set_style_text_color(lbl, lv_color_hex(0xDCE6F0), LV_PART_MAIN);
    }
}

static void update_net_ui(void)
{
    bool eth_ok = eth_mgr_is_connected();
    bool wf_ok = wifi_mgr_is_connected();
    bool eth_active = eth_ok && (s_prefer_eth || !wf_ok);
    bool wf_active = wf_ok && !eth_active;

    if (eth_active) {
        eth_mgr_set_default();
    } else if (wf_active) {
        wifi_mgr_set_default();
    }

    if (s_eth_label != NULL) {
        lv_label_set_text(s_eth_label, eth_ok ? "LAN" : "--");
    }
    style_net_btn(s_eth_btn, s_eth_label, eth_ok, eth_active);
    if (s_eth_icon != NULL) {
        lv_obj_invalidate(s_eth_icon);
    }

    if (s_wf_group != NULL) {
        if (!wf_ok) {
            lv_obj_set_style_bg_color(s_wf_group, lv_color_hex(0x182530), LV_PART_MAIN);
            lv_obj_set_style_border_width(s_wf_group, 0, LV_PART_MAIN);
            if (s_wf_div != NULL) {
                lv_obj_set_style_bg_color(s_wf_div, lv_color_hex(0x2E4352), LV_PART_MAIN);
            }
        } else if (wf_active) {
            lv_obj_set_style_bg_color(s_wf_group, lv_color_hex(0x174432), LV_PART_MAIN);
            lv_obj_set_style_border_width(s_wf_group, 2, LV_PART_MAIN);
            lv_obj_set_style_border_color(s_wf_group, lv_color_hex(0x4CFF9E), LV_PART_MAIN);
            if (s_wf_div != NULL) {
                lv_obj_set_style_bg_color(s_wf_div, lv_color_hex(0x4CFF9E), LV_PART_MAIN);
            }
        } else {
            lv_obj_set_style_bg_color(s_wf_group, lv_color_hex(0x22384A), LV_PART_MAIN);
            lv_obj_set_style_border_width(s_wf_group, 1, LV_PART_MAIN);
            lv_obj_set_style_border_color(s_wf_group, lv_color_hex(0x4F7A94), LV_PART_MAIN);
            if (s_wf_div != NULL) {
                lv_obj_set_style_bg_color(s_wf_div, lv_color_hex(0x4F7A94), LV_PART_MAIN);
            }
        }
    }
    if (s_wf_label != NULL) {
        if (wf_ok) {
            const char *ssid = wifi_mgr_get_ssid();
            char short_ssid[12] = {0};
            if (ssid != NULL && ssid[0] != '\0') {
                if (strlen(ssid) > 4) {
                    snprintf(short_ssid, sizeof(short_ssid), "%.4s...", ssid);
                } else {
                    snprintf(short_ssid, sizeof(short_ssid), "%s", ssid);
                }
            } else {
                snprintf(short_ssid, sizeof(short_ssid), "OK");
            }
            lv_label_set_text_fmt(s_wf_label, LV_SYMBOL_WIFI " %s", short_ssid);
            lv_obj_set_style_text_color(s_wf_label,
                                        wf_active ? lv_color_hex(0x4CFF9E) : lv_color_hex(0xDCE6F0),
                                        LV_PART_MAIN);
        } else {
            lv_label_set_text(s_wf_label, LV_SYMBOL_WIFI " --");
            lv_obj_set_style_text_color(s_wf_label, lv_color_hex(0x6E8090), LV_PART_MAIN);
        }
    }
}

static void on_eth_btn_clicked(lv_event_t *e)
{
    (void)e;
    if (!eth_mgr_is_connected()) {
        toast_post(false, 3000, "[ETH] Cable not connected.");
        return;
    }
    s_prefer_eth = true;
    update_net_ui();
    toast_post(false, 3000, "[NET] Active route -> Ethernet (%s)", eth_mgr_get_ip());
}

static void on_wf_route_btn_clicked(lv_event_t *e)
{
    (void)e;
    if (!wifi_mgr_is_connected()) {
        toast_post(false, 3000, "[WiFi] Not connected (tap list icon to choose AP).");
        return;
    }
    s_prefer_eth = false;
    update_net_ui();
    toast_post(false, 3000, "[NET] Active route -> Wi-Fi (%s, %s)", wifi_mgr_get_ssid(), wifi_mgr_get_ip());
}

static void on_eth_status(bool connected, const char *msg)
{
    (void)connected;
    s_net_ui_dirty = true;
    if (msg != NULL && msg[0] != '\0') {
        toast_post(false, 3500, "[ETH] %s", msg);
    }
}

static void on_wifi_status(bool connected, const char *msg)
{
    (void)connected;
    s_net_ui_dirty = true;
    if (msg != NULL && msg[0] != '\0') {
        toast_post(false, 3500, "[WiFi] %s", msg);
    }
}

/* Never block ssh_task on LVGL mutex; enqueue into ring buffer instead. */
static void on_ssh_data(const char *text, size_t len)
{
    size_t head = __atomic_load_n(&s_rx_head, __ATOMIC_RELAXED);
    size_t tail = __atomic_load_n(&s_rx_tail, __ATOMIC_ACQUIRE);
    for (size_t i = 0; i < len; i++) {
        size_t next = (head + 1) % SSH_RX_RING_SIZE;
        if (next == tail) {
            break; /* Drop excess incoming bytes rather than blocking SSH TX/RX */
        }
        s_ssh_rx_ring[head] = text[i];
        head = next;
    }
    __atomic_store_n(&s_rx_head, head, __ATOMIC_RELEASE);
    __atomic_store_n(&s_ssh_ui_dirty, true, __ATOMIC_RELEASE);
}

static void on_ssh_status(bool connected, const char *msg)
{
    s_ssh_ui_connected = connected;
    size_t head = __atomic_load_n(&s_ssh_sq_head, __ATOMIC_RELAXED);
    size_t next = (head + 1) % SSH_STATUS_Q_SIZE;
    if (next != __atomic_load_n(&s_ssh_sq_tail, __ATOMIC_ACQUIRE)) {
        s_ssh_status_q[head].connected = connected;
        snprintf(s_ssh_status_q[head].msg, sizeof(s_ssh_status_q[head].msg),
                 "%s", msg ? msg : "");
        __atomic_store_n(&s_ssh_sq_head, next, __ATOMIC_RELEASE);
    }
}

static void ssh_ui_timer_cb(lv_timer_t *t)
{
    (void)t;
    bool need_render = false;

    if (__atomic_exchange_n(&s_net_ui_dirty, false, __ATOMIC_ACQUIRE)) {
        update_net_ui();
    }

    if (__atomic_exchange_n(&s_ssh_ui_dirty, false, __ATOMIC_ACQUIRE)) {
        char chunk[512];
        size_t count = 0;
        size_t tail = __atomic_load_n(&s_rx_tail, __ATOMIC_RELAXED);
        size_t head = __atomic_load_n(&s_rx_head, __ATOMIC_ACQUIRE);
        while (tail != head) {
            chunk[count++] = s_ssh_rx_ring[tail];
            tail = (tail + 1) % SSH_RX_RING_SIZE;
            if (count == sizeof(chunk)) {
                term_feed_raw(chunk, count);
                count = 0;
            }
        }
        if (count > 0) {
            term_feed_raw(chunk, count);
        }
        __atomic_store_n(&s_rx_tail, tail, __ATOMIC_RELEASE);
        need_render = true;
    }

    while (__atomic_load_n(&s_ssh_sq_tail, __ATOMIC_RELAXED) !=
           __atomic_load_n(&s_ssh_sq_head, __ATOMIC_ACQUIRE)) {
        size_t tail = __atomic_load_n(&s_ssh_sq_tail, __ATOMIC_RELAXED);
        bool connected = s_ssh_status_q[tail].connected;
        char msg_copy[128];
        snprintf(msg_copy, sizeof(msg_copy), "%s", s_ssh_status_q[tail].msg);
        __atomic_store_n(&s_ssh_sq_tail, (tail + 1) % SSH_STATUS_Q_SIZE, __ATOMIC_RELEASE);

        if (s_ssh_label != NULL) {
            if (connected) {
                const char *host = ssh_cli_get_host();
                if (host != NULL && host[0] != '\0') {
                    char short_host[20];
                    if (strlen(host) > 16) {
                        snprintf(short_host, sizeof(short_host), "%.13s...", host);
                    } else {
                        snprintf(short_host, sizeof(short_host), "%.16s", host);
                    }
                    lv_label_set_text_fmt(s_ssh_label, "SSH:%s", short_host);
                } else {
                    lv_label_set_text(s_ssh_label, "SSH:OK");
                }
            } else {
                lv_label_set_text(s_ssh_label, "SSH:--");
            }
            lv_obj_set_style_text_color(s_ssh_label,
                                        connected ? lv_color_hex(0x4CFF9E) : lv_color_hex(0x9AAAB8),
                                        LV_PART_MAIN);
        }
        if (msg_copy[0] != '\0') {
            if (strncmp(msg_copy, "v: ", 3) == 0) {
                term_printf("[SSH] %s\r\n", msg_copy);
                need_render = true;
            } else if (strncmp(msg_copy, "Error: Wrong passphrase", 23) == 0) {
                if (s_ssh_pass_from_modal && s_pw_key_path[0] != '\0') {
                    open_ssh_passphrase_modal("Error: Wrong passphrase. Please try again.");
                } else {
                    term_printf("Error: Wrong passphrase. Please try again (Ctrl+C to cancel).\r\n");
                    if (s_pw_key_path[0] != '\0') {
                        s_pw_is_key_passphrase = true;
                        memset(s_pw_buf, 0, sizeof(s_pw_buf));
                        s_pw_len = 0;
                        s_pw_prompt_active = true;
                        term_printf("Enter passphrase for key '%s': ", s_pw_key_path);
                    }
                    need_render = true;
                }
            } else {
                bool is_err = (strstr(msg_copy, "Error:") != NULL ||
                               strstr(msg_copy, "failed") != NULL ||
                               strstr(msg_copy, "Failed") != NULL ||
                               strstr(msg_copy, "Wrong") != NULL ||
                               strstr(msg_copy, "Cannot") != NULL ||
                               strstr(msg_copy, "not found") != NULL ||
                               strstr(msg_copy, "Invalid") != NULL ||
                               strstr(msg_copy, "Out of memory") != NULL);
                toast_post(is_err, is_err ? 6000 : 3500, "[SSH] %s", msg_copy);
                static bool s_skip_next_close_prompt = false;
                if (!connected && !s_pw_prompt_active) {
                    if (is_err) {
                        s_skip_next_close_prompt = true;
                        term_append_str("\r\n" TERM_PROMPT);
                        need_render = true;
                    } else if (strcmp(msg_copy, "SSH session closed") == 0) {
                        if (s_skip_next_close_prompt) {
                            s_skip_next_close_prompt = false;
                        } else {
                            term_append_str("\r\n" TERM_PROMPT);
                            need_render = true;
                        }
                    }
                }
            }
        }
    }

    if (s_toast_obj != NULL && s_toast_lbl != NULL) {
        bool show = false;
        bool is_err = false;
        char tmsg[192];
        int64_t deadline = 0;
        portENTER_CRITICAL(&s_toast_mux);
        if (s_toast_dirty) {
            s_toast_dirty = false;
            snprintf(tmsg, sizeof(tmsg), "%s", s_toast_msg);
            is_err = s_toast_is_err;
            deadline = s_toast_deadline_us;
            show = true;
        } else {
            deadline = s_toast_deadline_us;
        }
        portEXIT_CRITICAL(&s_toast_mux);

        if (show) {
            lv_label_set_text(s_toast_lbl, tmsg);
            lv_obj_set_style_border_color(s_toast_obj,
                                          is_err ? lv_color_hex(0xFF6B6B) : lv_color_hex(0x3D6A8A),
                                          LV_PART_MAIN);
            lv_obj_set_style_text_color(s_toast_lbl,
                                        is_err ? lv_color_hex(0xFFD4D4) : lv_color_hex(0xDCE6F0),
                                        LV_PART_MAIN);
            lv_obj_clear_flag(s_toast_obj, LV_OBJ_FLAG_HIDDEN);
            lv_obj_move_foreground(s_toast_obj);
        } else if (deadline > 0 && esp_timer_get_time() >= deadline) {
            portENTER_CRITICAL(&s_toast_mux);
            s_toast_deadline_us = 0;
            portEXIT_CRITICAL(&s_toast_mux);
            lv_obj_add_flag(s_toast_obj, LV_OBJ_FLAG_HIDDEN);
        }
    }

    if (s_bt_label != NULL) {
        static bool s_bt_ui_init = false;
        static bool s_bt_ui_conn = false;
        bool bt_conn = ble_kbd_is_connected();
        if (!s_bt_ui_init || bt_conn != s_bt_ui_conn) {
            s_bt_ui_init = true;
            s_bt_ui_conn = bt_conn;
            lv_label_set_text(s_bt_label, bt_conn ? LV_SYMBOL_BLUETOOTH " OK" : LV_SYMBOL_BLUETOOTH " --");
            lv_obj_set_style_text_color(s_bt_label,
                                        bt_conn ? lv_color_hex(0x4CFF9E) : lv_color_hex(0x9AAAB8),
                                        LV_PART_MAIN);
        }
    }

    if (need_render) {
        term_render();
    }
}

static void set_kb_visible(bool visible)
{
    if (s_kb == NULL || s_term_box == NULL) {
        return;
    }
    if (visible) {
        lv_obj_clear_flag(s_kb, LV_OBJ_FLAG_HIDDEN);
        lv_obj_set_height(s_term_box, TERM_H_WITH_KB);
    } else {
        lv_obj_add_flag(s_kb, LV_OBJ_FLAG_HIDDEN);
        lv_obj_set_height(s_term_box, TERM_H_FULL);
    }
    term_scroll_bottom();
}

/* Bridge LVGL on-screen keyboard events into handle_terminal_input() */
static void on_kb_ta_changed(lv_event_t *e)
{
    (void)e;
    if (s_kb_ta == NULL || s_kb_resetting) {
        return;
    }
    const char *txt = lv_textarea_get_text(s_kb_ta);
    size_t len = txt ? strlen(txt) : 0;
    if (len > s_kb_prev_len) {
        handle_terminal_input(txt + s_kb_prev_len, len - s_kb_prev_len);
    } else if (len < s_kb_prev_len) {
        for (size_t i = 0; i < (s_kb_prev_len - len); i++) {
            char bs = '\b';
            handle_terminal_input(&bs, 1);
        }
    }
    /* Keep a single dummy char so Backspace always fires a value-change without growing the buffer */
    s_kb_resetting = true;
    lv_textarea_set_text(s_kb_ta, " ");
    s_kb_prev_len = 1;
    s_kb_resetting = false;
}

static void on_kb_event(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    if (code == LV_EVENT_READY) {
        char nl = '\n';
        handle_terminal_input(&nl, 1);
        if (s_kb_ta != NULL) {
            s_kb_resetting = true;
            lv_textarea_set_text(s_kb_ta, " ");
            s_kb_prev_len = 1;
            s_kb_resetting = false;
        }
    } else if (code == LV_EVENT_CANCEL) {
        set_kb_visible(false);
    }
}

static void on_kb_toggle_clicked(lv_event_t *e)
{
    (void)e;
    if (s_kb == NULL) {
        return;
    }
    set_kb_visible(lv_obj_has_flag(s_kb, LV_OBJ_FLAG_HIDDEN));
}

static void open_modal_base(const char *title);
static void close_modal(void);
static void style_modal_btn(lv_obj_t *btn, lv_obj_t *lbl);

static void on_ssh_pass_connect_clicked(lv_event_t *e)
{
    (void)e;
    if (s_modal_pass_ta == NULL) {
        return;
    }
    char pw_copy[64];
    const char *txt = lv_textarea_get_text(s_modal_pass_ta);
    snprintf(pw_copy, sizeof(pw_copy), "%s", txt ? txt : "");
    lv_textarea_set_text(s_modal_pass_ta, "");
    close_modal();

    ssh_cli_profile_t prof = {0};
    snprintf(prof.user, sizeof(prof.user), "%s", s_pw_user);
    snprintf(prof.host, sizeof(prof.host), "%s", s_pw_host);
    prof.port = (s_pw_port > 0) ? s_pw_port : 22;
    prof.use_key = true;
    snprintf(prof.key_path, sizeof(prof.key_path), "%s", s_pw_key_path);
    snprintf(prof.password, sizeof(prof.password), "%s", pw_copy);
    memset(pw_copy, 0, sizeof(pw_copy));

    s_ssh_pass_from_modal = true;
    esp_err_t ret = ssh_cli_connect_profile(&prof);
    memset(prof.password, 0, sizeof(prof.password));
    if (ret != ESP_OK) {
        s_ssh_pass_from_modal = false;
        toast_post(true, 6000, "[SSH] Start failed: %s", esp_err_to_name(ret));
    }
}

static void on_ssh_pass_kb_event(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    if (code == LV_EVENT_READY) {
        on_ssh_pass_connect_clicked(NULL);
    } else if (code == LV_EVENT_CANCEL) {
        s_ssh_pass_from_modal = false;
        close_modal();
    }
}

static void open_ssh_passphrase_modal(const char *err_msg)
{
    char title[96];
    snprintf(title, sizeof(title), "SSH: %.20s@%.40s:%d", s_pw_user, s_pw_host, s_pw_port);
    open_modal_base(title);
    s_ssh_pass_modal_active = true;

    if (s_modal_list != NULL) {
        lv_obj_add_flag(s_modal_list, LV_OBJ_FLAG_HIDDEN);
    }

    lv_obj_t *info_lbl = lv_label_create(s_modal);
    if (err_msg != NULL && err_msg[0] != '\0') {
        lv_label_set_text(info_lbl, err_msg);
        lv_obj_set_style_text_color(info_lbl, lv_color_hex(0xFF8A8A), LV_PART_MAIN);
    } else {
        lv_label_set_text_fmt(info_lbl, "Enter passphrase for key: %s", s_pw_key_path);
        lv_obj_set_style_text_color(info_lbl, lv_color_hex(0xDCE6F0), LV_PART_MAIN);
    }
    lv_obj_align(info_lbl, LV_ALIGN_TOP_LEFT, 6, 48);

    s_modal_pass_row = lv_obj_create(s_modal);
    lv_obj_set_size(s_modal_pass_row, lv_pct(100), 54);
    lv_obj_align(s_modal_pass_row, LV_ALIGN_TOP_MID, 0, 76);
    lv_obj_set_style_bg_color(s_modal_pass_row, lv_color_hex(0x162430), LV_PART_MAIN);
    lv_obj_set_style_border_width(s_modal_pass_row, 1, LV_PART_MAIN);
    lv_obj_set_style_border_color(s_modal_pass_row, lv_color_hex(0x3D6A8A), LV_PART_MAIN);
    lv_obj_set_style_pad_all(s_modal_pass_row, 8, LV_PART_MAIN);
    lv_obj_clear_flag(s_modal_pass_row, LV_OBJ_FLAG_SCROLLABLE);

    s_modal_pass_ta = lv_textarea_create(s_modal_pass_row);
    lv_textarea_set_one_line(s_modal_pass_ta, true);
    lv_textarea_set_password_mode(s_modal_pass_ta, true);
    lv_textarea_set_placeholder_text(s_modal_pass_ta, "Passphrase");
    lv_obj_set_size(s_modal_pass_ta, 520, 36);
    lv_obj_align(s_modal_pass_ta, LV_ALIGN_LEFT_MID, 0, 0);

    lv_obj_t *btn_conn = lv_button_create(s_modal_pass_row);
    lv_obj_set_size(btn_conn, 120, 34);
    lv_obj_align(btn_conn, LV_ALIGN_RIGHT_MID, 0, 0);
    lv_obj_add_event_cb(btn_conn, on_ssh_pass_connect_clicked, LV_EVENT_CLICKED, NULL);
    lv_obj_t *cl = lv_label_create(btn_conn);
    lv_label_set_text(cl, "Connect");
    lv_obj_center(cl);
    style_modal_btn(btn_conn, cl);

    s_modal_kb = lv_keyboard_create(s_modal);
    lv_obj_set_size(s_modal_kb, lv_pct(100), 210);
    lv_obj_align(s_modal_kb, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_keyboard_set_textarea(s_modal_kb, s_modal_pass_ta);
    lv_obj_add_event_cb(s_modal_kb, on_ssh_pass_kb_event, LV_EVENT_READY, NULL);
    lv_obj_add_event_cb(s_modal_kb, on_ssh_pass_kb_event, LV_EVENT_CANCEL, NULL);
}

static void on_ssh_profile_selected(lv_event_t *e)
{
    int idx = (int)(intptr_t)lv_event_get_user_data(e);
    if (idx < 0 || idx >= SSH_MAX_PROFILES) {
        return;
    }
    if (!wifi_mgr_is_connected() && !eth_mgr_is_connected()) {
        term_append_str("Connect network first (ETH cable or tap WF button).\n");
        close_modal();
        return;
    }
    if (ssh_cli_is_connected()) {
        toast_post(false, 3000, "[SSH] Switching host...");
    }
    const ssh_cli_profile_t *prof = &s_ssh_profiles[idx];
    if (prof->use_key && prof->password[0] == '\0') {
        const char *kpath = (prof->key_path[0] != '\0') ? prof->key_path : ssh_cli_find_default_key();
        if (kpath != NULL && ssh_cli_needs_passphrase(kpath)) {
            int prof_port = (prof->port > 0) ? prof->port : 22;
            int probe_err = 0;
            ssh_probe_result_t pr = ssh_cli_probe_host(prof->host, prof_port, NULL, 0, &probe_err);
            if (pr != SSH_PROBE_OK) {
                char emsg[160];
                ssh_cli_format_probe_error(pr, prof->host, prof_port, probe_err, emsg, sizeof(emsg));
                close_modal();
                toast_post(true, 6000, "[SSH] %s", emsg);
                return;
            }
            snprintf(s_pw_user, sizeof(s_pw_user), "%.31s", prof->user);
            snprintf(s_pw_host, sizeof(s_pw_host), "%.63s", prof->host);
            snprintf(s_pw_key_path, sizeof(s_pw_key_path), "%.63s", kpath);
            s_pw_port = prof_port;
            s_pw_is_key_passphrase = true;
            s_ssh_pass_from_modal = true;
            open_ssh_passphrase_modal(NULL);
            return;
        }
    }
    ssh_cli_connect_profile(prof);
    close_modal();
}

static void on_ssh_profile_delete(lv_event_t *e)
{
    int idx = (int)(intptr_t)lv_event_get_user_data(e);
    ssh_cli_delete_profile(idx);
    close_modal();
    toast_post(false, 3000, "[SSH] Saved profile deleted.");
}

static void style_modal_btn(lv_obj_t *btn, lv_obj_t *lbl)
{
    lv_obj_set_style_bg_color(btn, lv_color_hex(0x22384A), LV_PART_MAIN);
    lv_obj_set_style_bg_color(btn, lv_color_hex(0x3A6E94), LV_PART_MAIN | LV_STATE_PRESSED);
    lv_obj_set_style_border_width(btn, 1, LV_PART_MAIN);
    lv_obj_set_style_border_color(btn, lv_color_hex(0x3D6A8A), LV_PART_MAIN);
    lv_obj_set_style_border_color(btn, lv_color_hex(0x9FD3FF), LV_PART_MAIN | LV_STATE_PRESSED);
    lv_obj_set_style_border_width(btn, 2, LV_PART_MAIN | LV_STATE_PRESSED);
    lv_obj_set_style_shadow_width(btn, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(btn, 6, LV_PART_MAIN);
    if (lbl != NULL) {
        lv_obj_set_style_text_color(lbl, lv_color_hex(0xDCE6F0), LV_PART_MAIN);
    }
}

static void open_ssh_modal(void)
{
    open_modal_base("Saved SSH Hosts");
    if (s_modal_list == NULL) {
        return;
    }
    lv_obj_clean(s_modal_list);

    int count = ssh_cli_get_profiles(s_ssh_profiles, SSH_MAX_PROFILES);
    if (count <= 0) {
        lv_obj_t *lbl = lv_label_create(s_modal_list);
        lv_label_set_text(lbl,
                          "No saved SSH hosts yet.\n\n"
                          "Connect once with:\n"
                          "  ssh user@host password [port]\n"
                          "  sshkey user@host [key_path] [port]\n\n"
                          "Default key path: /sdcard/.ssh/id_ed25519");
        lv_obj_set_style_text_color(lbl, lv_color_hex(0xDCE6F0), LV_PART_MAIN);
        return;
    }

    for (int i = 0; i < count; i++) {
        lv_obj_t *row = lv_obj_create(s_modal_list);
        lv_obj_set_size(row, lv_pct(100), 46);
        lv_obj_set_style_bg_color(row, lv_color_hex(0x0E1922), LV_PART_MAIN);
        lv_obj_set_style_border_width(row, 0, LV_PART_MAIN);
        lv_obj_set_style_pad_all(row, 2, LV_PART_MAIN);
        lv_obj_clear_flag(row, LV_OBJ_FLAG_SCROLLABLE);

        lv_obj_t *btn = lv_button_create(row);
        lv_obj_set_size(btn, 580, 40);
        lv_obj_align(btn, LV_ALIGN_LEFT_MID, 0, 0);
        lv_obj_add_event_cb(btn, on_ssh_profile_selected, LV_EVENT_CLICKED, (void *)(intptr_t)i);
        lv_obj_t *lbl = lv_label_create(btn);
        lv_label_set_text_fmt(lbl, "[%s] %s@%s:%d",
                              s_ssh_profiles[i].use_key ? "KEY" : "PW",
                              s_ssh_profiles[i].user,
                              s_ssh_profiles[i].host,
                              s_ssh_profiles[i].port);
        lv_obj_align(lbl, LV_ALIGN_LEFT_MID, 6, 0);
        style_modal_btn(btn, lbl);

        lv_obj_t *del = lv_button_create(row);
        lv_obj_set_size(del, 64, 40);
        lv_obj_align(del, LV_ALIGN_RIGHT_MID, 0, 0);
        lv_obj_set_style_bg_color(del, lv_color_hex(0x5A2323), LV_PART_MAIN);
        lv_obj_set_style_bg_color(del, lv_color_hex(0xA83A3A), LV_PART_MAIN | LV_STATE_PRESSED);
        lv_obj_set_style_border_width(del, 1, LV_PART_MAIN);
        lv_obj_set_style_border_color(del, lv_color_hex(0x8A3A3A), LV_PART_MAIN);
        lv_obj_set_style_border_color(del, lv_color_hex(0xFF9E9E), LV_PART_MAIN | LV_STATE_PRESSED);
        lv_obj_set_style_border_width(del, 2, LV_PART_MAIN | LV_STATE_PRESSED);
        lv_obj_set_style_shadow_width(del, 0, LV_PART_MAIN);
        lv_obj_set_style_radius(del, 6, LV_PART_MAIN);
        lv_obj_add_event_cb(del, on_ssh_profile_delete, LV_EVENT_CLICKED, (void *)(intptr_t)i);
        lv_obj_t *dl = lv_label_create(del);
        lv_label_set_text(dl, "Del");
        lv_obj_set_style_text_color(dl, lv_color_hex(0xFFD4D4), LV_PART_MAIN);
        lv_obj_center(dl);
    }
}

static void on_ssh_btn_clicked(lv_event_t *e)
{
    (void)e;
    open_ssh_modal();
}

static void close_modal(void)
{
    if (s_modal != NULL) {
        if (s_modal_pass_ta != NULL) {
            lv_textarea_set_text(s_modal_pass_ta, "");
        }
        lv_obj_delete(s_modal);
        s_modal = NULL;
        s_modal_list = NULL;
        s_modal_title = NULL;
        s_modal_pass_row = NULL;
        s_modal_pass_ta = NULL;
        s_modal_kb = NULL;
        s_ssh_pass_modal_active = false;
    }
}

static void on_modal_close_clicked(lv_event_t *e)
{
    (void)e;
    s_ssh_pass_from_modal = false;
    close_modal();
}

static void on_wf_connect_clicked(lv_event_t *e)
{
    (void)e;
    if (s_selected_ssid[0] == '\0') {
        return;
    }
    const char *pw = (s_modal_pass_ta != NULL) ? lv_textarea_get_text(s_modal_pass_ta) : "";
    wifi_mgr_connect(s_selected_ssid, pw ? pw : "");
    close_modal();
}

static void on_wf_pass_kb_event(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    if (code == LV_EVENT_READY) {
        on_wf_connect_clicked(NULL);
    } else if (code == LV_EVENT_CANCEL) {
        close_modal();
    }
}

static void on_wf_ap_selected(lv_event_t *e)
{
    int idx = (int)(intptr_t)lv_event_get_user_data(e);
    if (idx < 0 || idx >= WIFI_MGR_MAX_SCAN_RESULTS) {
        return;
    }
    snprintf(s_selected_ssid, sizeof(s_selected_ssid), "%s", s_wf_results[idx].ssid);
    if (s_modal_title != NULL) {
        lv_label_set_text_fmt(s_modal_title, "Wi-Fi: %s", s_selected_ssid);
    }
    if (s_modal_list != NULL) {
        lv_obj_add_flag(s_modal_list, LV_OBJ_FLAG_HIDDEN);
    }
    if (s_modal_pass_row != NULL) {
        lv_obj_clear_flag(s_modal_pass_row, LV_OBJ_FLAG_HIDDEN);
    }
    if (s_modal_kb != NULL) {
        lv_obj_clear_flag(s_modal_kb, LV_OBJ_FLAG_HIDDEN);
    }
}

static void on_bt_dev_selected(lv_event_t *e)
{
    int idx = (int)(intptr_t)lv_event_get_user_data(e);
    if (idx < 0 || idx >= BLE_KBD_MAX_RESULTS) {
        return;
    }
    ble_kbd_connect_device(&s_bt_results[idx]);
    close_modal();
}

static void open_modal_base(const char *title)
{
    close_modal();
    lv_obj_t *scr = lv_screen_active();

    s_modal = lv_obj_create(scr);
    lv_obj_set_size(s_modal, 720, 460);
    lv_obj_center(s_modal);
    lv_obj_set_style_bg_color(s_modal, lv_color_hex(0x111C26), LV_PART_MAIN);
    lv_obj_set_style_border_width(s_modal, 2, LV_PART_MAIN);
    lv_obj_set_style_border_color(s_modal, lv_color_hex(0x3D6A8A), LV_PART_MAIN);
    lv_obj_set_style_radius(s_modal, 10, LV_PART_MAIN);
    lv_obj_set_style_pad_all(s_modal, 14, LV_PART_MAIN);
    lv_obj_clear_flag(s_modal, LV_OBJ_FLAG_SCROLLABLE);

    s_modal_title = lv_label_create(s_modal);
    lv_label_set_text(s_modal_title, title);
    lv_obj_set_style_text_color(s_modal_title, lv_color_hex(0x9FD3FF), LV_PART_MAIN);
    lv_obj_align(s_modal_title, LV_ALIGN_TOP_LEFT, 4, 4);

    lv_obj_t *btn_close = lv_button_create(s_modal);
    lv_obj_set_size(btn_close, 88, 32);
    lv_obj_align(btn_close, LV_ALIGN_TOP_RIGHT, 0, -2);
    lv_obj_add_event_cb(btn_close, on_modal_close_clicked, LV_EVENT_CLICKED, NULL);
    lv_obj_t *cl = lv_label_create(btn_close);
    lv_label_set_text(cl, "Close");
    lv_obj_center(cl);
    style_modal_btn(btn_close, cl);

    s_modal_list = lv_obj_create(s_modal);
    lv_obj_set_size(s_modal_list, lv_pct(100), 382);
    lv_obj_align(s_modal_list, LV_ALIGN_TOP_MID, 0, 44);
    lv_obj_set_style_bg_color(s_modal_list, lv_color_hex(0x070D12), LV_PART_MAIN);
    lv_obj_set_style_border_width(s_modal_list, 1, LV_PART_MAIN);
    lv_obj_set_style_border_color(s_modal_list, lv_color_hex(0x23424F), LV_PART_MAIN);
    lv_obj_set_style_pad_all(s_modal_list, 8, LV_PART_MAIN);
    lv_obj_set_flex_flow(s_modal_list, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_row(s_modal_list, 6, LV_PART_MAIN);

    lv_obj_t *loading = lv_label_create(s_modal_list);
    lv_label_set_text(loading, "Scanning...");
    lv_obj_set_style_text_color(loading, lv_color_hex(0x4CFF9E), LV_PART_MAIN);
}

static void on_wf_scan_list_done(const wifi_mgr_ap_t *list, int count)
{
    if (!lvgl_port_lock(100)) {
        return;
    }
    if (s_modal_list != NULL) {
        lv_obj_clean(s_modal_list);
        if (count <= 0) {
            lv_obj_t *lbl = lv_label_create(s_modal_list);
            lv_label_set_text(lbl, "No Wi-Fi AP found.");
            lv_obj_set_style_text_color(lbl, lv_color_hex(0xDCE6F0), LV_PART_MAIN);
        } else {
            int n = (count > WIFI_MGR_MAX_SCAN_RESULTS) ? WIFI_MGR_MAX_SCAN_RESULTS : count;
            for (int i = 0; i < n; i++) {
                s_wf_results[i] = list[i];
                lv_obj_t *btn = lv_button_create(s_modal_list);
                lv_obj_set_width(btn, lv_pct(100));
                lv_obj_set_height(btn, 40);
                lv_obj_add_event_cb(btn, on_wf_ap_selected, LV_EVENT_CLICKED, (void *)(intptr_t)i);
                lv_obj_t *lbl = lv_label_create(btn);
                lv_label_set_text_fmt(lbl, "%s   (ch %u, %d dBm)",
                                      s_wf_results[i].ssid,
                                      (unsigned)s_wf_results[i].channel,
                                      (int)s_wf_results[i].rssi);
                lv_obj_align(lbl, LV_ALIGN_LEFT_MID, 6, 0);
                style_modal_btn(btn, lbl);
            }
        }
    }
    lvgl_port_unlock();
}

static void on_bt_scan_list_done(const ble_kbd_device_t *list, int count)
{
    if (!lvgl_port_lock(100)) {
        return;
    }
    if (s_modal_list != NULL) {
        lv_obj_clean(s_modal_list);
        if (count <= 0) {
            lv_obj_t *lbl = lv_label_create(s_modal_list);
            lv_label_set_text(lbl, "No BLE HID device found.\nSet keyboard to pairing mode.");
            lv_obj_set_style_text_color(lbl, lv_color_hex(0xDCE6F0), LV_PART_MAIN);
        } else {
            int n = (count > BLE_KBD_MAX_RESULTS) ? BLE_KBD_MAX_RESULTS : count;
            for (int i = 0; i < n; i++) {
                s_bt_results[i] = list[i];
                lv_obj_t *btn = lv_button_create(s_modal_list);
                lv_obj_set_width(btn, lv_pct(100));
                lv_obj_set_height(btn, 44);
                lv_obj_add_event_cb(btn, on_bt_dev_selected, LV_EVENT_CLICKED, (void *)(intptr_t)i);
                lv_obj_t *lbl = lv_label_create(btn);
                lv_label_set_text_fmt(lbl, "%s%s   (%d dBm)",
                                      s_bt_results[i].is_keyboard ? "[KBD] " : "[HID] ",
                                      s_bt_results[i].name,
                                      s_bt_results[i].rssi);
                lv_obj_align(lbl, LV_ALIGN_LEFT_MID, 6, 0);
                style_modal_btn(btn, lbl);
            }
        }
    }
    lvgl_port_unlock();
}

static void on_wf_btn_clicked(lv_event_t *e)
{
    (void)e;
    open_modal_base("Select Wi-Fi Network");

    s_modal_pass_row = lv_obj_create(s_modal);
    lv_obj_set_size(s_modal_pass_row, lv_pct(100), 54);
    lv_obj_align(s_modal_pass_row, LV_ALIGN_TOP_MID, 0, 56);
    lv_obj_set_style_bg_color(s_modal_pass_row, lv_color_hex(0x162430), LV_PART_MAIN);
    lv_obj_set_style_pad_all(s_modal_pass_row, 8, LV_PART_MAIN);
    lv_obj_clear_flag(s_modal_pass_row, LV_OBJ_FLAG_SCROLLABLE);

    s_modal_pass_ta = lv_textarea_create(s_modal_pass_row);
    lv_textarea_set_one_line(s_modal_pass_ta, true);
    lv_textarea_set_placeholder_text(s_modal_pass_ta, "Wi-Fi Password (leave empty if open)");
    lv_obj_set_size(s_modal_pass_ta, 520, 36);
    lv_obj_align(s_modal_pass_ta, LV_ALIGN_LEFT_MID, 0, 0);

    lv_obj_t *btn_conn = lv_button_create(s_modal_pass_row);
    lv_obj_set_size(btn_conn, 120, 34);
    lv_obj_align(btn_conn, LV_ALIGN_RIGHT_MID, 0, 0);
    lv_obj_add_event_cb(btn_conn, on_wf_connect_clicked, LV_EVENT_CLICKED, NULL);
    lv_obj_t *cl = lv_label_create(btn_conn);
    lv_label_set_text(cl, "Connect");
    lv_obj_center(cl);
    style_modal_btn(btn_conn, cl);

    lv_obj_add_flag(s_modal_pass_row, LV_OBJ_FLAG_HIDDEN);

    s_modal_kb = lv_keyboard_create(s_modal);
    lv_obj_set_size(s_modal_kb, lv_pct(100), 210);
    lv_obj_align(s_modal_kb, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_keyboard_set_textarea(s_modal_kb, s_modal_pass_ta);
    lv_obj_add_event_cb(s_modal_kb, on_wf_pass_kb_event, LV_EVENT_READY, NULL);
    lv_obj_add_event_cb(s_modal_kb, on_wf_pass_kb_event, LV_EVENT_CANCEL, NULL);
    lv_obj_add_flag(s_modal_kb, LV_OBJ_FLAG_HIDDEN);

    wifi_mgr_scan_list(on_wf_scan_list_done);
}

static void on_kbd_layout_selected(lv_event_t *e)
{
    ble_kbd_layout_t lay = (ble_kbd_layout_t)(intptr_t)lv_event_get_user_data(e);
    ble_kbd_set_layout(lay);
    update_kbd_layout_ui();
    toast_post(false, 3000, "[BLE] Keyboard layout: %s", ble_kbd_get_layout_name());
    close_modal();
}

static void on_kbd_btn_clicked(lv_event_t *e)
{
    (void)e;
    open_modal_base("Select Keyboard Layout");
    if (s_modal_list == NULL) {
        return;
    }
    lv_obj_clean(s_modal_list);

    static const struct {
        ble_kbd_layout_t id;
        const char *label;
    } layouts[] = {
        { BLE_KBD_LAYOUT_US,  "US   (ANSI 104)" },
        { BLE_KBD_LAYOUT_JIS, "JIS  (Japanese 106/109)" },
    };
    ble_kbd_layout_t cur = ble_kbd_get_layout();
    for (size_t i = 0; i < sizeof(layouts) / sizeof(layouts[0]); i++) {
        lv_obj_t *btn = lv_button_create(s_modal_list);
        lv_obj_set_width(btn, lv_pct(100));
        lv_obj_set_height(btn, 44);
        lv_obj_add_event_cb(btn, on_kbd_layout_selected, LV_EVENT_CLICKED,
                            (void *)(intptr_t)layouts[i].id);
        lv_obj_t *lbl = lv_label_create(btn);
        lv_label_set_text_fmt(lbl, "%s%s",
                              layouts[i].label,
                              (layouts[i].id == cur) ? "   [Active]" : "");
        lv_obj_align(lbl, LV_ALIGN_LEFT_MID, 10, 0);
        style_modal_btn(btn, lbl);
        if (layouts[i].id == cur) {
            lv_obj_set_style_bg_color(btn, lv_color_hex(0x174432), LV_PART_MAIN);
            lv_obj_set_style_border_color(btn, lv_color_hex(0x4CFF9E), LV_PART_MAIN);
            lv_obj_set_style_text_color(lbl, lv_color_hex(0x4CFF9E), LV_PART_MAIN);
        }
    }
}

static void on_msg_hist_clear_clicked(lv_event_t *e)
{
    (void)e;
    portENTER_CRITICAL(&s_toast_mux);
    s_msg_hist_head = 0;
    s_msg_hist_count = 0;
    portEXIT_CRITICAL(&s_toast_mux);
    if (s_modal_list != NULL) {
        lv_obj_clean(s_modal_list);
        lv_obj_t *lbl = lv_label_create(s_modal_list);
        lv_label_set_text(lbl, "No messages.");
        lv_obj_set_style_text_color(lbl, lv_color_hex(0x9AAAB8), LV_PART_MAIN);
    }
}

static void on_msg_hist_btn_clicked(lv_event_t *e)
{
    (void)e;
    open_modal_base("System Messages");
    if (s_modal != NULL) {
        lv_obj_t *clr_btn = lv_button_create(s_modal);
        lv_obj_set_size(clr_btn, 84, 32);
        lv_obj_align(clr_btn, LV_ALIGN_TOP_RIGHT, -96, -2);
        lv_obj_add_event_cb(clr_btn, on_msg_hist_clear_clicked, LV_EVENT_CLICKED, NULL);
        lv_obj_t *cl = lv_label_create(clr_btn);
        lv_label_set_text(cl, "Clear");
        lv_obj_center(cl);
        style_modal_btn(clr_btn, cl);
    }
    if (s_modal_list == NULL) {
        return;
    }
    lv_obj_clean(s_modal_list);

    int count = 0;
    int head = 0;
    msg_hist_entry_t *snap = heap_caps_malloc(MSG_HIST_MAX * sizeof(msg_hist_entry_t),
                                              MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (snap == NULL) {
        return;
    }
    portENTER_CRITICAL(&s_toast_mux);
    count = s_msg_hist_count;
    head = s_msg_hist_head;
    if (s_msg_hist != NULL && count > 0) {
        memcpy(snap, s_msg_hist, MSG_HIST_MAX * sizeof(msg_hist_entry_t));
    } else {
        count = 0;
    }
    portEXIT_CRITICAL(&s_toast_mux);

    if (count == 0) {
        free(snap);
        lv_obj_t *lbl = lv_label_create(s_modal_list);
        lv_label_set_text(lbl, "No messages.");
        lv_obj_set_style_text_color(lbl, lv_color_hex(0x9AAAB8), LV_PART_MAIN);
        return;
    }

    int start = (head - count + MSG_HIST_MAX) % MSG_HIST_MAX;
    for (int i = 0; i < count; i++) {
        int idx = (start + i) % MSG_HIST_MAX;
        uint32_t s = snap[idx].ts_sec;
        unsigned hh = (unsigned)(s / 3600U);
        unsigned mm = (unsigned)((s % 3600U) / 60U);
        unsigned ss = (unsigned)(s % 60U);
        lv_obj_t *lbl = lv_label_create(s_modal_list);
        lv_obj_set_width(lbl, lv_pct(100));
        lv_label_set_long_mode(lbl, LV_LABEL_LONG_WRAP);
        lv_label_set_text_fmt(lbl, "[%02u:%02u:%02u] %s", hh, mm, ss, snap[idx].msg);
        lv_obj_set_style_text_color(lbl,
                                    snap[idx].is_err ? lv_color_hex(0xFFD4D4) : lv_color_hex(0xDCE6F0),
                                    LV_PART_MAIN);
    }
    free(snap);
    lv_obj_update_layout(s_modal_list);
    lv_obj_scroll_to_y(s_modal_list, LV_COORD_MAX, LV_ANIM_OFF);
}

static void on_bt_btn_clicked(lv_event_t *e)
{
    (void)e;
    open_modal_base("Select BLE HID Device");
    ble_kbd_scan_list(on_bt_scan_list_done);
}

static void on_term_lbl_draw_bg(lv_event_t *e)
{
    lv_obj_t *obj = lv_event_get_target_obj(e);
    lv_layer_t *layer = lv_event_get_layer(e);
    if (obj == NULL || layer == NULL) {
        return;
    }
    lv_area_t coords;
    lv_obj_get_coords(obj, &coords);

    /* font_cjk_mono_12 metrics: adv_w = 96/16 (6 px half-width), 192/16 (12 px full-width) */
    const int cell_w = 6;
    const int line_h = 16;
    const lv_font_t *font = (s_ext_font != NULL) ? s_ext_font : &font_cjk_mono_12;
    const int base_off = (int)font->line_height - (int)font->base_line - 3;
    int total_rows = vt100_get_display_rows();

    int r0 = (layer->_clip_area.y1 - coords.y1) / line_h;
    int r1 = (layer->_clip_area.y2 - coords.y1) / line_h;
    if (r0 < 0) r0 = 0;
    if (r1 >= total_rows) r1 = total_rows - 1;

    lv_draw_rect_dsc_t rect_dsc;
    lv_draw_rect_dsc_init(&rect_dsc);
    rect_dsc.bg_opa = LV_OPA_COVER;
    rect_dsc.border_width = 0;
    rect_dsc.radius = 0;

    lv_draw_letter_dsc_t let_dsc;
    lv_draw_letter_dsc_init(&let_dsc);
    let_dsc.font = font;
    let_dsc.opa = LV_OPA_COVER;

    for (int r = r0; r <= r1; r++) {
        int y1 = coords.y1 + r * line_h;
        int y_base = y1 + base_off;

        /* Pass 1: merged background rectangles */
        int c = 0;
        while (c < VT100_COLS) {
            uint32_t rgb = 0;
            if (!vt100_get_cell_bg_rgb(r, c, &rgb)) {
                c++;
                continue;
            }
            int start = c;
            c++;
            uint32_t next_rgb = 0;
            while (c < VT100_COLS && vt100_get_cell_bg_rgb(r, c, &next_rgb) && next_rgb == rgb) {
                c++;
            }
            lv_area_t rect = {
                .x1 = coords.x1 + start * cell_w,
                .x2 = coords.x1 + c * cell_w - 1,
                .y1 = y1,
                .y2 = y1 + line_h - 1,
            };
            rect_dsc.bg_color = lv_color_hex(rgb);
            lv_draw_rect(layer, &rect_dsc, &rect);
        }

        /* Pass 2: direct glyph rendering (no recolor tags, '#' renders cleanly) */
        for (c = 0; c < VT100_COLS; c++) {
            uint32_t cp = ' ';
            uint32_t fg_rgb = 0xFFFFFF;
            if (!vt100_get_cell(r, c, &cp, &fg_rgb, NULL, NULL, true)) {
                continue;
            }
            if (cp == ' ' || cp == 0 || cp == VT100_CP_CONT) {
                continue;
            }
            uint32_t next_cp = 0;
            bool is_wide = (c + 1 < VT100_COLS &&
                            vt100_get_cell(r, c + 1, &next_cp, NULL, NULL, NULL, false) &&
                            next_cp == VT100_CP_CONT);
            lv_point_t pt = {
                .x = coords.x1 + c * cell_w + (is_wide ? cell_w : (cell_w / 2)),
                .y = y_base,
            };
            let_dsc.unicode = cp;
            let_dsc.color = lv_color_hex(fg_rgb);
            lv_draw_letter(layer, &let_dsc, &pt);
        }
    }
}

static void build_terminal_ui(void)
{
    lv_obj_t *scr = lv_screen_active();
    lv_obj_set_style_bg_color(scr, lv_color_hex(0x0B1218), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_pad_all(scr, 12, LV_PART_MAIN);
    lv_obj_clear_flag(scr, LV_OBJ_FLAG_SCROLLABLE);

    /* Top header bar with interactive status buttons */
    lv_obj_t *header = lv_obj_create(scr);
    lv_obj_set_size(header, lv_pct(100), 40);
    lv_obj_align(header, LV_ALIGN_TOP_MID, 0, 0);
    lv_obj_set_style_bg_color(header, lv_color_hex(0x162430), LV_PART_MAIN);
    lv_obj_set_style_border_width(header, 1, LV_PART_MAIN);
    lv_obj_set_style_border_color(header, lv_color_hex(0x2D4A5E), LV_PART_MAIN);
    lv_obj_set_style_radius(header, 6, LV_PART_MAIN);
    lv_obj_set_style_pad_hor(header, 10, LV_PART_MAIN);
    lv_obj_set_style_pad_ver(header, 0, LV_PART_MAIN);
    lv_obj_clear_flag(header, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *header_lbl = lv_label_create(header);
    lv_label_set_text_fmt(header_lbl, "JC1060F570C Terminal v%s", esp_app_get_description()->version);
    lv_obj_set_style_text_color(header_lbl, lv_color_hex(0x9FD3FF), LV_PART_MAIN);
    lv_obj_align(header_lbl, LV_ALIGN_LEFT_MID, 0, 0);

    /* Right-aligned flex row so SSH button can resize dynamically up to 16 hostname chars */
    lv_obj_t *right_bar = lv_obj_create(header);
    lv_obj_remove_style_all(right_bar);
    lv_obj_set_size(right_bar, LV_SIZE_CONTENT, 32);
    lv_obj_set_flex_flow(right_bar, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(right_bar, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_column(right_bar, 6, LV_PART_MAIN);
    lv_obj_align(right_bar, LV_ALIGN_RIGHT_MID, 0, 0);

    lv_obj_t *ssh_btn = lv_button_create(right_bar);
    lv_obj_set_size(ssh_btn, LV_SIZE_CONTENT, 28);
    lv_obj_set_style_min_width(ssh_btn, 72, LV_PART_MAIN);
    lv_obj_set_style_bg_color(ssh_btn, lv_color_hex(0x22384A), LV_PART_MAIN);
    lv_obj_set_style_radius(ssh_btn, 6, LV_PART_MAIN);
    lv_obj_set_style_pad_hor(ssh_btn, 10, LV_PART_MAIN);
    lv_obj_set_style_pad_ver(ssh_btn, 0, LV_PART_MAIN);
    lv_obj_add_event_cb(ssh_btn, on_ssh_btn_clicked, LV_EVENT_CLICKED, NULL);
    s_ssh_label = lv_label_create(ssh_btn);
    lv_label_set_text(s_ssh_label, "SSH:--");
    lv_obj_set_style_text_color(s_ssh_label, lv_color_hex(0x9AAAB8), LV_PART_MAIN);
    lv_obj_center(s_ssh_label);

    s_eth_btn = lv_button_create(right_bar);
    lv_obj_set_size(s_eth_btn, 68, 28);
    lv_obj_set_style_bg_color(s_eth_btn, lv_color_hex(0x182530), LV_PART_MAIN);
    lv_obj_set_style_radius(s_eth_btn, 6, LV_PART_MAIN);
    lv_obj_set_style_pad_all(s_eth_btn, 0, LV_PART_MAIN);
    lv_obj_add_event_cb(s_eth_btn, on_eth_btn_clicked, LV_EVENT_CLICKED, NULL);
    s_eth_icon = lv_obj_create(s_eth_btn);
    lv_obj_remove_style_all(s_eth_icon);
    lv_obj_set_size(s_eth_icon, 16, 15);
    lv_obj_align(s_eth_icon, LV_ALIGN_LEFT_MID, 8, 0);
    lv_obj_clear_flag(s_eth_icon, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(s_eth_icon, on_eth_icon_draw, LV_EVENT_DRAW_MAIN, NULL);
    s_eth_label = lv_label_create(s_eth_btn);
    lv_label_set_text(s_eth_label, "--");
    lv_obj_set_style_text_color(s_eth_label, lv_color_hex(0x6E8090), LV_PART_MAIN);
    lv_obj_align(s_eth_label, LV_ALIGN_LEFT_MID, 29, 0);

    /* Unified split button: Wi-Fi route toggle | vertical divider | AP list */
    s_wf_group = lv_obj_create(right_bar);
    lv_obj_set_size(s_wf_group, 126, 28);
    lv_obj_set_style_bg_color(s_wf_group, lv_color_hex(0x182530), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(s_wf_group, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_border_width(s_wf_group, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(s_wf_group, 6, LV_PART_MAIN);
    lv_obj_set_style_pad_all(s_wf_group, 0, LV_PART_MAIN);
    lv_obj_clear_flag(s_wf_group, LV_OBJ_FLAG_SCROLLABLE);

    s_wf_btn = lv_button_create(s_wf_group);
    lv_obj_set_size(s_wf_btn, 91, 28);
    lv_obj_align(s_wf_btn, LV_ALIGN_LEFT_MID, 0, 0);
    lv_obj_set_style_bg_opa(s_wf_btn, LV_OPA_TRANSP, LV_PART_MAIN);
    lv_obj_set_style_shadow_width(s_wf_btn, 0, LV_PART_MAIN);
    lv_obj_set_style_border_width(s_wf_btn, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(s_wf_btn, 0, LV_PART_MAIN);
    lv_obj_add_event_cb(s_wf_btn, on_wf_route_btn_clicked, LV_EVENT_CLICKED, NULL);
    s_wf_label = lv_label_create(s_wf_btn);
    lv_label_set_text(s_wf_label, LV_SYMBOL_WIFI " --");
    lv_obj_set_style_text_color(s_wf_label, lv_color_hex(0x6E8090), LV_PART_MAIN);
    lv_obj_center(s_wf_label);

    s_wf_div = lv_obj_create(s_wf_group);
    lv_obj_remove_style_all(s_wf_div);
    lv_obj_set_size(s_wf_div, 1, 18);
    lv_obj_align(s_wf_div, LV_ALIGN_LEFT_MID, 91, 0);
    lv_obj_set_style_bg_color(s_wf_div, lv_color_hex(0x2E4352), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(s_wf_div, LV_OPA_COVER, LV_PART_MAIN);

    lv_obj_t *wf_cfg_btn = lv_button_create(s_wf_group);
    lv_obj_set_size(wf_cfg_btn, 34, 28);
    lv_obj_align(wf_cfg_btn, LV_ALIGN_RIGHT_MID, 0, 0);
    lv_obj_set_style_bg_opa(wf_cfg_btn, LV_OPA_TRANSP, LV_PART_MAIN);
    lv_obj_set_style_shadow_width(wf_cfg_btn, 0, LV_PART_MAIN);
    lv_obj_set_style_border_width(wf_cfg_btn, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(wf_cfg_btn, 0, LV_PART_MAIN);
    lv_obj_add_event_cb(wf_cfg_btn, on_wf_btn_clicked, LV_EVENT_CLICKED, NULL);
    lv_obj_t *wcl = lv_label_create(wf_cfg_btn);
    lv_label_set_text(wcl, LV_SYMBOL_LIST);
    lv_obj_center(wcl);

    /* Unified split button: Bluetooth devices | vertical divider | keyboard layout */
    lv_obj_t *bt_group = lv_obj_create(right_bar);
    lv_obj_set_size(bt_group, 99, 28);
    lv_obj_set_style_bg_color(bt_group, lv_color_hex(0x22384A), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(bt_group, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_border_width(bt_group, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(bt_group, 6, LV_PART_MAIN);
    lv_obj_set_style_pad_all(bt_group, 0, LV_PART_MAIN);
    lv_obj_clear_flag(bt_group, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *bt_btn = lv_button_create(bt_group);
    lv_obj_set_size(bt_btn, 56, 28);
    lv_obj_align(bt_btn, LV_ALIGN_LEFT_MID, 0, 0);
    lv_obj_set_style_bg_opa(bt_btn, LV_OPA_TRANSP, LV_PART_MAIN);
    lv_obj_set_style_shadow_width(bt_btn, 0, LV_PART_MAIN);
    lv_obj_set_style_border_width(bt_btn, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(bt_btn, 0, LV_PART_MAIN);
    lv_obj_add_event_cb(bt_btn, on_bt_btn_clicked, LV_EVENT_CLICKED, NULL);
    s_bt_label = lv_label_create(bt_btn);
    lv_label_set_text(s_bt_label, LV_SYMBOL_BLUETOOTH " --");
    lv_obj_set_style_text_color(s_bt_label, lv_color_hex(0x9AAAB8), LV_PART_MAIN);
    lv_obj_center(s_bt_label);

    lv_obj_t *bt_div = lv_obj_create(bt_group);
    lv_obj_remove_style_all(bt_div);
    lv_obj_set_size(bt_div, 1, 18);
    lv_obj_align(bt_div, LV_ALIGN_LEFT_MID, 56, 0);
    lv_obj_set_style_bg_color(bt_div, lv_color_hex(0x3D5A70), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(bt_div, LV_OPA_COVER, LV_PART_MAIN);

    lv_obj_t *kbd_btn = lv_button_create(bt_group);
    lv_obj_set_size(kbd_btn, 42, 28);
    lv_obj_align(kbd_btn, LV_ALIGN_RIGHT_MID, 0, 0);
    lv_obj_set_style_bg_opa(kbd_btn, LV_OPA_TRANSP, LV_PART_MAIN);
    lv_obj_set_style_shadow_width(kbd_btn, 0, LV_PART_MAIN);
    lv_obj_set_style_border_width(kbd_btn, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(kbd_btn, 0, LV_PART_MAIN);
    lv_obj_add_event_cb(kbd_btn, on_kbd_btn_clicked, LV_EVENT_CLICKED, NULL);
    s_kbd_label = lv_label_create(kbd_btn);
    lv_label_set_text(s_kbd_label, ble_kbd_get_layout_name());
    lv_obj_set_style_text_color(s_kbd_label, lv_color_hex(0xDCE6F0), LV_PART_MAIN);
    lv_obj_center(s_kbd_label);

    s_bl_btn = lv_button_create(right_bar);
    lv_obj_set_size(s_bl_btn, 34, 28);
    lv_obj_set_style_bg_color(s_bl_btn, lv_color_hex(0x2A475E), LV_PART_MAIN);
    lv_obj_set_style_radius(s_bl_btn, 6, LV_PART_MAIN);
    lv_obj_set_style_pad_all(s_bl_btn, 0, LV_PART_MAIN);
    lv_obj_add_event_cb(s_bl_btn, on_bl_btn_clicked, LV_EVENT_CLICKED, NULL);
    s_bl_label = lv_obj_create(s_bl_btn);
    lv_obj_remove_style_all(s_bl_label);
    lv_obj_set_size(s_bl_label, 21, 21);
    lv_obj_center(s_bl_label);
    lv_obj_clear_flag(s_bl_label, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(s_bl_label, on_bl_icon_draw, LV_EVENT_DRAW_MAIN, NULL);

    lv_obj_t *msg_btn = lv_button_create(right_bar);
    lv_obj_set_size(msg_btn, 34, 28);
    lv_obj_set_style_bg_color(msg_btn, lv_color_hex(0x2A475E), LV_PART_MAIN);
    lv_obj_set_style_radius(msg_btn, 6, LV_PART_MAIN);
    lv_obj_set_style_pad_all(msg_btn, 0, LV_PART_MAIN);
    lv_obj_add_event_cb(msg_btn, on_msg_hist_btn_clicked, LV_EVENT_CLICKED, NULL);
    lv_obj_t *ml = lv_label_create(msg_btn);
    lv_label_set_text(ml, LV_SYMBOL_BELL);
    lv_obj_center(ml);

    lv_obj_t *keys_btn = lv_button_create(right_bar);
    lv_obj_set_size(keys_btn, 42, 28);
    lv_obj_set_style_bg_color(keys_btn, lv_color_hex(0x2A475E), LV_PART_MAIN);
    lv_obj_set_style_radius(keys_btn, 6, LV_PART_MAIN);
    lv_obj_set_style_pad_all(keys_btn, 0, LV_PART_MAIN);
    lv_obj_add_event_cb(keys_btn, on_kb_toggle_clicked, LV_EVENT_CLICKED, NULL);
    lv_obj_t *kl = lv_label_create(keys_btn);
    lv_label_set_text(kl, LV_SYMBOL_KEYBOARD);
    lv_obj_center(kl);

    /* Floating backlight slider popup (hidden by default) */
    s_bl_popup = lv_obj_create(scr);
    lv_obj_set_size(s_bl_popup, 260, 82);
    lv_obj_align(s_bl_popup, LV_ALIGN_TOP_RIGHT, 0, 48);
    lv_obj_set_style_bg_color(s_bl_popup, lv_color_hex(0x111C26), LV_PART_MAIN);
    lv_obj_set_style_border_width(s_bl_popup, 1, LV_PART_MAIN);
    lv_obj_set_style_border_color(s_bl_popup, lv_color_hex(0x3D6A8A), LV_PART_MAIN);
    lv_obj_set_style_radius(s_bl_popup, 8, LV_PART_MAIN);
    lv_obj_set_style_pad_all(s_bl_popup, 10, LV_PART_MAIN);
    lv_obj_clear_flag(s_bl_popup, LV_OBJ_FLAG_SCROLLABLE);

    s_bl_val_lbl = lv_label_create(s_bl_popup);
    lv_label_set_text_fmt(s_bl_val_lbl, "Brightness: %d%%", s_bl_percent);
    lv_obj_set_style_text_color(s_bl_val_lbl, lv_color_hex(0x9FD3FF), LV_PART_MAIN);
    lv_obj_align(s_bl_val_lbl, LV_ALIGN_TOP_LEFT, 0, 0);

    s_bl_slider = lv_slider_create(s_bl_popup);
    lv_obj_set_size(s_bl_slider, 224, 14);
    lv_obj_align(s_bl_slider, LV_ALIGN_BOTTOM_MID, 0, -6);
    lv_slider_set_range(s_bl_slider, 5, 100);
    lv_slider_set_value(s_bl_slider, s_bl_percent, LV_ANIM_OFF);
    lv_obj_set_style_bg_color(s_bl_slider, lv_color_hex(0x22384A), LV_PART_MAIN);
    lv_obj_set_style_bg_color(s_bl_slider, lv_color_hex(0x5CA4D8), LV_PART_INDICATOR);
    lv_obj_set_style_bg_color(s_bl_slider, lv_color_hex(0xDCE6F0), LV_PART_KNOB);
    lv_obj_add_event_cb(s_bl_slider, on_bl_slider_changed, LV_EVENT_VALUE_CHANGED, NULL);

    lv_obj_add_flag(s_bl_popup, LV_OBJ_FLAG_HIDDEN);

    /* Floating system message toast popup (hidden by default; tap to dismiss) */
    s_toast_obj = lv_obj_create(scr);
    lv_obj_set_size(s_toast_obj, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    lv_obj_set_style_max_width(s_toast_obj, 540, LV_PART_MAIN);
    lv_obj_align(s_toast_obj, LV_ALIGN_TOP_RIGHT, -12, 54);
    lv_obj_set_style_bg_color(s_toast_obj, lv_color_hex(0x111C26), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(s_toast_obj, LV_OPA_90, LV_PART_MAIN);
    lv_obj_set_style_border_width(s_toast_obj, 1, LV_PART_MAIN);
    lv_obj_set_style_border_color(s_toast_obj, lv_color_hex(0x3D6A8A), LV_PART_MAIN);
    lv_obj_set_style_radius(s_toast_obj, 6, LV_PART_MAIN);
    lv_obj_set_style_pad_hor(s_toast_obj, 12, LV_PART_MAIN);
    lv_obj_set_style_pad_ver(s_toast_obj, 7, LV_PART_MAIN);
    lv_obj_clear_flag(s_toast_obj, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(s_toast_obj, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(s_toast_obj, on_toast_clicked, LV_EVENT_CLICKED, NULL);

    s_toast_lbl = lv_label_create(s_toast_obj);
    lv_label_set_long_mode(s_toast_lbl, LV_LABEL_LONG_WRAP);
    lv_obj_set_style_max_width(s_toast_lbl, 512, LV_PART_MAIN);
    lv_obj_set_style_text_color(s_toast_lbl, lv_color_hex(0xDCE6F0), LV_PART_MAIN);
    lv_label_set_text(s_toast_lbl, "");

    lv_obj_add_flag(s_toast_obj, LV_OBJ_FLAG_HIDDEN);

    /* Integrated full-height terminal screen */
    s_term_box = lv_obj_create(scr);
    lv_obj_set_size(s_term_box, lv_pct(100), TERM_H_FULL);
    lv_obj_align(s_term_box, LV_ALIGN_TOP_MID, 0, 48);
    lv_obj_set_style_bg_color(s_term_box, lv_color_hex(0x050A0E), LV_PART_MAIN);
    lv_obj_set_style_border_width(s_term_box, 1, LV_PART_MAIN);
    lv_obj_set_style_border_color(s_term_box, lv_color_hex(0x23424F), LV_PART_MAIN);
    lv_obj_set_style_radius(s_term_box, 6, LV_PART_MAIN);
    lv_obj_set_style_pad_all(s_term_box, 12, LV_PART_MAIN);
    lv_obj_set_scroll_dir(s_term_box, LV_DIR_VER);
    lv_obj_set_scrollbar_mode(s_term_box, LV_SCROLLBAR_MODE_ON);

    s_term_lbl = lv_obj_create(s_term_box);
    lv_obj_remove_style_all(s_term_lbl);
    lv_obj_set_size(s_term_lbl, VT100_COLS * 6, VT100_ROWS * 16);
    lv_obj_clear_flag(s_term_lbl, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_align(s_term_lbl, LV_ALIGN_TOP_LEFT, 0, 0);
    lv_obj_add_event_cb(s_term_lbl, on_term_lbl_draw_bg, LV_EVENT_DRAW_MAIN, NULL);

    /* Hidden textarea bridged to the optional on-screen keyboard */
    s_kb_ta = lv_textarea_create(scr);
    lv_obj_add_flag(s_kb_ta, LV_OBJ_FLAG_HIDDEN);
    lv_textarea_set_text(s_kb_ta, " ");
    s_kb_prev_len = 1;
    lv_obj_add_event_cb(s_kb_ta, on_kb_ta_changed, LV_EVENT_VALUE_CHANGED, NULL);

    /* Optional on-screen keyboard with persistent number row (hidden by default) */
    static const char *const kb_map_lc[] = {
        "1", "2", "3", "4", "5", "6", "7", "8", "9", "0", LV_SYMBOL_BACKSPACE, "\n",
        "q", "w", "e", "r", "t", "y", "u", "i", "o", "p", "\n",
        "a", "s", "d", "f", "g", "h", "j", "k", "l", LV_SYMBOL_NEW_LINE, "\n",
        "ABC", "z", "x", "c", "v", "b", "n", "m", "-", "/", "\n",
        "1#", ".", " ", "@", "_", ":", LV_SYMBOL_KEYBOARD, ""
    };
    static const char *const kb_map_uc[] = {
        "1", "2", "3", "4", "5", "6", "7", "8", "9", "0", LV_SYMBOL_BACKSPACE, "\n",
        "Q", "W", "E", "R", "T", "Y", "U", "I", "O", "P", "\n",
        "A", "S", "D", "F", "G", "H", "J", "K", "L", LV_SYMBOL_NEW_LINE, "\n",
        "abc", "Z", "X", "C", "V", "B", "N", "M", "-", "/", "\n",
        "1#", ".", " ", "@", "_", ":", LV_SYMBOL_KEYBOARD, ""
    };
    static const lv_buttonmatrix_ctrl_t kb_ctrl_map[] = {
        1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 2,
        1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
        1, 1, 1, 1, 1, 1, 1, 1, 1, 2,
        (lv_buttonmatrix_ctrl_t)(LV_BUTTONMATRIX_CTRL_NO_REPEAT | LV_BUTTONMATRIX_CTRL_CLICK_TRIG | LV_BUTTONMATRIX_CTRL_CHECKED | 2), 1, 1, 1, 1, 1, 1, 1, 1, 1,
        (lv_buttonmatrix_ctrl_t)(LV_BUTTONMATRIX_CTRL_NO_REPEAT | LV_BUTTONMATRIX_CTRL_CLICK_TRIG | LV_BUTTONMATRIX_CTRL_CHECKED | 1), 1, 4, 1, 1, 1, (lv_buttonmatrix_ctrl_t)(LV_BUTTONMATRIX_CTRL_NO_REPEAT | LV_BUTTONMATRIX_CTRL_CLICK_TRIG | LV_BUTTONMATRIX_CTRL_CHECKED | 1)
    };

    s_kb = lv_keyboard_create(scr);
    lv_keyboard_set_map(s_kb, LV_KEYBOARD_MODE_TEXT_LOWER, kb_map_lc, kb_ctrl_map);
    lv_keyboard_set_map(s_kb, LV_KEYBOARD_MODE_TEXT_UPPER, kb_map_uc, kb_ctrl_map);
    lv_obj_set_size(s_kb, lv_pct(100), 240);
    lv_obj_align(s_kb, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_keyboard_set_textarea(s_kb, s_kb_ta);
    lv_obj_add_event_cb(s_kb, on_kb_event, LV_EVENT_READY, NULL);
    lv_obj_add_event_cb(s_kb, on_kb_event, LV_EVENT_CANCEL, NULL);
    lv_obj_add_flag(s_kb, LV_OBJ_FLAG_HIDDEN);

    s_msg_hist = heap_caps_calloc(MSG_HIST_MAX, sizeof(msg_hist_entry_t),
                                  MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_render_buf = heap_caps_malloc(RENDER_BUF_SIZE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (s_render_buf == NULL) {
        s_render_buf = malloc(RENDER_BUF_SIZE);
    }
    s_ssh_rx_ring = heap_caps_malloc(SSH_RX_RING_SIZE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (s_ssh_rx_ring == NULL) {
        s_ssh_rx_ring = malloc(SSH_RX_RING_SIZE);
    }
    if (s_render_buf == NULL || s_ssh_rx_ring == NULL) {
        ESP_LOGE(TAG, "Failed to allocate terminal buffers");
        return;
    }

    vt100_init();
    term_printf(
        "[OK] JC1060F570C Terminal v%s ready (VT100 + ANSI color + raw SSH)\r\n"
        "[OK] Tap WF / BT / SSH buttons to connect, or Keys for on-screen keyboard.\r\n"
        "Type 'help' for local commands.\r\n\r\n" TERM_PROMPT,
        esp_app_get_description()->version
    );
}

void app_main(void)
{
    ESP_LOGI(TAG, "Starting JC1060F570C integrated terminal...");

    esp_err_t ret = esp_board_manager_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_board_manager_init failed: %s", esp_err_to_name(ret));
        return;
    }

    dev_display_lcd_handles_t *lcd_handles = NULL;
    ret = esp_board_manager_get_device_handle(BOARD_LCD_DEV_NAME, (void **)&lcd_handles);
    if (ret != ESP_OK || lcd_handles == NULL || lcd_handles->panel_handle == NULL) {
        ESP_LOGE(TAG, "Failed to get LCD handle: %s", esp_err_to_name(ret));
        return;
    }

    dev_display_lcd_config_t *lcd_cfg = NULL;
    ret = esp_board_manager_get_device_config(BOARD_LCD_DEV_NAME, (void **)&lcd_cfg);
    if (ret != ESP_OK || lcd_cfg == NULL) {
        ESP_LOGE(TAG, "Failed to get LCD config: %s", esp_err_to_name(ret));
        return;
    }

    ret = backlight_pwm_init(INITIAL_BL_PERCENT);
    ESP_LOGI(TAG, "Backlight GPIO %d PWM %d%%: %s", REAL_BACKLIGHT_GPIO, INITIAL_BL_PERCENT, esp_err_to_name(ret));

    const lvgl_port_cfg_t lvgl_cfg = {
        .task_priority = LVGL_TASK_PRIORITY,
        .task_stack = LVGL_TASK_STACK_SIZE,
        .task_max_sleep_ms = LVGL_TASK_MAX_SLEEP_MS,
        .timer_period_ms = LVGL_TICK_PERIOD_MS,
    };
    ret = lvgl_port_init(&lvgl_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "lvgl_port_init failed: %s", esp_err_to_name(ret));
        return;
    }

    const lvgl_port_display_cfg_t disp_cfg = {
        .io_handle = lcd_handles->io_handle,
        .panel_handle = lcd_handles->panel_handle,
        .buffer_size = (uint32_t)lcd_cfg->lcd_width * (uint32_t)lcd_cfg->lcd_height,
        .double_buffer = true,
        .hres = lcd_cfg->lcd_width,
        .vres = lcd_cfg->lcd_height,
        .monochrome = false,
        .rotation = {
            .swap_xy = lcd_cfg->swap_xy,
            .mirror_x = lcd_cfg->mirror_x,
            .mirror_y = lcd_cfg->mirror_y,
        },
        .flags = {
            .buff_spiram = true,
            .buff_dma = false,
            .swap_bytes = (lcd_cfg->frame_format == DEV_DISPLAY_LCD_FRAME_FORMAT_RGB565_BE),
            .direct_mode = (lcd_cfg->sub_cfg.rgb.panel_config.num_fbs > 1),
        },
    };
    const lvgl_port_display_rgb_cfg_t rgb_cfg = {
        .flags = {
            .bb_mode = (lcd_cfg->sub_cfg.rgb.panel_config.bounce_buffer_size_px > 0),
            .avoid_tearing = (lcd_cfg->sub_cfg.rgb.panel_config.num_fbs > 1),
        },
    };

    s_disp = lvgl_port_add_disp_rgb(&disp_cfg, &rgb_cfg);
    if (s_disp == NULL) {
        ESP_LOGE(TAG, "lvgl_port_add_disp_rgb failed");
        return;
    }

    if (esp_board_manager_check_name(BOARD_TOUCH_DEV_NAME)) {
        dev_lcd_touch_handles_t *touch_handles = NULL;
        ret = esp_board_manager_get_device_handle(BOARD_TOUCH_DEV_NAME, (void **)&touch_handles);
        if (ret == ESP_OK && touch_handles != NULL && touch_handles->touch_handle != NULL) {
            const lvgl_port_touch_cfg_t touch_cfg = {
                .disp = s_disp,
                .handle = touch_handles->touch_handle,
            };
            s_touch_indev = lvgl_port_add_touch(&touch_cfg);
            if (s_touch_indev != NULL) {
                ESP_LOGI(TAG, "LVGL GT911 touch attached.");
            }
        }
    }

    if (lvgl_port_lock(0)) {
        build_terminal_ui();
        lv_timer_create(ssh_ui_timer_cb, 50, NULL);
        lvgl_port_unlock();
    }

    ret = ble_kbd_init(on_ble_data, on_ble_status);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "ble_kbd_init failed: %s", esp_err_to_name(ret));
    } else if (lvgl_port_lock(100)) {
        update_kbd_layout_ui();
        lvgl_port_unlock();
    }

    ret = wifi_mgr_init(on_wifi_status);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "wifi_mgr_init failed: %s", esp_err_to_name(ret));
    }

    ret = eth_mgr_init(on_eth_status);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "eth_mgr_init failed: %s", esp_err_to_name(ret));
    }

    ssh_cli_init(on_ssh_data, on_ssh_status);
    term_autoload_font_nvs();

    ESP_LOGI(TAG, "Integrated terminal ready.");
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
