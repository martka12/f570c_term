#include "vt100.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_heap_caps.h"

#define FG_DEFAULT 15 /* White (#FFFFFF) */
#define BG_DEFAULT 0xFF
#define CP_CONT    0xFFFFFFFFU /* Second cell occupied by a fullwidth character */

static const char *const s_ansi_hex[16] = {
    "1E2A35", /* 0: black */
    "FF5F56", /* 1: red */
    "4CFF9E", /* 2: green */
    "FFD580", /* 3: yellow */
    "66B3FF", /* 4: blue */
    "D28EFF", /* 5: magenta */
    "5CE1E6", /* 6: cyan */
    "DCE6F0", /* 7: white */
    "6E8090", /* 8: bright black */
    "FF7B72", /* 9: bright red */
    "4CFF9E", /* 10: bright green */
    "FFE58F", /* 11: bright yellow */
    "9FD3FF", /* 12: bright blue */
    "E2B8FF", /* 13: bright magenta */
    "8CF0F5", /* 14: bright cyan */
    "FFFFFF", /* 15: bright white (default) */
};

static const uint32_t s_ansi_rgb[16] = {
    0x1E2A35, 0xFF5F56, 0x2ECC71, 0xFFD580,
    0x66B3FF, 0xD28EFF, 0x5CE1E6, 0xDCE6F0,
    0x6E8090, 0xFF7B72, 0x4CFF9E, 0xFFE58F,
    0x9FD3FF, 0xE2B8FF, 0x8CF0F5, 0xFFFFFF,
};

static uint32_t s_cp[VT100_ROWS][VT100_COLS];
static uint8_t s_fg[VT100_ROWS][VT100_COLS];
static uint8_t s_bg[VT100_ROWS][VT100_COLS];

/* Primary screen backup for Alternate Screen Buffer (?1049h / ?1049l) in PSRAM */
static uint32_t (*s_prim_cp)[VT100_COLS] = NULL;
static uint8_t (*s_prim_fg)[VT100_COLS] = NULL;
static uint8_t (*s_prim_bg)[VT100_COLS] = NULL;
static int s_prim_cur_row = 0;
static int s_prim_cur_col = 0;
static uint8_t s_prim_cur_fg = FG_DEFAULT;
static uint8_t s_prim_cur_bg = BG_DEFAULT;
static int s_prim_scroll_top = 0;
static int s_prim_scroll_bot = VT100_ROWS - 1;

/* Scrollback ring buffer (allocated in PSRAM) */
static uint32_t (*s_sb_cp)[VT100_COLS] = NULL;
static uint8_t (*s_sb_fg)[VT100_COLS] = NULL;
static uint8_t (*s_sb_bg)[VT100_COLS] = NULL;
static int s_sb_head = 0;  /* Next write index */
static int s_sb_count = 0; /* Valid rows (0..VT100_SCROLLBACK_ROWS) */
static bool s_alt_screen = false;

static int s_cur_row = 0;
static int s_cur_col = 0;
static int s_saved_row = 0;
static int s_saved_col = 0;
static int s_scroll_top = 0;
static int s_scroll_bot = VT100_ROWS - 1;
static uint8_t s_cur_fg = FG_DEFAULT;
static uint8_t s_cur_bg = BG_DEFAULT;
static bool s_bold = false;
static bool s_reverse = false;
static uint32_t s_last_cp = ' ';
static bool s_dec_graphics = false;
static int s_charset_target = 0;

static int s_state = 0; /* 0=normal, 1=ESC, 2=CSI, 3=OSC, 4=charset */
static char s_csi[48];
static size_t s_csi_len = 0;

/* UTF-8 decoder state */
static uint32_t s_utf8_cp = 0;
static int s_utf8_rem = 0;

static bool is_fullwidth(uint32_t cp)
{
    if (cp < 0x1100) {
        return false;
    }
    if ((cp >= 0x1100 && cp <= 0x115F) ||
        (cp >= 0x2E80 && cp <= 0x303E) ||
        (cp >= 0x3040 && cp <= 0x30FF) ||
        (cp >= 0x3100 && cp <= 0x318F) ||
        (cp >= 0x3400 && cp <= 0x4DBF) ||
        (cp >= 0x4E00 && cp <= 0x9FFF) ||
        (cp >= 0xAC00 && cp <= 0xD7A3) ||
        (cp >= 0xF900 && cp <= 0xFAFF) ||
        (cp >= 0xFF01 && cp <= 0xFF60)) {
        return true;
    }
    return false;
}

static size_t encode_utf8(uint32_t cp, char out[4])
{
    if (cp < 0x80) {
        out[0] = (char)cp;
        return 1;
    } else if (cp < 0x800) {
        out[0] = (char)(0xC0 | (cp >> 6));
        out[1] = (char)(0x80 | (cp & 0x3F));
        return 2;
    } else if (cp < 0x10000) {
        out[0] = (char)(0xE0 | (cp >> 12));
        out[1] = (char)(0x80 | ((cp >> 6) & 0x3F));
        out[2] = (char)(0x80 | (cp & 0x3F));
        return 3;
    } else if (cp <= 0x10FFFF) {
        out[0] = (char)(0xF0 | (cp >> 18));
        out[1] = (char)(0x80 | ((cp >> 12) & 0x3F));
        out[2] = (char)(0x80 | ((cp >> 6) & 0x3F));
        out[3] = (char)(0x80 | (cp & 0x3F));
        return 4;
    }
    return 0;
}

static void clear_cell(int r, int c)
{
    s_cp[r][c] = ' ';
    s_fg[r][c] = FG_DEFAULT;
    s_bg[r][c] = BG_DEFAULT;
}

static void clear_row_range(int r, int c0, int c1)
{
    if (r < 0 || r >= VT100_ROWS) return;
    if (c0 < 0) c0 = 0;
    if (c1 > VT100_COLS) c1 = VT100_COLS;
    for (int c = c0; c < c1; c++) {
        clear_cell(r, c);
    }
}

static void sb_push_row(const uint32_t *cp_row, const uint8_t *fg_row, const uint8_t *bg_row)
{
    if (s_sb_cp == NULL || s_sb_fg == NULL || s_sb_bg == NULL) {
        return;
    }
    memcpy(s_sb_cp[s_sb_head], cp_row, VT100_COLS * sizeof(uint32_t));
    memcpy(s_sb_fg[s_sb_head], fg_row, VT100_COLS * sizeof(uint8_t));
    memcpy(s_sb_bg[s_sb_head], bg_row, VT100_COLS * sizeof(uint8_t));
    s_sb_head = (s_sb_head + 1) % VT100_SCROLLBACK_ROWS;
    if (s_sb_count < VT100_SCROLLBACK_ROWS) {
        s_sb_count++;
    }
}

static int sb_index_for_display_row(int disp_row)
{
    int start = (s_sb_head - s_sb_count + VT100_SCROLLBACK_ROWS) % VT100_SCROLLBACK_ROWS;
    return (start + disp_row) % VT100_SCROLLBACK_ROWS;
}

static void scroll_up_region(int top, int bot)
{
    if (top < 0) top = 0;
    if (bot >= VT100_ROWS) bot = VT100_ROWS - 1;
    if (top >= bot) return;
    if (!s_alt_screen && top == 0 && bot == VT100_ROWS - 1) {
        sb_push_row(s_cp[0], s_fg[0], s_bg[0]);
    }
    for (int r = top; r < bot; r++) {
        memcpy(s_cp[r], s_cp[r + 1], sizeof(s_cp[0]));
        memcpy(s_fg[r], s_fg[r + 1], sizeof(s_fg[0]));
        memcpy(s_bg[r], s_bg[r + 1], sizeof(s_bg[0]));
    }
    clear_row_range(bot, 0, VT100_COLS);
}

static void scroll_down_region(int top, int bot)
{
    if (top < 0) top = 0;
    if (bot >= VT100_ROWS) bot = VT100_ROWS - 1;
    if (top >= bot) return;
    for (int r = bot; r > top; r--) {
        memcpy(s_cp[r], s_cp[r - 1], sizeof(s_cp[0]));
        memcpy(s_fg[r], s_fg[r - 1], sizeof(s_fg[0]));
        memcpy(s_bg[r], s_bg[r - 1], sizeof(s_bg[0]));
    }
    clear_row_range(top, 0, VT100_COLS);
}

static void newline(void)
{
    if (s_cur_row == s_scroll_bot) {
        scroll_up_region(s_scroll_top, s_scroll_bot);
    } else if (s_cur_row + 1 < VT100_ROWS) {
        s_cur_row++;
    }
}

static uint32_t map_dec_graphics(uint32_t cp)
{
    switch (cp) {
    case 'q': return 0x2500; /* ─ */
    case 'x': return 0x2502; /* │ */
    case 'l': return 0x250C; /* ┌ */
    case 'k': return 0x2510; /* ┐ */
    case 'm': return 0x2514; /* └ */
    case 'j': return 0x2518; /* ┘ */
    case 't': return 0x251C; /* ├ */
    case 'u': return 0x2524; /* ┤ */
    case 'w': return 0x252C; /* ┬ */
    case 'v': return 0x2534; /* ┴ */
    case 'n': return 0x253C; /* ┼ */
    case 'a': return '#';
    default:  return cp;
    }
}

static void put_cp(uint32_t cp)
{
    if (s_dec_graphics && cp < 0x80) {
        cp = map_dec_graphics(cp);
    }
    bool wide = is_fullwidth(cp);
    int w = wide ? 2 : 1;

    if (s_cur_col + w > VT100_COLS) {
        s_cur_col = 0;
        newline();
    }
    uint8_t fg = s_cur_fg;
    uint8_t bg = s_cur_bg;
    if (s_reverse) {
        uint8_t orig_fg = fg;
        fg = (bg == BG_DEFAULT) ? 0 : bg;
        bg = orig_fg;
    }

    /* Clear orphaned half when overwriting part of an existing fullwidth character */
    if (s_cp[s_cur_row][s_cur_col] == CP_CONT && s_cur_col > 0) {
        clear_cell(s_cur_row, s_cur_col - 1);
    }
    if (s_cur_col + 1 < VT100_COLS && s_cp[s_cur_row][s_cur_col + 1] == CP_CONT) {
        clear_cell(s_cur_row, s_cur_col + 1);
    }
    if (wide && s_cur_col + 2 < VT100_COLS && s_cp[s_cur_row][s_cur_col + 2] == CP_CONT) {
        clear_cell(s_cur_row, s_cur_col + 2);
    }

    s_cp[s_cur_row][s_cur_col] = cp;
    s_fg[s_cur_row][s_cur_col] = fg;
    s_bg[s_cur_row][s_cur_col] = bg;
    if (wide && s_cur_col + 1 < VT100_COLS) {
        s_cp[s_cur_row][s_cur_col + 1] = CP_CONT;
        s_fg[s_cur_row][s_cur_col + 1] = fg;
        s_bg[s_cur_row][s_cur_col + 1] = bg;
    }
    s_cur_col += w;
    s_last_cp = cp;
}

static int parse_csi_params(int *params, int max_params)
{
    int count = 0;
    const char *p = s_csi;
    if (*p == '?' || *p == '>' || *p == '!') p++;
    while (*p != '\0' && count < max_params) {
        int val = 0;
        bool has_digit = false;
        while (*p >= '0' && *p <= '9') {
            val = val * 10 + (*p - '0');
            has_digit = true;
            p++;
        }
        params[count++] = has_digit ? val : 0;
        if (*p == ';') p++;
        else break;
    }
    return count;
}

static uint8_t map_256_to_16(int idx)
{
    if (idx >= 0 && idx < 16) {
        return (uint8_t)idx;
    } else if (idx >= 16 && idx < 232) {
        int v = idx - 16;
        int r = v / 36;
        int g = (v / 6) % 6;
        int b = v % 6;
        return (uint8_t)(8 | ((r > 2) ? 1 : 0) | ((g > 2) ? 2 : 0) | ((b > 2) ? 4 : 0));
    }
    return (idx > 244) ? 15 : 8;
}

static void handle_sgr(const int *params, int n)
{
    if (n == 0) {
        s_cur_fg = FG_DEFAULT;
        s_cur_bg = BG_DEFAULT;
        s_bold = false;
        s_reverse = false;
        return;
    }
    for (int i = 0; i < n; i++) {
        int code = params[i];
        if (code == 0) {
            s_cur_fg = FG_DEFAULT;
            s_cur_bg = BG_DEFAULT;
            s_bold = false;
            s_reverse = false;
        } else if (code == 1) {
            s_bold = true;
            if (s_cur_fg < 8) s_cur_fg += 8;
        } else if (code == 7) {
            s_reverse = true;
        } else if (code == 22) {
            s_bold = false;
        } else if (code == 27) {
            s_reverse = false;
        } else if (code == 39) {
            s_cur_fg = FG_DEFAULT;
        } else if (code == 49) {
            s_cur_bg = BG_DEFAULT;
        } else if (code >= 30 && code <= 37) {
            s_cur_fg = (uint8_t)((code - 30) + (s_bold ? 8 : 0));
        } else if (code >= 40 && code <= 47) {
            s_cur_bg = (uint8_t)(code - 40);
        } else if (code >= 90 && code <= 97) {
            s_cur_fg = (uint8_t)(code - 90 + 8);
        } else if (code >= 100 && code <= 107) {
            s_cur_bg = (uint8_t)(code - 100 + 8);
        } else if (code == 38 || code == 48) {
            if (i + 1 < n && params[i + 1] == 5 && i + 2 < n) {
                uint8_t c = map_256_to_16(params[i + 2]);
                if (code == 38) s_cur_fg = c;
                else s_cur_bg = c;
                i += 2;
            } else if (i + 1 < n && params[i + 1] == 2) {
                i += 4;
            }
        }
    }
}

static void handle_csi(char final)
{
    bool priv = (s_csi[0] == '?');
    int params[8] = {0};
    int n = parse_csi_params(params, 8);

    if (priv) {
        if ((final == 'h' || final == 'l') && n > 0 &&
            (params[0] == 1049 || params[0] == 47 || params[0] == 1047)) {
            if (final == 'h' && !s_alt_screen) {
                if (s_prim_cp != NULL && s_prim_fg != NULL && s_prim_bg != NULL) {
                    memcpy(s_prim_cp, s_cp, sizeof(s_cp));
                    memcpy(s_prim_fg, s_fg, sizeof(s_fg));
                    memcpy(s_prim_bg, s_bg, sizeof(s_bg));
                    s_prim_cur_row = s_cur_row;
                    s_prim_cur_col = s_cur_col;
                    s_prim_cur_fg = s_cur_fg;
                    s_prim_cur_bg = s_cur_bg;
                    s_prim_scroll_top = s_scroll_top;
                    s_prim_scroll_bot = s_scroll_bot;
                }
                s_alt_screen = true;
                for (int r = 0; r < VT100_ROWS; r++) clear_row_range(r, 0, VT100_COLS);
                s_cur_row = 0;
                s_cur_col = 0;
                s_scroll_top = 0;
                s_scroll_bot = VT100_ROWS - 1;
            } else if (final == 'l' && s_alt_screen) {
                s_alt_screen = false;
                if (s_prim_cp != NULL && s_prim_fg != NULL && s_prim_bg != NULL) {
                    memcpy(s_cp, s_prim_cp, sizeof(s_cp));
                    memcpy(s_fg, s_prim_fg, sizeof(s_fg));
                    memcpy(s_bg, s_prim_bg, sizeof(s_bg));
                    s_cur_row = s_prim_cur_row;
                    s_cur_col = s_prim_cur_col;
                    s_cur_fg = s_prim_cur_fg;
                    s_cur_bg = s_prim_cur_bg;
                    s_scroll_top = s_prim_scroll_top;
                    s_scroll_bot = s_prim_scroll_bot;
                } else {
                    for (int r = 0; r < VT100_ROWS; r++) clear_row_range(r, 0, VT100_COLS);
                    s_cur_row = 0;
                    s_cur_col = 0;
                }
            }
        }
        return;
    }

    int p0 = (n >= 1 && params[0] > 0) ? params[0] : 1;
    int p1 = (n >= 2 && params[1] > 0) ? params[1] : 1;

    switch (final) {
    case 'A': s_cur_row -= p0; if (s_cur_row < s_scroll_top) s_cur_row = s_scroll_top; break;
    case 'B': s_cur_row += p0; if (s_cur_row > s_scroll_bot) s_cur_row = s_scroll_bot; break;
    case 'C': s_cur_col += p0; if (s_cur_col >= VT100_COLS) s_cur_col = VT100_COLS - 1; break;
    case 'D': s_cur_col -= p0; if (s_cur_col < 0) s_cur_col = 0; break;
    case 'G':
        s_cur_col = p0 - 1;
        if (s_cur_col < 0) s_cur_col = 0;
        if (s_cur_col >= VT100_COLS) s_cur_col = VT100_COLS - 1;
        break;
    case 'd':
        s_cur_row = p0 - 1;
        if (s_cur_row < 0) s_cur_row = 0;
        if (s_cur_row >= VT100_ROWS) s_cur_row = VT100_ROWS - 1;
        break;
    case 'H':
    case 'f':
        s_cur_row = p0 - 1;
        s_cur_col = p1 - 1;
        if (s_cur_row < 0) s_cur_row = 0;
        if (s_cur_row >= VT100_ROWS) s_cur_row = VT100_ROWS - 1;
        if (s_cur_col < 0) s_cur_col = 0;
        if (s_cur_col >= VT100_COLS) s_cur_col = VT100_COLS - 1;
        break;
    case 'J': {
        int mode = (n >= 1) ? params[0] : 0;
        if (mode == 2 || mode == 3) {
            for (int r = 0; r < VT100_ROWS; r++) clear_row_range(r, 0, VT100_COLS);
        } else if (mode == 0) {
            clear_row_range(s_cur_row, s_cur_col, VT100_COLS);
            for (int r = s_cur_row + 1; r < VT100_ROWS; r++) clear_row_range(r, 0, VT100_COLS);
        } else if (mode == 1) {
            for (int r = 0; r < s_cur_row; r++) clear_row_range(r, 0, VT100_COLS);
            clear_row_range(s_cur_row, 0, s_cur_col + 1);
        }
        break;
    }
    case 'K': {
        int mode = (n >= 1) ? params[0] : 0;
        if (mode == 0) clear_row_range(s_cur_row, s_cur_col, VT100_COLS);
        else if (mode == 1) clear_row_range(s_cur_row, 0, s_cur_col + 1);
        else if (mode == 2) clear_row_range(s_cur_row, 0, VT100_COLS);
        break;
    }
    case 'X':
        clear_row_range(s_cur_row, s_cur_col, s_cur_col + p0);
        break;
    case 'L':
        if (s_cur_row >= s_scroll_top && s_cur_row <= s_scroll_bot) {
            for (int i = 0; i < p0 && i < VT100_ROWS; i++) {
                scroll_down_region(s_cur_row, s_scroll_bot);
            }
        }
        break;
    case 'M':
        if (s_cur_row >= s_scroll_top && s_cur_row <= s_scroll_bot) {
            for (int i = 0; i < p0 && i < VT100_ROWS; i++) {
                scroll_up_region(s_cur_row, s_scroll_bot);
            }
        }
        break;
    case 'S':
        for (int i = 0; i < p0 && i < VT100_ROWS; i++) {
            scroll_up_region(s_scroll_top, s_scroll_bot);
        }
        break;
    case 'T':
        for (int i = 0; i < p0 && i < VT100_ROWS; i++) {
            scroll_down_region(s_scroll_top, s_scroll_bot);
        }
        break;
    case 'r': {
        int top = (n >= 1 && params[0] > 0) ? (params[0] - 1) : 0;
        int bot = (n >= 2 && params[1] > 0) ? (params[1] - 1) : (VT100_ROWS - 1);
        if (top < 0) top = 0;
        if (bot >= VT100_ROWS) bot = VT100_ROWS - 1;
        if (top < bot) {
            s_scroll_top = top;
            s_scroll_bot = bot;
            s_cur_row = top;
            s_cur_col = 0;
        }
        break;
    }
    case 's': s_saved_row = s_cur_row; s_saved_col = s_cur_col; break;
    case 'u': s_cur_row = s_saved_row; s_cur_col = s_saved_col; break;
    case 'b':
        for (int i = 0; i < p0 && i < VT100_COLS; i++) {
            put_cp(s_last_cp);
        }
        break;
    case 'm':
        handle_sgr(params, n);
        break;
    default:
        break;
    }
}

void vt100_init(void)
{
    if (s_sb_cp == NULL) {
        s_sb_cp = heap_caps_calloc(VT100_SCROLLBACK_ROWS, sizeof(s_sb_cp[0]), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (s_sb_cp == NULL) s_sb_cp = calloc(VT100_SCROLLBACK_ROWS, sizeof(s_sb_cp[0]));
    }
    if (s_sb_fg == NULL) {
        s_sb_fg = heap_caps_calloc(VT100_SCROLLBACK_ROWS, sizeof(s_sb_fg[0]), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (s_sb_fg == NULL) s_sb_fg = calloc(VT100_SCROLLBACK_ROWS, sizeof(s_sb_fg[0]));
    }
    if (s_sb_bg == NULL) {
        s_sb_bg = heap_caps_calloc(VT100_SCROLLBACK_ROWS, sizeof(s_sb_bg[0]), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (s_sb_bg == NULL) s_sb_bg = calloc(VT100_SCROLLBACK_ROWS, sizeof(s_sb_bg[0]));
    }
    if (s_prim_cp == NULL) {
        s_prim_cp = heap_caps_calloc(VT100_ROWS, sizeof(s_prim_cp[0]), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    }
    if (s_prim_fg == NULL) {
        s_prim_fg = heap_caps_calloc(VT100_ROWS, sizeof(s_prim_fg[0]), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    }
    if (s_prim_bg == NULL) {
        s_prim_bg = heap_caps_calloc(VT100_ROWS, sizeof(s_prim_bg[0]), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    }
    vt100_clear();
}

void vt100_clear(void)
{
    for (int r = 0; r < VT100_ROWS; r++) {
        clear_row_range(r, 0, VT100_COLS);
    }
    s_sb_head = 0;
    s_sb_count = 0;
    s_alt_screen = false;
    s_cur_row = 0;
    s_cur_col = 0;
    s_saved_row = 0;
    s_saved_col = 0;
    s_scroll_top = 0;
    s_scroll_bot = VT100_ROWS - 1;
    s_cur_fg = FG_DEFAULT;
    s_cur_bg = BG_DEFAULT;
    s_bold = false;
    s_reverse = false;
    s_last_cp = ' ';
    s_dec_graphics = false;
    s_state = 0;
    s_csi_len = 0;
    s_utf8_cp = 0;
    s_utf8_rem = 0;
}

void vt100_feed(const char *data, size_t len)
{
    for (size_t i = 0; i < len; i++) {
        unsigned char c = (unsigned char)data[i];
        if (s_state == 0) {
            if (s_utf8_rem > 0) {
                if ((c & 0xC0) == 0x80) {
                    s_utf8_cp = (s_utf8_cp << 6) | (c & 0x3F);
                    s_utf8_rem--;
                    if (s_utf8_rem == 0) {
                        put_cp(s_utf8_cp);
                    }
                    continue;
                } else {
                    s_utf8_rem = 0;
                }
            }
            if ((c & 0xE0) == 0xC0) {
                s_utf8_cp = c & 0x1F;
                s_utf8_rem = 1;
            } else if ((c & 0xF0) == 0xE0) {
                s_utf8_cp = c & 0x0F;
                s_utf8_rem = 2;
            } else if ((c & 0xF8) == 0xF0) {
                s_utf8_cp = c & 0x07;
                s_utf8_rem = 3;
            } else if (c == 0x1B) {
                s_state = 1;
            } else if (c == '\r') {
                s_cur_col = 0;
            } else if (c == '\n') {
                newline();
            } else if (c == '\b' || c == 0x7F) {
                if (s_cur_col > 0) s_cur_col--;
            } else if (c == '\t') {
                int next = ((s_cur_col / 8) + 1) * 8;
                if (next >= VT100_COLS) next = VT100_COLS - 1;
                s_cur_col = next;
            } else if (c >= 0x20 && c <= 0x7E) {
                put_cp((uint32_t)c);
            }
        } else if (s_state == 1) {
            if (c == '[') {
                s_state = 2;
                s_csi_len = 0;
            } else if (c == ']') {
                s_state = 3;
            } else if (c == '(' || c == ')' || c == '*' || c == '+') {
                s_charset_target = (c == '(') ? 0 : 1;
                s_state = 4;
            } else if (c == '7') {
                s_saved_row = s_cur_row;
                s_saved_col = s_cur_col;
                s_state = 0;
            } else if (c == '8') {
                s_cur_row = s_saved_row;
                s_cur_col = s_saved_col;
                s_state = 0;
            } else if (c == 'c') {
                vt100_clear();
            } else if (c == 'D') {
                newline();
                s_state = 0;
            } else if (c == 'M') {
                if (s_cur_row == s_scroll_top) {
                    scroll_down_region(s_scroll_top, s_scroll_bot);
                } else if (s_cur_row > 0) {
                    s_cur_row--;
                }
                s_state = 0;
            } else {
                s_state = 0;
            }
        } else if (s_state == 2) {
            if (c >= 0x40 && c <= 0x7E) {
                s_csi[s_csi_len] = '\0';
                handle_csi((char)c);
                s_state = 0;
            } else if (s_csi_len + 1 < sizeof(s_csi)) {
                s_csi[s_csi_len++] = (char)c;
            }
        } else if (s_state == 3) {
            if (c == 0x07 || c == '\\') s_state = 0;
        } else if (s_state == 4) {
            if (s_charset_target == 0) s_dec_graphics = (c == '0');
            s_state = 0;
        }
    }
}

int vt100_get_display_rows(void)
{
    if (s_alt_screen || s_sb_cp == NULL) {
        return VT100_ROWS;
    }
    return s_sb_count + VT100_ROWS;
}

static void get_display_row_ptrs(int disp_row, const uint32_t **cp_out, const uint8_t **fg_out, const uint8_t **bg_out, int *live_row_out)
{
    int sb_rows = (s_alt_screen || s_sb_cp == NULL) ? 0 : s_sb_count;
    if (disp_row < sb_rows) {
        int idx = sb_index_for_display_row(disp_row);
        *cp_out = s_sb_cp[idx];
        *fg_out = s_sb_fg[idx];
        *bg_out = s_sb_bg[idx];
        *live_row_out = -1;
    } else {
        int lr = disp_row - sb_rows;
        *cp_out = s_cp[lr];
        *fg_out = s_fg[lr];
        *bg_out = s_bg[lr];
        *live_row_out = lr;
    }
}

static int row_last_used_col_ptr(const uint32_t *cp_row, int live_row, bool show_cursor)
{
    int last = -1;
    for (int c = VT100_COLS - 1; c >= 0; c--) {
        if (cp_row[c] != ' ' && cp_row[c] != CP_CONT) {
            last = c;
            break;
        }
    }
    if (show_cursor && live_row == s_cur_row && s_cur_col > last) {
        last = (s_cur_col < VT100_COLS) ? s_cur_col : (VT100_COLS - 1);
    }
    return last;
}

size_t vt100_render_recolor(char *out, size_t out_cap, bool show_cursor)
{
    if (out == NULL || out_cap == 0) return 0;

    int total_rows = vt100_get_display_rows();
    size_t pos = 0;
    for (int r = 0; r < total_rows && pos + 20 < out_cap; r++) {
        const uint32_t *cp_row = NULL;
        const uint8_t *fg_row = NULL;
        const uint8_t *bg_row = NULL;
        int live_row = -1;
        get_display_row_ptrs(r, &cp_row, &fg_row, &bg_row, &live_row);

        int last = row_last_used_col_ptr(cp_row, live_row, show_cursor);
        int open_fg = -1;
        for (int c = 0; c <= last && pos + 20 < out_cap; c++) {
            uint32_t cp = cp_row[c];
            if (cp == CP_CONT) {
                continue;
            }
            bool is_cur = (show_cursor && live_row == s_cur_row && c == s_cur_col);
            uint8_t fg = is_cur ? 15 : fg_row[c];
            if (is_cur) cp = '_';

            if ((int)fg != open_fg) {
                if (open_fg >= 0) out[pos++] = '#';
                if (fg != FG_DEFAULT) {
                    int w = snprintf(out + pos, out_cap - pos, "#%s ", s_ansi_hex[fg & 0x0F]);
                    if (w > 0 && pos + (size_t)w < out_cap) {
                        pos += (size_t)w;
                        open_fg = (int)fg;
                    } else {
                        open_fg = -1;
                    }
                } else {
                    open_fg = -1;
                }
            }
            if (cp == '#') {
                cp = ' ';
            }
            char u8[4];
            size_t ul = encode_utf8(cp, u8);
            if (pos + ul + 4 < out_cap) {
                memcpy(out + pos, u8, ul);
                pos += ul;
            }
        }
        if (open_fg >= 0 && pos + 2 < out_cap) out[pos++] = '#';
        if (r + 1 < total_rows && pos + 2 < out_cap) out[pos++] = '\n';
    }
    out[pos] = '\0';
    return pos;
}

bool vt100_get_cell_bg_rgb(int row, int col, uint32_t *rgb_out)
{
    int total_rows = vt100_get_display_rows();
    if (row < 0 || row >= total_rows || col < 0 || col >= VT100_COLS) {
        return false;
    }
    const uint32_t *cp_row = NULL;
    const uint8_t *fg_row = NULL;
    const uint8_t *bg_row = NULL;
    int live_row = -1;
    get_display_row_ptrs(row, &cp_row, &fg_row, &bg_row, &live_row);

    uint8_t bg = bg_row[col];
    if (bg == BG_DEFAULT) {
        return false;
    }
    if (rgb_out != NULL) {
        *rgb_out = s_ansi_rgb[bg & 0x0F];
    }
    return true;
}

bool vt100_get_cell(int row, int col, uint32_t *cp_out, uint32_t *fg_rgb_out,
                    bool *has_bg_out, uint32_t *bg_rgb_out, bool show_cursor)
{
    int total_rows = vt100_get_display_rows();
    if (row < 0 || row >= total_rows || col < 0 || col >= VT100_COLS) {
        return false;
    }
    const uint32_t *cp_row = NULL;
    const uint8_t *fg_row = NULL;
    const uint8_t *bg_row = NULL;
    int live_row = -1;
    get_display_row_ptrs(row, &cp_row, &fg_row, &bg_row, &live_row);

    bool is_cur = (show_cursor && live_row == s_cur_row && col == s_cur_col);
    uint32_t cp = is_cur ? '_' : cp_row[col];
    uint8_t fg = is_cur ? 15 : fg_row[col];
    uint8_t bg = bg_row[col];

    if (cp_out != NULL) *cp_out = cp;
    if (fg_rgb_out != NULL) *fg_rgb_out = s_ansi_rgb[fg & 0x0F];
    if (has_bg_out != NULL) *has_bg_out = (bg != BG_DEFAULT);
    if (bg_rgb_out != NULL && bg != BG_DEFAULT) *bg_rgb_out = s_ansi_rgb[bg & 0x0F];
    return true;
}
