#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define VT100_COLS 120
#define VT100_ROWS 30
#define VT100_SCROLLBACK_ROWS 120
#define VT100_CP_CONT 0xFFFFFFFFU

void vt100_init(void);
void vt100_clear(void);
void vt100_feed(const char *data, size_t len);

int vt100_get_display_rows(void);
size_t vt100_render_recolor(char *out, size_t out_cap, bool show_cursor);
bool vt100_get_cell_bg_rgb(int row, int col, uint32_t *rgb_out);
bool vt100_get_cell(int row, int col, uint32_t *cp_out, uint32_t *fg_rgb_out,
                    bool *has_bg_out, uint32_t *bg_rgb_out, bool show_cursor);

#ifdef __cplusplus
}
#endif
