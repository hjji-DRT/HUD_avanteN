/*
 * Camera overlay band: drawn by the CPU into one of two ARGB8888 buffers when the text
 * changes, blended over each frame by the PPA (see camera.c). The glyphs are copied
 * straight from the LVGL font bitmaps, because LVGL does not draw while the camera
 * owns the panel.
 */
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_heap_caps.h"
#include "esp_cache.h"
#include "lvgl.h"
#include "cam_overlay.h"

LV_FONT_DECLARE(hud_font_ovl);      /* digits, '-', 'N' */
LV_FONT_DECLARE(hud_font_small);    /* units */

#define ALIGN      128              /* P4 L2 cache line, needed by PPA DMA */
#define BUF_SIZE   (OVL_W * OVL_H * 4)
#define BAND_ALPHA 0x90             /* translucent black under the text */
#define BASE       46               /* text baseline in the band */
#define WHITE      0xFFFFFFu

static uint32_t *s_buf[2];
static volatile int s_front = -1;   /* buffer the camera blends, -1 = none yet */
static SemaphoreHandle_t s_lock;
static char s_last[32];

/* Lays one 4 bpp glyph over the band ("over" blend of white onto the ARGB pixel).
 * Returns the advance in pixels. */
static int put_glyph(uint32_t *buf, const lv_font_t *f, uint32_t ch, int x, uint32_t rgb)
{
    lv_font_glyph_dsc_t g;
    if (!lv_font_get_glyph_dsc(f, &g, ch, 0)) {
        return 0;
    }
    if (!g.gid.index || g.resolved_font != f || !buf) {
        return g.adv_w;
    }
    const lv_font_fmt_txt_dsc_t *fd = f->dsc;
    const uint8_t *bm = fd->glyph_bitmap + fd->glyph_dsc[g.gid.index].bitmap_index;
    const int x0 = x + g.ofs_x, y0 = BASE - g.box_h - g.ofs_y;
    for (int yy = 0; yy < g.box_h; yy++) {
        const int py = y0 + yy;
        for (int xx = 0; xx < g.box_w; xx++) {
            const int p = yy * g.box_w + xx;          /* rows are packed without padding */
            const int a = ((bm[p >> 1] >> ((p & 1) ? 0 : 4)) & 0xF) * 17;
            const int px = x0 + xx;
            if (!a || px < 0 || px >= OVL_W || py < 0 || py >= OVL_H) {
                continue;
            }
            uint32_t *d = &buf[py * OVL_W + px];
            const uint32_t old = *d;
            const int ob = old >> 24;
            uint32_t out = 0;
            for (int sh = 0; sh < 24; sh += 8) {
                const int c = (((rgb >> sh) & 0xFF) * a + ((old >> sh) & 0xFF) * (255 - a)) / 255;
                out |= (uint32_t)c << sh;
            }
            out |= (uint32_t)(a + ob * (255 - a) / 255) << 24;
            *d = out;
        }
    }
    return g.adv_w;
}

/* Draws text with its left edge at x, or measures it when buf is NULL. Returns the width. */
static int put_text(uint32_t *buf, const lv_font_t *f, const char *s, int x, uint32_t rgb)
{
    int w = 0;
    for (; *s; s++) {
        w += put_glyph(buf, f, (uint8_t)*s, x + w, rgb);
    }
    return w;
}

static void put_right(uint32_t *buf, const lv_font_t *f, const char *s, int right)
{
    put_text(buf, f, s, right - put_text(NULL, f, s, 0, 0), WHITE);
}

void cam_overlay_set(int speed_kmh, const char *gear, int rpm)
{
    char sp[8], rp[8], key[32];
    if (speed_kmh >= 0) {
        snprintf(sp, sizeof(sp), "%d", speed_kmh > 999 ? 999 : speed_kmh);
    } else {
        strcpy(sp, "-");
    }
    if (rpm >= 0) {
        snprintf(rp, sizeof(rp), "%d", rpm > 9999 ? 9999 : rpm / 10 * 10);   /* steadier digits */
    } else {
        strcpy(rp, "-");
    }
    snprintf(key, sizeof(key), "%s|%s|%s", sp, gear, rp);
    if (s_front >= 0 && strcmp(key, s_last) == 0) {
        return;                         /* nothing changed: keep the band */
    }
    if (!s_lock) {
        s_lock = xSemaphoreCreateMutex();
        for (int i = 0; i < 2; i++) {
            s_buf[i] = heap_caps_aligned_calloc(ALIGN, 1, BUF_SIZE, MALLOC_CAP_SPIRAM | MALLOC_CAP_DMA);
        }
    }
    if (!s_lock || !s_buf[0] || !s_buf[1]) {
        return;
    }
    strcpy(s_last, key);

    /* The camera only reads the front buffer, and only while it holds the lock. */
    const int back = s_front == 0 ? 1 : 0;
    uint32_t *b = s_buf[back];
    for (int i = 0; i < OVL_W * OVL_H; i++) {
        b[i] = (uint32_t)BAND_ALPHA << 24;
    }
    put_right(b, &hud_font_ovl, sp, 118);
    put_text(b, &hud_font_small, "km/h", 124, WHITE);
    const int gw = put_text(NULL, &hud_font_ovl, gear, 0, 0);
    put_text(b, &hud_font_ovl, gear, OVL_W / 2 - gw / 2, WHITE);
    put_right(b, &hud_font_ovl, rp, 404);
    put_text(b, &hud_font_small, "rpm", 410, WHITE);
    esp_cache_msync(b, BUF_SIZE, ESP_CACHE_MSYNC_FLAG_DIR_C2M);

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_front = back;
    xSemaphoreGive(s_lock);
}

const uint32_t *cam_overlay_lock(void)
{
    if (!s_lock || s_front < 0) {
        return NULL;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    return s_buf[s_front];
}

void cam_overlay_unlock(void)
{
    xSemaphoreGive(s_lock);
}
