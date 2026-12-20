#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "sdkconfig.h"
#include "lvgl.h"
#include "hud_ui.h"
#include "hud_layout.h"
#include "rpm_sweep.h"
#include "vehicle_state.h"
#include "obd.h"
#include "raw_items.h"
#include "config.h"
#include "wifi_web.h"
#include "camera.h"
#include "cam_overlay.h"
#include "sdlog.h"
#include "misc/cache/instance/lv_image_cache.h"

/* Settings as this task sees them: a copy refreshed when they change, so a save from
 * the web page never shows up half written. Only call from this file's task(s). */
static const hud_config_t *cfg(void)
{
    static hud_config_t cache;
    static uint32_t gen = UINT32_MAX;
    return config_cached(&cache, &gen);
}

LV_FONT_DECLARE(hud_font_speed);
LV_FONT_DECLARE(hud_font_gear);
LV_FONT_DECLARE(hud_font_value);
LV_FONT_DECLARE(hud_font_small);
LV_FONT_DECLARE(hud_font_value_s);   /* page 2: 70 % sizes */
LV_FONT_DECLARE(hud_font_small_s);

#define COL_WHITE   0xFFFFFF
#define COL_DIM     0x9FB4C8
#define COL_GREEN   0x2FE36A
#define COL_BLUE    0x3FB0FF
#define COL_TRACK   0x1D3550
#define COL_RED     0xFF2E2E
#define COL_YELLOW  0xFFD23F

#define BLINK_MS    350     /* turn arrow half period */
#define FLASH_MS    80      /* shift light half period */
#define MAX_GEARS   8

static lv_obj_t *s_lamps;
static int       s_light_sw = -2;   /* last drawn switch byte */
static lv_obj_t *s_sweep, *s_arrow_l, *s_arrow_r, *s_boost_arc, *s_boost_val, *s_boost_unit;
static lv_obj_t *s_gear, *s_unit, *s_status;

/* Speed: one label per digit in equal-width slots, so the number does not shift sideways
 * as digits of different widths come and go. s_speed_dig[0] is the ones digit. */
#define SPEED_DIGITS 3
static lv_obj_t *s_speed_dig[SPEED_DIGITS];

/* Page 2: list of engine values. Long press or a left/right swipe switches pages. */
static lv_obj_t *s_page2;
static bool      s_on_page2;
/* Page 3: rear camera. */
#define PAGE_COUNT (PAGE_CAMERA + 1)
static int       s_page;          /* 0 gauges, 1 values, PAGE_LAB, PAGE_CAMERA */
#define PAGE_LAB    2
#define PAGE_BROWSE 3               /* one block, all bytes; tap left/right half: previous/next */
#define PAGE_RAW0   4               /* every changing byte, RAW_PER_PAGE per page */
#define RAW_PER_PAGE 56
#define RAW_PAGES   ((int)((RAW_NITEMS + RAW_PER_PAGE - 1) / RAW_PER_PAGE))
#define PAGE_CAMERA (PAGE_RAW0 + RAW_PAGES)
static lv_obj_t *s_page3;
/* Page 4 (lab): extra and not yet understood values, small, three columns. */
static lv_obj_t *s_page4;
#define P4_MAX   48
#define P4_ROWS  13
#define P4_TOP   4
#define P4_ROW_H 24
#define P4_COL_W 160
static lv_obj_t *s_p4val[P4_MAX];
static int       s_p4n;
static lv_obj_t *s_cam_img;
static lv_obj_t *s_cam_msg;
static lv_image_dsc_t s_cam_dsc[2];
static const uint8_t *s_cam_shown;
static uint32_t  s_mark_until;    /* show "MARK n" until this tick */
static int       s_mark_shown;
static bool      s_gestured;
static lv_point_t s_press_pt;     /* where this touch started */
#define SWIPE_MIN_PX 50      /* this touch was a swipe: do not also count it as a tap */

typedef struct {
    const char *name;
    const char *unit;
    int         idx;              /* VS_X_*, or -1 for boost */
    const char *fmt;
} xitem_t;


static const xitem_t XITEMS[] = {
    /* left column */
    {"COOLANT",  "C",   VS_X_COOLANT,  "%.0f"},
    {"OIL",      "C",   VS_X_OIL,      "%.0f"},
    {"INTAKE",   "C",   VS_X_INTAKE,   "%.0f"},
    {"AMBIENT",  "C",   VS_X_AMBIENT,  "%.0f"},
    {"CATALYST", "C",   VS_X_CATALYST, "%.0f"},
    {"TURBO T",  "C",   VS_X_EGT,      "%.0f"},
    {"BATTERY",  "V",   VS_X_BATTERY,  "%.1f"},
    {"FUEL",     "%",   VS_X_FUEL,     "%.0f"},
    {"BOOST",    "",    -1,            ""},
    /* right column */
    {"RAIL",     "MPa", VS_X_RAIL,     "%.1f"},
    {"LOAD",     "%",   VS_X_LOAD,     "%.0f"},
    {"THROTTLE", "%",   VS_X_THROTTLE, "%.0f"},
    {"PEDAL",    "%",   VS_X_PEDAL,    "%.0f"},
    {"IGN ADV",  "",    VS_X_TIMING,   "%.1f"},
    {"AFR",      "",    VS_X_AFR,      "%.1f"},
    {"AFR TGT",  "",    VS_X_AFR_TGT,  "%.1f"},
    {"STFT",     "%",   VS_X_STFT,     "%+.1f"},
    {"LTFT",     "%",   VS_X_LTFT,     "%+.1f"},
};
#define XITEM_COUNT (sizeof(XITEMS) / sizeof(XITEMS[0]))
static lv_obj_t *s_xval[XITEM_COUNT], *s_xunit_boost;

static float s_gear_ratio[MAX_GEARS];
static int   s_gear_count;

/* ---------------------------------------------------------- turn arrows */

static void arrow_draw_cb(lv_event_t *e)
{
    lv_obj_t *obj = lv_event_get_target(e);
    const bool left = (bool)(uintptr_t)lv_event_get_user_data(e);
    const bool on = lv_obj_has_state(obj, LV_STATE_CHECKED);
    lv_area_t a;
    lv_obj_get_coords(obj, &a);

    lv_draw_triangle_dsc_t d;
    lv_draw_triangle_dsc_init(&d);
    d.color = lv_color_hex(on ? COL_GREEN : 0x7A7A7A);
    d.opa = on ? LV_OPA_COVER : LV_OPA_20;
    const int32_t midy = (a.y1 + a.y2) / 2;
    if (left) {
        d.p[0] = (lv_point_precise_t){a.x2, a.y1};
        d.p[1] = (lv_point_precise_t){a.x1, midy};
        d.p[2] = (lv_point_precise_t){a.x2, a.y2};
    } else {
        d.p[0] = (lv_point_precise_t){a.x1, a.y1};
        d.p[1] = (lv_point_precise_t){a.x2, midy};
        d.p[2] = (lv_point_precise_t){a.x1, a.y2};
    }
    lv_draw_triangle(lv_event_get_layer(e), &d);
}

static lv_obj_t *arrow_create(lv_obj_t *parent, int x, int y, bool left)
{
    lv_obj_t *o = lv_obj_create(parent);
    lv_obj_remove_style_all(o);
    lv_obj_set_pos(o, x, y);
    lv_obj_set_size(o, ARROW_W, ARROW_H);
    lv_obj_set_clickable(o, false);
    lv_obj_set_scrollable(o, false);
    lv_obj_add_event_cb(o, arrow_draw_cb, LV_EVENT_DRAW_MAIN, (void *)(uintptr_t)left);
    return o;
}

/* ---------------------------------------------------------- boost gauge */

#define BOOST_MIN   (-100)          /* kPa, full vacuum */
#define BOOST_MAX   200
#define BOOST_NONE  (-1000)
#define BOOST_A0    135.0f          /* start angle (LVGL: 0 = right, clockwise) */
#define BOOST_SPAN  270.0f
#define BOOST_GAP   4.0f            /* degrees each side of 0 kPa */
#define COL_VAC       0x3FB0FF      /* vacuum: blue */
#define COL_VAC_TRACK 0x14304A
#define COL_BST       0xFF8A1E      /* boost: orange */
#define COL_BST_TRACK 0x3D2610

static int  s_boost_v = BOOST_NONE - 1;
static bool s_boost_warn;

static float boost_angle(int kpa)
{
    return BOOST_A0 + (float)(kpa - BOOST_MIN) / (BOOST_MAX - BOOST_MIN) * BOOST_SPAN;
}

static void boost_arc(lv_layer_t *l, const lv_area_t *a, float from, float to, uint32_t color)
{
    if (to - from < 0.5f) {
        return;
    }
    lv_draw_arc_dsc_t d;
    lv_draw_arc_dsc_init(&d);
    d.color = lv_color_hex(color);
    d.width = BOOST_ARC_W;
    d.center = (lv_point_t){(a->x1 + a->x2) / 2, (a->y1 + a->y2) / 2};
    d.radius = (a->x2 - a->x1 + 1) / 2;
    d.start_angle = from >= 360 ? from - 360 : from;
    d.end_angle = to >= 360 ? to - 360 : to;
    lv_draw_arc(l, &d);
}

static void boost_draw_cb(lv_event_t *e)
{
    lv_obj_t *obj = lv_event_get_target(e);
    lv_layer_t *l = lv_event_get_layer(e);
    lv_area_t a;
    lv_obj_get_coords(obj, &a);
    const float a_min = boost_angle(BOOST_MIN), a_max = boost_angle(BOOST_MAX);
    const float a_zero = boost_angle(0);
    const float vac_end = a_zero - BOOST_GAP, bst_start = a_zero + BOOST_GAP;

    boost_arc(l, &a, a_min, vac_end, COL_VAC_TRACK);
    boost_arc(l, &a, bst_start, a_max, COL_BST_TRACK);
    if (s_boost_v == BOOST_NONE) {
        return;
    }
    const float av = boost_angle(s_boost_v);
    if (s_boost_v < 0 && av < vac_end) {
        boost_arc(l, &a, av, vac_end, COL_VAC);            /* grows down from 0 */
    } else if (s_boost_v > 0 && av > bst_start) {
        boost_arc(l, &a, bst_start, av, s_boost_warn ? COL_RED : COL_BST);
    }
}

static void boost_set(int kpa, bool warn)
{
    if (kpa != s_boost_v || warn != s_boost_warn) {
        s_boost_v = kpa;
        s_boost_warn = warn;
        lv_obj_invalidate(s_boost_arc);
    }
}

/* ------------------------------------------------- light switch icons */

/* CN7 N light switch byte (0x7A6 B303 byte 4). */
#define LSW_HEAD  0x01
#define LSW_TAIL  0x02
#define LSW_AUTO  0x04
#define LSW_OFF   0x08
#define LSW_HIGH  0x10

typedef enum { ICON_TEXT, ICON_TAIL, ICON_HEAD, ICON_HIGH } icon_kind_t;
static const struct {
    icon_kind_t kind;
    const char *text;
    uint8_t     bit;
    uint32_t    color;
} LAMP_ICONS[] = {
    { ICON_TEXT, "OFF",  LSW_OFF,  COL_WHITE },
    { ICON_TEXT, "AUTO", LSW_AUTO, COL_WHITE },
    { ICON_TAIL, NULL,   LSW_TAIL, COL_GREEN },
    { ICON_HEAD, NULL,   LSW_HEAD, COL_GREEN },
    { ICON_HIGH, NULL,   LSW_HIGH, COL_BLUE },
};

static void icon_line(lv_layer_t *l, lv_color_t c, lv_opa_t o, float x1, float y1, float x2, float y2)
{
    lv_draw_line_dsc_t d;
    lv_draw_line_dsc_init(&d);
    d.color = c;
    d.opa = o;
    d.width = 3;
    d.round_start = d.round_end = 1;
    d.p1 = (lv_point_precise_t){x1, y1};
    d.p2 = (lv_point_precise_t){x2, y2};
    lv_draw_line(l, &d);
}

/* Lamp body: a "D" with the flat side at fx, rounded side facing dir (+1 right, -1 left). */
static void icon_lamp(lv_layer_t *l, lv_color_t c, lv_opa_t o, int fx, int cy, int r, int dir)
{
    lv_draw_arc_dsc_t a;
    lv_draw_arc_dsc_init(&a);
    a.color = c;
    a.opa = o;
    a.width = 3;
    a.center = (lv_point_t){fx, cy};
    a.radius = r;
    a.start_angle = dir > 0 ? 270 : 90;
    a.end_angle = dir > 0 ? 90 : 270;
    lv_draw_arc(l, &a);
    icon_line(l, c, o, fx, cy - r + 1, fx, cy + r - 1);
}

/* One slot: show the switch position that matters most. */
static int lamp_icon_index(int sw)
{
    static const uint8_t ORDER[] = { LSW_HIGH, LSW_HEAD, LSW_TAIL, LSW_AUTO, LSW_OFF };
    if (sw < 0) {
        return -1;
    }
    for (size_t k = 0; k < sizeof(ORDER); k++) {
        if (sw & ORDER[k]) {
            for (size_t i = 0; i < sizeof(LAMP_ICONS) / sizeof(LAMP_ICONS[0]); i++) {
                if (LAMP_ICONS[i].bit == ORDER[k]) {
                    return (int)i;
                }
            }
        }
    }
    return -1;
}

static void lamps_draw_cb(lv_event_t *e)
{
    lv_obj_t *obj = lv_event_get_target(e);
    lv_layer_t *l = lv_event_get_layer(e);
    const int i = lamp_icon_index(s_light_sw);
    if (i < 0) {
        return;             /* unknown: show nothing */
    }
    lv_area_t a;
    lv_obj_get_coords(obj, &a);
    const int cy = (a.y1 + a.y2) / 2, cx = (a.x1 + a.x2) / 2;
    const lv_color_t c = lv_color_hex(LAMP_ICONS[i].color);
    const lv_opa_t o = LV_OPA_COVER;

    switch (LAMP_ICONS[i].kind) {
    case ICON_TEXT: {
        lv_draw_label_dsc_t d;
        lv_draw_label_dsc_init(&d);
        d.font = &hud_font_small;
        d.color = c;
        d.opa = o;
        d.align = LV_TEXT_ALIGN_CENTER;
        d.text = LAMP_ICONS[i].text;
        lv_area_t ta = { a.x1, cy - 13, a.x2, cy + 13 };
        lv_draw_label(l, &d, &ta);
        break;
    }
    case ICON_TAIL:     /* two lamps back to back, short rays outward */
        icon_lamp(l, c, o, cx - 3, cy, 7, -1);
        icon_lamp(l, c, o, cx + 3, cy, 7, +1);
        for (int k = -1; k <= 1; k++) {
            icon_line(l, c, o, cx - 13, cy + k * 5, cx - 17, cy + k * 7);
            icon_line(l, c, o, cx + 13, cy + k * 5, cx + 17, cy + k * 7);
        }
        break;
    case ICON_HEAD:     /* lamp on the right, rays slanting down to the left */
    case ICON_HIGH: {   /* same lamp, level rays */
        const int fx = cx + 6;
        icon_lamp(l, c, o, fx, cy, 10, +1);
        const int drop = LAMP_ICONS[i].kind == ICON_HEAD ? 4 : 0;
        for (int k = -1; k <= 1; k++) {
            icon_line(l, c, o, fx - 5, cy + k * 6, fx - 16, cy + k * 6 + drop);
        }
        break;
    }
    }
}

static void arrow_set(lv_obj_t *o, bool on)
{
    if (on != lv_obj_has_state(o, LV_STATE_CHECKED)) {
        lv_obj_set_state(o, LV_STATE_CHECKED, on);
        lv_obj_invalidate(o);
    }
}

/* ------------------------------------------------------------- helpers */

static lv_obj_t *label_create(lv_obj_t *parent, const lv_font_t *font, uint32_t color, int x, int y)
{
    lv_obj_t *l = lv_label_create(parent);
    lv_obj_set_style_text_font(l, font, 0);
    lv_obj_set_style_text_color(l, lv_color_hex(color), 0);
    lv_obj_set_pos(l, x, y);
    return l;
}

/* Label with a dim copy behind it at (SHADOW_DX, SHADOW_DY). The copy is created first so
 * it is drawn underneath; label_set() keeps its text in step. Width and alignment set on the
 * label afterwards must also go to the copy: use label_width(). */
static lv_obj_t *shadow_label_create(lv_obj_t *parent, const lv_font_t *font, uint32_t color,
                                     int x, int y)
{
    lv_obj_t *sh = NULL;
    if (SHADOW_DX || SHADOW_DY) {
        sh = label_create(parent, font, SHADOW_COLOR, x + SHADOW_DX, y + SHADOW_DY);
    }
    lv_obj_t *l = label_create(parent, font, color, x, y);
    lv_obj_set_user_data(l, sh);
    return l;
}

static void label_width(lv_obj_t *l, int w, lv_text_align_t align)
{
    for (lv_obj_t *o = l; o; o = (o == l) ? lv_obj_get_user_data(l) : NULL) {
        lv_obj_set_width(o, w);
        lv_obj_set_style_text_align(o, align, 0);
    }
}

/* Set label text only when it changed, so LVGL does not redraw it. */
static void label_set(lv_obj_t *l, const char *txt)
{
    if (strcmp(lv_label_get_text(l), txt) != 0) {
        lv_label_set_text(l, txt);
        lv_obj_t *sh = lv_obj_get_user_data(l);
        if (sh) {
            lv_label_set_text(sh, txt);
        }
    }
}

static void parse_gear_ratios(void)
{
    const char *p = cfg()->gear_ratios;
    s_gear_count = 0;
    while (*p && s_gear_count < MAX_GEARS) {
        char *end;
        float v = strtof(p, &end);
        if (end == p) {
            break;
        }
        s_gear_ratio[s_gear_count++] = v;
        p = (*end == ',') ? end + 1 : end;
    }
}

/* Nearest gear by km/h per 1000 rpm. 0 = unknown. */
static __attribute__((unused)) int estimate_gear(int rpm, int speed)
{
    if (s_gear_count == 0 || rpm < 900 || speed < 5) {
        return 0;
    }
    const float r = speed * 1000.0f / rpm;
    int best = 0;
    float best_err = 1e9f;
    for (int i = 0; i < s_gear_count; i++) {
        float err = fabsf(r - s_gear_ratio[i]) / s_gear_ratio[i];
        if (err < best_err) {
            best_err = err;
            best = i + 1;
        }
    }
    return best_err < 0.12f ? best : 0;   /* clutch in / slipping: unknown */
}

/* -------------------------------------------------------------- update */

/* Settings changed (web page or touch): re-apply everything that depends on them. */
static void apply_settings(void)
{
    parse_gear_ratios();
    label_set(s_boost_unit, cfg()->boost_psi ? "psi" : "bar");
    label_set(s_xunit_boost, cfg()->boost_psi ? "psi" : "bar");
    rpm_sweep_reconfigure(s_sweep);
}

static void page2_update(const vehicle_state_t *s)
{
    static uint32_t last;
    if (lv_tick_get() - last < 250) {
        return;             /* these values change slowly */
    }
    last = lv_tick_get();
    char buf[16];
    for (size_t i = 0; i < XITEM_COUNT; i++) {
        const xitem_t *it = &XITEMS[i];
        float boost;
        if (it->idx < 0) {
            if (s->link_ok && vs_boost_kpa(s, &boost)) {
                if (cfg()->boost_psi) {
                    snprintf(buf, sizeof(buf), "%.1f", boost * 0.145038f);
                } else {
                    snprintf(buf, sizeof(buf), "%.2f", boost / 100.0f);
                }
            } else {
                strcpy(buf, "-");
            }
        } else if (s->link_ok && (s->ext_ok & (1u << it->idx))) {
            snprintf(buf, sizeof(buf), it->fmt, s->ext[it->idx]);
        } else {
            strcpy(buf, "-");
        }
        label_set(s_xval[i], buf);
    }
}

/* Raw pages. Cell colours: dim = has not changed since the page was opened, white = has
 * changed, yellow = changed in the last RAW_HOT_MS. */
#define RAW_HOT_MS   1500
#define RAW_COLS     4
#define RAW_ROWS     14
#define RAW_COL_W    120
#define RAW_ROW_H    22
#define BR_COLS      12
#define BR_ROWS      14
#define BR_CELLS     (BR_COLS * BR_ROWS)
#define BR_CELL_W    36
#define BR_X0        40
#define BR_Y0        24
#define BR_ROW_H     21
typedef struct { int16_t prev; uint8_t col; bool changed; uint32_t t; } raw_cell_t;

static lv_obj_t *s_raw_page, *s_raw_name[RAW_PER_PAGE], *s_raw_val[RAW_PER_PAGE];
static raw_cell_t s_raw_cell[RAW_PER_PAGE];
static lv_obj_t *s_br_page, *s_br_head, *s_br_off[BR_ROWS], *s_br_val[BR_CELLS];
static raw_cell_t s_br_cell[BR_CELLS];
static int s_br_blk, s_br_off0;
static uint32_t s_br_t0, s_br_n0;
static char s_br_rate[8] = "-";

static lv_obj_t *page_create(lv_obj_t *scr)
{
    lv_obj_t *p = lv_obj_create(scr);
    lv_obj_remove_style_all(p);
    lv_obj_set_size(p, HUD_W, HUD_H);
    lv_obj_set_style_bg_color(p, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(p, LV_OPA_COVER, 0);
    lv_obj_set_clickable(p, false);
    lv_obj_set_scrollable(p, false);
    lv_obj_set_hidden(p, true);
    return p;
}

static void cells_reset(raw_cell_t *c, int n)
{
    for (int i = 0; i < n; i++) {
        c[i] = (raw_cell_t) { .prev = -2, .col = 0xFF };
    }
}

/* Show one byte value in a cell, with the colour for how recently it changed. */
static void cell_show(lv_obj_t *l, raw_cell_t *c, int v, uint32_t now)
{
    char buf[12];
    if (v < 0) {
        strcpy(buf, "-");
    } else {
        snprintf(buf, sizeof(buf), "%d", v);
        if (c->prev >= 0 && v != c->prev) {
            c->changed = true;
            c->t = now;
        }
    }
    if (v >= 0 || c->prev < 0) {
        c->prev = v;
    }
    label_set(l, buf);
    const uint8_t col = !c->changed ? 0 : (now - c->t < RAW_HOT_MS ? 2 : 1);
    if (col != c->col) {
        c->col = col;
        static const uint32_t COLS[] = { COL_DIM, COL_WHITE, COL_YELLOW };
        lv_obj_set_style_text_color(l, lv_color_hex(COLS[col]), 0);
    }
}

static void raw_page_create(lv_obj_t *scr)
{
    s_raw_page = page_create(scr);
    for (int i = 0; i < RAW_PER_PAGE; i++) {
        const int x = (i / RAW_ROWS) * RAW_COL_W, y = 4 + (i % RAW_ROWS) * RAW_ROW_H;
        s_raw_name[i] = label_create(s_raw_page, &hud_font_small_s, COL_DIM, x + 4, y);
        s_raw_val[i] = label_create(s_raw_page, &hud_font_small_s, COL_DIM, x + 80, y);
        label_width(s_raw_val[i], 36, LV_TEXT_ALIGN_RIGHT);
    }
}

/* Raw page k: names, and the blocks to read. */
static void raw_page_enter(int k)
{
    uint64_t mask = 0;
    for (int i = 0; i < RAW_PER_PAGE; i++) {
        const int it = k * RAW_PER_PAGE + i;
        const bool on = it < (int)RAW_NITEMS;
        lv_label_set_text(s_raw_name[i], on ? RAW_ITEMS[it].name : "");
        lv_label_set_text(s_raw_val[i], "");
        if (on) {
            mask |= 1ULL << RAW_ITEMS[it].blk;
        }
    }
    cells_reset(s_raw_cell, RAW_PER_PAGE);
    obd_raw_want(mask);
}

static void raw_page_update(int k, bool link)
{
    const uint32_t now = lv_tick_get();
    for (int i = 0; i < RAW_PER_PAGE; i++) {
        const int it = k * RAW_PER_PAGE + i;
        if (it >= (int)RAW_NITEMS) {
            break;
        }
        const int v = link ? obd_raw_byte(RAW_ITEMS[it].blk, RAW_ITEMS[it].byte) : -1;
        cell_show(s_raw_val[i], &s_raw_cell[i], v, now);
    }
}

static void browse_create(lv_obj_t *scr)
{
    s_br_page = page_create(scr);
    s_br_head = label_create(s_br_page, &hud_font_small_s, COL_WHITE, 4, 2);
    for (int r = 0; r < BR_ROWS; r++) {
        s_br_off[r] = label_create(s_br_page, &hud_font_small_s, COL_GREEN, 0, BR_Y0 + r * BR_ROW_H);
        label_width(s_br_off[r], BR_X0 - 6, LV_TEXT_ALIGN_RIGHT);
        for (int c = 0; c < BR_COLS; c++) {
            lv_obj_t *l = label_create(s_br_page, &hud_font_small_s, COL_DIM,
                                       BR_X0 + c * BR_CELL_W, BR_Y0 + r * BR_ROW_H);
            label_width(l, BR_CELL_W - 4, LV_TEXT_ALIGN_RIGHT);
            s_br_val[r * BR_COLS + c] = l;
        }
    }
}

static void browse_enter(void)
{
    for (int r = 0; r < BR_ROWS; r++) {
        char buf[12];
        snprintf(buf, sizeof(buf), "%d", s_br_off0 + r * BR_COLS);
        lv_label_set_text(s_br_off[r], buf);
    }
    for (int i = 0; i < BR_CELLS; i++) {
        lv_label_set_text(s_br_val[i], "");
    }
    cells_reset(s_br_cell, BR_CELLS);
    s_br_t0 = lv_tick_get();
    s_br_n0 = obd_raw_reads(s_br_blk);
    strcpy(s_br_rate, "-");
    obd_raw_want(1ULL << s_br_blk);
}

/* Tap on the browser: dir +1 next part or block, -1 previous. */
static void browse_step(int dir)
{
    const int len = obd_raw_len(s_br_blk);
    if (dir > 0) {
        if (len > 0 && s_br_off0 + BR_CELLS < len) {
            s_br_off0 += BR_CELLS;
        } else {
            s_br_blk = (s_br_blk + 1) % (int)RAW_NBLOCKS;
            s_br_off0 = 0;
        }
    } else if (s_br_off0 > 0) {
        s_br_off0 -= BR_CELLS;
    } else {
        s_br_blk = (s_br_blk + (int)RAW_NBLOCKS - 1) % (int)RAW_NBLOCKS;
        const int l = obd_raw_len(s_br_blk);
        s_br_off0 = l > 0 ? ((l - 1) / BR_CELLS) * BR_CELLS : 0;
    }
    browse_enter();
}

static void browse_update(bool link)
{
    const uint32_t now = lv_tick_get();
    if (now - s_br_t0 >= 2000) {        /* answers per second over the last 2 s */
        const uint32_t n = obd_raw_reads(s_br_blk);
        snprintf(s_br_rate, sizeof(s_br_rate), "%.1f", (n - s_br_n0) * 1000.0f / (now - s_br_t0));
        s_br_t0 = now;
        s_br_n0 = n;
    }
    const raw_block_t *b = &RAW_BLOCKS[s_br_blk];
    const int len = obd_raw_len(s_br_blk);
    char head[96];
    if (len < 0) {
        snprintf(head, sizeof(head), "%03X  %04X   no answer", b->req, b->did);
    } else {
        snprintf(head, sizeof(head), "%03X  %04X   %d-%d / %d   %s Hz   %d/%d", b->req, b->did,
                 s_br_off0, s_br_off0 + BR_CELLS - 1, len, s_br_rate, s_br_blk + 1, (int)RAW_NBLOCKS);
    }
    label_set(s_br_head, head);
    for (int i = 0; i < BR_CELLS; i++) {
        const int byte = s_br_off0 + i;
        if (len > 0 && byte >= len) {
            label_set(s_br_val[i], "");
            continue;
        }
        cell_show(s_br_val[i], &s_br_cell[i], link ? obd_raw_byte(s_br_blk, byte) : -1, now);
    }
}


static void page_show(int page)
{
    s_page = (page + PAGE_COUNT) % PAGE_COUNT;
    s_on_page2 = s_page == 1;
    lv_obj_set_hidden(s_page2, s_page != 1);
    lv_obj_set_hidden(s_page3, s_page != PAGE_CAMERA);
    lv_obj_set_hidden(s_page4, s_page != PAGE_LAB);
    lv_obj_set_hidden(s_br_page, s_page != PAGE_BROWSE);
    const bool raw = s_page >= PAGE_RAW0 && s_page < PAGE_CAMERA;
    lv_obj_set_hidden(s_raw_page, !raw);
    camera_set_active(s_page == PAGE_CAMERA);
    obd_set_list_mode(s_page == 1);
    obd_set_lab_mode(s_page == PAGE_LAB);
    if (s_page == PAGE_BROWSE) {
        browse_enter();
    } else if (raw) {
        raw_page_enter(s_page - PAGE_RAW0);
    } else {
        obd_raw_want(0);
    }
}

/* Gear: the ECU value (ECM E011 byte 13, gearbox input shaft against the wheels).
 * 1..6 = gear, 0 = N. A new value is shown only once it has held for GEAR_HOLD_MS, so
 * the sweep while the lever is out of gear shows nothing instead of passing digits.
 * No ECU value: nothing (no rpm/speed guess). */
#define GEAR_HOLD_MS 300
static void gear_text(const vehicle_state_t *s, char *buf, size_t n)
{
    static int raw = -2, shown = -1;
    static uint32_t since;
    const int g = (s->link_ok && s->gear_pos >= 0 && s->gear_pos <= 6) ? s->gear_pos : -1;
    const uint32_t now = lv_tick_get();
    if (g != raw) {
        raw = g;
        since = now;
    }
    if (g < 0) {
        shown = -1;
    } else if (g != shown && now - since >= GEAR_HOLD_MS) {
        shown = g;
    } else if (g != shown) {
        shown = -1;     /* changing: blank until it settles */
    }
    if (shown < 0) {
        snprintf(buf, n, " ");
    } else if (shown == 0) {
        snprintf(buf, n, "N");
    } else {
        snprintf(buf, n, "%d", shown);
    }
}

static void page3_update(const vehicle_state_t *vs)
{
    static const char *const ORIENT[] = { "", "ROT 180", "MIRROR", "FLIP" };
    switch (camera_state()) {
    case CAM_FAILED:
        lv_label_set_text(s_cam_msg, "NO CAMERA");
        return;
    case CAM_RUNNING:
        break;
    default:
        lv_label_set_text(s_cam_msg, "CAMERA ...");
        return;
    }
    lv_label_set_text(s_cam_msg, ORIENT[camera_orient() & 3]);
    char g[4];
    gear_text(vs, g, sizeof(g));
    cam_overlay_set(vs->link_ok ? vs->speed_kmh : -1, vs->link_ok ? g : "-",
                    vs->link_ok ? vs->rpm : -1);
    if (camera_direct()) {
        return;     /* camera.c blits to the panel itself; the image widget would only cost CPU */
    }
    const uint8_t *f = camera_frame();
    if (f && f != s_cam_shown) {
        const int i = (f == s_cam_dsc[0].data) ? 0 : 1;
        s_cam_dsc[i].data = f;
        lv_image_cache_drop(&s_cam_dsc[i]);
        lv_image_set_src(s_cam_img, &s_cam_dsc[i]);
        lv_obj_invalidate(s_cam_img);
        s_cam_shown = f;
    }
}

static void page4_update(bool link)
{
    char buf[16];
    for (int i = 0; i < s_p4n; i++) {
        if (!link || !obd_lab_text(i, buf, sizeof(buf))) {
            strcpy(buf, "-");
        }
        label_set(s_p4val[i], buf);
    }
}

static void update_cb(lv_timer_t *t)
{
    static uint32_t gen = UINT32_MAX;
    if (gen != config_generation()) {
        gen = config_generation();
        apply_settings();
    }
    const bool screen_on = app_apply_display();
    camera_set_active(s_page == PAGE_CAMERA && screen_on);   /* camera runs only while seen */
    if (!screen_on) {
        return;             /* screen off: skip drawing */
    }

    vehicle_state_t s;
    vs_get(&s);
    const uint32_t now = lv_tick_get();
    char buf[16];

    if (s_page == 1) {
        page2_update(&s);
        return;
    }
    if (s_page == PAGE_CAMERA) {
        page3_update(&s);
        return;
    }
    if (s_page == PAGE_LAB) {
        page4_update(s.link_ok);
        return;
    }
    if (s_page == PAGE_BROWSE) {
        browse_update(s.link_ok);
        return;
    }
    if (s_page >= PAGE_RAW0 && s_page < PAGE_CAMERA) {
        raw_page_update(s_page - PAGE_RAW0, s.link_ok);
        return;
    }

    rpm_sweep_set(s_sweep, s.link_ok ? s.rpm : -1, (now / FLASH_MS) % 2 == 0);

    const bool blink = (now / BLINK_MS) % 2 == 0;
    arrow_set(s_arrow_l, s.turn_left && blink);
    arrow_set(s_arrow_r, s.turn_right && blink);
    if (lamp_icon_index(s.light_sw) != lamp_icon_index(s_light_sw)) {
        lv_obj_invalidate(s_lamps);
    }
    s_light_sw = s.light_sw;

    /* Speed, digit by digit, right aligned; leading slots stay empty. */
    if (s.link_ok && s.speed_kmh >= 0) {
        snprintf(buf, sizeof(buf), "%d", s.speed_kmh > 999 ? 999 : s.speed_kmh);
    } else {
        strcpy(buf, "");
    }
    const int len = strlen(buf);
    for (int i = 0; i < SPEED_DIGITS; i++) {
        char d[2] = {i < len ? buf[len - 1 - i] : '\0', '\0'};
        label_set(s_speed_dig[i], d);
    }

    /* Boost */
    float boost;
    if (s.link_ok && vs_boost_kpa(&s, &boost)) {
        if (cfg()->boost_psi) {
            snprintf(buf, sizeof(buf), "%.0f", boost * 0.145038f);
        } else {
            snprintf(buf, sizeof(buf), "%.1f", boost / 100.0f);
        }
        if (strcmp(buf, "-0.0") == 0 || strcmp(buf, "-0") == 0) {
            strcpy(buf, buf[2] == '.' ? "0.0" : "0");
        }
        int v = (int)lroundf(boost);
        v = v < BOOST_MIN ? BOOST_MIN : (v > BOOST_MAX ? BOOST_MAX : v);
        const bool warn = boost > cfg()->boost_warn_kpa;
        boost_set(v, warn);
    } else {
        strcpy(buf, "-");
        boost_set(BOOST_NONE, false);
    }
    label_set(s_boost_val, buf);

    gear_text(&s, buf, sizeof(buf));
    label_set(s_gear, buf);

    /* Status: hidden in normal operation. */
    const char *mode = obd_mode_name();
    if (now < 30000) {
        /* First 30 s after boot: show how to reach the web page. */
        char wifi[48];
        wifi_web_status(wifi, sizeof(wifi));
        if (wifi[0]) {
            label_set(s_status, wifi);
            return;
        }
    }
    char st[48], sd[16];
    if (now < s_mark_until) {
        snprintf(st, sizeof(st), "MARK %d", s_mark_shown);   /* double tap seen */
    } else {
        sdlog_status(sd, sizeof(sd));
        const char *base = mode[0] ? mode : (s.link_ok ? "" : "NO OBD");
        snprintf(st, sizeof(st), "%s%s%s", base, base[0] && sd[0] ? "  " : "", sd);
    }
    label_set(s_status, st);
}

/* --------------------------------------------------------------- touch */

/* While the SD log runs, a double tap writes a mark into the log. The single-tap action
 * (brightness) then waits TAP_WAIT_MS to see whether a second tap follows. Own timing,
 * not LVGL's double click: that also needs both taps within 10 px. */
#define TAP_WAIT_MS 400
static lv_timer_t *s_tap_timer;

static void tap_timer_cb(lv_timer_t *t)
{
    s_tap_timer = NULL;
    app_on_tap();
}

static void tap_or_mark(void)
{
    if (s_tap_timer) {
        lv_timer_delete(s_tap_timer);
        s_tap_timer = NULL;
        const int n = sdlog_mark();
        if (n > 0) {
            s_mark_shown = n;
            s_mark_until = lv_tick_get() + 2000;
        }
        return;
    }
    if (!sdlog_active() || !app_screen_is_on()) {
        app_on_tap();
        return;
    }
    s_tap_timer = lv_timer_create(tap_timer_cb, TAP_WAIT_MS, NULL);
    lv_timer_set_repeat_count(s_tap_timer, 1);
}

static void touch_cb(lv_event_t *e)
{
    switch (lv_event_get_code(e)) {
    case LV_EVENT_PRESSED:
        s_gestured = false;
        lv_indev_get_point(lv_indev_active(), &s_press_pt);
        break;
    case LV_EVENT_PRESSING: {
        /* Own swipe check: the page changes as soon as the finger has moved SWIPE_MIN_PX
         * sideways. LVGL's gesture needs a minimum speed between two touch reads, which a
         * busy screen (camera page) often missed. */
        if (s_gestured || !app_screen_is_on()) {
            break;
        }
        lv_point_t pt;
        lv_indev_get_point(lv_indev_active(), &pt);
        const int dx = pt.x - s_press_pt.x, dy = pt.y - s_press_pt.y;
        if (abs(dx) >= SWIPE_MIN_PX && abs(dx) > 2 * abs(dy)) {
            s_gestured = true;
            page_show(dx < 0 ? s_page + 1 : s_page - 1);
        }
        break;
    }
    case LV_EVENT_SHORT_CLICKED:
        if (!s_gestured) {
            if (s_page == PAGE_CAMERA && app_screen_is_on()) {
                camera_next_orient();   /* camera page: tap turns the picture */
            } else if (s_page == PAGE_BROWSE && app_screen_is_on()) {
                lv_point_t pt;
                lv_indev_get_point(lv_indev_active(), &pt);
                browse_step(pt.x < HUD_W / 2 ? -1 : 1);
            } else {
                tap_or_mark();
            }
        }
        break;
    case LV_EVENT_LONG_PRESSED:
        if (s_gestured) {
            break;
        }
        if (app_screen_is_on()) {
            page_show(s_page + 1);
        } else {
            app_on_long_press();    /* wakes the screen */
        }
        break;
    default:
        break;
    }
}

static void page3_create(lv_obj_t *scr)
{
    s_page3 = lv_obj_create(scr);
    lv_obj_remove_style_all(s_page3);
    lv_obj_set_size(s_page3, HUD_W, HUD_H);
    lv_obj_set_style_bg_color(s_page3, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(s_page3, LV_OPA_COVER, 0);
    lv_obj_set_clickable(s_page3, false);
    lv_obj_set_scrollable(s_page3, false);

    for (int i = 0; i < 2; i++) {
        s_cam_dsc[i] = (lv_image_dsc_t) {
            .header = {
                .magic = LV_IMAGE_HEADER_MAGIC,
                .cf = LV_COLOR_FORMAT_RGB565,
                .w = CAM_OUT_W,
                .h = CAM_OUT_H,
                .stride = CAM_OUT_W * 2,
            },
            .data_size = CAM_OUT_W * CAM_OUT_H * 2,
        };
    }
    s_cam_img = lv_image_create(s_page3);
    lv_obj_set_pos(s_cam_img, (HUD_W - CAM_OUT_W) / 2, (HUD_H - CAM_OUT_H) / 2);
    lv_obj_set_size(s_cam_img, CAM_OUT_W, CAM_OUT_H);

    s_cam_msg = label_create(s_page3, &hud_font_small, COL_DIM, 12, 8);
    lv_label_set_text(s_cam_msg, "");
    lv_obj_set_hidden(s_page3, true);
}

/* Page 4: three columns of P4_ROWS rows, "NAME  value", all in the small page 2 font. */
static void page4_create(lv_obj_t *scr)
{
    s_page4 = lv_obj_create(scr);
    lv_obj_remove_style_all(s_page4);
    lv_obj_set_size(s_page4, HUD_W, HUD_H);
    lv_obj_set_style_bg_color(s_page4, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(s_page4, LV_OPA_COVER, 0);
    lv_obj_set_clickable(s_page4, false);
    lv_obj_set_scrollable(s_page4, false);
    s_p4n = LV_MIN(obd_lab_count(), P4_MAX);
    for (int i = 0; i < s_p4n; i++) {
        const int x = (i / P4_ROWS) * P4_COL_W, y = P4_TOP + (i % P4_ROWS) * P4_ROW_H;
        lv_obj_t *n = label_create(s_page4, &hud_font_small_s, COL_DIM, x + 6, y);
        lv_label_set_text(n, obd_lab_name(i));
        s_p4val[i] = label_create(s_page4, &hud_font_small_s, COL_WHITE, x + 82, y);
        label_width(s_p4val[i], 72, LV_TEXT_ALIGN_RIGHT);
        lv_label_set_text(s_p4val[i], "-");
    }
    lv_obj_set_hidden(s_page4, true);
}

/* Page 2: two columns of P2_ROWS rows, "NAME   value unit". */
static void page2_create(lv_obj_t *scr)
{
    s_page2 = lv_obj_create(scr);
    lv_obj_remove_style_all(s_page2);
    lv_obj_set_size(s_page2, HUD_W, HUD_H);
    lv_obj_set_style_bg_color(s_page2, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(s_page2, LV_OPA_COVER, 0);
    lv_obj_set_clickable(s_page2, false);
    lv_obj_set_scrollable(s_page2, false);

    for (size_t i = 0; i < XITEM_COUNT; i++) {
        const int col = i / P2_ROWS, row = i % P2_ROWS;
        const int x = col * (HUD_W / 2), y = P2_TOP + row * P2_ROW_H;
        lv_obj_t *n = label_create(s_page2, &hud_font_small_s, COL_DIM, x + P2_NAME_X, y + P2_SMALL_DY);
        lv_label_set_text(n, XITEMS[i].name);
        s_xval[i] = shadow_label_create(s_page2, &hud_font_value_s, COL_WHITE, x + P2_VAL_X, y);
        label_width(s_xval[i], P2_VAL_W, LV_TEXT_ALIGN_RIGHT);
        label_set(s_xval[i], "-");
        lv_obj_t *u = label_create(s_page2, &hud_font_small_s, COL_DIM,
                                   x + P2_VAL_X + P2_VAL_W + 6, y + P2_SMALL_DY);
        lv_label_set_text(u, XITEMS[i].unit);
        if (XITEMS[i].idx < 0) {
            s_xunit_boost = u;
        }
    }
    lv_obj_set_hidden(s_page2, true);
}

/* -------------------------------------------------------------- create */

void hud_ui_create(void)
{
    lv_obj_t *scr = lv_screen_active();
    lv_obj_remove_style_all(scr);
    lv_obj_set_style_bg_color(scr, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);
    lv_obj_set_scrollable(scr, false);

    s_sweep = rpm_sweep_create(scr);
    s_arrow_l = arrow_create(scr, ARROW_L_X, ARROW_L_Y, true);
    s_arrow_r = arrow_create(scr, ARROW_R_X, ARROW_R_Y, false);
    s_lamps = lv_obj_create(scr);
    lv_obj_remove_style_all(s_lamps);
    lv_obj_set_pos(s_lamps, LAMP_X, ARROW_L_Y);
    lv_obj_set_size(s_lamps, LAMP_W, ARROW_H);
    lv_obj_set_clickable(s_lamps, false);
    lv_obj_set_scrollable(s_lamps, false);
    lv_obj_add_event_cb(s_lamps, lamps_draw_cb, LV_EVENT_DRAW_MAIN, NULL);

    /* Boost gauge: 270 degrees, vacuum and boost parts split at 0 kPa. */
    s_boost_arc = lv_obj_create(scr);
    lv_obj_remove_style_all(s_boost_arc);
    lv_obj_set_pos(s_boost_arc, BOOST_X, BOOST_Y);
    lv_obj_set_size(s_boost_arc, BOOST_SIZE, BOOST_SIZE);
    lv_obj_set_clickable(s_boost_arc, false);
    lv_obj_set_scrollable(s_boost_arc, false);
    lv_obj_add_event_cb(s_boost_arc, boost_draw_cb, LV_EVENT_DRAW_MAIN, NULL);

    s_boost_val = shadow_label_create(s_boost_arc, &hud_font_value, COL_WHITE, 0, 0);
    lv_obj_align(s_boost_val, LV_ALIGN_CENTER, 0, -6);
    if (lv_obj_get_user_data(s_boost_val)) {
        lv_obj_align(lv_obj_get_user_data(s_boost_val), LV_ALIGN_CENTER, SHADOW_DX, -6 + SHADOW_DY);
    }
    s_boost_unit = lv_label_create(s_boost_arc);
    lv_obj_set_style_text_font(s_boost_unit, &hud_font_small, 0);
    lv_obj_set_style_text_color(s_boost_unit, lv_color_hex(COL_DIM), 0);
    lv_label_set_text(s_boost_unit, "");
    lv_obj_align(s_boost_unit, LV_ALIGN_CENTER, 0, 30);

    s_gear = shadow_label_create(scr, &hud_font_gear, COL_WHITE, GEAR_X, GEAR_Y);
    label_set(s_gear, "N");

    /* Slot width: the widest digit of the speed font. */
    int32_t adv = 0;
    for (uint32_t c = '0'; c <= '9'; c++) {
        const int32_t w = lv_font_get_glyph_width(&hud_font_speed, c, 0);
        adv = w > adv ? w : adv;
    }
    for (int i = 0; i < SPEED_DIGITS; i++) {
        s_speed_dig[i] = shadow_label_create(scr, &hud_font_speed, COL_WHITE,
                                             SPEED_X + SPEED_W - (i + 1) * adv, SPEED_Y);
        label_width(s_speed_dig[i], adv, LV_TEXT_ALIGN_CENTER);
        label_set(s_speed_dig[i], "");
    }

    s_unit = shadow_label_create(scr, &hud_font_small, COL_WHITE, UNIT_X, UNIT_Y);
    label_width(s_unit, UNIT_W, LV_TEXT_ALIGN_RIGHT);
    label_set(s_unit, "km/h");

    s_status = label_create(scr, &hud_font_small, COL_RED, STATUS_X, STATUS_Y);
    lv_label_set_text(s_status, "");

    page2_create(scr);
    page3_create(scr);
    page4_create(scr);
    browse_create(scr);
    raw_page_create(scr);

    /* Invisible layer on top that takes all touches, swipes included. */
    lv_obj_t *touch = lv_obj_create(scr);
    lv_obj_remove_style_all(touch);
    lv_obj_set_size(touch, HUD_W, HUD_H);
    lv_obj_set_clickable(touch, true);
    lv_obj_set_gesture_bubble(touch, false);
    lv_obj_remove_flag(touch, LV_OBJ_FLAG_SCROLLABLE);  /* a drag stays a press: PRESSING keeps coming */
    lv_obj_add_event_cb(touch, touch_cb, LV_EVENT_ALL, NULL);

    lv_timer_create(update_cb, 33, NULL);
}
