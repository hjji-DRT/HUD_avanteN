#include <math.h>
#include "sdkconfig.h"
#include "rpm_sweep.h"
#include "hud_layout.h"
#include "config.h"
#include "misc/lv_area_private.h"
#include "draw/lv_draw_private.h"

#define BLOCK_GAP    5.0f   /* gap at every 1000 rpm (px along the path) */
#define SLICE_RPM    25     /* fill resolution */
#define MAX_SLICES   (12000 / SLICE_RPM)
#define SAMPLES      256

typedef struct {
    lv_point_precise_t p[4];    /* inner start, inner end, outer end, outer start */
    lv_area_t          bbox;
    lv_color_t         color;
    bool               red;     /* above the redline: red underline */
    lv_point_precise_t red_line[4];
} slice_t;

typedef struct {
    slice_t   sl[MAX_SLICES];
    int       n;            /* number of slices = rpm_max / SLICE_RPM */
    int       lit;          /* number of lit slices */
    bool      flash;
} sweep_t;

static sweep_t s_sw;
static float s_px[SAMPLES + 1], s_py[SAMPLES + 1], s_len[SAMPLES + 1];

static void bezier(float t, float *x, float *y)
{
    const float u = 1.0f - t;
    const float b0 = u * u * u, b1 = 3 * u * u * t, b2 = 3 * u * t * t, b3 = t * t * t;
    *x = b0 * SWEEP_P0X + b1 * SWEEP_P1X + b2 * SWEEP_P2X + b3 * SWEEP_P3X;
    *y = b0 * SWEEP_P0Y + b1 * SWEEP_P1Y + b2 * SWEEP_P2Y + b3 * SWEEP_P3Y;
}

static lv_color_t lerp_color(uint32_t a, uint32_t b, float f)
{
    f = f < 0 ? 0 : (f > 1 ? 1 : f);
    lv_color_t ca = lv_color_hex(a), cb = lv_color_hex(b);
    return lv_color_mix(cb, ca, (uint8_t)(f * 255));
}

static void quad_bbox(const lv_point_precise_t *p, lv_area_t *a)
{
    float x1 = p[0].x, x2 = p[0].x, y1 = p[0].y, y2 = p[0].y;
    for (int i = 1; i < 4; i++) {
        x1 = fminf(x1, p[i].x); x2 = fmaxf(x2, p[i].x);
        y1 = fminf(y1, p[i].y); y2 = fmaxf(y2, p[i].y);
    }
    a->x1 = (int32_t)floorf(x1) - 1; a->y1 = (int32_t)floorf(y1) - 1;
    a->x2 = (int32_t)ceilf(x2) + 1;  a->y2 = (int32_t)ceilf(y2) + 1;
}

/* Edge of the bar at arc length `at`: inner point, outer point, red-line points. */
typedef struct { lv_point_precise_t in, out, r_in, r_out; } edge_t;

static edge_t edge_at(float at)
{
    const float total = s_len[SAMPLES];
    int k = 1;
    while (k < SAMPLES && s_len[k] < at) {
        k++;
    }
    const float f = (at - s_len[k - 1]) / (s_len[k] - s_len[k - 1]);
    const float cx = s_px[k - 1] + (s_px[k] - s_px[k - 1]) * f;
    const float cy = s_py[k - 1] + (s_py[k] - s_py[k - 1]) * f;
    float tx = s_px[k] - s_px[k - 1], ty = s_py[k] - s_py[k - 1];
    const float tl = hypotf(tx, ty);
    tx /= tl; ty /= tl;
    const float nx = ty, ny = -tx;               /* outer side: left of travel */
    const float g = at / total;
    const float th = SWEEP_TH_MIN + (SWEEP_TH_MAX - SWEEP_TH_MIN) * powf(g, 1.6f);
    const float sk = th * SWEEP_SKEW;            /* italic slant of the outer edge */
    const float off = SWEEP_RED_OFFSET, w = SWEEP_RED_WIDTH;
    edge_t e;
    e.in    = (lv_point_precise_t){cx, cy};
    e.out   = (lv_point_precise_t){cx + nx * th + tx * sk, cy + ny * th + ty * sk};
    e.r_in  = (lv_point_precise_t){cx - nx * off, cy - ny * off};
    e.r_out = (lv_point_precise_t){cx - nx * (off + w), cy - ny * (off + w)};
    return e;
}

static void build_geometry(void)
{
    s_len[0] = 0;
    for (int i = 0; i <= SAMPLES; i++) {
        bezier((float)i / SAMPLES, &s_px[i], &s_py[i]);
        if (i) {
            s_len[i] = s_len[i - 1] + hypotf(s_px[i] - s_px[i - 1], s_py[i] - s_py[i - 1]);
        }
    }
    const hud_config_t *c = config_get();
    const float total = s_len[SAMPLES];
    const float per_rpm = total / c->rpm_max;
    s_sw.n = c->rpm_max / SLICE_RPM;
    if (s_sw.n > MAX_SLICES) {
        s_sw.n = MAX_SLICES;
    }
    const float red_fr = (float)c->rpm_redline / c->rpm_max;

    for (int i = 0; i < s_sw.n; i++) {
        const int r0 = i * SLICE_RPM, r1 = r0 + SLICE_RPM;
        float a0 = r0 * per_rpm, a1 = r1 * per_rpm;
        /* Gap at each 1000 rpm; elsewhere overlap a little so no seam shows. */
        if (r0 % 1000 == 0 && r0 > 0) {
            a0 += BLOCK_GAP / 2;
        }
        if (r1 % 1000 == 0 && r1 < c->rpm_max) {
            a1 -= BLOCK_GAP / 2;
        } else if (r1 < c->rpm_max) {
            a1 += 0.6f;
        }
        const edge_t e0 = edge_at(a0), e1 = edge_at(a1 > total ? total : a1);
        slice_t *sl = &s_sw.sl[i];
        sl->p[0] = e0.in; sl->p[1] = e1.in; sl->p[2] = e1.out; sl->p[3] = e0.out;
        quad_bbox(sl->p, &sl->bbox);

        /* Red underline: continuous, from the redline to the end. */
        const edge_t u0 = edge_at(r0 * per_rpm);
        const edge_t u1 = edge_at(fminf(r1 * per_rpm + 0.6f, total));
        sl->red_line[0] = u0.r_in; sl->red_line[1] = u1.r_in;
        sl->red_line[2] = u1.r_out; sl->red_line[3] = u0.r_out;
        lv_area_t rb;
        quad_bbox(sl->red_line, &rb);
        lv_area_join(&sl->bbox, &sl->bbox, &rb);    /* redraw covers both */

        const float fr = (float)r1 / c->rpm_max;
        sl->red = r0 >= c->rpm_redline;
        if (sl->red) {
            sl->color = lv_color_hex(0xFF2E2E);
        } else if (fr > 0.55f) {
            sl->color = lerp_color(0xFFB21E, 0xFF5A1E, (fr - 0.55f) / (red_fr - 0.55f));
        } else {
            sl->color = lerp_color(0x2F8CFF, 0xB4F0FF, fr / 0.55f);
        }
    }
}

static void draw_quad(lv_layer_t *layer, const lv_point_precise_t *p, lv_color_t c, lv_opa_t opa)
{
    lv_draw_triangle_dsc_t d;
    lv_draw_triangle_dsc_init(&d);
    d.color = c;
    d.opa = opa;
    d.p[0] = p[0]; d.p[1] = p[1]; d.p[2] = p[2];
    lv_draw_triangle(layer, &d);
    d.p[0] = p[0]; d.p[1] = p[2]; d.p[2] = p[3];
    lv_draw_triangle(layer, &d);
}

static int shift_slices(void)
{
    return config_get()->rpm_shift / SLICE_RPM;
}

static void draw_cb(lv_event_t *e)
{
    lv_layer_t *layer = lv_event_get_layer(e);
    const lv_area_t *clip = &layer->_clip_area;
    const bool shift = s_sw.lit >= shift_slices();

    for (int i = 0; i < s_sw.n; i++) {
        const slice_t *sl = &s_sw.sl[i];
        lv_area_t tmp;
        if (!lv_area_intersect(&tmp, &sl->bbox, clip)) {
            continue;       /* outside the area being redrawn */
        }
        if (sl->red) {
            draw_quad(layer, sl->red_line, lv_color_hex(0xFF2E2E), LV_OPA_COVER);
        }
        const bool on = i < s_sw.lit;
        if (shift && on) {
            /* Shift light: lit part blinks red. */
            draw_quad(layer, sl->p, lv_color_hex(0xFF2E2E), s_sw.flash ? LV_OPA_COVER : LV_OPA_20);
        } else {
            draw_quad(layer, sl->p, sl->color, on ? LV_OPA_COVER : SWEEP_OFF_OPA);
        }
    }
}

static void invalidate_range(lv_obj_t *obj, int from, int to)
{
    if (from > to) {
        return;
    }
    lv_area_t a = s_sw.sl[from].bbox;
    for (int i = from + 1; i <= to; i++) {
        const lv_area_t *b = &s_sw.sl[i].bbox;
        a.x1 = LV_MIN(a.x1, b->x1); a.y1 = LV_MIN(a.y1, b->y1);
        a.x2 = LV_MAX(a.x2, b->x2); a.y2 = LV_MAX(a.y2, b->y2);
    }
    lv_obj_invalidate_area(obj, &a);
}

lv_obj_t *rpm_sweep_create(lv_obj_t *parent)
{
    build_geometry();
    lv_obj_t *obj = lv_obj_create(parent);
    lv_obj_remove_style_all(obj);
    lv_obj_set_size(obj, HUD_W, HUD_H);
    lv_obj_set_pos(obj, 0, 0);
    lv_obj_set_clickable(obj, false);
    lv_obj_set_scrollable(obj, false);
    lv_obj_add_event_cb(obj, draw_cb, LV_EVENT_DRAW_MAIN, NULL);
    s_sw.lit = -1;
    return obj;
}

void rpm_sweep_set(lv_obj_t *obj, int rpm, bool flash)
{
    int lit = rpm <= 0 ? 0 : (rpm + SLICE_RPM / 2) / SLICE_RPM;
    if (lit > s_sw.n) {
        lit = s_sw.n;
    }
    const int shift_n = shift_slices();
    const bool shift = lit >= shift_n;
    const bool old_shift = s_sw.lit >= shift_n;
    if (lit == s_sw.lit && (!shift || flash == s_sw.flash)) {
        return;
    }

    /* Redraw only the part that changed (keeps SPI traffic small).
     * Entering, leaving or blinking the shift light redraws all of it. */
    int from = 0, to = s_sw.n - 1;
    if (!shift && !old_shift && s_sw.lit >= 0) {
        from = LV_MIN(lit, s_sw.lit);
        to = LV_MAX(lit, s_sw.lit) - 1;
    }
    s_sw.lit = lit;
    s_sw.flash = flash;
    invalidate_range(obj, from, to);
}

void rpm_sweep_reconfigure(lv_obj_t *obj)
{
    build_geometry();   /* colors and redline depend on the RPM settings */
    s_sw.lit = -1;
    lv_obj_invalidate(obj);
}
