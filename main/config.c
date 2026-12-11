#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "config.h"

static const char *TAG = "config";
static const char *NVS_NS = "hud";
static const char *NVS_KEY = "cfg";
#define CFG_VERSION 3   /* bump when hud_config_t changes: old blobs fall back to defaults */

static hud_config_t s_cfg;
static volatile uint32_t s_gen;
static SemaphoreHandle_t s_lock;

/* ------------------------------------------------------------ field table */

typedef enum { T_U8, T_U16, T_I16, T_STR } ftype_t;

typedef struct {
    const char *name;
    ftype_t     type;
    size_t      off;
    size_t      size;
    int32_t     min, max;   /* numbers: range; strings: min/max length */
    bool        secret;     /* never sent to the browser; empty input keeps the value */
    bool        reboot;     /* change takes effect after restart */
} field_t;

#define F_NUM(n, t, lo, hi, rb) { #n, t, offsetof(hud_config_t, n), sizeof(((hud_config_t *)0)->n), lo, hi, false, rb }
#define F_STR(n, lo, rb, sec)   { #n, T_STR, offsetof(hud_config_t, n), sizeof(((hud_config_t *)0)->n), lo, sizeof(((hud_config_t *)0)->n) - 1, sec, rb }

static const field_t FIELDS[] = {
    F_NUM(mode,           T_U8,  0, 3, true),
    F_NUM(orient,         T_U8,  0, 3, false),
    F_NUM(bright_day,     T_U8,  5, 100, false),
    F_NUM(bright_night,   T_U8,  1, 100, false),
    F_NUM(dim_source,     T_U8,  0, 2, false),
    F_NUM(screen_off_s,   T_U16, 0, 3600, false),
    F_NUM(sleep_probe_s,  T_U16, 2, 120, false),
    F_NUM(lamp_req_id,    T_U16, 0, 0x7FF, false),
    F_NUM(lamp_rsp_id,    T_U16, 0, 0x7FF, false),
    F_NUM(lamp_did,       T_U16, 0, 0xFFFF, false),
    F_NUM(lamp_byte,      T_U8,  0, 60, false),
    F_NUM(lamp_mask,      T_U8,  0, 0xFF, false),
    F_NUM(sens_req_id,    T_U16, 0, 0x7FF, false),
    F_NUM(sens_rsp_id,    T_U16, 0, 0x7FF, false),
    F_NUM(sens_did,       T_U16, 0, 0xFFFF, false),
    F_NUM(sens_byte,      T_U8,  0, 60, false),
    F_NUM(sens_len,       T_U8,  1, 2, false),
    F_NUM(sens_invert,    T_U8,  0, 1, false),
    F_NUM(sens_dark,      T_U16, 0, 0xFFFF, false),
    F_NUM(sens_light,     T_U16, 0, 0xFFFF, false),
    F_NUM(rpm_max,        T_U16, 3000, 12000, false),
    F_NUM(rpm_redline,    T_U16, 1000, 12000, false),
    F_NUM(rpm_shift,      T_U16, 1000, 12000, false),
    F_NUM(speed_scale,    T_U16, 80, 120, false),
    F_NUM(boost_psi,      T_U8,  0, 1, false),
    F_NUM(boost_warn_kpa, T_I16, 0, 300, false),
    F_STR(gear_ratios,    0, false, false),
    F_NUM(turn_enable,    T_U8,  0, 1, false),
    F_NUM(turn_req_id,    T_U16, 0, 0x7FF, false),
    F_NUM(turn_rsp_id,    T_U16, 0, 0x7FF, false),
    F_NUM(turn_did,       T_U16, 0, 0xFFFF, false),
    F_NUM(turn_l_byte,    T_U8,  0, 60, false),
    F_NUM(turn_l_mask,    T_U8,  0, 0xFF, false),
    F_NUM(turn_r_byte,    T_U8,  0, 60, false),
    F_NUM(turn_r_mask,    T_U8,  0, 0xFF, false),
    F_NUM(turn_hold_ms,   T_U16, 100, 3000, false),
    F_NUM(scan_req_id,    T_U16, 0, 0x7FF, true),
    F_NUM(scan_rsp_id,    T_U16, 0, 0x7FF, true),
    F_NUM(scan_start,     T_U16, 0, 0xFFFF, true),
    F_NUM(scan_end,       T_U16, 0, 0xFFFF, true),
    F_STR(ap_ssid,        1, true, false),
    F_STR(ap_pass,        8, true, true),
    F_STR(sta_ssid,       0, true, false),
    F_STR(sta_pass,       0, true, true),
    F_NUM(wifi_off_min,   T_U16, 0, 600, true),
};
#define N_FIELDS (sizeof(FIELDS) / sizeof(FIELDS[0]))

static int32_t get_num(const hud_config_t *c, const field_t *f)
{
    const uint8_t *p = (const uint8_t *)c + f->off;
    switch (f->type) {
    case T_U8:  return *(const uint8_t *)p;
    case T_U16: return *(const uint16_t *)p;
    case T_I16: return *(const int16_t *)p;
    default:    return 0;
    }
}

static void set_num(hud_config_t *c, const field_t *f, int32_t v)
{
    uint8_t *p = (uint8_t *)c + f->off;
    switch (f->type) {
    case T_U8:  *(uint8_t *)p = v; break;
    case T_U16: *(uint16_t *)p = v; break;
    case T_I16: *(int16_t *)p = v; break;
    default: break;
    }
}

/* -------------------------------------------------------------- defaults */

static void set_defaults(hud_config_t *c)
{
    memset(c, 0, sizeof(*c));
#if CONFIG_HUD_MODE_DEMO
    c->mode = HUD_MODE_DEMO;
#elif CONFIG_HUD_MODE_SNIFF
    c->mode = HUD_MODE_SNIFF;
#elif CONFIG_HUD_MODE_DID_SCAN
    c->mode = HUD_MODE_DID_SCAN;
#else
    c->mode = HUD_MODE_OBD;
#endif
    c->orient = 0;          /* direct view on the dashboard; 1 = flip X for windshield reflection */
    c->bright_day = 100;
    c->bright_night = 25;
    c->dim_source = DIM_MANUAL;     /* until the lamp or sensor DID is known */
    c->screen_off_s = 60;
    c->sleep_probe_s = 10;
    c->lamp_req_id = CONFIG_HUD_TURN_REQ_ID;    /* body module, same as turn signals */
    c->lamp_rsp_id = CONFIG_HUD_TURN_RSP_ID;
    c->lamp_did = CONFIG_HUD_TURN_DID;          /* CN7 N: 0x7A6 B303 byte 4, light switch */
    c->lamp_byte = 4;
    c->lamp_mask = 0x03;                        /* 0x02 tail, 0x01 head (0x04 AUTO, 0x08 OFF) */
    c->sens_req_id = CONFIG_HUD_TURN_REQ_ID;
    c->sens_rsp_id = CONFIG_HUD_TURN_RSP_ID;
    c->sens_len = 1;
    c->sens_dark = 40;
    c->sens_light = 60;
    c->rpm_max = CONFIG_HUD_RPM_MAX;
    c->rpm_redline = CONFIG_HUD_RPM_REDLINE;
    c->rpm_shift = CONFIG_HUD_RPM_SHIFT;
    c->speed_scale = CONFIG_HUD_SPEED_SCALE_PERCENT;
#if CONFIG_HUD_BOOST_PSI
    c->boost_psi = 1;
#endif
    c->boost_warn_kpa = CONFIG_HUD_BOOST_WARN_KPA;
    strlcpy(c->gear_ratios, CONFIG_HUD_GEAR_RATIOS, sizeof(c->gear_ratios));
#if CONFIG_HUD_TURN_ENABLE
    c->turn_enable = 1;
#endif
    c->turn_req_id = CONFIG_HUD_TURN_REQ_ID;
    c->turn_rsp_id = CONFIG_HUD_TURN_RSP_ID;
    c->turn_did = CONFIG_HUD_TURN_DID;
    c->turn_l_byte = CONFIG_HUD_TURN_LEFT_BYTE;
    c->turn_l_mask = CONFIG_HUD_TURN_LEFT_MASK;
    c->turn_r_byte = CONFIG_HUD_TURN_RIGHT_BYTE;
    c->turn_r_mask = CONFIG_HUD_TURN_RIGHT_MASK;
    c->turn_hold_ms = CONFIG_HUD_TURN_HOLD_MS;
    c->scan_req_id = CONFIG_HUD_SCAN_REQ_ID;
    c->scan_rsp_id = CONFIG_HUD_SCAN_RSP_ID;
    c->scan_start = CONFIG_HUD_SCAN_DID_START;
    c->scan_end = CONFIG_HUD_SCAN_DID_END;
    strlcpy(c->ap_ssid, CONFIG_HUD_AP_SSID, sizeof(c->ap_ssid));
    strlcpy(c->ap_pass, CONFIG_HUD_AP_PASSWORD, sizeof(c->ap_pass));
    c->wifi_off_min = CONFIG_HUD_WIFI_OFF_MIN;
}

/* ------------------------------------------------------------------ NVS */

typedef struct {
    uint32_t     version;
    hud_config_t cfg;
} stored_t;

static void save_locked(void)
{
    static stored_t st;
    st.version = CFG_VERSION;
    st.cfg = s_cfg;
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    if (nvs_set_blob(h, NVS_KEY, &st, sizeof(st)) == ESP_OK) {
        nvs_commit(h);
    }
    nvs_close(h);
}

void config_init(void)
{
    s_lock = xSemaphoreCreateMutex();
    set_defaults(&s_cfg);

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        err = nvs_flash_init();
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "NVS init failed: %s", esp_err_to_name(err));
        return;
    }
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) {
        return;
    }
    static stored_t st;
    size_t len = sizeof(st);
    if (nvs_get_blob(h, NVS_KEY, &st, &len) == ESP_OK && len == sizeof(st) && st.version == CFG_VERSION) {
        s_cfg = st.cfg;
        ESP_LOGI(TAG, "loaded from NVS");
    } else {
        ESP_LOGI(TAG, "using defaults");
    }
    nvs_close(h);
}

const hud_config_t *config_get(void)
{
    return &s_cfg;
}

void config_copy(hud_config_t *out)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    *out = s_cfg;
    xSemaphoreGive(s_lock);
}

const hud_config_t *config_cached(hud_config_t *cache, uint32_t *gen)
{
    const uint32_t g = s_gen;
    if (g != *gen) {
        config_copy(cache);
        *gen = g;   /* a change after reading g bumps s_gen again: caught next call */
    }
    return cache;
}

uint32_t config_generation(void)
{
    return s_gen;
}

void config_set_orient(uint8_t orient)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_cfg.orient = orient & 3;
    s_gen++;
    save_locked();
    xSemaphoreGive(s_lock);
}

void config_set_brightness(bool night, uint8_t percent)
{
    percent = percent < 1 ? 1 : (percent > 100 ? 100 : percent);
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (night) {
        s_cfg.bright_night = percent;
    } else {
        s_cfg.bright_day = percent < 5 ? 5 : percent;
    }
    s_gen++;
    save_locked();
    xSemaphoreGive(s_lock);
}

/* ----------------------------------------------------------------- JSON */

cJSON *config_to_json(void)
{
    cJSON *o = cJSON_CreateObject();
    xSemaphoreTake(s_lock, portMAX_DELAY);
    for (size_t i = 0; i < N_FIELDS; i++) {
        const field_t *f = &FIELDS[i];
        if (f->secret) {
            char key[40];
            snprintf(key, sizeof(key), "%s_set", f->name);
            cJSON_AddBoolToObject(o, key, ((const char *)&s_cfg + f->off)[0] != 0);
        } else if (f->type == T_STR) {
            cJSON_AddStringToObject(o, f->name, (const char *)&s_cfg + f->off);
        } else {
            cJSON_AddNumberToObject(o, f->name, get_num(&s_cfg, f));
        }
    }
    xSemaphoreGive(s_lock);
    return o;
}

esp_err_t config_from_json(const cJSON *in, bool *reboot, char *err, size_t err_len)
{
    *reboot = false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    hud_config_t next = s_cfg;

    for (size_t i = 0; i < N_FIELDS; i++) {
        const field_t *f = &FIELDS[i];
        const cJSON *item = cJSON_GetObjectItemCaseSensitive(in, f->name);
        if (!item) {
            continue;
        }
        if (f->type == T_STR) {
            if (!cJSON_IsString(item)) {
                snprintf(err, err_len, "%s: text expected", f->name);
                goto fail;
            }
            const char *v = item->valuestring;
            size_t len = strlen(v);
            if (f->secret && len == 0) {
                continue;       /* empty password field = keep the stored one */
            }
            /* An empty STA SSID is allowed (disables STA); other limits apply when set. */
            if (len > (size_t)f->max || (len < (size_t)f->min)) {
                snprintf(err, err_len, "%s: length %d..%d", f->name, (int)f->min, (int)f->max);
                goto fail;
            }
            char *dst = (char *)&next + f->off;
            if (strcmp(dst, v) != 0) {
                strlcpy(dst, v, f->size);
                *reboot |= f->reboot;
            }
        } else {
            if (!cJSON_IsNumber(item)) {
                snprintf(err, err_len, "%s: number expected", f->name);
                goto fail;
            }
            int32_t v = (int32_t)item->valuedouble;
            if (v < f->min || v > f->max) {
                snprintf(err, err_len, "%s: range %d..%d", f->name, (int)f->min, (int)f->max);
                goto fail;
            }
            if (get_num(&next, f) != v) {
                set_num(&next, f, v);
                *reboot |= f->reboot;
            }
        }
    }

    if (next.rpm_redline > next.rpm_max || next.rpm_shift > next.rpm_max) {
        snprintf(err, err_len, "redline and shift must be <= rpm_max");
        goto fail;
    }
    /* Hysteresis: the "light" threshold must be on the bright side of "dark". */
    if (next.dim_source == DIM_SENSOR &&
        (next.sens_invert ? next.sens_light >= next.sens_dark : next.sens_light <= next.sens_dark)) {
        snprintf(err, err_len, next.sens_invert ? "sens_light must be < sens_dark (inverted)"
                                                : "sens_light must be > sens_dark");
        goto fail;
    }
    if (next.scan_end < next.scan_start) {
        snprintf(err, err_len, "scan_end must be >= scan_start");
        goto fail;
    }
    if (next.sta_pass[0] && strlen(next.sta_pass) < 8) {
        snprintf(err, err_len, "sta_pass: at least 8 characters");
        goto fail;
    }

    s_cfg = next;
    s_gen++;
    save_locked();
    xSemaphoreGive(s_lock);
    return ESP_OK;

fail:
    xSemaphoreGive(s_lock);
    return ESP_ERR_INVALID_ARG;
}
