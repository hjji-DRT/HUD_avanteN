#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "cJSON.h"

/*
 * Runtime settings, stored in NVS as one blob. Defaults come from menuconfig.
 * Changed from the web page (all fields) or the touch screen (orient, brightness).
 *
 * Brightness has a day and a night level. dim_source selects what switches them:
 * the lamp switch (parking/head lamps on) or the car's light sensor value.
 */
typedef enum {
    HUD_MODE_OBD = 0,
    HUD_MODE_DEMO,
    HUD_MODE_SNIFF,
    HUD_MODE_DID_SCAN,
} hud_mode_t;

typedef enum {
    DIM_MANUAL = 0,             /* always the day level */
    DIM_LAMP,                   /* night level while the lamps are on */
    DIM_SENSOR,                 /* night level while the light sensor reads dark */
} hud_dim_source_t;

typedef struct {
    uint8_t  mode;              /* hud_mode_t, applied after reboot */
    uint8_t  orient;            /* 0..3: bit0 flip X, bit1 flip Y */
    uint8_t  bright_day;        /* percent */
    uint8_t  bright_night;      /* percent */
    uint8_t  dim_source;        /* hud_dim_source_t */
    uint16_t screen_off_s;      /* OBD mode: screen off after the ECU is silent this long, 0 = never */
    uint16_t sleep_probe_s;     /* while the ECU is silent: seconds between "are you there" requests */

    /* Lamp state: UDS 0x22, bit test like the turn signals */
    uint16_t lamp_req_id;
    uint16_t lamp_rsp_id;
    uint16_t lamp_did;
    uint8_t  lamp_byte;
    uint8_t  lamp_mask;

    /* Light sensor: UDS 0x22, 1- or 2-byte value with two thresholds (hysteresis) */
    uint16_t sens_req_id;
    uint16_t sens_rsp_id;
    uint16_t sens_did;
    uint8_t  sens_byte;
    uint8_t  sens_len;          /* 1 or 2 (big endian) */
    uint8_t  sens_invert;       /* 1: larger value = darker */
    uint16_t sens_dark;         /* at or past this: night */
    uint16_t sens_light;        /* at or past this: day */

    uint16_t rpm_max;
    uint16_t rpm_redline;
    uint16_t rpm_shift;
    uint16_t speed_scale;       /* percent */
    uint8_t  boost_psi;
    int16_t  boost_warn_kpa;
    char     gear_ratios[64];

    uint8_t  turn_enable;
    uint16_t turn_req_id;
    uint16_t turn_rsp_id;
    uint16_t turn_did;
    uint8_t  turn_l_byte;
    uint8_t  turn_l_mask;
    uint8_t  turn_r_byte;
    uint8_t  turn_r_mask;
    uint16_t turn_hold_ms;

    uint16_t scan_req_id;
    uint16_t scan_rsp_id;
    uint16_t scan_start;
    uint16_t scan_end;

    char     ap_ssid[33];
    char     ap_pass[65];
    char     sta_ssid[33];
    char     sta_pass[65];
    uint16_t wifi_off_min;      /* 0 = always on */
} hud_config_t;

void config_init(void);

/* Live settings. A field read here can be torn while the web page saves new settings;
 * tasks that read many fields in a loop use config_cached() instead. */
const hud_config_t *config_get(void);

/* Consistent copy of the settings, taken under the lock. */
void config_copy(hud_config_t *out);

/* Returns *cache, refreshed with config_copy() when the settings changed since *gen.
 * Each task keeps its own cache and gen (start gen at UINT32_MAX). */
const hud_config_t *config_cached(hud_config_t *cache, uint32_t *gen);

/* Increases on every change. The UI compares it to re-apply settings. */
uint32_t config_generation(void);

void config_set_orient(uint8_t orient);
/* Set the level of the profile in use now (touch screen). */
void config_set_brightness(bool night, uint8_t percent);

/* JSON for the web page. Passwords are never included. Caller frees. */
cJSON *config_to_json(void);

/* Apply a (partial) JSON object. Validates every field before changing anything.
 * *reboot is set when a changed field needs a restart. */
esp_err_t config_from_json(const cJSON *in, bool *reboot, char *err, size_t err_len);
