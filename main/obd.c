/*
 * OBD2 over the D-CAN pins (6 = CAN-H, 14 = CAN-L), 500 kbit/s, 11-bit IDs.
 *
 * Hyundai cars put a gateway between the OBD port and the vehicle buses, so
 * the port normally carries no broadcast traffic. All data is requested:
 *   - Mode 01 PIDs from the ECM (0x7E0 -> 0x7E8): RPM, speed, MAP, baro
 *   - UDS 0x22 ReadDataByIdentifier from the body module for the turn signals
 *
 * This file only sends read requests (0x01, 0x22, ISO-TP flow control).
 * It never writes to or resets an ECU.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <sys/param.h>
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_twai.h"
#include "esp_twai_onchip.h"
#include "driver/gpio.h"
#include "obd.h"

#include "vehicle_state.h"
#include "config.h"

/* Settings as this task sees them: a copy refreshed when they change, so a save from
 * the web page never shows up half written. Only call from this file's task(s). */
static const hud_config_t *cfg(void)
{
    static hud_config_t cache;
    static uint32_t gen = UINT32_MAX;
    return config_cached(&cache, &gen);
}

static const char *TAG = "obd";

#define ISOTP_PAD   0xAA
#define LINK_LOST_MS 1000

typedef struct {
    uint32_t id;
    uint8_t  len;
    uint8_t  d[8];
} can_msg_t;

static twai_node_handle_t s_node;
static QueueHandle_t      s_rxq;
static SemaphoreHandle_t  s_tx_done;
static volatile bool      s_bus_off;
static twai_frame_t       s_tx_frame;   /* must stay valid until TX is done */
static uint8_t            s_tx_buf[8];
static int64_t            s_last_rx_ms;
static bool               s_accept_all;   /* SNIFF: queue every frame */
/* One request at a time: the poll task and the web probe share the bus and the RX queue. */
static SemaphoreHandle_t  s_diag_lock;

static inline int64_t now_ms(void)
{
    return esp_timer_get_time() / 1000;
}

/* ------------------------------------------------------------------ TWAI */

static bool on_rx_done(twai_node_handle_t h, const twai_rx_done_event_data_t *e, void *ctx)
{
    can_msg_t m = {0};
    twai_frame_t f = { .buffer = m.d, .buffer_len = sizeof(m.d) };
    BaseType_t woken = pdFALSE;

    if (twai_node_receive_from_isr(h, &f) != ESP_OK || f.header.ide) {
        return false;
    }
    m.id = f.header.id;
    m.len = MIN(f.header.dlc, 8);
    if (!s_accept_all && m.id < 0x700) {
        return false;   /* only diagnostic responses are needed */
    }
    xQueueSendFromISR(s_rxq, &m, &woken);
    return woken == pdTRUE;
}

static bool on_tx_done(twai_node_handle_t h, const twai_tx_done_event_data_t *e, void *ctx)
{
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(s_tx_done, &woken);
    return woken == pdTRUE;
}

static bool on_state_change(twai_node_handle_t h, const twai_state_change_event_data_t *e, void *ctx)
{
    if (e->new_sta == TWAI_ERROR_BUS_OFF) {
        s_bus_off = true;
    }
    return false;
}

static esp_err_t can_init(bool listen_only)
{
    if (s_node) {
        return ESP_OK;      /* already up (deep sleep probe) */
    }
    s_rxq = xQueueCreate(64, sizeof(can_msg_t));
    s_diag_lock = xSemaphoreCreateMutex();
    s_tx_done = xSemaphoreCreateBinary();
    xSemaphoreGive(s_tx_done);

    twai_onchip_node_config_t cfg = {
        .io_cfg = {
            .tx = CONFIG_HUD_CAN_TX_GPIO,
            .rx = CONFIG_HUD_CAN_RX_GPIO,
            .quanta_clk_out = -1,
            .bus_off_indicator = -1,
        },
        .bit_timing.bitrate = CONFIG_HUD_CAN_BITRATE,
        .fail_retry_cnt = 3,
        .tx_queue_depth = 4,
        .flags.enable_listen_only = listen_only,
    };
    esp_err_t err = twai_new_node_onchip(&cfg, &s_node);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "twai_new_node_onchip: %s", esp_err_to_name(err));
        return err;
    }
    twai_event_callbacks_t cbs = {
        .on_rx_done = on_rx_done,
        .on_tx_done = on_tx_done,
        .on_state_change = on_state_change,
    };
    ESP_ERROR_CHECK(twai_node_register_event_callbacks(s_node, &cbs, NULL));
    ESP_ERROR_CHECK(twai_node_enable(s_node));
    ESP_LOGI(TAG, "TWAI up: TX=%d RX=%d %d bit/s%s", CONFIG_HUD_CAN_TX_GPIO,
             CONFIG_HUD_CAN_RX_GPIO, CONFIG_HUD_CAN_BITRATE, listen_only ? " (listen only)" : "");
    return ESP_OK;
}

static esp_err_t can_send(uint32_t id, const uint8_t d[8])
{
    /* Wait for the previous frame. Without a car (no ACK) this times out. */
    xSemaphoreTake(s_tx_done, pdMS_TO_TICKS(50));
    memcpy(s_tx_buf, d, 8);
    memset(&s_tx_frame, 0, sizeof(s_tx_frame));
    s_tx_frame.header.id = id;
    s_tx_frame.header.dlc = 8;
    s_tx_frame.buffer = s_tx_buf;
    s_tx_frame.buffer_len = 8;
    esp_err_t err = twai_node_transmit(s_node, &s_tx_frame, 20);
    if (err != ESP_OK) {
        xSemaphoreGive(s_tx_done);
    }
    return err;
}

static void check_bus_off(void)
{
    if (s_bus_off) {
        ESP_LOGW(TAG, "bus off, recovering");
        s_bus_off = false;
        twai_node_recover(s_node);
        vTaskDelay(pdMS_TO_TICKS(200));
        xSemaphoreGive(s_tx_done);
    }
}

/* --------------------------------------------------------------- ISO-TP */

/* Receive one ISO-TP message from rsp_id. Sends flow control to req_id.
 * Returns payload length or -1 on timeout. */
static int isotp_recv(uint32_t req_id, uint32_t rsp_id, uint8_t *out, int out_max, int timeout_ms)
{
    int64_t deadline = now_ms() + timeout_ms;
    int total = -1, got = 0;
    uint8_t next_seq = 1;
    can_msg_t m;

    for (;;) {
        int64_t left = deadline - now_ms();
        if (left <= 0 || xQueueReceive(s_rxq, &m, pdMS_TO_TICKS(left)) != pdTRUE) {
            return -1;
        }
        if (m.id != rsp_id || m.len < 2) {
            continue;
        }

        switch (m.d[0] >> 4) {
        case 0: { /* single frame */
            int n = m.d[0] & 0x0F;
            if (n == 0 || n > m.len - 1) {
                continue;
            }
            n = MIN(n, out_max);
            memcpy(out, &m.d[1], n);
            return n;
        }
        case 1: { /* first frame */
            total = ((m.d[0] & 0x0F) << 8) | m.d[1];
            for (got = 0; got < 6 && got < total; got++) {
                if (got < out_max) {
                    out[got] = m.d[2 + got];
                }
            }
            next_seq = 1;
            const uint8_t fc[8] = {0x30, 0x00, 0x00, ISOTP_PAD, ISOTP_PAD, ISOTP_PAD, ISOTP_PAD, ISOTP_PAD};
            can_send(req_id, fc);
            deadline = now_ms() + timeout_ms;
            break;
        }
        case 2: /* consecutive frame */
            if (total < 0 || (m.d[0] & 0x0F) != (next_seq & 0x0F)) {
                return -1;
            }
            next_seq++;
            for (int i = 1; i < m.len && got < total; i++, got++) {
                if (got < out_max) {
                    out[got] = m.d[i];
                }
            }
            if (got >= total) {
                return MIN(total, out_max);
            }
            deadline = now_ms() + timeout_ms;
            break;
        default:
            break;
        }
    }
}

/* Send a request (max 7 bytes, single frame) and wait for the answer.
 * Handles "response pending" (7F xx 78). */
static int diag_request_unlocked(uint32_t req_id, uint32_t rsp_id, const uint8_t *req, int req_len,
                                 uint8_t *rsp, int rsp_max, int timeout_ms)
{
    uint8_t f[8];
    memset(f, ISOTP_PAD, sizeof(f));
    f[0] = req_len;
    memcpy(&f[1], req, req_len);

    can_msg_t junk;
    while (xQueueReceive(s_rxq, &junk, 0) == pdTRUE) {
        /* drop late answers to earlier requests */
    }
    check_bus_off();
    if (can_send(req_id, f) != ESP_OK) {
        return -1;
    }
    for (int i = 0; i < 10; i++) {
        int n = isotp_recv(req_id, rsp_id, rsp, rsp_max, timeout_ms);
        if (n >= 3 && rsp[0] == 0x7F && rsp[2] == 0x78) {
            continue;
        }
        /* The link counts as up only on a real (positive) answer. A half-awake ECU after
         * ignition off can keep sending negative or "pending" replies; counting those kept
         * the HUD polling, and the car awake, for 7 hours (SD logs D0009, D0013). */
        if (n >= 1 && rsp[0] == (uint8_t)(req[0] + 0x40)) {
            s_last_rx_ms = now_ms();
        }
        return n;
    }
    return -1;
}

static int diag_request(uint32_t req_id, uint32_t rsp_id, const uint8_t *req, int req_len,
                        uint8_t *rsp, int rsp_max, int timeout_ms)
{
    if (!s_diag_lock || xSemaphoreTake(s_diag_lock, pdMS_TO_TICKS(2000)) != pdTRUE) {
        return -1;
    }
    int n = diag_request_unlocked(req_id, rsp_id, req, req_len, rsp, rsp_max, timeout_ms);
    xSemaphoreGive(s_diag_lock);
    return n;
}

int obd_diag(uint16_t req_id, uint16_t rsp_id, const uint8_t *req, int req_len,
             uint8_t *rsp, int rsp_max, int timeout_ms)
{
    if (!s_node || s_accept_all || req_len < 1 || req_len > 7) {
        return -2;
    }
    /* Read-only services only: OBD current data, vehicle info, read by local id / by DID. */
    switch (req[0]) {
    case 0x01: case 0x09: case 0x21: case 0x22:
        break;
    default:
        return -3;
    }
    return diag_request(req_id, rsp_id, req, req_len, rsp, rsp_max, timeout_ms);
}

/* ---------------------------------------------------------- OBD Mode 01 */

static uint8_t s_supported[32];   /* bit per PID 0x00..0xFF */

static bool pid_supported(uint8_t pid)
{
    return s_supported[pid >> 3] & (0x80 >> (pid & 7));
}

static int obd_pid(uint8_t pid, uint8_t *data, int max)
{
    const uint8_t req[2] = {0x01, pid};
    uint8_t rsp[16];
    int n = diag_request(CONFIG_HUD_ECM_REQ_ID, CONFIG_HUD_ECM_RSP_ID, req, 2, rsp, sizeof(rsp),
                         CONFIG_HUD_OBD_TIMEOUT_MS);
    if (n < 3 || rsp[0] != 0x41 || rsp[1] != pid) {
        return -1;
    }
    n = MIN(n - 2, max);
    memcpy(data, &rsp[2], n);
    return n;
}

static bool discover_pids(void)
{
    memset(s_supported, 0, sizeof(s_supported));
    for (int base = 0x00; base <= 0xE0; base += 0x20) {
        if (base != 0 && !pid_supported(base)) {
            break;
        }
        uint8_t d[4];
        if (obd_pid(base, d, 4) != 4) {
            if (base == 0) {
                return false;
            }
            break;
        }
        for (int i = 0; i < 32; i++) {
            if (d[i / 8] & (0x80 >> (i % 8))) {
                int pid = base + 1 + i;
                s_supported[pid >> 3] |= 0x80 >> (pid & 7);
            }
        }
    }
    ESP_LOGI(TAG, "PIDs: RPM %d, speed %d, MAP 0B %d, MAP 87 %d, baro %d",
             pid_supported(0x0C), pid_supported(0x0D), pid_supported(0x0B),
             pid_supported(0x87), pid_supported(0x33));
    return true;
}

static bool poll_rpm(void)
{
    uint8_t d[2];
    if (obd_pid(0x0C, d, 2) != 2) {
        return false;
    }
    vs_set_rpm(((d[0] << 8) | d[1]) / 4);
    return true;
}

static void poll_speed(void)
{
    uint8_t d[1];
    if (obd_pid(0x0D, d, 1) == 1) {
        vs_set_speed(d[0] * cfg()->speed_scale / 100);
    }
}

static void poll_map(void)
{
    uint8_t d[5];
    /* PID 0x87 has 1/32 kPa resolution and no 255 kPa limit. Prefer it. */
    if (pid_supported(0x87) && obd_pid(0x87, d, 5) == 5 && (d[0] & 0x01)) {
        vs_set_map(((d[1] << 8) | d[2]) / 32.0f);
    } else if (obd_pid(0x0B, d, 1) == 1) {
        vs_set_map(d[0]);
    }
}

static void poll_baro(void)
{
    uint8_t d[1];
    if (pid_supported(0x33) && obd_pid(0x33, d, 1) == 1 && d[0] > 50) {
        vs_set_baro(d[0]);
    }
}

/* UDS 0x22 ReadDataByIdentifier. Copies the data after the DID into out.
 * Returns its length, or -1 when there is no positive answer. */
static int uds_read(uint16_t req_id, uint16_t rsp_id, uint16_t did, uint8_t *out, int out_max)
{
    const uint8_t req[3] = {0x22, did >> 8, did & 0xFF};
    uint8_t rsp[264];       /* E091 (oil temperature, neutral switch) is about 250 bytes */
    int n = diag_request(req_id, rsp_id, req, 3, rsp, sizeof(rsp), CONFIG_HUD_OBD_TIMEOUT_MS);
    if (n <= 3 || rsp[0] != 0x62 || rsp[1] != (did >> 8) || rsp[2] != (did & 0xFF)) {
        return -1;
    }
    n = MIN(n - 3, out_max);
    memcpy(out, &rsp[3], n);
    return n;
}

/* CN7 N (6MT): gear the ECU works out from speed and rpm, ECM block E011 byte 13
 * (0 = none: standing, clutch in or neutral; 1..6). Byte 14 carries the same value.
 * It is not the lever: with the engine off it stays 0 in any gear. */
#define GEAR_DID   0xE011
#define GEAR_BYTE  13

static void poll_gear(void)
{
    static int fails;
    uint8_t data[60];
    const int n = uds_read(CONFIG_HUD_ECM_REQ_ID, CONFIG_HUD_ECM_RSP_ID, GEAR_DID, data, sizeof(data));
    if (n > GEAR_BYTE && data[GEAR_BYTE] <= 6) {
        fails = 0;
        vs_set_gear(data[GEAR_BYTE]);
    } else if (++fails >= 3) {
        vs_set_gear(-1);
    }
}

static void poll_turn(void)
{
    static int64_t left_until, right_until;
    static int left_run, right_run;     /* consecutive ON samples */
    const hud_config_t *c = cfg();
    uint8_t data[60];
    int dlen = uds_read(c->turn_req_id, c->turn_rsp_id, c->turn_did, data, sizeof(data));
    int64_t t = now_ms();
    if (dlen > 0) {
        const bool l = c->turn_l_byte < dlen && (data[c->turn_l_byte] & c->turn_l_mask);
        const bool r = c->turn_r_byte < dlen && (data[c->turn_r_byte] & c->turn_r_mask);
        left_run = l ? left_run + 1 : 0;
        right_run = r ? right_run + 1 : 0;
        /* Two ON samples in a row: a single stray bit (seen on CN7 N B301) does not light
         * the arrow. Costs one poll period, about 60 ms. */
        if (left_run >= 2) {
            left_until = t + c->turn_hold_ms;
        }
        if (right_run >= 2) {
            right_until = t + c->turn_hold_ms;
        }
        /* CN7 N: the light switch is in the same reply (B303 byte 4). */
        if (c->lamp_did == c->turn_did && c->lamp_req_id == c->turn_req_id && c->lamp_byte < dlen) {
            vs_set_light_sw(data[c->lamp_byte]);
        }
    }
    /* Keep the state for a short time after the last ON sample (blinking lamp signals). */
    vs_set_turn(t < left_until, t < right_until);
}

/* Day/night for the display brightness. Lamp: one bit. Sensor: a value with two
 * thresholds, so it does not flicker around a single switching point. */
#define SENS_HOLD_MS 3000
static void poll_dimming(void)
{
    static bool night;
    const hud_config_t *c = cfg();
    uint8_t data[60];

    if (c->dim_source == DIM_LAMP) {
        int dlen = uds_read(c->lamp_req_id, c->lamp_rsp_id, c->lamp_did, data, sizeof(data));
        if (dlen > c->lamp_byte) {
            vs_set_light_sw(data[c->lamp_byte]);
            night = (data[c->lamp_byte] & c->lamp_mask) != 0;
            vs_set_night(true, night, -1);
        }
    } else if (c->dim_source == DIM_SENSOR) {
        int dlen = uds_read(c->sens_req_id, c->sens_rsp_id, c->sens_did, data, sizeof(data));
        if (dlen >= c->sens_byte + c->sens_len) {
            const uint8_t *p = &data[c->sens_byte];
            int v = c->sens_len == 2 ? (p[0] << 8) | p[1] : p[0];
            bool dark = c->sens_invert ? v >= c->sens_dark : v <= c->sens_dark;
            bool light = c->sens_invert ? v <= c->sens_light : v >= c->sens_light;
            /* Switch only after the new state has held SENS_HOLD_MS: a bridge or a tree
             * shadow does not dim the screen, a tunnel does. The first reading sets it at once. */
            static bool known;
            static int64_t want_since;
            const bool want = dark ? true : (light ? false : night);
            if (!known || want == night) {
                night = want;
                known = true;
                want_since = now_ms();
            } else if (now_ms() - want_since >= SENS_HOLD_MS) {
                night = want;
            }
            vs_set_night(true, night, v);
        }
    }
}

static void log_gear_ratio(void)
{
    static int64_t next;
    if (now_ms() < next) {
        return;
    }
    next = now_ms() + 1000;
    vehicle_state_t s;
    vs_get(&s);
    if (s.rpm > 800 && s.speed_kmh > 5) {
        ESP_LOGI(TAG, "rpm %d speed %d -> km/h per 1000 rpm = %.2f", s.rpm, s.speed_kmh,
                 s.speed_kmh * 1000.0f / s.rpm);
    }
}

/* Second-page values: one standard PID per call, round robin over the values that are due.
 * Slow temperatures and fuel level need not be read often; exhaust (catalyst) and the
 * engine values are read every turn. */
static const struct { uint8_t pid, len, idx; uint16_t period_ms; } EXT_PIDS[] = {
    {0x05, 1, VS_X_COOLANT,  3000}, {0x0F, 1, VS_X_INTAKE,   3000},
    {0x46, 1, VS_X_AMBIENT,  3000}, {0x2F, 1, VS_X_FUEL,     3000},
    {0x42, 2, VS_X_BATTERY,  1000}, {0x3C, 2, VS_X_CATALYST,  500},
    {0x04, 1, VS_X_LOAD,        0}, {0x11, 1, VS_X_THROTTLE,    0},
    {0x0E, 1, VS_X_TIMING,      0}, {0x06, 1, VS_X_STFT,        0},
    {0x07, 1, VS_X_LTFT,        0}, {0x59, 2, VS_X_RAIL,        0},
    {0x49, 1, VS_X_PEDAL,       0}, {0x34, 2, VS_X_AFR,         0},
    {0x44, 2, VS_X_AFR_TGT,     0},
};
#define EXT_COUNT (sizeof(EXT_PIDS) / sizeof(EXT_PIDS[0]))

static float ext_decode(uint8_t pid, const uint8_t *d)
{
    const int a = d[0], ab = d[0] * 256 + d[1];
    switch (pid) {
    case 0x05: case 0x0F: case 0x46: return a - 40;
    case 0x3C: return ab / 10.0f - 40;
    case 0x42: return ab / 1000.0f;
    case 0x2F: case 0x04: case 0x11: return a * 100.0f / 255;
    case 0x0E: return a / 2.0f - 64;
    case 0x06: case 0x07: return a * 100.0f / 128 - 100;
    case 0x59: return ab * 10 / 1000.0f;                 /* kPa x 10 -> MPa */
    case 0x49: return a * 100.0f / 255;
    case 0x34: case 0x44: return ab * 2.0f / 65536 * 14.7f;  /* lambda -> AFR */
    default: return 0;
    }
}

static int64_t s_ext_next[sizeof(EXT_PIDS) / sizeof(EXT_PIDS[0])];  /* due time, ms */
static volatile bool s_list_mode;   /* page 2 shown: list values first */

void obd_set_list_mode(bool on)
{
    s_list_mode = on;
}

/* CN7 N, ECM block E091 (checked against the cluster on 2026-12-11):
 *   byte 123: engine oil temperature, value - 40 = C (30 C cold, about 68 C warm)
 *   bytes 141-142, little-endian, x 0.05 = C: an ECU temperature model, shown as "TURBO T".
 *     Rises like the catalyst value (corr 0.97) but cools 4-5 times slower (2 C/s at most),
 *     so it is a heavy part (turbine housing or manifold), not the exhaust gas.
 *   byte 241 bit 7: first thought to be the neutral switch; it is not (see poll_e091). */
#define E091_DID        0xE091
#define OIL_BYTE        123
#define EGT_BYTE        141
#define NEUTRAL_BYTE    241
#define NEUTRAL_INGEAR  0x80
#define USE_NEUTRAL_BIT 0
/* E091 is ~245 bytes (35+ ISO-TP frames) and blocks RPM while it streams. Oil and TURBO T
 * change slowly: once a second on page 2, every 3 s elsewhere (gauge page does not show them).
 * Go back to 300 ms on the gauge page only if a real neutral bit is found here. */
#define E091_PERIOD_LIST 1000
#define E091_PERIOD      3000

static void poll_e091(void)
{
    static int64_t due;
    static int fails, last_in_gear = -1;
    const int64_t t = now_ms();
    if (t < due) {
        return;
    }
    uint8_t d[NEUTRAL_BYTE + 4];
    const int n = uds_read(CONFIG_HUD_ECM_REQ_ID, CONFIG_HUD_ECM_RSP_ID, E091_DID, d, sizeof(d));
    if (n > OIL_BYTE) {
        fails = 0;
        vs_set_ext(VS_X_OIL, true, (float)d[OIL_BYTE] - 40.0f);
        if (n > EGT_BYTE + 1) {
            vs_set_ext(VS_X_EGT, true, (float)(d[EGT_BYTE] | d[EGT_BYTE + 1] << 8) * 0.05f);
        }
    } else if (++fails >= 3) {
        vs_set_ext(VS_X_OIL, false, 0);
        vs_set_ext(VS_X_EGT, false, 0);
        vs_set_in_gear(-1);
        last_in_gear = -1;
    }
    /* 2026-12-11 evening: byte 241 bit 7 flips every 0.2-1 s at standstill whatever the lever
     * does, and the low bits drift: it is not a neutral switch. Not used until one is found. */
    if (USE_NEUTRAL_BIT && n > NEUTRAL_BYTE) {
        /* Two equal answers in a row: the switch flickers while the lever passes the gate. */
        const int in_gear = (d[NEUTRAL_BYTE] & NEUTRAL_INGEAR) ? 1 : 0;
        if (in_gear == last_in_gear) {
            vs_set_in_gear(in_gear);
        }
        last_in_gear = in_gear;
    }
    due = t + (fails >= 3 ? 10000 : (s_list_mode ? E091_PERIOD_LIST : E091_PERIOD));
}

/* Reads the next value that is due. Returns false when none is due. */
static bool poll_ext(void)
{
    static size_t next;
    const int64_t t = now_ms();
    for (size_t tries = 0; tries < EXT_COUNT; tries++) {
        const size_t i = next;
        next = (next + 1) % EXT_COUNT;
        if (t < s_ext_next[i]) {
            continue;
        }
        if (!pid_supported(EXT_PIDS[i].pid)) {
            vs_set_ext(EXT_PIDS[i].idx, false, 0);
            s_ext_next[i] = t + 10000;
            continue;       /* skip PIDs this ECU does not have */
        }
        uint8_t d[2];
        const bool ok = obd_pid(EXT_PIDS[i].pid, d, 2) >= EXT_PIDS[i].len;
        vs_set_ext(EXT_PIDS[i].idx, ok, ok ? ext_decode(EXT_PIDS[i].pid, d) : 0);
        s_ext_next[i] = t + EXT_PIDS[i].period_ms;
        return true;
    }
    return false;
}

/* ------------------------------------------------------------- page 4 */

/* Page 4 ("LAB"): values the main pages do not show, and ECU bytes whose meaning is not
 * known yet, so the driver can watch them and guess. Read-only, round robin, one source
 * per call. A source is one request; every item that uses it is filled from the answer. */
enum { LAB_PID, LAB_U8, LAB_U16BE, LAB_U24BE };
typedef struct { uint16_t req, rsp, did, period_ms; } lab_src_t;
typedef struct { const char *name; uint8_t src, kind, byte; float scale, offset; const char *fmt; } lab_item_t;

#define ECM CONFIG_HUD_ECM_REQ_ID, CONFIG_HUD_ECM_RSP_ID
static const lab_src_t LAB_SRC[] = {
    /* 0..10: UDS blocks */
    {ECM, 0xE011, 1000}, {ECM, 0xE020, 1000}, {ECM, 0xE01C, 1000}, {ECM, 0xE001, 1000},
    {ECM, 0xE019, 1000}, {ECM, 0xE092, 1000}, {ECM, 0xE0F2, 1000}, {ECM, 0xE023, 500},
    {ECM, 0xE091, 1000}, {0x7A0, 0x7A8, 0xC00B, 3000}, {0x7A6, 0x7AE, 0xB302, 1000},
    /* 11..: mode 01 PIDs (req 0 = OBD PID, did = PID) */
    {0, 0, 0x43, 500}, {0, 0, 0x45, 500}, {0, 0, 0x47, 500}, {0, 0, 0x4C, 500},
    {0, 0, 0x2E, 1000}, {0, 0, 0x32, 1000}, {0, 0, 0x3E, 1000}, {0, 0, 0x55, 1000},
    {0, 0, 0x56, 1000}, {0, 0, 0x1F, 1000}, {0, 0, 0x31, 5000}, {0, 0, 0x33, 5000},
    /* 23: cluster B002, bytes 6-8 = odometer km (format from the HKMC EV PID lists;
     * 159780 km on 2026-12-11, owner: "over 150 000") */
    {0x7C6, 0x7CE, 0xB002, 5000},
};
#undef ECM
#define LAB_NSRC (sizeof(LAB_SRC) / sizeof(LAB_SRC[0]))

static const lab_item_t LAB_ITEMS[] = {
    /* column 1: standard values with a known meaning */
    {"ABS LOAD", 11, LAB_PID, 0, 1, 0, "%.0f"},
    {"REL THR",  12, LAB_PID, 0, 1, 0, "%.0f"},
    {"THR B",    13, LAB_PID, 0, 1, 0, "%.0f"},
    {"CMD THR",  14, LAB_PID, 0, 1, 0, "%.0f"},
    {"PURGE",    15, LAB_PID, 0, 1, 0, "%.0f"},
    {"EVAP Pa",  16, LAB_PID, 0, 1, 0, "%.0f"},
    {"CAT 2",    17, LAB_PID, 0, 1, 0, "%.0f"},
    {"O2 STRIM", 18, LAB_PID, 0, 1, 0, "%.1f"},
    {"O2 LTRIM", 19, LAB_PID, 0, 1, 0, "%.1f"},
    {"RUN s",    20, LAB_PID, 0, 1, 0, "%.0f"},
    {"CLR km",   21, LAB_PID, 0, 1, 0, "%.0f"},
    {"BARO",     22, LAB_PID, 0, 1, 0, "%.0f"},
    {"ODO km", 23, LAB_U24BE, 6, 1, 0, "%.0f"},
    /* column 2: tyres (BCM C00B, wheel order unknown), light sensor, temperature-like bytes */
    {"TP 1 psi", 9, LAB_U8,  4, 0.2f, 0, "%.1f"},
    {"TP 2 psi", 9, LAB_U8,  9, 0.2f, 0, "%.1f"},
    {"TP 3 psi", 9, LAB_U8, 14, 0.2f, 0, "%.1f"},
    {"TP 4 psi", 9, LAB_U8, 19, 0.2f, 0, "%.1f"},
    {"TT 1 C",   9, LAB_U8,  5, 1, -50, "%.0f"},
    {"TT 2 C",   9, LAB_U8, 10, 1, -50, "%.0f"},
    {"TT 3 C",   9, LAB_U8, 15, 1, -50, "%.0f"},
    {"TT 4 C",   9, LAB_U8, 20, 1, -50, "%.0f"},
    {"LIGHT",   10, LAB_U8,  5, 1, 0, "%.0f"},
    {"E011:38", 0, LAB_U8, 38, 1, -40, "%.0f"},
    {"E020:62", 1, LAB_U8, 62, 1, -40, "%.0f"},
    {"E01C:46", 2, LAB_U8, 46, 1, -40, "%.0f"},
    /* column 3: unknown bytes, raw */
    {"E001:34", 3, LAB_U8, 34, 1, 0, "%.0f"},
    {"E019:7",  4, LAB_U8,  7, 1, 0, "%.0f"},
    {"E092:65", 5, LAB_U8, 65, 1, 0, "%.0f"},
    {"E092:34", 5, LAB_U8, 34, 1, 0, "%.0f"},
    {"E0F2:6",  6, LAB_U8,  6, 1, 0, "%.0f"},
    {"E091:7",  8, LAB_U8,  7, 1, 0, "%.0f"},
    {"E091:120", 8, LAB_U8, 120, 1, 0, "%.0f"},
    {"E091:122", 8, LAB_U8, 122, 1, 0, "%.0f"},
    {"E023:24", 7, LAB_U16BE, 24, 1, 0, "%.0f"},
    {"E023:26", 7, LAB_U16BE, 26, 1, 0, "%.0f"},
    {"E023:28", 7, LAB_U16BE, 28, 1, 0, "%.0f"},
    {"E023:30", 7, LAB_U16BE, 30, 1, 0, "%.0f"},
};
#define LAB_N (sizeof(LAB_ITEMS) / sizeof(LAB_ITEMS[0]))

static float s_lab_val[LAB_N];
static volatile bool s_lab_ok[LAB_N];
static int64_t s_lab_due[LAB_NSRC];
static volatile bool s_lab_mode;

void obd_set_lab_mode(bool on)
{
    s_lab_mode = on;
}

int obd_lab_count(void)
{
    return LAB_N;
}

const char *obd_lab_name(int i)
{
    return LAB_ITEMS[i].name;
}

bool obd_lab_text(int i, char *buf, int len)
{
    if (i < 0 || i >= (int)LAB_N || !s_lab_ok[i]) {
        return false;
    }
    snprintf(buf, len, LAB_ITEMS[i].fmt, s_lab_val[i]);
    return true;
}

static void lab_clear(void)
{
    for (size_t i = 0; i < LAB_N; i++) {
        s_lab_ok[i] = false;
    }
}

static float lab_pid_decode(uint8_t pid, const uint8_t *d)
{
    const int a = d[0], ab = d[0] * 256 + d[1];
    switch (pid) {
    case 0x43: return ab * 100.0f / 255;
    case 0x45: case 0x47: case 0x4C: case 0x2E: return a * 100.0f / 255;
    case 0x32: return (int16_t)ab / 4.0f;
    case 0x3E: return ab / 10.0f - 40;
    case 0x55: case 0x56: return a * 100.0f / 128 - 100;
    case 0x1F: case 0x31: return ab;
    case 0x33: return a;
    default: return 0;
    }
}

static void poll_lab(void)
{
    static size_t next;
    const int64_t t = now_ms();
    for (size_t tries = 0; tries < LAB_NSRC; tries++) {
        const size_t s = next;
        next = (next + 1) % LAB_NSRC;
        if (t < s_lab_due[s]) {
            continue;
        }
        const lab_src_t *src = &LAB_SRC[s];
        uint8_t d[128];
        int n;
        if (src->req == 0) {
            n = pid_supported(src->did) ? obd_pid(src->did, d, 4) : -1;
        } else {
            n = uds_read(src->req, src->rsp, src->did, d, sizeof(d));
        }
        s_lab_due[s] = t + (n > 0 ? src->period_ms : 5000);
        for (size_t i = 0; i < LAB_N; i++) {
            const lab_item_t *it = &LAB_ITEMS[i];
            if (it->src != s) {
                continue;
            }
            float v;
            bool ok = true;
            if (it->kind == LAB_PID) {
                ok = n >= 1;
                v = ok ? lab_pid_decode(src->did, d) : 0;
            } else if (it->kind == LAB_U24BE) {
                ok = n > it->byte + 2;
                v = ok ? (float)(d[it->byte] << 16 | d[it->byte + 1] << 8 | d[it->byte + 2]) : 0;
            } else if (it->kind == LAB_U16BE) {
                ok = n > it->byte + 1;
                v = ok ? (d[it->byte] << 8 | d[it->byte + 1]) : 0;
            } else {
                ok = n > it->byte;
                v = ok ? d[it->byte] : 0;
            }
            s_lab_val[i] = v * it->scale + it->offset;
            s_lab_ok[i] = ok;
        }
        return;
    }
}

/* ------------------------------------------------------- raw byte pages */

/* Raw pages and the block browser: whole blocks read round robin, only the blocks the
 * page on screen needs (bit mask over RAW_BLOCKS). The UI reads single bytes. */
#include "raw_items.h"
static uint8_t s_blk[RAW_NBLOCKS][256];
static volatile int16_t s_blk_len[RAW_NBLOCKS];     /* 0 unknown, -1 no answer */
static volatile uint64_t s_raw_want;
static volatile uint32_t s_blk_reads[RAW_NBLOCKS];  /* answers so far, for the rate shown */

void obd_raw_want(uint64_t mask)
{
    s_raw_want = mask;
}

int obd_raw_len(int blk)
{
    return (blk >= 0 && blk < (int)RAW_NBLOCKS) ? s_blk_len[blk] : 0;
}

int obd_raw_byte(int blk, int byte)
{
    if (blk < 0 || blk >= (int)RAW_NBLOCKS || byte < 0 || byte >= s_blk_len[blk]) {
        return -1;
    }
    return s_blk[blk][byte];
}

uint32_t obd_raw_reads(int blk)
{
    return (blk >= 0 && blk < (int)RAW_NBLOCKS) ? s_blk_reads[blk] : 0;
}

static void raw_clear(void)
{
    for (size_t i = 0; i < RAW_NBLOCKS; i++) {
        s_blk_len[i] = 0;
    }
}

static void poll_raw(void)
{
    static size_t next;
    const uint64_t want = s_raw_want;
    for (size_t tries = 0; tries < RAW_NBLOCKS; tries++) {
        const size_t b = next;
        next = (next + 1) % RAW_NBLOCKS;
        if (!(want & (1ULL << b))) {
            continue;
        }
        uint8_t d[256];
        const int n = uds_read(RAW_BLOCKS[b].req, RAW_BLOCKS[b].rsp, RAW_BLOCKS[b].did, d, sizeof(d));
        if (n > 0) {
            memcpy(s_blk[b], d, n);
            s_blk_reads[b]++;
        }
        s_blk_len[b] = n > 0 ? n : -1;
        return;
    }
}

static void obd_task(void *arg)
{
    bool have_pids = false;
    uint32_t tick = 0;

    for (;;) {
        if (!have_pids) {
            have_pids = discover_pids();
            if (!have_pids) {
                vs_set_link(false);
                /* ECU silent (ignition off). Once it has been silent as long as the screen-off
                 * time, ask only every sleep_probe_s: every request can wake sleeping modules. */
                const hud_config_t *c = cfg();
                const bool asleep = c->screen_off_s > 0 &&
                                    now_ms() - s_last_rx_ms > (int64_t)c->screen_off_s * 1000;
                vTaskDelay(pdMS_TO_TICKS(asleep ? c->sleep_probe_s * 1000 : 1000));
                continue;
            }
            poll_baro();
        }

        if (s_raw_want) {
            /* Raw pages: the blocks on screen, plus enough of the rest for link and lamps. */
            if (tick % 4 == 0) {
                poll_rpm();
            }
            if (tick % 8 == 2) {
                poll_speed();
            }
            if (cfg()->turn_enable && tick % 8 == 6) {
                poll_turn();
            }
            if (cfg()->dim_source != DIM_MANUAL && tick % 16 == 8) {
                poll_dimming();
            }
            poll_raw();
        } else if (s_lab_mode) {
            /* Page 4: the lab values, plus enough of the rest to keep the link and lamps. */
            if (tick % 4 == 0) {
                poll_rpm();
            }
            if (tick % 8 == 2) {
                poll_speed();
            }
            if (cfg()->turn_enable && tick % 8 == 6) {
                poll_turn();
            }
            if (cfg()->dim_source != DIM_MANUAL && tick % 16 == 8) {
                poll_dimming();
            }
            poll_lab();
        } else if (s_list_mode) {
            /* Page 2: the RPM gauge is hidden. List values first; RPM, boost and the
             * rest less often (boost is on the list, RPM keeps the link check). */
            if (tick % 4 == 0) {
                poll_rpm();
            }
            if (tick % 2 == 1) {
                poll_map();
            }
            if (tick % 8 == 2) {
                poll_speed();
            }
            if (cfg()->turn_enable && tick % 8 == 6) {
                poll_turn();
            }
            if (cfg()->dim_source != DIM_MANUAL && tick % 16 == 8) {
                poll_dimming();
            }
            if (tick % 500 == 499) {
                poll_baro();
            } else {
                poll_e091();
                poll_ext();
            }
        } else {
            poll_rpm();
            poll_map();
            if (tick % 2 == 0) {
                poll_speed();
            }
            if (tick % 3 == 1) {
                poll_gear();        /* about every 100 ms */
            }
            poll_e091();            /* oil and TURBO T, every 3 s here */
            if (cfg()->turn_enable && tick % 2 == 1) {
                poll_turn();
            }
            if (cfg()->dim_source != DIM_MANUAL && tick % 16 == 8) {
                poll_dimming();     /* lamps and ambient light change slowly */
            }
            if (tick % 500 == 499) {
                poll_baro();
            } else if (tick % 3 == 2) {
                poll_ext();         /* fast values about once a second, slow ones every 3 s */
            }
        }
        tick++;

        bool link = (now_ms() - s_last_rx_ms) < LINK_LOST_MS;
        vs_set_link(link);
        if (!link) {
            vs_set_rpm(-1);
            vs_set_speed(-1);
            vs_set_map(-1.0f);
            vs_clear_ext();
            lab_clear();
            raw_clear();
            vs_set_in_gear(-1);
            have_pids = false;   /* ECU gone (ignition off?): rediscover later */
        }
        log_gear_ratio();
        vTaskDelay(pdMS_TO_TICKS(CONFIG_HUD_POLL_GAP_MS));
    }
}

/* ---------------------------------------------------------------- SNIFF */

static void sniff_task(void *arg)
{
    can_msg_t m;
    for (;;) {
        if (xQueueReceive(s_rxq, &m, portMAX_DELAY) == pdTRUE) {
            char hex[3 * 8 + 1] = {0};
            for (int i = 0; i < m.len; i++) {
                sprintf(&hex[i * 3], "%02X ", m.d[i]);
            }
            ESP_LOGI("can", "%03lX [%d] %s", (unsigned long)m.id, m.len, hex);
        }
    }
}

/* ------------------------------------------------------------- DID scan */

#define SCAN_MAX 64
typedef struct {
    uint16_t did;
    uint8_t  len;
    uint8_t  data[48];
} scan_entry_t;

static void scan_task(void *arg)
{
    static scan_entry_t found[SCAN_MAX];
    int count = 0;
    uint8_t rsp[64];

    const hud_config_t *c = cfg();
    ESP_LOGI(TAG, "scanning DIDs %04X..%04X on %03X", c->scan_start, c->scan_end, c->scan_req_id);
    for (uint32_t did = c->scan_start; did <= c->scan_end && count < SCAN_MAX; did++) {
        const uint8_t req[3] = {0x22, did >> 8, did & 0xFF};
        int n = diag_request(c->scan_req_id, c->scan_rsp_id, req, 3, rsp, sizeof(rsp), 60);
        if (n > 3 && rsp[0] == 0x62) {
            scan_entry_t *e = &found[count++];
            e->did = did;
            e->len = MIN(n - 3, (int)sizeof(e->data));
            memcpy(e->data, &rsp[3], e->len);
            ESP_LOG_BUFFER_HEX_LEVEL("did", e->data, e->len, ESP_LOG_INFO);
            ESP_LOGI(TAG, "DID %04X answered, %d bytes", e->did, e->len);
        }
    }
    ESP_LOGI(TAG, "%d DIDs found. Now watching for changes: operate the turn signal.", count);

    for (;;) {
        for (int i = 0; i < count; i++) {
            scan_entry_t *e = &found[i];
            const uint8_t req[3] = {0x22, e->did >> 8, e->did & 0xFF};
            int n = diag_request(c->scan_req_id, c->scan_rsp_id, req, 3, rsp, sizeof(rsp), 60);
            if (n <= 3 || rsp[0] != 0x62) {
                continue;
            }
            int len = MIN(n - 3, (int)sizeof(e->data));
            for (int b = 0; b < len; b++) {
                uint8_t v = rsp[3 + b];
                if (b < e->len && v != e->data[b]) {
                    ESP_LOGI("did", "DID %04X byte %2d: %02X -> %02X (changed bits %02X)",
                           e->did, b, e->data[b], v, e->data[b] ^ v);
                }
            }
            memcpy(e->data, &rsp[3], len);
            e->len = len;
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

/* ----------------------------------------------------------------- DEMO */

static void demo_task(void *arg)
{
    float t = 0;
    vs_set_link(true);
    for (;;) {
        /* Rev up through the gears, then cruise, so every widget moves. */
        float phase = fmodf(t, 12.0f);
        int rpm = phase < 9.0f ? 1500 + (int)(fmodf(phase, 3.0f) / 3.0f * 5300.0f) : 2200;
        int speed = phase < 9.0f ? (int)(phase * 14.0f) : 126 - (int)((phase - 9.0f) * 8.0f);
        float boost = (rpm - 2500) / 30.0f;
        vs_set_rpm(rpm);
        vs_set_speed(speed);
        vs_set_map(101.3f + (boost < -60 ? -60 : boost));
        vs_set_turn(phase > 9.0f && phase < 10.5f, phase < 1.5f);
        /* Day for 12 s, night for 12 s, to show the brightness change. */
        vs_set_night(cfg()->dim_source != DIM_MANUAL, fmodf(t, 24.0f) >= 12.0f, -1);
        t += 0.03f;
        vTaskDelay(pdMS_TO_TICKS(30));
    }
}

/* ------------------------------------------------------------------ API */

const char *obd_mode_name(void)
{
    switch (config_get()->mode) {
    case HUD_MODE_DEMO:     return "DEMO";
    case HUD_MODE_SNIFF:    return "SNIFF";
    case HUD_MODE_DID_SCAN: return "DID SCAN";
    default:                return "";
    }
}

/* Deep sleep wake-up: one request to the ECU. True when it answers (ignition on). */
bool obd_probe(void)
{
    if (can_init(false) != ESP_OK) {
        return true;        /* cannot check: start normally rather than sleep forever */
    }
    uint8_t d[4];
    for (int i = 0; i < 2; i++) {
        if (obd_pid(0x00, d, 4) == 4) {
            return true;
        }
    }
    return false;
}

/* Before deep sleep: stop the TWAI controller and hold TX high (recessive), so the
 * transceiver never drives the car's bus while the chip sleeps. */
void obd_prepare_sleep(void)
{
    if (s_node) {
        twai_node_disable(s_node);
    }
    const gpio_num_t tx = CONFIG_HUD_CAN_TX_GPIO;
    gpio_reset_pin(tx);
    gpio_set_direction(tx, GPIO_MODE_OUTPUT);
    gpio_set_level(tx, 1);
    gpio_hold_en(tx);
}

void obd_start(void)
{
    switch (config_get()->mode) {
    case HUD_MODE_DEMO:
        xTaskCreate(demo_task, "demo", 3072, NULL, 5, NULL);
        break;
    case HUD_MODE_SNIFF:
        s_accept_all = true;
        if (can_init(true) == ESP_OK) {
            xTaskCreate(sniff_task, "sniff", 4096, NULL, 6, NULL);
        }
        break;
    case HUD_MODE_DID_SCAN:
        if (can_init(false) == ESP_OK) {
            xTaskCreate(scan_task, "didscan", 6144, NULL, 6, NULL);
        }
        break;
    default:
        if (can_init(false) == ESP_OK) {
            xTaskCreate(obd_task, "obd", 4096, NULL, 6, NULL);
        }
        break;
    }
}
