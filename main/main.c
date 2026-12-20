/*
 * Avante N (CN7 N) HUD
 * Board : Waveshare ESP32-P4-WIFI6-Touch-LCD-3.5 (ST7796 320x480 SPI, FT6336 touch, C6 Wi-Fi)
 * Data  : OBD2 D-CAN via an external CAN transceiver on the TWAI pins
 * Output: landscape 480x320, mirrored for windshield reflection
 *
 * Touch: tap = brightness of the current day/night profile, long press = cycle mirror/flip.
 *        While the screen is off (ECU silent: ignition off), any touch wakes it for 30 s.
 * Web  : join Wi-Fi "HUD-AvanteN", open http://192.168.4.1 (settings, log, OTA).
 */
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_lcd_panel_ops.h"
#include "esp_ota_ops.h"
#include "esp_sleep.h"
#include "driver/gpio.h"
#include "bsp/esp-bsp.h"
#include "bsp/display.h"
#include "config.h"
#include "hud_ui.h"
#include "camera.h"
#include "obd.h"
#include "sdlog.h"
#include "vehicle_state.h"
#include "weblog.h"
#include "wifi_web.h"

static const char *TAG = "hud";

static const uint8_t DAY_STEPS[]   = {40, 70, 100};
static const uint8_t NIGHT_STEPS[] = {5, 10, 20, 35, 50};
#define FADE_STEP 2.5f      /* percent per UI frame (~33 ms): about 1 s from 100 % to 25 % */
#define TOUCH_WAKE_MS 30000

static int64_t       s_last_link_ms;    /* last time the ECU answered (or boot) */
static int64_t       s_wake_until_ms;   /* touch keeps the screen on until then */
static volatile bool s_screen_on = true;

static int64_t now_ms(void)
{
    return esp_timer_get_time() / 1000;
}

#ifdef CONFIG_HUD_LCD_SWAP_XY
#define BASE_SWAP true
#else
#define BASE_SWAP false
#endif
#ifdef CONFIG_HUD_LCD_MIRROR_X
#define BASE_MX true
#else
#define BASE_MX false
#endif
#ifdef CONFIG_HUD_LCD_MIRROR_Y
#define BASE_MY true
#else
#define BASE_MY false
#endif

/* Night profile in use: dimming enabled and the car reports lamps on / dark. */
static bool display_is_night(void)
{
    vehicle_state_t s;
    vs_get(&s);
    return config_get()->dim_source != DIM_MANUAL && s.night_known && s.night;
}

/* OBD mode only: the screen goes off when the ECU has been silent for screen_off_s
 * (ignition off). It comes back when the ECU answers again or on touch. */
static bool screen_should_be_on(void)
{
    const hud_config_t *c = config_get();
    vehicle_state_t s;
    vs_get(&s);
    const int64_t now = now_ms();
    if (s.link_ok) {
        s_last_link_ms = now;
    }
    if (c->mode != HUD_MODE_OBD || c->screen_off_s == 0 || now < s_wake_until_ms) {
        return true;
    }
    return now - s_last_link_ms < (int64_t)c->screen_off_s * 1000;
}

bool app_screen_is_on(void)
{
    return s_screen_on;
}

/* Called from the LVGL task on every UI frame. The panel flips in hardware
 * (ST7796 MADCTL), so mirroring costs nothing. Brightness fades to its target.
 * Returns false while the screen is off. */
bool app_apply_display(void)
{
    static int applied_orient = -1, applied_pct = -1;
    static float level = -1.0f;
    const hud_config_t *c = config_get();

    if (c->orient != applied_orient) {
        applied_orient = c->orient;
        esp_lcd_panel_handle_t panel = bsp_display_get_panel_handle();
        const bool mx = BASE_MX ^ ((c->orient & 1) != 0);
        const bool my = BASE_MY ^ ((c->orient & 2) != 0);
        esp_lcd_panel_swap_xy(panel, BASE_SWAP);
        esp_lcd_panel_mirror(panel, mx, my);
        lv_obj_invalidate(lv_screen_active());
        ESP_LOGI(TAG, "orientation %d (mirror x=%d y=%d)", c->orient, mx, my);
    }

    const bool on = screen_should_be_on();
    if (on != s_screen_on) {
        s_screen_on = on;
        esp_lcd_panel_handle_t panel = bsp_display_get_panel_handle();
        if (on) {
            esp_lcd_panel_disp_on_off(panel, true);
            lv_obj_invalidate(lv_screen_active());
            level = 0;          /* fade in from dark */
            ESP_LOGI(TAG, "screen on");
        } else {
            bsp_display_backlight_off();
            esp_lcd_panel_disp_on_off(panel, false);
            applied_pct = 0;
            ESP_LOGI(TAG, "screen off: no ECU answer for %d s", c->screen_off_s);
        }
    }
    if (!on) {
        return false;
    }

    const float target = display_is_night() ? c->bright_night : c->bright_day;
    if (level < 0) {
        level = target;     /* first frame: no fade */
    } else if (level < target) {
        level = level + FADE_STEP > target ? target : level + FADE_STEP;
    } else if (level > target) {
        level = level - FADE_STEP < target ? target : level - FADE_STEP;
    }
    const int pct = (int)(level + 0.5f);
    if (pct != applied_pct) {
        applied_pct = pct;
        bsp_display_brightness_set(pct);
    }
    return true;
}

static uint8_t next_step(const uint8_t *steps, size_t n, uint8_t cur)
{
    for (size_t i = 0; i < n; i++) {
        if (steps[i] > cur) {
            return steps[i];
        }
    }
    return steps[0];
}

void app_on_tap(void)
{
    if (!s_screen_on) {
        s_wake_until_ms = now_ms() + TOUCH_WAKE_MS;   /* wake only, keep the brightness */
        return;
    }
    /* Change only the profile in use now: tapping at night does not touch the day level. */
    const hud_config_t *c = config_get();
    if (display_is_night()) {
        config_set_brightness(true, next_step(NIGHT_STEPS, sizeof(NIGHT_STEPS), c->bright_night));
    } else {
        config_set_brightness(false, next_step(DAY_STEPS, sizeof(DAY_STEPS), c->bright_day));
    }
}

void app_on_long_press(void)
{
    /* Only wakes the screen. Orientation is set on the web page: cycling it by long press
     * fired by accident while the unit was being handled. */
    if (!s_screen_on) {
        s_wake_until_ms = now_ms() + TOUCH_WAKE_MS;
    }
}

/* ------------------------------------------------------------ deep sleep */

#if CONFIG_HUD_DEEP_SLEEP
#define C6_RESET_GPIO 54            /* ESP32-C6 enable (esp_hosted reset pin), low = off */

/* Screen, C6 and CAN made safe, then deep sleep until the next ECU check. */
static void enter_deep_sleep(void)
{
    obd_prepare_sleep();
    const gpio_num_t hold_low[] = { BSP_LCD_BACKLIGHT, C6_RESET_GPIO };
    for (size_t i = 0; i < sizeof(hold_low) / sizeof(hold_low[0]); i++) {
        gpio_reset_pin(hold_low[i]);
        gpio_set_direction(hold_low[i], GPIO_MODE_OUTPUT);
        gpio_set_level(hold_low[i], 0);
        gpio_hold_en(hold_low[i]);
    }
    if (CONFIG_HUD_DEEP_SLEEP_PROBE_S > 0) {
        esp_sleep_enable_timer_wakeup((uint64_t)CONFIG_HUD_DEEP_SLEEP_PROBE_S * 1000000ULL);
    }
    esp_deep_sleep_start();
}

/* Goes to deep sleep after the ECU has been silent long enough (OBD mode only). */
static void deep_sleep_task(void *arg)
{
    const bool cold = (bool)(uintptr_t)arg;
    const int64_t start = now_ms();
    int64_t last_link = start;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        vehicle_state_t s;
        vs_get(&s);
        const int64_t now = now_ms();
        if (s.link_ok || config_get()->mode != HUD_MODE_OBD) {
            last_link = now;
            continue;
        }
        if (cold && now - start < CONFIG_HUD_DEEP_SLEEP_COLD_S * 1000LL) {
            continue;       /* just powered up: leave time for the web page / OTA */
        }
        if (now - last_link >= CONFIG_HUD_DEEP_SLEEP_AFTER_S * 1000LL) {
            ESP_LOGI(TAG, "no ECU answer for %d s: deep sleep (%s)", CONFIG_HUD_DEEP_SLEEP_AFTER_S,
                     CONFIG_HUD_DEEP_SLEEP_PROBE_S > 0 ? "timer check" : "wake by power cycle only");
            vTaskDelay(pdMS_TO_TICKS(100));
            if (bsp_display_lock(500)) {
                esp_lcd_panel_disp_sleep(bsp_display_get_panel_handle(), true);
                bsp_display_unlock();
            }
            enter_deep_sleep();
        }
    }
}
#endif

/* After an OTA update the new firmware runs "on trial". If it gets this far
 * and keeps running, keep it; if it crashes first, the bootloader goes back. */
static void confirm_firmware_task(void *arg)
{
    vTaskDelay(pdMS_TO_TICKS(15000));
    esp_ota_img_states_t st;
    const esp_partition_t *run = esp_ota_get_running_partition();
    if (esp_ota_get_state_partition(run, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY) {
        esp_ota_mark_app_valid_cancel_rollback();
        ESP_LOGI(TAG, "new firmware confirmed");
    }
    vTaskDelete(NULL);
}

void app_main(void)
{
    weblog_init();
    config_init();
#if CONFIG_HUD_DEEP_SLEEP
    const bool from_sleep = esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_TIMER;
    if (from_sleep) {
        /* Quick check: ECU silent -> straight back to sleep, screen and Wi-Fi stay off. */
        gpio_hold_dis(CONFIG_HUD_CAN_TX_GPIO);
        if (config_get()->mode == HUD_MODE_OBD && !obd_probe()) {
            enter_deep_sleep();
        }
        ESP_LOGI(TAG, "ECU answered: starting");
    }
    gpio_hold_dis(BSP_LCD_BACKLIGHT);
    gpio_hold_dis(C6_RESET_GPIO);
#endif
    s_last_link_ms = now_ms();      /* stay on for screen_off_s after power-up */
    vs_init();

    /* LVGL sees 480x320. For SPI panels the adapter does not rotate pixels;
     * app_apply_display() sets the panel scan direction instead. */
    bsp_display_cfg_t cfg = {
        .lv_adapter_cfg = ESP_LV_ADAPTER_DEFAULT_CONFIG(),
        .rotation = ESP_LV_ADAPTER_ROTATE_90,
        .tear_avoid_mode = ESP_LV_ADAPTER_TEAR_AVOID_MODE_NONE,
        .touch_flags = { .swap_xy = 1, .mirror_x = 0, .mirror_y = 0 },
    };
    if (bsp_display_start_with_config(&cfg) == NULL) {
        ESP_LOGE(TAG, "display start failed");
        return;
    }
    if (bsp_display_lock(1000)) {
        hud_ui_create();        /* first refresh applies orientation and brightness */
        bsp_display_unlock();
    }

    camera_start_task();
    obd_start();
    wifi_web_start();
    sdlog_start();
    xTaskCreate(confirm_firmware_task, "fwok", 3072, NULL, 2, NULL);
#if CONFIG_HUD_DEEP_SLEEP
    xTaskCreate(deep_sleep_task, "dsleep", 3072, (void *)(uintptr_t)!from_sleep, 2, NULL);
#endif
    ESP_LOGI(TAG, "running, mode: %s", obd_mode_name()[0] ? obd_mode_name() : "OBD");
}
