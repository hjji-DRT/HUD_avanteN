/*
 * Rear-mounted OV5647 (MIPI CSI) shown on page 3.
 *
 * Same camera path as Waveshare's 09_video_lcd_display example for this board:
 * esp_video (V4L2) with the ISP pipeline controller, which runs auto exposure and
 * auto white balance. Sensor 1280x960 RAW10 (2x2 binning) -> ISP -> RGB565 1280x960
 * -> PPA scale 0.375 (centre crop 1280x854) -> 480x320 RGB565, two buffers
 * -> speed/gear/RPM band blended over the bottom (PPA, cam_overlay.c) -> panel.
 *
 * The camera starts the first time page 3 opens and streams only while
 * page 3 is shown. Orientation (rotate 180 / mirror) is kept in NVS.
 */
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "esp_cache.h"
#include "nvs.h"
#include "driver/ppa.h"
#include "linux/videodev2.h"
#include "esp_video_init.h"
#include "esp_video_device.h"
#include "bsp/esp32_p4_wifi6_touch_lcd_3_5.h"
#include "esp_lv_adapter.h"
#include "camera.h"
#include "cam_overlay.h"

static const char *TAG = "cam";

#define CAM_BUFS      2
#define ALIGN         128                 /* P4 L2 cache line, needed by CSI and PPA DMA */

static int       s_fd = -1;
static uint32_t  s_cam_w, s_cam_h, s_crop_h;
static uint8_t  *s_cam[CAM_BUFS];         /* camera frames, RGB565, filled by the driver */
static size_t    s_cam_size;
static ppa_client_handle_t s_ppa;
static uint8_t  *s_out[2];                /* CAM_OUT_W x CAM_OUT_H RGB565 */
static size_t    s_out_size;
static volatile int  s_ready = -1;        /* index of the newest finished buffer */
static volatile bool s_want;              /* page 3 shown */
static volatile bool s_running;
static volatile camera_state_t s_state = CAM_OFF;
static uint8_t   s_orient;                /* 0 normal, 1 rotate 180, 2 mirror, 3 flip */
static SemaphoreHandle_t s_wake;
static uint32_t  s_frames;

/* Page 3 bypasses LVGL (as Waveshare's example does): LVGL would re-render the whole
 * 480x320 picture for every frame. The frame goes byte-swapped (the SPI panel wants
 * big-endian RGB565) through a small internal DMA stripe straight to the panel. */
#define STRIPE_LINES 40
static uint16_t *s_stripe;

/* Speed/gear/RPM band: the PPA blends the overlay (cam_overlay.c) over the bottom
 * OVL_H lines of the frame into s_band; show_frame takes those lines from s_band. */
#define BAND_Y (CAM_OUT_H - OVL_H)
static ppa_client_handle_t s_ppa_blend;
static uint8_t  *s_band;                  /* OVL_W x OVL_H RGB565 */
#define BAND_SIZE (OVL_W * OVL_H * 2)     /* 53760, a multiple of ALIGN */
static bool      s_direct;                /* dummy draw on: the camera owns the screen */

static void orient_load(void)
{
    nvs_handle_t n;
    if (nvs_open("cam", NVS_READONLY, &n) == ESP_OK) {
        nvs_get_u8(n, "orient", &s_orient);
        nvs_close(n);
    }
    s_orient &= 3;
}

static void orient_save(void)
{
    nvs_handle_t n;
    if (nvs_open("cam", NVS_READWRITE, &n) == ESP_OK) {
        nvs_set_u8(n, "orient", s_orient);
        nvs_commit(n);
        nvs_close(n);
    }
}

static esp_err_t queue_buffer(int i)
{
    struct v4l2_buffer b = {
        .type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
        .memory = V4L2_MEMORY_USERPTR,
        .index = i,
        .m.userptr = (unsigned long)s_cam[i],
        .length = s_cam_size,
    };
    return ioctl(s_fd, VIDIOC_QBUF, &b) == 0 ? ESP_OK : ESP_FAIL;
}

static esp_err_t cam_open(void)
{
    /* esp_video powers the MIPI PHY (LDO 3, 2.5 V), finds the sensor on the BSP I2C bus
     * and, with the pipeline controller, runs AE/AWB from the ISP statistics. */
    esp_video_init_csi_config_t csi = {
        .sccb_config = {
            .init_sccb = false,
            .i2c_handle = bsp_i2c_get_handle(),
            .freq = CONFIG_BSP_I2C_CLK_SPEED_HZ,
        },
        .reset_pin = -1,
        .pwdn_pin = -1,
    };
    if (!csi.sccb_config.i2c_handle) {
        return ESP_ERR_INVALID_STATE;
    }
    esp_video_init_config_t vc = { .csi = &csi };
    esp_err_t err = esp_video_init(&vc);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_video_init: %s", esp_err_to_name(err));
        return err;
    }

    s_fd = open(ESP_VIDEO_MIPI_CSI_DEVICE_NAME, O_RDONLY);
    if (s_fd < 0) {
        ESP_LOGE(TAG, "open %s failed", ESP_VIDEO_MIPI_CSI_DEVICE_NAME);
        return ESP_FAIL;
    }
    struct v4l2_format f = { .type = V4L2_BUF_TYPE_VIDEO_CAPTURE };
    if (ioctl(s_fd, VIDIOC_G_FMT, &f) != 0) {
        return ESP_FAIL;
    }
    s_cam_w = f.fmt.pix.width;
    s_cam_h = f.fmt.pix.height;
    if (f.fmt.pix.pixelformat != V4L2_PIX_FMT_RGB565) {
        struct v4l2_format nf = {
            .type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
            .fmt.pix.width = s_cam_w,
            .fmt.pix.height = s_cam_h,
            .fmt.pix.pixelformat = V4L2_PIX_FMT_RGB565,
        };
        if (ioctl(s_fd, VIDIOC_S_FMT, &nf) != 0) {
            ESP_LOGE(TAG, "RGB565 not offered");
            return ESP_FAIL;
        }
    }
    /* Crop to the 3:2 screen ratio (rounded up, so the scaled crop fills all 320 lines). */
    s_crop_h = (s_cam_w * CAM_OUT_H + CAM_OUT_W - 1) / CAM_OUT_W;
    if (s_crop_h > s_cam_h) {
        s_crop_h = s_cam_h;
    }
    ESP_LOGI(TAG, "camera %lux%lu RGB565, crop %lux%lu",
             (unsigned long)s_cam_w, (unsigned long)s_cam_h,
             (unsigned long)s_cam_w, (unsigned long)s_crop_h);

    s_cam_size = (s_cam_w * s_cam_h * 2 + ALIGN - 1) / ALIGN * ALIGN;
    for (int i = 0; i < CAM_BUFS; i++) {
        s_cam[i] = heap_caps_aligned_calloc(ALIGN, 1, s_cam_size, MALLOC_CAP_SPIRAM | MALLOC_CAP_DMA);
    }
    s_out_size = (CAM_OUT_W * CAM_OUT_H * 2 + ALIGN - 1) / ALIGN * ALIGN;
    for (int i = 0; i < 2; i++) {
        s_out[i] = heap_caps_aligned_calloc(ALIGN, 1, s_out_size, MALLOC_CAP_SPIRAM | MALLOC_CAP_DMA);
    }
    if (!s_cam[0] || !s_cam[1] || !s_out[0] || !s_out[1]) {
        ESP_LOGE(TAG, "no memory for frame buffers");
        return ESP_ERR_NO_MEM;
    }
    struct v4l2_requestbuffers req = {
        .count = CAM_BUFS,
        .type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
        .memory = V4L2_MEMORY_USERPTR,
    };
    if (ioctl(s_fd, VIDIOC_REQBUFS, &req) != 0 || req.count != CAM_BUFS) {
        ESP_LOGE(TAG, "REQBUFS failed");
        return ESP_FAIL;
    }

    ppa_client_config_t pc = { .oper_type = PPA_OPERATION_SRM };
    err = ppa_register_client(&pc, &s_ppa);
    if (err != ESP_OK) {
        return err;
    }
    /* The overlay is optional: without it the picture still shows. */
    ppa_client_config_t bc = { .oper_type = PPA_OPERATION_BLEND };
    s_band = heap_caps_aligned_calloc(ALIGN, 1, BAND_SIZE, MALLOC_CAP_SPIRAM | MALLOC_CAP_DMA);
    if (!s_band || ppa_register_client(&bc, &s_ppa_blend) != ESP_OK) {
        ESP_LOGW(TAG, "no overlay blender");
        s_ppa_blend = NULL;
    }
    return ESP_OK;
}

static esp_err_t stream(bool on)
{
    if (on == s_running) {
        return ESP_OK;
    }
    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (on) {
        /* STREAMOFF returns every buffer, so queue them all again first. */
        for (int i = 0; i < CAM_BUFS; i++) {
            if (queue_buffer(i) != ESP_OK) {
                ESP_LOGE(TAG, "QBUF %d failed", i);
                return ESP_FAIL;
            }
        }
        if (ioctl(s_fd, VIDIOC_STREAMON, &type) != 0) {
            ESP_LOGE(TAG, "stream on failed");
            return ESP_FAIL;
        }
    } else {
        ioctl(s_fd, VIDIOC_STREAMOFF, &type);
    }
    s_running = on;
    return ESP_OK;
}

/* The sensor sits on the back of the board turned a quarter: the picture comes out
 * turned 90 degrees clockwise, so the PPA turns it back (its angles are counter-clockwise).
 * Turned, the 480x320 screen takes a 640x960 portrait block from the middle, scale 0.5. */
#define CAM_BASE_ROT90  1

static void scale_frame(const uint8_t *src, int dst)
{
    const bool rot90 = CAM_BASE_ROT90;
    const uint32_t bw = rot90 ? s_cam_h * CAM_OUT_H / CAM_OUT_W : s_cam_w;
    const uint32_t bh = rot90 ? s_cam_h : s_crop_h;
    const float scale = rot90 ? (float)CAM_OUT_H / bw : (float)CAM_OUT_W / s_cam_w;
    ppa_srm_rotation_angle_t ang;
    if (rot90) {
        ang = s_orient == 1 ? PPA_SRM_ROTATION_ANGLE_270 : PPA_SRM_ROTATION_ANGLE_90;
    } else {
        ang = s_orient == 1 ? PPA_SRM_ROTATION_ANGLE_180 : PPA_SRM_ROTATION_ANGLE_0;
    }
    ppa_srm_oper_config_t op = {
        .in = {
            .buffer = src,
            .pic_w = s_cam_w,
            .pic_h = s_cam_h,
            .block_w = bw,
            .block_h = bh,
            .block_offset_x = (s_cam_w - bw) / 2,
            .block_offset_y = (s_cam_h - bh) / 2,
            .srm_cm = PPA_SRM_COLOR_MODE_RGB565,
        },
        .out = {
            .buffer = s_out[dst],
            .buffer_size = s_out_size,
            .pic_w = CAM_OUT_W,
            .pic_h = CAM_OUT_H,
            .srm_cm = PPA_SRM_COLOR_MODE_RGB565,
        },
        .rotation_angle = ang,
        .scale_x = scale,
        .scale_y = scale,
        .mirror_x = s_orient == 2,
        .mirror_y = s_orient == 3,
        .mode = PPA_TRANS_MODE_BLOCKING,
    };
    esp_err_t err = ppa_do_scale_rotate_mirror(s_ppa, &op);
    if (err != ESP_OK && s_frames % 100 == 0) {
        ESP_LOGE(TAG, "PPA: %s", esp_err_to_name(err));
    }
}

static void direct_mode(bool on)
{
    if (on == s_direct) {
        return;
    }
    lv_display_t *disp = lv_display_get_default();
    if (disp && esp_lv_adapter_set_dummy_draw(disp, on) == ESP_OK) {
        s_direct = on;      /* switching off makes LVGL redraw the whole screen */
    }
}

/* Blends the overlay band over the bottom of frame dst into s_band. False: no band. */
static bool blend_band(int dst)
{
    if (!s_ppa_blend || !s_band) {
        return false;
    }
    const uint32_t *ovl = cam_overlay_lock();
    if (!ovl) {
        return false;
    }
    ppa_blend_oper_config_t op = {
        .in_bg = {
            .buffer = s_out[dst],
            .pic_w = CAM_OUT_W,
            .pic_h = CAM_OUT_H,
            .block_w = OVL_W,
            .block_h = OVL_H,
            .block_offset_x = 0,
            .block_offset_y = BAND_Y,
            .blend_cm = PPA_BLEND_COLOR_MODE_RGB565,
        },
        .in_fg = {
            .buffer = ovl,
            .pic_w = OVL_W,
            .pic_h = OVL_H,
            .block_w = OVL_W,
            .block_h = OVL_H,
            .blend_cm = PPA_BLEND_COLOR_MODE_ARGB8888,
        },
        .out = {
            .buffer = s_band,
            .buffer_size = BAND_SIZE,
            .pic_w = OVL_W,
            .pic_h = OVL_H,
            .blend_cm = PPA_BLEND_COLOR_MODE_RGB565,
        },
        .bg_alpha_update_mode = PPA_ALPHA_NO_CHANGE,
        .fg_alpha_update_mode = PPA_ALPHA_NO_CHANGE,
        .mode = PPA_TRANS_MODE_BLOCKING,
    };
    const esp_err_t err = ppa_do_blend(s_ppa_blend, &op);
    cam_overlay_unlock();
    if (err != ESP_OK) {
        if (s_frames % 100 == 0) {
            ESP_LOGE(TAG, "blend: %s", esp_err_to_name(err));
        }
        return false;
    }
    esp_cache_msync(s_band, BAND_SIZE, ESP_CACHE_MSYNC_FLAG_DIR_M2C);
    return true;
}

static void show_frame(const uint16_t *src, const uint16_t *band)
{
    lv_display_t *disp = lv_display_get_default();
    if (!s_stripe) {
        s_stripe = heap_caps_aligned_calloc(ALIGN, 1, CAM_OUT_W * STRIPE_LINES * 2,
                                            MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
    }
    if (!disp || !s_stripe) {
        return;
    }
    direct_mode(true);
    if (!s_direct) {
        return;
    }
    for (int y = 0; y < CAM_OUT_H; y += STRIPE_LINES) {
        const int h = CAM_OUT_H - y < STRIPE_LINES ? CAM_OUT_H - y : STRIPE_LINES;
        for (int r = 0; r < h; r++) {
            const int line = y + r;
            const uint16_t *in = (band && line >= BAND_Y) ? band + (line - BAND_Y) * OVL_W
                                                          : src + line * CAM_OUT_W;
            uint16_t *o = s_stripe + r * CAM_OUT_W;
            for (int i = 0; i < CAM_OUT_W; i++) {
                const uint16_t p = in[i];
                o[i] = (uint16_t)((p << 8) | (p >> 8));
            }
        }
        if (esp_lv_adapter_dummy_draw_blit(disp, 0, y, CAM_OUT_W, y + h, s_stripe, true) != ESP_OK) {
            break;
        }
    }
}

static void cam_task(void *arg)
{
    orient_load();
    for (;;) {
        if (!s_want) {
            if (s_running) {
                stream(false);
            }
            direct_mode(false);
            xSemaphoreTake(s_wake, portMAX_DELAY);
            continue;
        }
        if (s_state == CAM_OFF) {
            s_state = CAM_STARTING;
            if (cam_open() != ESP_OK) {
                s_state = CAM_FAILED;
            }
        }
        if (s_state == CAM_FAILED) {
            s_want = false;
            continue;
        }
        if (!s_running && stream(true) != ESP_OK) {
            s_state = CAM_FAILED;
            continue;
        }
        struct v4l2_buffer vb = { .type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .memory = V4L2_MEMORY_USERPTR };
        if (ioctl(s_fd, VIDIOC_DQBUF, &vb) != 0 || vb.index >= CAM_BUFS) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        const int dst = s_ready == 0 ? 1 : 0;
        scale_frame(s_cam[vb.index], dst);
        const bool band = s_want && blend_band(dst);
        esp_cache_msync(s_out[dst], s_out_size, ESP_CACHE_MSYNC_FLAG_DIR_M2C);
        if (s_want) {
            show_frame((const uint16_t *)s_out[dst], band ? (const uint16_t *)s_band : NULL);
            /* A full frame keeps the LCD bus busy about 30 ms. Leave a gap so touch and page
             * changes are handled at once (about 20 frames per second is enough here). */
            vTaskDelay(pdMS_TO_TICKS(20));
        }
        if (s_frames % 200 == 0) {
            uint32_t so = 0;
            for (size_t k = 0; k < s_out_size; k += 2048) { so += s_out[dst][k]; }
            ESP_LOGI(TAG, "frame %lu out sum %lu", (unsigned long)s_frames, (unsigned long)so);
        }
        queue_buffer(vb.index);
        s_ready = dst;
        s_frames++;
        s_state = CAM_RUNNING;
    }
}

void camera_start_task(void)
{
    s_wake = xSemaphoreCreateBinary();
    xTaskCreatePinnedToCore(cam_task, "cam", 4096, NULL, 4, NULL, 1);
}

void camera_set_active(bool on)
{
    s_want = on;
    if (on && s_wake) {
        xSemaphoreGive(s_wake);
    }
}

const uint8_t *camera_frame(void)
{
    const int i = s_ready;
    return i < 0 ? NULL : s_out[i];
}

bool camera_direct(void)
{
    return s_direct;
}

camera_state_t camera_state(void)
{
    return s_state;
}

uint32_t camera_frames(void)
{
    return s_frames;
}

void camera_next_orient(void)
{
    s_orient = (s_orient + 1) & 3;
    orient_save();
}

int camera_orient(void)
{
    return s_orient;
}
