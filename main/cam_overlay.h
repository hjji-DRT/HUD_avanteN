/*
 * Speed, gear and RPM band over the bottom of the camera picture.
 *
 * The UI task draws the band (ARGB8888, white text on translucent black) only when the
 * text changes; the camera task lays it over each frame with the PPA blender.
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define OVL_W 480
#define OVL_H 56                      /* band height, at the bottom of the 480x320 picture */

/* UI task (LVGL context): new values. speed/rpm < 0 = unknown, gear = text ("3", "N", "-"). */
void cam_overlay_set(int speed_kmh, const char *gear, int rpm);

/* Camera task: the newest finished band, or NULL if none yet. Held until the unlock,
 * so the UI does not reuse it while the PPA reads it. */
const uint32_t *cam_overlay_lock(void);
void cam_overlay_unlock(void);
