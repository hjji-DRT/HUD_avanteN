#pragma once
#include <stdbool.h>
#include <stdint.h>

#define CAM_OUT_W 480
#define CAM_OUT_H 320

typedef enum { CAM_OFF, CAM_STARTING, CAM_RUNNING, CAM_FAILED } camera_state_t;

void            camera_start_task(void);
void            camera_set_active(bool on);   /* page 3 shown / hidden */
const uint8_t  *camera_frame(void);           /* newest 480x320 RGB565 frame, or NULL */
camera_state_t  camera_state(void);
bool            camera_direct(void);         /* frames go straight to the panel, not via LVGL */
uint32_t        camera_frames(void);
void            camera_next_orient(void);     /* normal -> 180 -> mirror -> flip */
int             camera_orient(void);
