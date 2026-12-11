#pragma once
#include <stdbool.h>

/* Build the HUD screen and start its refresh timer. Call with the display lock held. */
void hud_ui_create(void);

/* Implemented in main.c: touch actions. Called from the LVGL task. */
void app_on_tap(void);          /* cycle brightness of the day or night profile in use */
void app_on_long_press(void);   /* cycle mirror/flip orientation */
bool app_apply_display(void);   /* every frame: orientation, brightness fade, screen off. false = off */
bool app_screen_is_on(void);
