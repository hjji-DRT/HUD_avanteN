#pragma once
#include <stdbool.h>
#include "lvgl.h"

/* Curved RPM bar: rises on the left, bends, runs to the right.
 * Fills continuously (25 rpm steps), gets taller toward the redline,
 * and has a small gap at every 1000 rpm. */
lv_obj_t *rpm_sweep_create(lv_obj_t *parent);

/* rpm < 0 turns all segments off. flash = shift-light phase. */
void rpm_sweep_set(lv_obj_t *obj, int rpm, bool flash);

/* Re-read RPM max/redline/shift from the settings and redraw. */
void rpm_sweep_reconfigure(lv_obj_t *obj);
