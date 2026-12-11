#pragma once
/*
 * Screen layout in LVGL coordinates (landscape 480 x 320).
 * tools/preview.html uses the same numbers: change both together.
 */
#define HUD_W 480
#define HUD_H 320

/* RPM sweep: cubic Bezier center line from bottom-left to top-right. */
#define SWEEP_P0X  44
#define SWEEP_P0Y  304
#define SWEEP_P1X  50
#define SWEEP_P1Y  150
#define SWEEP_P2X  96
#define SWEEP_P2Y  92
#define SWEEP_P3X  462     /* runs to the right edge (outer corner at ~476) */
#define SWEEP_P3Y  80
#define SWEEP_TH_MIN      20.0f   /* segment thickness at the low end */
#define SWEEP_TH_MAX      46.0f   /* segment thickness at the high end */
#define SWEEP_SKEW        0.30f   /* italic slant, fraction of thickness */
#define SWEEP_RED_OFFSET  6.0f    /* red underline distance below the segments */
#define SWEEP_RED_WIDTH   5.0f
#define SWEEP_OFF_OPA     LV_OPA_20

/* Turn arrows: filled triangles in the top-left corner, light switch icon between them.
 * Box = x, y, w, h. */
#define ARROW_L_X  6
#define ARROW_L_Y  8
#define ARROW_R_X  120
#define ARROW_R_Y  8
#define LAMP_X     44        /* light switch: one slot, shows the current position */
#define LAMP_W     72
#define ARROW_W    32
#define ARROW_H    38

/* Boost gauge (arc with value inside). */
#define BOOST_X    82
#define BOOST_Y    146
#define BOOST_SIZE 170
#define BOOST_ARC_W 20

/* Gear / N mark. */
#define GEAR_X     262
#define GEAR_Y     104

/* Speed: right-aligned box. Unit on the line below, right-aligned to the same edge. */
#define SPEED_X    250
#define SPEED_Y    176
#define SPEED_W    218
#define UNIT_X     368
#define UNIT_Y     262
#define UNIT_W     100

/* Status text (only shown when something is wrong or in a test mode). */
#define STATUS_X   104
#define STATUS_Y   290

/* Direct view: a dim copy of the big text, offset down-right, stands in for the second
 * reflection the windshield used to add. Set SHADOW_DX and SHADOW_DY to 0 to turn it off. */
#define SHADOW_DX     4
#define SHADOW_DY     4
#define SHADOW_COLOR  0x2A3340

/* Page 2 (value list): two columns of P2_ROWS rows, each half the screen wide. */
#define P2_ROWS       9
#define P2_TOP        4
#define P2_ROW_H      35
#define P2_NAME_X     10      /* name, small font */
#define P2_VAL_X      92      /* value box, right aligned */
#define P2_VAL_W      74
#define P2_SMALL_DY   6       /* small font baseline offset to sit on the value baseline */
