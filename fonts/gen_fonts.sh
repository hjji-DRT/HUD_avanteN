#!/bin/sh
# Regenerate the LVGL fonts in main/fonts from Barlow (SIL OFL 1.1, see src/OFL.txt).
# Needs Node.js. Run once before the first build, and again after changing sizes.
set -e
cd "$(dirname "$0")"
OUT=../main/fonts
mkdir -p "$OUT"
CONV="npx -y lv_font_conv@1.5.3"
B=src/Barlow-BlackItalic.ttf
E=src/Barlow-ExtraBoldItalic.ttf

gen() { # name font size range
  echo "  $1 ($3 px)"
  $CONV --font "$2" -r "$4" --size "$3" --bpp 4 --format lvgl --no-compress \
        --lv-include lvgl.h --lv-font-name "$1" -o "$OUT/$1.c"
}

gen hud_font_speed "$B" 110 0x30-0x39
gen hud_font_gear  "$B" 76  0x30-0x39,0x2D,0x4E,0x50,0x52
gen hud_font_value "$E" 40  0x2B-0x2E,0x30-0x39
gen hud_font_small "$E" 24  0x20-0x7E
# Page 2 (value list): 70 % of value/small, 9 rows
gen hud_font_value_s "$E" 28 0x2B-0x2E,0x30-0x39
gen hud_font_small_s "$E" 17 0x20-0x7E
# Camera page overlay band (speed, gear, rpm over the picture)
gen hud_font_ovl "$B" 46 0x2D,0x30-0x39,0x4E
echo "done"
