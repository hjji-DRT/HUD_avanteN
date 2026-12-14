set(HUD_FONTS
    fonts/hud_font_speed.c
    fonts/hud_font_gear.c
    fonts/hud_font_value.c
    fonts/hud_font_small.c
    fonts/hud_font_value_s.c
    fonts/hud_font_small_s.c
    fonts/hud_font_ovl.c
)
if(NOT CMAKE_BUILD_EARLY_EXPANSION)
    foreach(f ${HUD_FONTS})
        if(NOT EXISTS "${COMPONENT_DIR}/${f}")
            message(FATAL_ERROR "Missing ${f}. Run fonts/gen_fonts.sh first.")
        endif()
    endforeach()
endif()

idf_component_register(
    SRCS "main.c" "vehicle_state.c" "obd.c" "hud_ui.c" "rpm_sweep.c" "config.c"
         "weblog.c" "wifi_web.c" "camera.c" "cam_overlay.c" "sdlog.c"
         ${HUD_FONTS}
    INCLUDE_DIRS "."
    REQUIRES esp_driver_twai esp_timer esp_lcd nvs_flash json esp_http_server
             app_update esp_wifi esp_netif esp_event esp_app_format
             esp_video esp_driver_ppa esp_driver_i2c esp_mm
             fatfs
    EMBED_TXTFILES "web/index.html"
)
