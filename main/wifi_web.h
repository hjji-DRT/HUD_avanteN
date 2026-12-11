#pragma once
#include <stdbool.h>
#include <stddef.h>

/* Start Wi-Fi (access point, plus station if configured), mDNS (hud.local)
 * and the web server: settings page, live data, log, OTA upload. */
void wifi_web_start(void);

/* Short text for the screen, e.g. "WiFi HUD-AvanteN". Empty when Wi-Fi is off. */
void wifi_web_status(char *out, size_t len);
