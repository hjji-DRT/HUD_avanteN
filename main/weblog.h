#pragma once
#include <stddef.h>
#include <stdint.h>

/* Copy every ESP_LOG line into a RAM ring buffer so the web page can show it. */
void weblog_init(void);

/* Copy text written after position `since` into out (NUL terminated).
 * Returns the position to pass next time. If `since` is too old, starts at the
 * oldest text still in the buffer. */
uint32_t weblog_read(uint32_t since, char *out, size_t out_len);
