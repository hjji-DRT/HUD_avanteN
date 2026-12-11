#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "esp_log.h"
#include "weblog.h"

#define RING_SIZE (32 * 1024)

static char         s_ring[RING_SIZE];
static uint32_t     s_head;     /* total bytes ever written */
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static vprintf_like_t s_orig;

static void ring_write(const char *s, size_t n)
{
    portENTER_CRITICAL(&s_mux);
    for (size_t i = 0; i < n; i++) {
        s_ring[(s_head + i) % RING_SIZE] = s[i];
    }
    s_head += n;
    portEXIT_CRITICAL(&s_mux);
}

static int tee_vprintf(const char *fmt, va_list ap)
{
    char line[256];
    va_list copy;
    va_copy(copy, ap);
    int n = vsnprintf(line, sizeof(line), fmt, copy);
    va_end(copy);
    if (n > 0) {
        size_t len = n < (int)sizeof(line) ? (size_t)n : sizeof(line) - 1;
        /* Drop ANSI color codes so the web page shows plain text. */
        char clean[256];
        size_t c = 0;
        for (size_t i = 0; i < len; i++) {
            if (line[i] == 0x1B) {
                while (i < len && line[i] != 'm') {
                    i++;
                }
                continue;
            }
            clean[c++] = line[i];
        }
        ring_write(clean, c);
    }
    return s_orig ? s_orig(fmt, ap) : n;
}

void weblog_init(void)
{
    s_orig = esp_log_set_vprintf(tee_vprintf);
}

uint32_t weblog_read(uint32_t since, char *out, size_t out_len)
{
    portENTER_CRITICAL(&s_mux);
    uint32_t head = s_head;
    uint32_t oldest = head > RING_SIZE ? head - RING_SIZE : 0;
    if (since < oldest || since > head) {
        since = oldest;
    }
    size_t n = head - since;
    if (n > out_len - 1) {
        n = out_len - 1;
    }
    for (size_t i = 0; i < n; i++) {
        out[i] = s_ring[(since + i) % RING_SIZE];
    }
    portEXIT_CRITICAL(&s_mux);
    out[n] = '\0';
    return since + n;
}
