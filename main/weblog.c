#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_system.h"
#include "weblog.h"

#define RING_SIZE (32 * 1024)

static char         s_ring[RING_SIZE];
static uint32_t     s_head;     /* total bytes ever written */
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static vprintf_like_t s_orig;

/* The last log lines also go into RAM that a crash or watchdog reset does not clear,
 * so the next boot can save what happened just before (weblog_prev). */
#define TAIL_SIZE  4096
#define TAIL_MAGIC 0x484C4F47u
static __NOINIT_ATTR uint32_t s_tail_magic;
static __NOINIT_ATTR uint32_t s_tail_head;
static __NOINIT_ATTR char     s_tail[TAIL_SIZE];
static char *s_prev;            /* copy of the tail from before this boot, or NULL */

static void ring_write(const char *s, size_t n)
{
    portENTER_CRITICAL(&s_mux);
    for (size_t i = 0; i < n; i++) {
        s_ring[(s_head + i) % RING_SIZE] = s[i];
    }
    s_head += n;
    for (size_t i = 0; i < n; i++) {
        s_tail[(s_tail_head + i) % TAIL_SIZE] = s[i];
    }
    s_tail_head += n;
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
    const esp_reset_reason_t r = esp_reset_reason();
    const bool kept = r != ESP_RST_POWERON && r != ESP_RST_BROWNOUT && r != ESP_RST_UNKNOWN &&
                      r != ESP_RST_DEEPSLEEP;
    if (kept && s_tail_magic == TAIL_MAGIC && s_tail_head > 0) {
        const uint32_t n = s_tail_head < TAIL_SIZE ? s_tail_head : TAIL_SIZE;
        s_prev = malloc(n + 1);
        if (s_prev) {
            const uint32_t start = s_tail_head - n;
            for (uint32_t i = 0; i < n; i++) {
                s_prev[i] = s_tail[(start + i) % TAIL_SIZE];
            }
            s_prev[n] = '\0';
        }
    }
    s_tail_magic = TAIL_MAGIC;
    s_tail_head = 0;
    s_orig = esp_log_set_vprintf(tee_vprintf);
}

const char *weblog_prev(void)
{
    return s_prev;
}

const char *weblog_reset_reason(void)
{
    switch (esp_reset_reason()) {
    case ESP_RST_POWERON:   return "power-on";
    case ESP_RST_SW:        return "software";
    case ESP_RST_PANIC:     return "panic";
    case ESP_RST_INT_WDT:   return "int-wdt";
    case ESP_RST_TASK_WDT:  return "task-wdt";
    case ESP_RST_WDT:       return "wdt";
    case ESP_RST_DEEPSLEEP: return "deep-sleep";
    case ESP_RST_BROWNOUT:  return "brownout";
    case ESP_RST_SDIO:      return "sdio";
    case ESP_RST_PWR_GLITCH: return "power-glitch";
    case ESP_RST_CPU_LOCKUP: return "cpu-lockup";
    default:                return "other";
    }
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
