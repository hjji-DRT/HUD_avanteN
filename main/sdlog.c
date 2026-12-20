/*
 * Drive log on the microSD card. See sdlog.h.
 *
 * Line format (JSON lines, one object per line):
 *   {"start":1,"file":"D0003.TXT","period_ms":200,"items":["7E0:22E011",...]}   first line
 *   {"t":12345,"rpm":900,"spd":0,"gear":0,"map":35.2,"r":{"7E0:22E011":"62E011..",...}}
 *   {"t":12399,"mark":1}                                                         touch mark
 * t = ms since power-up. A request without an answer is "" in "r".
 */
#include <dirent.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "cJSON.h"
#include "bsp/esp-bsp.h"
#include "config.h"
#include "obd.h"
#include "sdlog.h"
#include "vehicle_state.h"
#include "weblog.h"

static const char *TAG = "sdlog";

#define ROOT        BSP_SD_MOUNT_POINT
#define LOG_DIR     ROOT "/LOGS"
#define CFG_PATH    ROOT "/SDLOG.CFG"
#define MAX_ITEMS   12
#define FLUSH_MS    2000
#define CLOSE_MS    10000       /* ECU silent this long: drive over, close the file */

typedef struct {
    uint16_t req, rsp;
    uint8_t  data[7];
    uint8_t  len;
    uint16_t timeout_ms;
    char     key[24];           /* "7E0:22E011" */
} item_t;

static item_t   s_items[MAX_ITEMS];
static int      s_nitems;
static int      s_period_ms = 200;

typedef enum { ST_NOCARD, ST_IDLE, ST_LOGGING, ST_ERROR } sd_state_t;
static volatile sd_state_t s_state = ST_NOCARD;
static volatile int  s_mark_req;    /* marks asked for by touch, not yet written */
static volatile int  s_mark_no;     /* last mark number given out in this file */
static int           s_mark_written;
static char          s_file[16];    /* current or last file name */
static volatile uint32_t s_lines;

static int64_t now_ms(void)
{
    return esp_timer_get_time() / 1000;
}

/* ------------------------------------------------------------ settings */

static const char *DEFAULT_CFG =
    "{\n"
    "  \"period_ms\": 200,\n"
    "  \"items\": [\n"
    "    {\"req\": \"7E0\", \"rsp\": \"7E8\", \"data\": \"22E011\"},\n"
    "    {\"req\": \"7E0\", \"rsp\": \"7E8\", \"data\": \"22E01D\"},\n"
    "    {\"req\": \"7E0\", \"rsp\": \"7E8\", \"data\": \"22E00A\"},\n"
    "    {\"req\": \"7E0\", \"rsp\": \"7E8\", \"data\": \"010C0D\"}\n"
    "  ]\n"
    "}\n";

static int hexval(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

/* Number from a JSON value: integer, or a hex string like "7E0". */
static bool json_u16(const cJSON *v, uint16_t *out)
{
    if (cJSON_IsNumber(v) && v->valuedouble >= 0 && v->valuedouble <= 0xFFFF) {
        *out = (uint16_t)v->valuedouble;
        return true;
    }
    if (cJSON_IsString(v)) {
        char *end;
        unsigned long x = strtoul(v->valuestring, &end, 16);
        if (*v->valuestring && *end == '\0' && x <= 0xFFFF) {
            *out = (uint16_t)x;
            return true;
        }
    }
    return false;
}

static bool parse_cfg(const char *text)
{
    cJSON *root = cJSON_Parse(text);
    if (!root) {
        return false;
    }
    const cJSON *p = cJSON_GetObjectItem(root, "period_ms");
    if (cJSON_IsNumber(p) && p->valueint >= 50 && p->valueint <= 60000) {
        s_period_ms = p->valueint;
    }
    s_nitems = 0;
    const cJSON *it;
    cJSON_ArrayForEach(it, cJSON_GetObjectItem(root, "items")) {
        if (s_nitems >= MAX_ITEMS) {
            break;
        }
        item_t *x = &s_items[s_nitems];
        const cJSON *d = cJSON_GetObjectItem(it, "data");
        if (!json_u16(cJSON_GetObjectItem(it, "req"), &x->req) ||
            !json_u16(cJSON_GetObjectItem(it, "rsp"), &x->rsp) || !cJSON_IsString(d)) {
            continue;
        }
        const char *h = d->valuestring;
        const size_t hl = strlen(h);
        if (hl < 2 || hl > 14 || hl % 2) {
            continue;
        }
        bool ok = true;
        for (size_t i = 0; i < hl / 2; i++) {
            const int a = hexval(h[2 * i]), b = hexval(h[2 * i + 1]);
            ok &= a >= 0 && b >= 0;
            x->data[i] = (uint8_t)((a << 4) | b);
        }
        /* Read-only services only (obd_diag refuses the rest anyway). */
        if (!ok || !(x->data[0] == 0x01 || x->data[0] == 0x09 ||
                     x->data[0] == 0x21 || x->data[0] == 0x22)) {
            continue;
        }
        x->len = hl / 2;
        const cJSON *t = cJSON_GetObjectItem(it, "timeout");
        x->timeout_ms = (cJSON_IsNumber(t) && t->valueint >= 20 && t->valueint <= 1000) ? t->valueint : 100;
        snprintf(x->key, sizeof(x->key), "%03X:%s", x->req, h);
        for (char *c = x->key; *c; c++) {
            if (*c >= 'a' && *c <= 'f') *c -= 32;
        }
        s_nitems++;
    }
    cJSON_Delete(root);
    return s_nitems > 0;
}

/* Read SDLOG.CFG; write the default file when it is missing. */
static void load_cfg(void)
{
    FILE *f = fopen(CFG_PATH, "r");
    if (!f) {
        f = fopen(CFG_PATH, "w");
        if (f) {
            fputs(DEFAULT_CFG, f);
            fclose(f);
        }
        parse_cfg(DEFAULT_CFG);
        ESP_LOGI(TAG, "wrote default " CFG_PATH);
        return;
    }
    char *buf = calloc(1, 4096);
    const size_t n = buf ? fread(buf, 1, 4095, f) : 0;
    fclose(f);
    if (!buf || !parse_cfg(buf)) {
        ESP_LOGW(TAG, CFG_PATH " not valid: using the default list");
        parse_cfg(DEFAULT_CFG);
    }
    free(buf);
    (void)n;
}

/* ------------------------------------------------------------ files */

static int file_number(const char *name)
{
    /* Dnnnn.TXT */
    if ((name[0] != 'D' && name[0] != 'd') || strlen(name) != 9 || strcasecmp(&name[5], ".TXT")) {
        return -1;
    }
    for (int i = 1; i < 5; i++) {
        if (name[i] < '0' || name[i] > '9') {
            return -1;
        }
    }
    return atoi(&name[1]);
}

static int next_file_number(void)
{
    int max = 0;
    DIR *d = opendir(LOG_DIR);
    if (d) {
        struct dirent *e;
        while ((e = readdir(d)) != NULL) {
            const int n = file_number(e->d_name);
            if (n > max) {
                max = n;
            }
        }
        closedir(d);
    }
    return max >= 9999 ? 1 : max + 1;
}

static FILE *open_new_file(void)
{
    snprintf(s_file, sizeof(s_file), "D%04d.TXT", next_file_number());
    char path[48];
    snprintf(path, sizeof(path), LOG_DIR "/%s", s_file);
    FILE *f = fopen(path, "w");
    if (!f) {
        ESP_LOGE(TAG, "cannot create %s", path);
        return NULL;
    }
    setvbuf(f, NULL, _IOFBF, 16 * 1024);
    fprintf(f, "{\"start\":1,\"file\":\"%s\",\"t\":%lld,\"reset\":\"%s\",\"period_ms\":%d,\"items\":[",
            s_file, (long long)now_ms(), weblog_reset_reason(), s_period_ms);
    for (int i = 0; i < s_nitems; i++) {
        fprintf(f, "%s\"%s\"", i ? "," : "", s_items[i].key);
    }
    fputs("]}\n", f);
    s_mark_no = 0;
    s_mark_written = 0;
    s_lines = 0;
    ESP_LOGI(TAG, "logging to %s", path);
    return f;
}

static void close_file(FILE *f)
{
    fflush(f);
    fsync(fileno(f));
    fclose(f);
    ESP_LOGI(TAG, "closed %s (%lu lines)", s_file, (unsigned long)s_lines);
}

/* One entry per boot in LOGS/BOOT.TXT: reset reason, and after a crash or watchdog
 * reset the last log lines from before it. */
static void save_boot_note(void)
{
    FILE *f = fopen(LOG_DIR "/BOOT.TXT", "a");
    if (!f) {
        return;
    }
    fprintf(f, "=== boot, reset: %s, next log D%04d\n", weblog_reset_reason(), next_file_number());
    const char *prev = weblog_prev();
    if (prev) {
        fputs("--- last lines before the reset:\n", f);
        fputs(prev, f);
        fputs("\n--- end\n", f);
    }
    fclose(f);
}

/* ------------------------------------------------------------ task */

static void write_sample(FILE *f)
{
    static char hex[2 * 264 + 1];
    uint8_t rsp[264];
    vehicle_state_t s;
    vs_get(&s);
    fprintf(f, "{\"t\":%lld,\"rpm\":%d,\"spd\":%d,\"gear\":%d", (long long)now_ms(),
            s.rpm, s.speed_kmh, s.gear_pos);
    if (s.map_kpa >= 0) {
        fprintf(f, ",\"map\":%.1f", s.map_kpa);
    }
    fputs(",\"r\":{", f);
    for (int i = 0; i < s_nitems; i++) {
        const item_t *x = &s_items[i];
        const int n = obd_diag(x->req, x->rsp, x->data, x->len, rsp, sizeof(rsp), x->timeout_ms);
        int k = 0;
        for (int j = 0; j < n && j < (int)sizeof(rsp); j++) {
            static const char H[] = "0123456789ABCDEF";
            hex[k++] = H[rsp[j] >> 4];
            hex[k++] = H[rsp[j] & 15];
        }
        hex[k] = '\0';
        fprintf(f, "%s\"%s\":\"%s\"", i ? "," : "", x->key, hex);
    }
    fputs("}}\n", f);
    s_lines++;
}

static void sdlog_task(void *arg)
{
    esp_err_t err = bsp_sdcard_mount();
    if (err != ESP_OK) {
        ESP_LOGI(TAG, "no SD card (%s): logging off", esp_err_to_name(err));
        s_state = ST_NOCARD;
        vTaskDelete(NULL);
        return;
    }
    mkdir(LOG_DIR, 0775);
    load_cfg();
    save_boot_note();
    ESP_LOGI(TAG, "SD card ready: %d items every %d ms", s_nitems, s_period_ms);
    s_state = ST_IDLE;

    FILE *f = NULL;
    int64_t last_link = 0, last_flush = 0;
    for (;;) {
        const int64_t t0 = now_ms();
        vehicle_state_t s;
        vs_get(&s);
        const bool obd = config_get()->mode == HUD_MODE_OBD;
        if (s.link_ok && obd) {
            last_link = t0;
        }

        if (!f && s.link_ok && obd) {
            f = open_new_file();
            last_flush = t0;
            s_state = f ? ST_LOGGING : ST_ERROR;
            if (!f) {
                vTaskDelay(pdMS_TO_TICKS(5000));   /* card full or removed: try again later */
                continue;
            }
        }
        if (f && t0 - last_link > CLOSE_MS) {
            close_file(f);
            f = NULL;
            s_state = ST_IDLE;
        }
        if (!f) {
            s_mark_req = 0;
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        while (s_mark_req > 0) {
            s_mark_req--;
            fprintf(f, "{\"t\":%lld,\"mark\":%d}\n", (long long)now_ms(), ++s_mark_written);
        }
        if (s.link_ok) {
            write_sample(f);
        }
        if (ferror(f)) {
            ESP_LOGE(TAG, "write error: card removed or full");
            fclose(f);
            f = NULL;
            s_state = ST_ERROR;
            vTaskDelay(pdMS_TO_TICKS(5000));
            continue;
        }
        if (now_ms() - last_flush >= FLUSH_MS) {
            /* Power cut (engine off) loses at most this much. */
            fflush(f);
            fsync(fileno(f));
            last_flush = now_ms();
        }
        const int64_t used = now_ms() - t0;
        vTaskDelay(pdMS_TO_TICKS(used < s_period_ms ? s_period_ms - used : 10));
    }
}

void sdlog_start(void)
{
    /* Mounting waits for the card; do it here, not in app_main, so a bad card never
     * delays the screen or the OTA confirm. */
    xTaskCreate(sdlog_task, "sdlog", 6144, NULL, 3, NULL);
}

/* ------------------------------------------------------------ API */

int sdlog_mark(void)
{
    if (s_state != ST_LOGGING) {
        return 0;
    }
    s_mark_req++;
    return ++s_mark_no;
}

bool sdlog_active(void)
{
    return s_state == ST_LOGGING;
}

void sdlog_status(char *buf, size_t n)
{
    switch (s_state) {
    case ST_LOGGING: snprintf(buf, n, "SD %s", s_file[0] ? &s_file[1] : ""); break;
    case ST_ERROR:   snprintf(buf, n, "SD ERR"); break;
    case ST_IDLE:    snprintf(buf, n, "SD"); break;
    default:         buf[0] = '\0'; break;
    }
    /* "SD 0003.TXT" -> "SD 0003" */
    char *dot = strchr(buf, '.');
    if (dot) {
        *dot = '\0';
    }
}

cJSON *sdlog_info_json(void)
{
    static const char *NAMES[] = {"nocard", "idle", "logging", "error"};
    cJSON *o = cJSON_CreateObject();
    cJSON_AddStringToObject(o, "state", NAMES[s_state]);
    cJSON_AddStringToObject(o, "file", s_file);
    cJSON_AddNumberToObject(o, "lines", s_lines);
    cJSON_AddNumberToObject(o, "marks", s_mark_no);
    cJSON_AddNumberToObject(o, "period_ms", s_period_ms);
    cJSON *items = cJSON_AddArrayToObject(o, "items");
    for (int i = 0; i < s_nitems; i++) {
        cJSON_AddItemToArray(items, cJSON_CreateString(s_items[i].key));
    }
    cJSON *files = cJSON_AddArrayToObject(o, "files");
    if (s_state == ST_NOCARD) {
        return o;
    }
    DIR *d = opendir(LOG_DIR);
    if (d) {
        struct dirent *e;
        while ((e = readdir(d)) != NULL) {
            if (file_number(e->d_name) < 0) {
                continue;
            }
            char path[48];
            struct stat st;
            snprintf(path, sizeof(path), LOG_DIR "/%s", e->d_name);
            cJSON *fo = cJSON_CreateObject();
            cJSON_AddStringToObject(fo, "name", e->d_name);
            cJSON_AddNumberToObject(fo, "size", stat(path, &st) == 0 ? st.st_size : -1);
            cJSON_AddItemToArray(files, fo);
        }
        closedir(d);
    }
    return o;
}

bool sdlog_file_path(const char *name, char *path, size_t n)
{
    if (s_state == ST_NOCARD || !name || (file_number(name) < 0 && strcasecmp(name, "BOOT.TXT"))) {
        return false;
    }
    snprintf(path, n, LOG_DIR "/%s", name);
    return true;
}
