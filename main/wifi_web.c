#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/param.h>
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_app_desc.h"
#include "esp_app_format.h"
#include "esp_chip_info.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "mdns.h"
#include "cJSON.h"
#include "config.h"
#include "hud_ui.h"
#include "obd.h"
#include "camera.h"
#include "sdlog.h"
#include "vehicle_state.h"
#include "weblog.h"
#include "wifi_web.h"

static const char *TAG = "web";

extern const char index_html_start[] asm("_binary_index_html_start");
extern const char index_html_end[]   asm("_binary_index_html_end");

#define BODY_MAX     4096
#define OTA_CHUNK    4096

static bool     s_wifi_on;
static int      s_ap_clients;
static int64_t  s_last_client_us;
static char     s_sta_ip[16];
static esp_timer_handle_t s_reboot_timer;

/* -------------------------------------------------------------- helpers */

static void reboot_cb(void *arg)
{
    esp_restart();
}

static void schedule_reboot(void)
{
    if (!s_reboot_timer) {
        const esp_timer_create_args_t a = { .callback = reboot_cb, .name = "reboot" };
        esp_timer_create(&a, &s_reboot_timer);
    }
    esp_timer_start_once(s_reboot_timer, 800 * 1000);
}

static esp_err_t send_json(httpd_req_t *req, cJSON *o)
{
    char *txt = cJSON_PrintUnformatted(o);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    esp_err_t r = httpd_resp_sendstr(req, txt ? txt : "{}");
    free(txt);
    return r;
}

static esp_err_t send_error(httpd_req_t *req, const char *status, const char *msg)
{
    httpd_resp_set_status(req, status);
    httpd_resp_set_type(req, "application/json");
    char buf[160];
    snprintf(buf, sizeof(buf), "{\"ok\":false,\"error\":\"%s\"}", msg);
    return httpd_resp_sendstr(req, buf);
}

/* Read the whole request body (small JSON only). Caller frees. */
static char *read_body(httpd_req_t *req)
{
    if (req->content_len == 0 || req->content_len > BODY_MAX) {
        return NULL;
    }
    char *buf = malloc(req->content_len + 1);
    if (!buf) {
        return NULL;
    }
    size_t got = 0;
    while (got < req->content_len) {
        int r = httpd_req_recv(req, buf + got, req->content_len - got);
        if (r == HTTPD_SOCK_ERR_TIMEOUT) {
            continue;
        }
        if (r <= 0) {
            free(buf);
            return NULL;
        }
        got += r;
    }
    buf[got] = '\0';
    return buf;
}

/* ------------------------------------------------------------- handlers */

static esp_err_t index_get(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    return httpd_resp_send(req, index_html_start, index_html_end - index_html_start - 1);
}

static esp_err_t config_get_h(httpd_req_t *req)
{
    cJSON *o = config_to_json();
    esp_err_t r = send_json(req, o);
    cJSON_Delete(o);
    return r;
}

static esp_err_t config_post_h(httpd_req_t *req)
{
    char *body = read_body(req);
    if (!body) {
        return send_error(req, "400 Bad Request", "body missing or too large");
    }
    cJSON *in = cJSON_Parse(body);
    free(body);
    if (!cJSON_IsObject(in)) {
        cJSON_Delete(in);
        return send_error(req, "400 Bad Request", "invalid JSON");
    }
    bool reboot = false;
    char err[96] = "";
    esp_err_t e = config_from_json(in, &reboot, err, sizeof(err));
    cJSON_Delete(in);
    if (e != ESP_OK) {
        return send_error(req, "400 Bad Request", err);
    }
    ESP_LOGI(TAG, "settings saved%s", reboot ? ", restarting" : "");
    cJSON *o = cJSON_CreateObject();
    cJSON_AddBoolToObject(o, "ok", true);
    cJSON_AddBoolToObject(o, "reboot", reboot);
    send_json(req, o);
    cJSON_Delete(o);
    if (reboot) {
        schedule_reboot();
    }
    return ESP_OK;
}

static esp_err_t live_get(httpd_req_t *req)
{
    vehicle_state_t s;
    vs_get(&s);
    float boost = 0;
    char boost_txt[16] = "null";
    if (vs_boost_kpa(&s, &boost)) {
        snprintf(boost_txt, sizeof(boost_txt), "%.1f", boost);
    }
    /* Page-2 values in VS_X_* order (coolant, intake, ambient, catalyst, battery, fuel,
     * load, throttle, timing, stft, ltft); null when unknown. */
    char ext[200] = "[";
    for (int i = 0; i < VS_X_COUNT; i++) {
        size_t n = strlen(ext);
        if (s.ext_ok & (1u << i)) {
            snprintf(ext + n, sizeof(ext) - n, "%s%.1f", i ? "," : "", s.ext[i]);
        } else {
            snprintf(ext + n, sizeof(ext) - n, "%snull", i ? "," : "");
        }
    }
    strlcat(ext, "]", sizeof(ext));
    char buf[800];
    snprintf(buf, sizeof(buf),
             "{\"rpm\":%d,\"speed\":%d,\"gear\":%d,\"in_gear\":%d,\"light_sw\":%d,\"map\":%.1f,\"baro\":%.1f,\"boost\":%s,"
             "\"turn_l\":%s,\"turn_r\":%s,\"link\":%s,\"mode\":%d,\"uptime\":%lld,"
             "\"clients\":%d,\"sta_ip\":\"%s\",\"heap\":%lu,"
             "\"night\":%s,\"night_known\":%s,\"light\":%d,\"screen_on\":%s,\"ext\":%s}",
             s.rpm, s.speed_kmh, s.gear_pos, s.in_gear, s.light_sw, s.map_kpa, s.baro_kpa, boost_txt,
             s.turn_left ? "true" : "false", s.turn_right ? "true" : "false",
             s.link_ok ? "true" : "false", config_get()->mode,
             esp_timer_get_time() / 1000000, s_ap_clients, s_sta_ip,
             (unsigned long)esp_get_free_heap_size(),
             s.night ? "true" : "false", s.night_known ? "true" : "false", s.light_raw,
             app_screen_is_on() ? "true" : "false", ext);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_sendstr(req, buf);
}

static esp_err_t info_get(httpd_req_t *req)
{
    const esp_app_desc_t *app = esp_app_get_description();
    const esp_partition_t *run = esp_ota_get_running_partition();
    esp_chip_info_t chip;
    esp_chip_info(&chip);
    cJSON *o = cJSON_CreateObject();
    cJSON_AddStringToObject(o, "version", app->version);
    cJSON_AddStringToObject(o, "project", app->project_name);
    cJSON_AddStringToObject(o, "built", app->date);
    cJSON_AddStringToObject(o, "idf", app->idf_ver);
    cJSON_AddStringToObject(o, "partition", run ? run->label : "?");
    char rev[8];
    snprintf(rev, sizeof(rev), "v%d.%d", chip.revision / 100, chip.revision % 100);
    cJSON_AddStringToObject(o, "chip_rev", rev);
    cJSON_AddStringToObject(o, "reset", weblog_reset_reason());
    esp_err_t r = send_json(req, o);
    cJSON_Delete(o);
    return r;
}

static esp_err_t log_get(httpd_req_t *req)
{
    static char out[4096];
    uint32_t since = 0;
    char q[48], v[16];
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK &&
        httpd_query_key_value(q, "since", v, sizeof(v)) == ESP_OK) {
        since = strtoul(v, NULL, 10);
    }
    uint32_t next = weblog_read(since, out, sizeof(out));
    char hdr[16];
    snprintf(hdr, sizeof(hdr), "%lu", (unsigned long)next);
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    httpd_resp_set_hdr(req, "X-Next", hdr);
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_sendstr(req, out);
}

/* SD log: state, current file and the list of log files. */
static esp_err_t sdlog_get(httpd_req_t *req)
{
    cJSON *o = sdlog_info_json();
    send_json(req, o);
    cJSON_Delete(o);
    return ESP_OK;
}

/* GET /api/sdfile?name=D0003.TXT[&from=bytes]: one log file, from an offset so a
 * download can continue where the last one stopped. */
static esp_err_t sdfile_get(httpd_req_t *req)
{
    char q[64], name[16], v[16], path[48];
    long from = 0;
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) != ESP_OK ||
        httpd_query_key_value(q, "name", name, sizeof(name)) != ESP_OK ||
        !sdlog_file_path(name, path, sizeof(path))) {
        return send_error(req, "404 Not Found", "give name=Dnnnn.TXT of a file on the SD card");
    }
    if (httpd_query_key_value(q, "from", v, sizeof(v)) == ESP_OK) {
        from = strtol(v, NULL, 10);
    }
    FILE *f = fopen(path, "r");
    if (!f) {
        return send_error(req, "404 Not Found", "no such file");
    }
    if (from > 0) {
        fseek(f, from, SEEK_SET);
    }
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    char *buf = malloc(4096);
    esp_err_t err = buf ? ESP_OK : ESP_ERR_NO_MEM;
    size_t n;
    while (err == ESP_OK && (n = fread(buf, 1, 4096, f)) > 0) {
        err = httpd_resp_send_chunk(req, buf, n);
    }
    fclose(f);
    free(buf);
    if (err == ESP_OK) {
        httpd_resp_send_chunk(req, NULL, 0);
    }
    return err;
}

static esp_err_t reboot_post(httpd_req_t *req)
{
    httpd_resp_sendstr(req, "{\"ok\":true}");
    schedule_reboot();
    return ESP_OK;
}

/* Raw .bin upload: POST /api/ota with the application image as the body. */
static esp_err_t ota_post(httpd_req_t *req)
{
    const esp_partition_t *part = esp_ota_get_next_update_partition(NULL);
    if (!part) {
        return send_error(req, "500 Internal Server Error", "no OTA partition");
    }
    if (req->content_len < 1024 || req->content_len > part->size) {
        return send_error(req, "400 Bad Request", "file size is wrong");
    }

    char *buf = malloc(OTA_CHUNK);
    if (!buf) {
        return send_error(req, "500 Internal Server Error", "out of memory");
    }
    esp_ota_handle_t h = 0;
    bool begun = false;
    size_t remaining = req->content_len;
    const char *fail = NULL;
    ESP_LOGI(TAG, "OTA start: %u bytes -> %s", (unsigned)req->content_len, part->label);

    while (remaining > 0) {
        int r = httpd_req_recv(req, buf, MIN(remaining, OTA_CHUNK));
        if (r == HTTPD_SOCK_ERR_TIMEOUT) {
            continue;
        }
        if (r <= 0) {
            fail = "upload interrupted";
            break;
        }
        if (!begun) {
            /* Check the image header and that it is firmware for this project. */
            const size_t desc_off = sizeof(esp_image_header_t) + sizeof(esp_image_segment_header_t);
            if ((uint8_t)buf[0] != ESP_IMAGE_HEADER_MAGIC || (size_t)r < desc_off + sizeof(esp_app_desc_t)) {
                fail = "not an ESP32 application image";
                break;
            }
            const esp_app_desc_t *nd = (const esp_app_desc_t *)(buf + desc_off);
            if (strncmp(nd->project_name, esp_app_get_description()->project_name, sizeof(nd->project_name)) != 0) {
                fail = "firmware is for another project";
                break;
            }
            if (esp_ota_begin(part, OTA_WITH_SEQUENTIAL_WRITES, &h) != ESP_OK) {
                fail = "esp_ota_begin failed";
                break;
            }
            begun = true;
        }
        if (esp_ota_write(h, buf, r) != ESP_OK) {
            fail = "flash write failed";
            break;
        }
        remaining -= r;
    }
    free(buf);

    if (!fail) {
        esp_err_t e = esp_ota_end(h);
        begun = false;
        if (e == ESP_ERR_OTA_VALIDATE_FAILED) {
            fail = "image check failed (wrong chip or damaged file)";
        } else if (e != ESP_OK) {
            fail = "esp_ota_end failed";
        } else if (esp_ota_set_boot_partition(part) != ESP_OK) {
            fail = "cannot select new partition";
        }
    }
    if (begun) {
        esp_ota_abort(h);
    }
    if (fail) {
        ESP_LOGE(TAG, "OTA failed: %s", fail);
        return send_error(req, "400 Bad Request", fail);
    }
    ESP_LOGI(TAG, "OTA done, restarting");
    httpd_resp_sendstr(req, "{\"ok\":true}");
    schedule_reboot();
    return ESP_OK;
}

static void hex_of(const uint8_t *d, int n, char *out)
{
    for (int i = 0; i < n; i++) {
        sprintf(out + i * 2, "%02X", d[i]);
    }
    out[n * 2] = '\0';
}

/* Read-only diagnostic probe, for finding DIDs from a laptop.
 * {"req":2016,"rsp":2024,"data":"22B001"}           -> one request, raw answer
 * {"req":1952,"rsp":1960,"from":45056,"to":45311}  -> 22 xxxx over a range, positive answers
 * {"req":2016,"rsp":2024,"dids":[57345,57346]}       -> 22 xxxx for each listed DID
 * Optional "timeout" in ms (default 60). Only services 01, 09, 21, 22 are sent. */
/* Newest camera frame as a 16-bit BMP (only while page 3 is shown). */
static esp_err_t cam_get(httpd_req_t *req)
{
    const uint8_t *f = camera_frame();
    if (camera_state() != CAM_RUNNING || !f) {
        httpd_resp_set_status(req, "503 Service Unavailable");
        return httpd_resp_sendstr(req, "camera not running: open page 3\n");
    }
    const uint32_t w = CAM_OUT_W, h = CAM_OUT_H, img = w * h * 2, off = 14 + 40 + 12;
    uint8_t hd[14 + 40 + 12] = {0};
    #define PUT32(p, v) do { (p)[0] = (v); (p)[1] = (v) >> 8; (p)[2] = (v) >> 16; (p)[3] = (v) >> 24; } while (0)
    hd[0] = 'B'; hd[1] = 'M';
    PUT32(hd + 2, off + img);
    PUT32(hd + 10, off);
    PUT32(hd + 14, 40);
    PUT32(hd + 18, w);
    PUT32(hd + 22, (uint32_t)(-(int32_t)h));     /* top-down rows */
    hd[26] = 1; hd[28] = 16;
    PUT32(hd + 30, 3);                           /* BI_BITFIELDS */
    PUT32(hd + 34, img);
    PUT32(hd + 54, 0xF800);
    PUT32(hd + 58, 0x07E0);
    PUT32(hd + 62, 0x001F);
    #undef PUT32
    httpd_resp_set_type(req, "image/bmp");
    httpd_resp_send_chunk(req, (const char *)hd, sizeof(hd));
    for (uint32_t o = 0; o < img; o += 8192) {
        const uint32_t n = img - o < 8192 ? img - o : 8192;
        if (httpd_resp_send_chunk(req, (const char *)f + o, n) != ESP_OK) {
            return ESP_FAIL;
        }
    }
    return httpd_resp_send_chunk(req, NULL, 0);
}

static esp_err_t diag_post(httpd_req_t *req)
{
    char *body = read_body(req);
    cJSON *in = body ? cJSON_Parse(body) : NULL;
    free(body);
    const cJSON *jr = cJSON_GetObjectItem(in, "req"), *js = cJSON_GetObjectItem(in, "rsp");
    if (!cJSON_IsNumber(jr) || !cJSON_IsNumber(js)) {
        cJSON_Delete(in);
        return send_error(req, "400 Bad Request", "req and rsp are required");
    }
    const uint16_t rid = jr->valueint, sid = js->valueint;
    const cJSON *jt = cJSON_GetObjectItem(in, "timeout");
    const int tmo = cJSON_IsNumber(jt) ? MAX(10, MIN(jt->valueint, 1000)) : 60;
    const cJSON *jd = cJSON_GetObjectItem(in, "data");
    const cJSON *jf = cJSON_GetObjectItem(in, "from"), *jto = cJSON_GetObjectItem(in, "to");
    static uint8_t rsp[256];               /* httpd runs one handler at a time */
    static char hex[2 * sizeof(rsp) + 1];
    cJSON *o = cJSON_CreateObject();

    if (cJSON_IsString(jd)) {
        uint8_t q[7];
        int n = 0;
        const char *p = jd->valuestring;
        while (p[0] && p[1] && n < 7) {
            char b[3] = {p[0], p[1], 0};
            q[n++] = (uint8_t)strtoul(b, NULL, 16);
            p += 2;
        }
        int r = obd_diag(rid, sid, q, n, rsp, sizeof(rsp), tmo);
        cJSON_AddNumberToObject(o, "n", r);
        if (r > 0) {
            hex_of(rsp, MIN(r, (int)sizeof(rsp)), hex);
            cJSON_AddStringToObject(o, "rsp", hex);
        }
    } else if (cJSON_IsArray(cJSON_GetObjectItem(in, "dids"))) {
        /* 22 xxxx for each DID in the list (at most 128): one snapshot in one call. */
        cJSON *res = cJSON_AddObjectToObject(o, "data");
        const cJSON *it;
        int count = 0;
        cJSON_ArrayForEach(it, cJSON_GetObjectItem(in, "dids")) {
            if (!cJSON_IsNumber(it) || ++count > 128) {
                break;
            }
            const int did = it->valueint & 0xFFFF;
            const uint8_t q[3] = {0x22, did >> 8, did & 0xFF};
            int r = obd_diag(rid, sid, q, 3, rsp, sizeof(rsp), tmo);
            char key[5];
            sprintf(key, "%04X", did);
            if (r > 3 && rsp[0] == 0x62) {
                hex_of(&rsp[3], MIN(r - 3, (int)sizeof(rsp) - 3), hex);
                cJSON_AddStringToObject(res, key, hex);
            } else {
                cJSON_AddNullToObject(res, key);
            }
        }
    } else if (cJSON_IsNumber(jf) && cJSON_IsNumber(jto) && jto->valueint >= jf->valueint &&
               jto->valueint - jf->valueint < 1024 && jto->valueint <= 0xFFFF) {
        cJSON *arr = cJSON_AddArrayToObject(o, "found");
        int negative = 0, silent = 0;
        for (int did = jf->valueint; did <= jto->valueint; did++) {
            const uint8_t q[3] = {0x22, did >> 8, did & 0xFF};
            int r = obd_diag(rid, sid, q, 3, rsp, sizeof(rsp), tmo);
            if (r > 3 && rsp[0] == 0x62) {
                cJSON *e = cJSON_CreateObject();
                cJSON_AddNumberToObject(e, "did", did);
                hex_of(&rsp[3], MIN(r - 3, (int)sizeof(rsp) - 3), hex);
                cJSON_AddStringToObject(e, "data", hex);
                cJSON_AddItemToArray(arr, e);
            } else if (r > 0) {
                negative++;
            } else {
                silent++;
            }
        }
        cJSON_AddNumberToObject(o, "negative", negative);
        cJSON_AddNumberToObject(o, "silent", silent);
    } else {
        cJSON_Delete(o);
        cJSON_Delete(in);
        return send_error(req, "400 Bad Request", "give data, or from/to (at most 1024 DIDs)");
    }
    cJSON_Delete(in);
    send_json(req, o);
    cJSON_Delete(o);
    return ESP_OK;
}

static void start_http(void)
{
    httpd_config_t c = HTTPD_DEFAULT_CONFIG();
    c.max_uri_handlers = 16;
    c.stack_size = 8192;
    c.recv_wait_timeout = 15;
    c.send_wait_timeout = 15;
    c.lru_purge_enable = true;
    httpd_handle_t srv;
    if (httpd_start(&srv, &c) != ESP_OK) {
        ESP_LOGE(TAG, "httpd_start failed");
        return;
    }
    const httpd_uri_t uris[] = {
        { .uri = "/api/cam.bmp", .method = HTTP_GET,  .handler = cam_get },
        { .uri = "/",            .method = HTTP_GET,  .handler = index_get },
        { .uri = "/api/config",  .method = HTTP_GET,  .handler = config_get_h },
        { .uri = "/api/config",  .method = HTTP_POST, .handler = config_post_h },
        { .uri = "/api/live",    .method = HTTP_GET,  .handler = live_get },
        { .uri = "/api/info",    .method = HTTP_GET,  .handler = info_get },
        { .uri = "/api/log",     .method = HTTP_GET,  .handler = log_get },
        { .uri = "/api/reboot",  .method = HTTP_POST, .handler = reboot_post },
        { .uri = "/api/ota",     .method = HTTP_POST, .handler = ota_post },
        { .uri = "/api/diag",    .method = HTTP_POST, .handler = diag_post },
        { .uri = "/api/sdlog",   .method = HTTP_GET,  .handler = sdlog_get },
        { .uri = "/api/sdfile",  .method = HTTP_GET,  .handler = sdfile_get },
    };
    for (size_t i = 0; i < sizeof(uris) / sizeof(uris[0]); i++) {
        httpd_register_uri_handler(srv, &uris[i]);
    }
}

/* ----------------------------------------------------------------- Wi-Fi */

static void wifi_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT) {
        switch (id) {
        case WIFI_EVENT_AP_STACONNECTED:
            s_ap_clients++;
            s_last_client_us = esp_timer_get_time();
            ESP_LOGI(TAG, "client connected (%d)", s_ap_clients);
            break;
        case WIFI_EVENT_AP_STADISCONNECTED:
            s_ap_clients = s_ap_clients > 0 ? s_ap_clients - 1 : 0;
            s_last_client_us = esp_timer_get_time();
            break;
        case WIFI_EVENT_STA_START:
            esp_wifi_connect();
            break;
        case WIFI_EVENT_STA_DISCONNECTED:
            s_sta_ip[0] = '\0';
            vTaskDelay(pdMS_TO_TICKS(3000));   /* event task: short wait before retry */
            esp_wifi_connect();
            break;
        default:
            break;
        }
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        const ip_event_got_ip_t *e = data;
        snprintf(s_sta_ip, sizeof(s_sta_ip), IPSTR, IP2STR(&e->ip_info.ip));
        ESP_LOGI(TAG, "station IP %s (http://%s)", s_sta_ip, s_sta_ip);
    }
}

static void idle_off_cb(void *arg)
{
    const hud_config_t *c = config_get();
    if (!s_wifi_on || c->wifi_off_min == 0 || s_ap_clients > 0 || s_sta_ip[0]) {
        return;
    }
    if (esp_timer_get_time() - s_last_client_us > (int64_t)c->wifi_off_min * 60 * 1000000) {
        ESP_LOGI(TAG, "no client for %d min, Wi-Fi off until restart", c->wifi_off_min);
        esp_wifi_stop();
        s_wifi_on = false;
    }
}

void wifi_web_start(void)
{
#if CONFIG_HUD_WIFI_ENABLE
    const hud_config_t *c = config_get();
    const bool sta = c->sta_ssid[0] != '\0';

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();
    if (sta) {
        esp_netif_create_default_wifi_sta();
    }

    wifi_init_config_t ic = WIFI_INIT_CONFIG_DEFAULT();
    esp_err_t err = esp_wifi_init(&ic);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_wifi_init failed (%s). Is the C6 running esp_hosted firmware?",
                 esp_err_to_name(err));
        return;
    }
    esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event, NULL);
    esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event, NULL);
    esp_wifi_set_storage(WIFI_STORAGE_RAM);

    wifi_config_t ap = { 0 };
    strlcpy((char *)ap.ap.ssid, c->ap_ssid, sizeof(ap.ap.ssid));
    ap.ap.ssid_len = strlen(c->ap_ssid);
    strlcpy((char *)ap.ap.password, c->ap_pass, sizeof(ap.ap.password));
    ap.ap.channel = CONFIG_HUD_AP_CHANNEL;
    ap.ap.max_connection = 3;
    ap.ap.authmode = WIFI_AUTH_WPA2_PSK;
    ap.ap.pmf_cfg.required = false;

    esp_wifi_set_mode(sta ? WIFI_MODE_APSTA : WIFI_MODE_AP);
    esp_wifi_set_config(WIFI_IF_AP, &ap);
    if (sta) {
        wifi_config_t st = { 0 };
        strlcpy((char *)st.sta.ssid, c->sta_ssid, sizeof(st.sta.ssid));
        strlcpy((char *)st.sta.password, c->sta_pass, sizeof(st.sta.password));
        st.sta.threshold.authmode = c->sta_pass[0] ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
        esp_wifi_set_config(WIFI_IF_STA, &st);
    }
    err = esp_wifi_start();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_wifi_start failed: %s", esp_err_to_name(err));
        return;
    }
    s_wifi_on = true;
    s_last_client_us = esp_timer_get_time();
    ESP_LOGI(TAG, "AP \"%s\" up: http://192.168.4.1 or http://hud.local", c->ap_ssid);

    if (mdns_init() == ESP_OK) {
        mdns_hostname_set("hud");
        mdns_instance_name_set("Avante N HUD");
        mdns_service_add(NULL, "_http", "_tcp", 80, NULL, 0);
    }
    start_http();

    const esp_timer_create_args_t t = { .callback = idle_off_cb, .name = "wifi_idle" };
    esp_timer_handle_t th;
    if (esp_timer_create(&t, &th) == ESP_OK) {
        esp_timer_start_periodic(th, 30 * 1000000);
    }
#else
    ESP_LOGI(TAG, "Wi-Fi disabled in menuconfig");
#endif
}

void wifi_web_status(char *out, size_t len)
{
    if (!s_wifi_on) {
        out[0] = '\0';
        return;
    }
    snprintf(out, len, "WiFi %s", config_get()->ap_ssid);
}
