#pragma once
#include <stdbool.h>
#include <stddef.h>

/*
 * Drive log on the microSD card.
 *
 * While the ECU answers, a task reads the requests listed in /sdcard/SDLOG.CFG (read-only
 * diagnostic services only, through obd_diag) and writes one JSON line per cycle to
 * /sdcard/LOGS/Dnnnn.TXT. A new file starts for each drive; the file is closed 10 s after
 * the ECU goes silent. Data is flushed to the card every 2 s.
 *
 * No card: the HUD runs as before.
 */
void sdlog_start(void);

/* Write a mark line (touch: double tap). Returns the mark number, 0 when not logging. */
int sdlog_mark(void);

/* true while a log file is open. */
bool sdlog_active(void);

/* Short text for the screen: "SD 12", "SD ERR", "" (no card). */
void sdlog_status(char *buf, size_t n);

/* JSON for /api/sdlog: state, current file, list of log files. Caller frees. */
struct cJSON;
struct cJSON *sdlog_info_json(void);

/* Full path of a log file for download, or false if the name is not a log file. */
bool sdlog_file_path(const char *name, char *path, size_t n);
