#pragma once

/* Start the data source selected in menuconfig (OBD, DEMO, SNIFF or DID_SCAN).
 * Results go to vehicle_state. */
void obd_start(void);

/* Short text for the status line, e.g. "DEMO". Empty in normal OBD mode. */
const char *obd_mode_name(void);

/* Send one read-only diagnostic request (service 01, 09, 21 or 22, single frame) and wait
 * for the answer. Returns the answer length, -1 on no answer, -2 if CAN is not active
 * for requests (SNIFF/DEMO), -3 for a service that is not allowed. */
#include <stdint.h>
int obd_diag(uint16_t req_id, uint16_t rsp_id, const uint8_t *req, int req_len,
             uint8_t *rsp, int rsp_max, int timeout_ms);

/* Page 2 (value list) shown: read the list values first. */
void obd_set_list_mode(bool on);

/* Page 4 (lab values) shown: read those. Names and current text by index;
 * obd_lab_text returns false when the value is not known. */
void obd_set_lab_mode(bool on);
int obd_lab_count(void);
const char *obd_lab_name(int i);
bool obd_lab_text(int i, char *buf, int len);

/* Raw byte pages (blocks listed in raw_items.h): read the blocks in mask (bit = block
 * index; 0 = none). obd_raw_byte gives -1 while unknown; obd_raw_len 0 unknown, -1 no answer. */
void obd_raw_want(uint64_t mask);
int obd_raw_len(int blk);
int obd_raw_byte(int blk, int byte);
uint32_t obd_raw_reads(int blk);     /* answers received so far, to show the rate */

/* Deep sleep support: one ECU request after a timer wake-up (true = answered),
 * and making the CAN pins safe before sleeping. */
bool obd_probe(void);
void obd_prepare_sleep(void);
