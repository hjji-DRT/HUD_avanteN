# HUD Avante N (CN7 N, 2022)

English | [한국어](README.ko.md)

An ESP32-P4 OBD2 D-CAN multi-page telemetry display, rear camera monitor, and standalone microSD drive logger built for the **2022 Hyundai Avante N / Elantra N (CN7 N, 6-speed manual)**.

![Main HUD Preview](docs/hud_preview.png)

- **Board**: Waveshare `ESP32-P4-WIFI6-Touch-LCD-3.5` (`ST7796` 480×320 SPI LCD, `FT6336` capacitive touch, onboard `ESP32-C6` Wi-Fi 6/BLE via `esp_hosted`, `OV5647` MIPI-CSI camera, microSD slot)
- **Framework**: ESP-IDF 5.5.6 (`~/esp/esp-idf`), LVGL 9.6, Waveshare BSP `esp32_p4_wifi6_touch_lcd_3_5` 2.0.3
- **CAN Safety**: Strictly **read-only** (`0x01`, `0x09`, `0x21`, `0x22` + ISO-TP flow control). Never writes, clears DTCs, resets ECUs, or switches diagnostic sessions.

> [!TIP]
> **Direct-View Mounting Recommended**: This project was originally conceived as a windshield-reflection HUD (and still supports zero-CPU hardware LCD X/Y mirroring in settings). However, real-world daytime driving showed that the LCD panel's backlight is **too dim for clear windshield reflection under sunlight**. Mounting it as a **direct-view display (`orientation 0`, unmirrored)** on the dash is strongly recommended. Bold italic typography with a subtle drop shadow keeps numbers crisp at a glance.

> [!WARNING]
> **Parking Battery Drain Notice (OBD2 Pin 16 Constant +12 V)**: OBD2 pin 16 stays live at +12 V when the engine is off. Although the firmware enters deep sleep after 120 s of ECU silence, its current 5-second periodic CAN wake-up probe keeps vehicle gateway/ECU modules from sleeping and **can drain the 12 V starter battery if left plugged in for 8+ hours**. Until passive wake detection is finalized, **unplug the OBD2 cable when parking for extended periods** or power the board from an ignition-switched (`ACC`/`IG`) fuse tap.

---

## Screen Previews

| Page 1 — Main Gauges | Page 2 — Engine Telemetry (18 items) |
| :---: | :---: |
| ![Main HUD](docs/hud_preview.png) | ![Page 2 Telemetry](docs/page2_preview.png) |
| **LAB — Extended PIDs, TPMS & Odometer** | **BROWSE — Live UDS Block Matrix** |
| ![LAB Page](docs/page4_preview.png) | ![BROWSE Page](docs/browse_preview.png) |
| **RAW — 610 Changing Bytes Watch (11 pages)** | **Rear Camera + PPA Telemetry Overlay** |
| ![RAW Page](docs/raw_preview.png) | ![Camera Overlay](docs/cam_overlay_preview.png) |

Unified top-left turn signal & light-switch indicator states (`OFF` / `AUTO` / Tail / Low Beam / High Beam):

![Light Switch Slot States](docs/light_slot_preview.png)

---

## Key Features

### 1. Multi-Page Display
Swipe left/right or long-press anywhere on the touchscreen to cycle through pages:
- **Page 1 (Main Gauges)**:
  - **Curved Continuous RPM Bar**: 25-RPM resolution along a cubic Bezier curve with 1,000-RPM tick gaps, redline underline, and shift-light flashing; redraws only changed slices.
  - **Split Vacuum / Boost Arc**: Separate blue vacuum and orange boost arcs (`bar` or `psi`) with configurable overboost warning color.
  - **ECU Gear Indicator**: Displays `ECM 0x7E0` DID `E011` byte 13 (`N`, `1`–`6`) directly once stable for 300 ms (blanks cleanly during shift transitions; no noisy RPM/speed guessing).
  - **Fixed-Pitch Speedometer**: 3 equal-width digit slots (`Barlow Black Italic`) so digits never jitter horizontally as speed changes.
  - **Turn Signals & Light Switch**: Left/right indicators framing a single status slot (`OFF`, `AUTO`, tail, headlamp, high beam).
- **Page 2 (Engine Telemetry)**: Two-column, 18-item live readout (`COOLANT`, `OIL`, `INTAKE`, `AMBIENT`, `CATALYST`, `TURBO T`, `BATTERY`, `FUEL`, `BOOST`, `RAIL`, `LOAD`, `THROTTLE`, `PEDAL`, `IGN ADV`, `AFR`, `AFR TGT`, `STFT`, `LTFT`).
- **LAB Page**: Three-column diagnostic page displaying 37 items including odometer (`ODO km`), 4-wheel TPMS pressure/temperature (`TP 1..4`, `TT 1..4`), barometric pressure, fuel/O2 trims, and candidate manufacturer bytes.
- **BROWSE Page**: Full live decimal byte matrix for 42 UDS data blocks across ECM (`0x7E0`), BCM (`0x7A0`), IBU (`0x7A6`), and Cluster (`0x7C6`) with live polling rate (`Hz`). Tap the left/right half of the screen to step backward/forward through blocks.
- **RAW Pages (11 pages)**: Monitors ~610 known-changing bytes (`main/raw_items.h`). Unchanged bytes stay dim blue-gray, changed bytes turn white, and bytes modified within the last 1.5 s light up **yellow** for effortless signal reverse-engineering.
- **Rear Camera Page**: Streams an `OV5647` MIPI-CSI camera (`1280×960` RAW10 → `esp_video` ISP auto-exposure & auto-white-balance → hardware **PPA** crop/scale/rotate to `480×320` RGB565) with a hardware **PPA alpha-blended 56 px bottom bar** (`km/h`, gear, `rpm`), written directly to the SPI LCD bypassing LVGL for high frame rate.

### 2. Standalone microSD Drive Logger (`main/sdlog.c`)
- Insert a FAT32 microSD card and the HUD automatically logs while the ECU is active—no laptop required.
- Reads `/sdcard/SDLOG.CFG` (auto-creates a default config if missing; restricted to read-only diagnostic services `0x01`, `0x09`, `0x21`, `0x22`) and records one JSON Line every ~200 ms to `/sdcard/LOGS/Dnnnn.TXT`.
- Flushes every 2 s (losing at most 2 s on sudden power cut) and closes the file 10 s after ignition off.
- **Double-Tap Event Marker**: Double-tapping the screen while logging writes `{"t": ..., "mark": n}` into the log and flashes `MARK n` on the status line so you can tag moments on the road.
- Download logs wirelessly via `GET /api/sdlog` (file list & status) and `GET /api/sdfile?name=D0001.TXT` (supports `&from=<byte_offset>` resume).

### 3. Wi-Fi Web Console, Live UDS Query & Safe Rollback OTA
- Runs an onboard SoftAP (`HUD-AvanteN`, default password `avanten-hud`) at `http://192.168.4.1` / `http://hud.local` and can simultaneously join a phone hotspot or garage Wi-Fi router (STA mode).
- Configure orientation, RPM scale/redline/shift, speed scale factor, boost unit/warning, day/night brightness & auto-dimming, turn-signal UDS DIDs, and operating mode (`OBD`, `DEMO`, `SNIFF`, `DID_SCAN`) live from any browser.
- **Dual-Slot OTA (`partitions.csv`)**: Upload `build/hud_avanten.bin` over Wi-Fi. Bootloader rollback is enabled—if a new image crashes or fails to confirm boot (`esp_ota_mark_app_valid_cancel_rollback`), the board automatically reverts to the previous working slot (verified on hardware).
- **Live Read-Only Diagnostics (`POST /api/diag`)**: Query single PIDs/DIDs, DID lists, or UDS `0x22` ranges live over HTTP JSON without rebooting.

---

## Hardware Wiring

| OBD2 Pin | Signal | Connection |
| :---: | :--- | :--- |
| **6** | `CAN-H` | CAN Transceiver `CANH` |
| **14** | `CAN-L` | CAN Transceiver `CANL` |
| **4, 5** | `GND` | Transceiver `GND`, Board `GND`, DC-DC `GND` |
| **16** | `+12 V` (Constant) | 12 V → 5 V DC-DC Buck Converter → Board USB 5 V *(or use an `ACC`/`IG` fuse tap)* |

| CAN Transceiver | ESP32-P4 |
| :--- | :--- |
| `TXD` (`D`) | `GPIO 5` (`HUD_CAN_TX_GPIO`) |
| `RXD` (`R`) | `GPIO 4` (`HUD_CAN_RX_GPIO`) |
| `VCC` | `3.3 V` (`SN65HVD230`, `TJA1051T/3`, etc.) |

**Wiring Notes**:
- Use a **3.3 V I/O** CAN transceiver (`SN65HVD230` or `TJA1051T/3`). 5 V-only transceivers (`TJA1050`) output 5 V on `RXD` and require level shifting.
- Most breakout modules ship with a **120 Ω termination resistor** soldered onboard. **Remove it**—the vehicle's OBD2 bus is already terminated.

---

## Verified CN7 N (2022 Avante N / Elantra N 6MT) Data Map

| Signal | Source (OBD2 / UDS `0x22`) | Conversion / Notes |
| :--- | :--- | :--- |
| **RPM** | Mode `01` PID `0x0C` | Polled ~25 Hz |
| **Vehicle Speed** | Mode `01` PID `0x0D` | Adjustable via `HUD_SPEED_SCALE_PERCENT` to match cluster |
| **Boost Pressure** | PID `0x87` (preferred) or `0x0B − 0x33` | `0x0B` saturates at 255 kPa (~1.5 bar gauge); auto-selects `0x87` when supported |
| **Gear Position** | ECM `0x7E0/0x7E8` DID `E011` byte `13` | `0` = Neutral/Stopped, `1`–`6` = Gear (input-shaft/wheel ratio; held 300 ms) |
| **Turn Signals** | IBU `0x7A6/0x7AE` DID `B303` byte `4` | `0x40` Left, `0x80` Right (stalk state; hazard button not reflected here) |
| **Light Switch** | IBU `0x7A6/0x7AE` DID `B303` byte `4` | `0x08` OFF, `0x04` AUTO, `0x02` Tail, `0x01` Headlamp, `0x10` High Beam |
| **Engine Oil Temp** | ECM `0x7E0/0x7E8` DID `E091` byte `123` | `raw − 40` (°C) (standard PID `0x5C` is unsupported on this ECU) |
| **Turbo Temp (`TURBO T`)** | ECM `0x7E0/0x7E8` DID `E091` bytes `141–142` (LE) | `raw × 0.05` (°C) — slow-cooling turbine/component thermal model, not raw EGT |
| **Coolant / Intake / Ambient / Cat / Batt** | Mode `01` PIDs `0x05`, `0x0F`, `0x46`, `0x3C`, `0x42` | Standard OBD2 scaling |
| **Odometer** | Cluster `0x7C6/0x7CE` DID `B002` bytes `6–8` (BE) | Total distance in `km` (24-bit big-endian) |
| **TPMS (4 Wheels)** | BCM `0x7A0/0x7A8` DID `C00B` (4 × 5 bytes from byte `4`) | Pressure = `raw / 5` (`psi`), Temp = `raw − 50` (°C) |

---

## Touch Controls

| Gesture | Action |
| :--- | :--- |
| **Single Tap** | Cycles brightness for the active mode (Day: `40 → 70 → 100%`, Night: `5 → 10 → 20 → 35 → 50%`) |
| **Double Tap** *(while SD logging)* | Inserts an event marker (`{"mark": n}`) into the current SD log and shows `MARK n` |
| **Swipe Left / Right** | Switches to the next / previous page |
| **Long Press** | Advances to the next page (or wakes a blanked screen) |
| **Tap on Camera Page** | Cycles camera orientation (`0°` / `180°` / mirror / flip, saved in NVS) |
| **Tap Left / Right Half on BROWSE Page** | Steps to the previous / next UDS block or byte slice |
| **Tap Blanked Screen** | Wakes the display for 30 s |

---

## Build & Flash

```bash
# 1. Generate LVGL C fonts from Barlow TTFs (requires Node.js; needed once)
./fonts/gen_fonts.sh

# 2. Load ESP-IDF 5.5.6 environment
. ~/esp/esp-idf/export.sh

# 3. Set target and (optionally) customize defaults
idf.py set-target esp32p4
idf.py menuconfig

# 4. First-time USB flash (required once for custom 2-slot OTA partition & rollback bootloader)
idf.py -p /dev/cu.usbmodem* flash monitor
```

- **Chip Revision Note**: Default config targets ESP32-P4 revision `v3.1+`. If `esptool` reports an earlier chip (e.g. `revision v1.x`), enable `Component config → Hardware Settings → Chip revision → Select ESP32-P4 revisions <3.0` in `idf.py menuconfig` and rebuild.
- **Subsequent Updates**: Connect to `HUD-AvanteN` Wi-Fi (or shared hotspot), open `http://hud.local` (`http://192.168.4.1`), and upload `build/hud_avanten.bin`.

---

## Desktop Tools (No Hardware Required)

- **Web Console Mock Server**:
  ```bash
  python3 tools/mock_server.py
  # Open http://127.0.0.1:8766 (serves main/web/index.html with simulated vehicle data)
  ```
- **Layout Preview**:
  ```bash
  python3 -m http.server 8765
  # Open http://localhost:8765/tools/preview.html
  ```
- **In-Car Diagnostic & Capture Scripts (`tools/drive/`)**:
  - `drivecap.py`, `fastcap.py` (`--gear`), `modscan.py` (`--sniff`), `pedaltest.py`, `pidmulti.py` — talk to `http://hud.local` (override with `HUD=http://<ip>`) over `/api/diag`.

---

## Project Structure

| Path | Description |
| :--- | :--- |
| `main/main.c` | Display bring-up, orientation, smooth day/night brightness, screen blanking & deep sleep |
| `main/obd.c` | TWAI CAN driver, ISO-TP, Mode 01 & UDS `0x22` polling, `/api/diag`, `DEMO`/`SNIFF`/`DID_SCAN` |
| `main/hud_ui.c` | Multi-page LVGL UI (Main HUD, Page 2 Telemetry, LAB, BROWSE, RAW, touch gestures) |
| `main/rpm_sweep.c` | Incremental Bezier-curve RPM bar renderer |
| `main/camera.c` | `OV5647` MIPI-CSI V4L2/ISP capture, PPA crop/scale/rotate, direct SPI LCD streaming |
| `main/cam_overlay.c` | 56 px speed/gear/RPM bottom band blended via ESP32-P4 hardware PPA |
| `main/sdlog.c` | Standalone microSD JSONL drive logger (`SDLOG.CFG`, touch marks, HTTP download) |
| `main/config.c` | Thread-safe configuration store (NVS persistence, JSON serialization, validation) |
| `main/wifi_web.c` | ESP32-C6 `esp_hosted` Wi-Fi (AP+STA), HTTP API server, rollback-safe OTA |
| `main/web/index.html` | Embedded single-page web configuration & live diagnostic UI |
| `main/raw_items.h` | Auto-generated watch list of 42 UDS blocks and ~610 changing bytes |
| `components/espressif__esp_video/` | Patched `esp_video` component for ESP-IDF 5.5.6 ISP pipeline |
| `tools/` | Mock web server, HTML layout preview, UDS raw-item generator, and laptop capture scripts |
| [`docs/WORKLOG.md`](docs/WORKLOG.md) | Detailed chronological engineering & in-car testing log (in Korean) |

---

## License

Released under the [MIT License](LICENSE).
- Bundled Barlow fonts (`fonts/src/`) are licensed under the [SIL Open Font License 1.1](fonts/src/OFL.txt).
- Patched `esp_video` component (`components/espressif__esp_video/`) is licensed under the [Apache License 2.0](components/espressif__esp_video/LICENSE).
