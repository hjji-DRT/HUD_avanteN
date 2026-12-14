# HUD Avante N (CN7 N, 2022)

[English](README.md) | 한국어

**2022 현대 아반떼 N (CN7 N, 6단 수동)** 차량의 OBD2 D-CAN 데이터를 읽어 실시간 게이지·센서 값·UDS 원시 데이터 탐색·후방 카메라 오버레이를 표시하고, microSD 카드에 주행 로그를 단독 기록하는 ESP32-P4 기반 멀티 페이지 디스플레이입니다.

![메인 HUD 미리보기](docs/hud_preview.png)

- **보드**: Waveshare `ESP32-P4-WIFI6-Touch-LCD-3.5` (`ST7796` 480×320 SPI LCD, `FT6336` 정전식 터치, `esp_hosted` 기반 온보드 `ESP32-C6` Wi-Fi 6/BLE, `OV5647` MIPI-CSI 카메라, microSD 슬롯)
- **프레임워크**: ESP-IDF 5.5.6 (`~/esp/esp-idf`), LVGL 9.6, Waveshare BSP `esp32_p4_wifi6_touch_lcd_3_5` 2.0.3
- **CAN 안전 원칙**: 읽기 전용 서비스(`0x01`, `0x09`, `0x21`, `0x22`)와 ISO-TP 흐름 제어만 송신합니다. ECU 쓰기, 고장 코드 삭제, 리셋, 진단 세션 변경은 일절 수행하지 않습니다.

> [!TIP]
> **직시형(Direct-View) 설치 권장**: 처음에는 앞유리에 반사해 보는 반사식 HUD로 기획해 패널 하드웨어 좌우 반전과 이중 반사 대비 굵은 이탤릭 글꼴까지 구현했으나, 실제 주간 주행에서 확인한 결과 **이 보드의 액정 밝기가 앞유리 반사용으로는 어두워 낮 시간 시인성이 부족합니다**. 따라서 앞유리 반사식 대신 **대시보드 위에 바로 세워 보는 직시형(화면 방향 `0`, 반전 없음)으로 제작·설치하는 것을 권장**합니다(직시형에서도 입체감을 살리기 위해 큰 숫자 뒤에 우하단 그림자를 렌더링합니다).

> [!WARNING]
> **장시간 주차 시 배터리 방전 주의 (OBD2 16번 핀 상시 12 V)**: OBD2 16번 핀은 시동을 꺼도 상시 +12 V가 공급됩니다. 현재 펌웨어는 ECU 무응답 120초 뒤 딥 슬립에 들어가지만, 5초마다 깨어나 시동 확인용 CAN 요청을 1회 보내는 동작 때문에 차량 게이트웨이·모듈이 잠들지 못해 **약 8시간 이상 꽂아 두면 차량 시동 배터리가 방전될 수 있습니다** (실차 시험에서 확인). CAN 무송신 기상 방식으로 수정하기 전까지는 **장시간 주차 시 OBD 케이블을 분리**하거나, 퓨즈 박스 `ACC`/`IG` 전원으로 배선해 시동과 함께 전원이 꺼지도록 구성하세요.

---

## 화면 미리보기

| 1페이지 — 메인 게이지 화면 | 2페이지 — 엔진 센서 목록 (18개 항목) |
| :---: | :---: |
| ![메인 HUD](docs/hud_preview.png) | ![2페이지 센서 목록](docs/page2_preview.png) |
| **LAB — 확장 PID·TPMS·누적 주행거리** | **BROWSE — 실시간 UDS 데이터 블록 탐색기** |
| ![LAB 페이지](docs/page4_preview.png) | ![BROWSE 페이지](docs/browse_preview.png) |
| **RAW — 실시간 변화 바이트 감시 (11페이지, 610개)** | **후방 카메라 + 하드웨어 PPA 주행 정보 오버레이** |
| ![RAW 페이지](docs/raw_preview.png) | ![카메라 오버레이](docs/cam_overlay_preview.png) |

좌측 상단 방향지시등 및 통합 라이트 스위치 상태 아이콘 (`OFF` / `AUTO` / 미등 / 전조등 / 하이빔):

![라이트 스위치 상태 아이콘](docs/light_slot_preview.png)

---

## 주요 기능

### 1. 멀티 페이지 화면 구성
터치스크린을 좌·우로 스와이프하거나 길게 누르면 페이지가 전환됩니다.
- **1페이지 (메인 게이지)**:
  - **곡선 연속 RPM 바**: 3차 베지어 곡선을 따라 25 RPM 단위로 채워지며 1,000 RPM 간격 눈금 틈, 레드존 밑줄, 시프트 라이트 점멸을 지원합니다. 바뀐 구간만 부분 갱신합니다.
  - **진공/부스트 분리형 아크 게이지**: 0 kPa 기준으로 진공(파란색)과 부스트(주황색)를 분리 표시하며(`bar` / `psi` 선택), 설정 압력 초과 시 경고색으로 바뀝니다.
  - **ECU 기어 단수 표시**: ECM `0x7E0` DID `E011` byte 13 값(`N`, `1`–`6`)을 직접 읽어 0.3초 이상 유지된 단수만 깔끔하게 표시합니다 (변속 중 거치는 숫자는 숨기며, 부정확한 RPM/속도 비율 추정은 사용하지 않음).
  - **고정 폭 속도계**: 세 자리 숫자를 동일 폭 슬롯에 개별 배치해(`Barlow Black Italic`) 숫자가 바뀔 때 좌우로 흔들리지 않습니다.
  - **방향지시등 & 라이트 스위치 슬롯**: 좌·우 방향지시등 화살표 사이에 현재 라이트 스위치 위치(`OFF`, `AUTO`, 미등, 전조등, 하이빔)를 한 칸 아이콘으로 표시합니다.
- **2페이지 (엔진 센서 목록)**: 2열 9행 총 18개 항목(`COOLANT`, `OIL`, `INTAKE`, `AMBIENT`, `CATALYST`, `TURBO T`, `BATTERY`, `FUEL`, `BOOST`, `RAIL`, `LOAD`, `THROTTLE`, `PEDAL`, `IGN ADV`, `AFR`, `AFR TGT`, `STFT`, `LTFT`) 실시간 표시.
- **LAB 페이지**: 누적 주행거리(`ODO km`), 4륜 TPMS 공기압·온도(`TP 1..4`, `TT 1..4`), 대기압, 연료/산소 센서 트림 및 미확인 후보 바이트 등 37개 항목을 3열로 표시합니다.
- **BROWSE 페이지**: ECM(`0x7E0`), BCM(`0x7A0`), IBU(`0x7A6`), 계기판(`0x7C6`) 등 42개 UDS 블록의 전체 바이트와 응답 속도(`Hz`)를 격자로 실시간 표시합니다. 화면 왼쪽/오른쪽 절반을 탭해 이전/다음 블록으로 넘깁니다.
- **RAW 페이지 (11페이지)**: 주행 중 값이 변하는 약 610개 바이트(`main/raw_items.h`)를 모아 감시합니다. 페이지 진입 후 안 바뀐 값은 어두운 회청색, 한 번이라도 바뀐 값은 **흰색**, 최근 1.5초 이내 바뀐 값은 **노란색**으로 강조되어 차 안에서 스위치를 조작하며 신호를 바로 찾을 수 있습니다.
- **후방 카메라 + 하단 주행 정보 띠**: `OV5647` MIPI-CSI 카메라(`1280×960` RAW10 → `esp_video` ISP 자동 노출·화이트밸런스 → 하드웨어 **PPA** 크롭·스케일·회전 → `480×320` RGB565) 영상 하단 56 px 영역에 속도·기어·RPM 오버레이를 **PPA 하드웨어 알파 블렌딩**으로 합성한 뒤, LVGL을 거치지 않고 패널에 직접 전송해 높은 프레임 속도를 유지합니다.

### 2. microSD 단독 주행 로거 (`main/sdlog.c`)
- FAT32 포맷 microSD 카드를 꽂아 두면 노트북 없이도 시동이 켜져 ECU가 응답하는 동안 자동으로 주행 데이터를 기록합니다.
- `/sdcard/SDLOG.CFG`(없으면 기본 파일 자동 생성, 읽기 전용 서비스만 허용)에 적힌 요청들을 약 200 ms 주기로 읽어 `/sdcard/LOGS/Dnnnn.TXT`에 JSON Lines 형식으로 저장합니다.
- 2초마다 카드에 `flush`/`fsync`하여 시동 차단 시 손실을 최대 2초로 줄이고, ECU 응답이 끊기면 10초 뒤 파일을 안전하게 닫습니다.
- **더블 탭 이벤트 마크**: 기록 중 화면을 두 번 탭하면 로그에 `{"t": ..., "mark": n}` 줄을 즉시 남기고 화면 하단에 `MARK n`을 2초간 표시해 주행 중 특정 시점을 쉽게 표시할 수 있습니다.
- Wi-Fi 웹 API(`GET /api/sdlog`, `GET /api/sdfile?name=D0001.TXT&from=...`)로 카드의 로그 목록 확인 및 이어받기가 가능합니다.

### 3. Wi-Fi 웹 설정·실시간 진단·자동 롤백 OTA
- 부팅 시 자체 AP(`HUD-AvanteN`, 기본 비밀번호 `avanten-hud`)를 열며(`http://192.168.4.1` 또는 `http://hud.local`), 휴대폰 핫스팟이나 공유기(STA) 동시 접속도 지원합니다.
- 화면 방향, RPM 눈금·레드존·시프트, 속도 보정 비율, 부스트 단위·경고치, 주간·야간 밝기 및 자동 전환 기준, 방향지시등 DID, 동작 모드(`OBD`, `DEMO`, `SNIFF`, `DID_SCAN`)를 브라우저에서 즉시 변경할 수 있습니다.
- **2슬롯 자동 롤백 OTA (`partitions.csv`)**: 웹에서 `build/hud_avanten.bin`을 무선 업로드합니다. 새 펌웨어가 정상 부팅 확인 전에 멈추거나 재부팅되면 부트로더가 자동으로 이전 정상 슬롯으로 복귀합니다 (실차에서 3회 연속 롤백 복귀 검증 완료).
- **실시간 읽기 진단 (`POST /api/diag`)**: 재부팅 없이 노트북에서 단일 요청, DID 목록, UDS `0x22` 범위를 실시간 조회할 수 있습니다 (읽기 전용 서비스 `01`, `09`, `21`, `22`만 허용).

---

## 1. 하드웨어 배선

| OBD2 핀 | 신호 | 연결 |
| :---: | :--- | :--- |
| **6** | `CAN-H` | 트랜시버 `CANH` |
| **14** | `CAN-L` | 트랜시버 `CANL` |
| **4, 5** | `GND` | 트랜시버 `GND`, 보드 `GND`, DC-DC `GND` |
| **16** | `+12 V` (상시) | DC-DC 12→5 V → 보드 USB 5 V *(장기 주차 시 방전 방지를 위해 `ACC`/`IG` 퓨즈 탭 권장)* |

| CAN 트랜시버 | ESP32-P4 |
| :--- | :--- |
| `TXD` (`D`) | `GPIO 5` (`HUD_CAN_TX_GPIO`) |
| `RXD` (`R`) | `GPIO 4` (`HUD_CAN_RX_GPIO`) |
| `VCC` | `3.3 V` (`SN65HVD230`, `TJA1051T/3` 등) |

**배선 주의사항**:
- 트랜시버는 반드시 **3.3 V I/O 제품**(`SN65HVD230`, `TJA1051T/3` 등)을 사용합니다. 5 V 전용 `TJA1050`은 `RXD`에 5 V가 출력되어 레벨 변환이 필요합니다.
- 시중 트랜시버 모듈 대부분에 달린 **120 Ω 종단 저항은 반드시 제거**합니다 (차량 CAN 버스는 이미 양단이 종단되어 있음).

---

## 2. CN7 N (2022 아반떼 N 6단 수동) 실차 확인 데이터

| 항목 | 출처 (OBD2 / UDS `0x22`) | 변환식 및 비고 |
| :--- | :--- | :--- |
| **RPM** | Mode `01` PID `0x0C` | 초당 약 25회 폴링 |
| **속도** | Mode `01` PID `0x0D` | 계기판 대비 오차는 `HUD_SPEED_SCALE_PERCENT`로 보정 |
| **부스트 압력** | PID `0x87` (우선) 또는 `0x0B − 0x33` | `0x0B`는 255 kPa(약 1.5 bar) 상한이 있어 부팅 시 지원 확인 후 `0x87` 우선 사용 |
| **기어 단수** | ECM `0x7E0/0x7E8` DID `E011` byte `13` | `0` 중립/정지, `1`–`6`단 (입력축/바퀴 회전비 기반, 0.3초 유지 시 표시) |
| **방향지시등** | IBU `0x7A6/0x7AE` DID `B303` byte `4` | `0x40` 좌, `0x80` 우 (레버 스위치 상태이며 비상등은 여기에 나타나지 않음) |
| **라이트 스위치** | IBU `0x7A6/0x7AE` DID `B303` byte `4` | `0x08` OFF, `0x04` AUTO, `0x02` 미등, `0x01` 전조등, `0x10` 하이빔 |
| **엔진 오일 온도** | ECM `0x7E0/0x7E8` DID `E091` byte `123` | `raw − 40` (°C) (표준 PID `0x5C` 미지원 ECU) |
| **터보 온도 (`TURBO T`)** | ECM `0x7E0/0x7E8` DID `E091` byte `141–142` (LE) | `raw × 0.05` (°C) — 실시간 배기가스가 아닌 천천히 식는 터빈 부품 온도 모델 |
| **수온·흡기·외기·촉매·전압** | Mode `01` PID `0x05`, `0x0F`, `0x46`, `0x3C`, `0x42` | 표준 OBD2 변환식 |
| **누적 주행거리** | 계기판 `0x7C6/0x7CE` DID `B002` byte `6–8` (BE) | `km` (24비트 빅 엔디언) |
| **TPMS (4륜)** | BCM `0x7A0/0x7A8` DID `C00B` (byte `4`부터 5바이트×4) | 공기압 `raw / 5` (`psi`), 온도 `raw − 50` (°C) (바퀴 순서 미확정) |

---

## 3. 터치 조작

| 조작 | 동작 |
| :--- | :--- |
| **짧게 한 번 탭** | 현재 적용 중인 주간/야간 밝기 단계 변경 (주간 `40 → 70 → 100%`, 야간 `5 → 10 → 20 → 35 → 50%`) |
| **빠르게 두 번 탭** *(SD 로깅 중)* | 현재 SD 로그 파일에 `{"mark": n}` 마크 기록 및 화면 하단에 `MARK n` 표시 |
| **좌 / 우 스와이프** | 다음 / 이전 페이지로 전환 |
| **길게 누름** | 다음 페이지로 전환 (화면이 꺼진 상태에서는 화면 깨우기) |
| **카메라 페이지에서 탭** | 카메라 화면 회전/반전 전환 (`0°` / `180°` / 좌우 반전 / 상하 반전, NVS 저장) |
| **BROWSE 페이지 좌/우 절반 탭** | 이전 / 다음 UDS 데이터 블록(또는 바이트 구간)으로 이동 |
| **꺼진 화면 탭** | 30초 동안 화면 켜기 |

---

## 4. 빌드 및 플래시

```bash
# 1. Barlow 원본 폰트(SIL OFL)를 LVGL C 폰트로 변환 (Node.js 필요, 최초 1회)
./fonts/gen_fonts.sh

# 2. ESP-IDF 5.5.6 환경 불러오기
. ~/esp/esp-idf/export.sh

# 3. 타깃 설정 및 기본값 조정(선택)
idf.py set-target esp32p4
idf.py menuconfig

# 4. 최초 1회 USB 플래시 (2슬롯 OTA 파티션 및 롤백 부트로더 적용)
idf.py -p /dev/cu.usbmodem* flash monitor
```

- **칩 리비전 참고**: 기본 설정은 ESP32-P4 리비전 `v3.1` 이상 기준입니다. 플래시 중 `Chip is ESP32-P4 (revision v1.x)`처럼 `v3.0` 미만으로 표시되면 `idf.py menuconfig` → `Component config → Hardware Settings → Chip revision`에서 `Select ESP32-P4 revisions <3.0`을 켜고 다시 빌드하세요.
- **이후 업데이트**: 노트북에서 `HUD-AvanteN` Wi-Fi(또는 함께 연결된 핫스팟)에 접속해 `http://hud.local` (`http://192.168.4.1`)에서 `build/hud_avanten.bin`을 OTA 업로드합니다.

---

## 5. PC 미리보기 및 개발 도구

- **보드 없이 웹 설정 페이지 시험**:
  ```bash
  python3 tools/mock_server.py
  # 브라우저에서 http://127.0.0.1:8766 접속 (원본: main/web/index.html)
  ```
- **화면 레이아웃 미리보기**:
  ```bash
  python3 -m http.server 8765
  # 브라우저에서 http://localhost:8765/tools/preview.html 접속
  ```
- **실차 진단·기록 스크립트 (`tools/drive/`)**:
  - `drivecap.py`, `fastcap.py` (`--gear`), `modscan.py` (`--sniff`), `pedaltest.py`, `pidmulti.py` — 기본 주소 `http://hud.local`(`HUD=http://<IP>` 환경변수로 변경 가능)의 `/api/diag`를 통해 데이터를 수집합니다.

---

## 6. 파일 구성

| 경로 | 설명 |
| :--- | :--- |
| `main/main.c` | 디스플레이 초기화, 방향·주야간 밝기 제어, 무응답 화면 끄기 및 딥 슬립 |
| `main/obd.c` | TWAI CAN 드라이버, ISO-TP, Mode 01·UDS `0x22` 폴링, `/api/diag`, `DEMO`/`SNIFF`/`DID_SCAN` |
| `main/hud_ui.c` | 멀티 페이지 LVGL 화면 (메인 게이지, 2페이지 센서 목록, LAB, BROWSE, RAW, 터치 제스처) |
| `main/rpm_sweep.c` | 3차 베지어 곡선 RPM 바 (변경된 슬라이스만 부분 렌더링) |
| `main/camera.c` | `OV5647` MIPI-CSI V4L2/ISP 캡처, PPA 크롭·스케일·회전 및 패널 직접 출력 |
| `main/cam_overlay.c` | 카메라 화면 하단 56 px 속도·기어·RPM 띠 생성 및 PPA 하드웨어 블렌딩 |
| `main/sdlog.c` | microSD 단독 주행 로거 (`SDLOG.CFG`, 더블 탭 마크, 웹 파일 목록·다운로드) |
| `main/config.c` | 설정 관리 (NVS 저장, 스레드 안전 스냅샷 복사, 웹 JSON 직렬화 및 유효성 검사) |
| `main/wifi_web.c` | ESP32-C6 `esp_hosted` Wi-Fi(AP+STA), 웹 서버, 자동 롤백 OTA |
| `main/web/index.html` | 펌웨어 내장 단일 페이지 웹 설정 및 실시간 로그·진단 UI |
| `main/raw_items.h` | 42개 UDS 블록 및 약 610개 변화 바이트 감시 목록 |
| `components/espressif__esp_video/` | ESP-IDF 5.5.6 호환 패치가 적용된 `esp_video` 컴포넌트 |
| `tools/` | 웹 목업 서버, 레이아웃 미리보기, RAW 항목 생성기 및 실차 데이터 수집 스크립트 |
| [`docs/WORKLOG.md`](docs/WORKLOG.md) | 날짜별 상세 개발 지시 사항, 실차 실험 및 신호 분석 기록 |

---

## 7. 라이선스

[MIT License](LICENSE)로 배포됩니다.
- 포함된 Barlow 글꼴(`fonts/src/`)은 [SIL Open Font License 1.1](fonts/src/OFL.txt)을 따릅니다.
- 패치된 `esp_video` 컴포넌트(`components/espressif__esp_video/`)는 [Apache License 2.0](components/espressif__esp_video/LICENSE)을 따릅니다.
