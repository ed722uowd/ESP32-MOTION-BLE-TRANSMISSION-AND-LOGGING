# ESP32 DevKit V1 — IMU BLE Logger

Real-time motion data acquisition on an **ESP32 DevKit V1 (WROOM-32)**, streamed live over BLE and logged to an SD card under FreeRTOS with strict timing and robustness guarantees.

---

## Schematic

The KiCad schematic (`esp32_project_schematic.pdf`) is included in the project root. It shows the full wiring of the ESP32 DevKit V1, MPU-6050, and SD card reader.

> **File:** `esp32_project_schematic.pdf` — open with any PDF viewer or KiCad.

![Schematic](esp32_project_schematic.pdf)

---

## Hardware wiring

All GPIO assignments match the schematic (`esp32_project_schematic.pdf`, rev. vJUNE\_2026) and are defined in `include/config.h`. I2C is initialised at **400 kHz** fast-mode.

| Signal     | ESP32 DevKit V1 GPIO | Module pin            |
|------------|----------------------|-----------------------|
| I2C SDA    | GPIO 21              | MPU-6050 SDA          |
| I2C SCL    | GPIO 22              | MPU-6050 SCL          |
| MPU INT    | GPIO 4               | MPU-6050 INT *(optional)* |
| SD MOSI    | GPIO 23              | SD MOSI / DI          |
| SD MISO    | GPIO 19              | SD MISO / DO          |
| SD SCK     | GPIO 18              | SD CLK                |
| SD CS      | GPIO 5               | SD CS                 |
| 3.3 V      | 3V3                  | MPU-6050 VCC, SD VCC  |
| GND        | GND                  | MPU-6050 GND, SD GND  |

> **Note:** The MPU-6050's AD0 pin is tied to GND, giving I2C address `0x68` (WHO\_AM\_I = `0x70` confirmed at runtime).
> All pins are configurable in `include/config.h`.

---

## Directory layout

```
phd_proj_ble_imu_esp32/
├── include/
│   ├── config.h          # All tuneable constants (pins, rates, sizes)
│   ├── types.h           # Shared data structures + CRC-8
│   ├── ring_buffer.h     # Lock-free SP/SC ring buffer
│   ├── jitter.h          # Rolling timing jitter tracker
│   ├── imu.h             # imu.cpp prototypes
│   └── sd_import.h       # sd_import.cpp prototypes
├── src/
│   ├── main.cpp          # Hardware init + FreeRTOS task launch
│   ├── imu.cpp           # Low-level MPU-6050 I2C driver
│   ├── task_imu.cpp      # IMU sampling task (Core 1, 100 Hz)
│   ├── task_feature.cpp  # Feature computation + packet assembly
│   ├── task_ble.cpp      # BLE advertising + GATT notifications
│   ├── task_sd.cpp       # SD card logging + file rotation
│   ├── sd_import.cpp     # SD mount / file helpers
│   ├── test_imu.cpp      # On-device IMU smoke test
│   ├── test_ble.cpp      # On-device BLE smoke test
│   └── test_sd.cpp       # On-device SD smoke test
├── integration/
│   └── test_imu.cpp      # Integration-level IMU test
├── test/
│   └── test_unit.cpp     # Native unit tests (PlatformIO native env)
├── esp32_project_schematic.pdf   # KiCad schematic (A4, vJUNE_2026)
├── task_flow.png         # RTOS data-flow diagram
└── platformio.ini
```

---

## Build and flash

```bash
# Install PlatformIO CLI (or use the VS Code extension)
pip install platformio

# Build firmware for ESP32 DevKit V1
pio run -e esp32dev

# Flash and open the serial monitor
pio run -e esp32dev -t upload && pio device monitor
```

### Run unit tests (native, no hardware required)

```bash
pio test -e native_test
```

Expected output:
```
test/test_unit.cpp:30:test_ble_payload_size                    [PASSED]
test/test_unit.cpp:40:test_ble_payload_crc_zero                [PASSED]
test/test_unit.cpp:55:test_ble_payload_crc_detects_corruption  [PASSED]
test/test_unit.cpp:70:test_crc8_known_vector                   [PASSED]
test/test_unit.cpp:83:test_ring_buffer_basic                   [PASSED]
test/test_unit.cpp:107:test_ring_buffer_overflow_drop_policy   [PASSED]
test/test_unit.cpp:132:test_ring_buffer_fifo_order             [PASSED]
test/test_unit.cpp:152:test_ring_buffer_drain                  [PASSED]
test/test_unit.cpp:176:test_ring_buffer_wraparound             [PASSED]

9 Tests 0 Failures 0 Ignored
```

---

## RTOS architecture

### Tasks and priorities

| Task          | Core | Priority      | Period                  |
|---------------|------|---------------|-------------------------|
| `imuTask`     | 1    | 5 (highest)   | 10 ms (100 Hz normal) / 20 ms (50 Hz LP) |
| `featureTask` | 0    | 3             | event-driven            |
| `bleTask`     | 0    | 2             | 100 ms notify / 1 s LP  |
| `sdTask`      | 0    | 2             | queue-driven            |

`imuTask` is pinned to Core 1 because the BT/WiFi stack consumes variable CPU slices on Core 0, which would corrupt the fixed-rate schedule.

### Inter-task communication

```
MPU-6050
   │ I2C read (every 10 ms @ 100 Hz)
   ▼
imuTask ──rb_push()──► RingBuffer (256 × ImuSample_t, lock-free)
                              │
                              │ rb_drain() on EVT_IMU_SAMPLE_READY
                              ▼
                        featureTask
                         │          │
              xQueueSend │          │ xQueueSend
                         ▼          ▼
                  BlePayload_t   SdLogRecord_t
                  queue (8)      queue (64)
                         │          │
                    bleTask      sdTask
                         │          │
                    BLE notify   SD CSV write
```

### Drop policy (explicit)

The ring buffer uses **overwrite-oldest** on overflow: if `featureTask` falls behind, `imuTask` increments `rb.dropped` and overwrites the oldest sample. This is preferable to blocking the IMU task (which would violate the timing guarantee). The `BlePayload_t` sequence number allows the BLE client to detect gaps.

For the queues, `featureTask` pops-oldest-then-pushes when either downstream queue is full, maintaining bounded memory while guaranteeing the latest data is always delivered.

---

## Timestamping strategy

All raw samples carry `esp_timer_get_time()` timestamps (monotonic µs since boot, 64-bit). This provides sub-microsecond resolution, no rollover for ~585,000 years, and no dependency on RTC or NTP.

The SD CSV log uses `timestamp_s = ts_us / 1_000_000` (uptime seconds). To obtain wall-clock time, record the device boot epoch once via NTP or RTC and add it to all timestamps in post-processing.

---

## Timing / jitter

`imuTask` uses `vTaskDelayUntil()` (not `vTaskDelay()`). The former suspends until an absolute tick count, so any overrun in one cycle is automatically compensated in the next.

The table below reflects **measured results** from a live hardware run (serial monitor output, ~245 s uptime, 12,000+ samples):

| Metric              | Measured value      |
|---------------------|---------------------|
| Mean Absolute Dev.  | 0 µs (effectively < 1 µs)  |
| Peak jitter (steady-state) | 150 µs      |
| Peak jitter (first 5 s, BLE init) | 6 µs |
| Min/max deviation   | −75 µs / +75 µs     |
| Dropped samples     | 0                   |
| Nominal interval    | 10,000 µs (100 Hz) / 20,000 µs (50 Hz LP) |

> The brief 150 µs peak observed after ~45 s coincides with SD mount and NimBLE sync completing on Core 0. No samples were dropped throughout.

Jitter stats are printed every 5 seconds to the serial console:
```
[IMU] Timing stats: MAD=0 µs  peak=150 µs  min_dev=-75  max_dev=75  dropped=0  seq=5000
```

---

## Boot sequence

The observed startup sequence (from serial monitor) is:

```
[431 ms]  MAIN   — ESP32 DevKit V1 booting, I2C master SDA=21 SCL=22 @ 400 kHz
[449 ms]  MAIN   — All tasks launched. Free heap: 193,484 bytes
[449 ms]  FEATURE — featureTask running on Core 0
[465 ms]  BLE    — bleTask starting on Core 0
[466 ms]  SD     — sdTask starting on Core 0
[500 ms]  IMU    — MPU-6050 initialised OK (WHO_AM_I=0x70)
[508 ms]  IMU    — imuTask running at 100 Hz on Core 1
[782 ms]  BLE    — NimBLE started and synced; advertising as "IMU"
[2009 ms] FEATURE — Low-power mode entered (rms=0.996 g < 1.00 g threshold)
[2018 ms] IMU    — Switched to low-power rate (50 Hz)
[2528 ms] SD     — SPI bus detected (SCK=18 MISO=19 MOSI=23 CS=5)
[5525 ms] SD     — Log file opened: /imu/imu_0038.csv
[15533 ms] SD    — SD ready — 14,874 MB total, 14,868 MB free
[20 s+]   MAIN  — Steady state: imu_ok=1  sd_ok=1  ble=0  lp=1  dropped=0
```

> The SD card took ~15 s to fully mount on this run due to filesystem enumeration. This is normal behaviour; the SD task retries every 2 s and queued records are discarded (not lost to back-pressure) during the wait.

---

## Reliability / fault recovery

### SD card

The `sdTask` implements a four-state machine:

```
UNINIT ──mount OK──► READY ──write error──► ERROR/REMOVED
  ▲                                              │
  └─────────── retry every 2 s ─────────────────┘
```

Card hot-removal is detected by `SD.exists("/")` returning false. The task drains its queue to prevent back-pressure on `featureTask`, retries `SD.begin()` every 2 seconds, and fires `EVT_SD_RECOVERED` when the card is reinserted. The firmware never crashes on card removal.

### BLE disconnect

The `bleTask` implements:

```
ADVERTISING ──connect──► CONNECTED ──disconnect──► DISCONNECTED
      ▲                                                  │
      └──────── re-advertise after 500 ms ───────────────┘
```

The NimBLE server object is never destroyed; only advertising is toggled. Reconnection is automatic.

---

## Power-save mode

`featureTask` tracks RMS acceleration per window (50 samples):

- RMS stays below `1.00 g` for 3 consecutive windows → `EVT_LOW_POWER_ENTER`
- `imuTask` switches to 50 Hz; BLE notify rate drops to 1 Hz
- RMS rises above `1.05 g` → `EVT_LOW_POWER_EXIT` → restore 100 Hz / 10 Hz notify

The `low_power` flag is included in the BLE payload and the SD log line so the analysis pipeline can account for the variable sample rate.

> **Observed behaviour:** When the device is stationary on a desk, the RMS reads ~0.996 g (gravity only). This falls just below the 1.00 g threshold, so low-power mode is entered automatically within ~2 s of boot. Motion above 1.05 g is required to restore full 100 Hz sampling.

---

## BLE payload format

```
Offset  Size  Field
0       1     magic (0xA5)
1       4     seq (uint32, monotonic)
5       4     timestamp_s (uint32, uptime seconds)
9       2     rms_accel_mg (int16, milli-g)
11      2     pitch_10 (int16, degrees × 10)
13      2     roll_10 (int16, degrees × 10)
15      2     steps (uint16, cumulative)
17      1     flags (bit0=BLE, bit1=SD, bit2=LP)
18      1     crc8 (Dallas/Maxim, poly 0x31)

Total: 19 bytes (fits one BLE 4.0 notification MTU)
```

> **Current implementation note:** The notify characteristic presently sends a human-readable ASCII string (for easier debugging with nRF Connect). Swap `pNotifyCh->setValue(msg)` for `pNotifyCh->setValue((uint8_t *)&pkt, sizeof(pkt))` in `task_ble.cpp` to switch to the binary format above.

### Receiving on iOS / Android

Use **nRF Connect** or any BLE scanner:
1. Scan for device name `IMU`
2. Connect → navigate to service `4FAFC201-1FB5-459E-8FCC-C5C9C331914B`
3. Enable notifications on characteristic `BEB5483E-36E1-4688-B7F5-EA07361B26A8`
4. Data arrives at 10 Hz normal / 1 Hz in low-power mode

A write characteristic (`1C95D5E3-D8F7-413A-BF3D-7A2E5D7BE87E`) accepts:
- `0x01` — force normal rate
- `0x02` — force low-power rate

---

## SD log format

Files are stored as `/imu/imu_0001.csv`, `/imu/imu_0002.csv` … (rotated at 4 MB).

```csv
seq,ts_s,rms_mg,pitch_deg,roll_deg,steps,low_power
0,12,989.2,1.4,-0.8,0,0
1,13,1003.7,1.5,-0.9,0,0
…
```

---

## Customisation

All tuneable parameters live in `include/config.h`:

```c
// GPIO (match schematic / breadboard wiring)
#define PIN_I2C_SDA          21    // MPU-6500 SDA → ESP32 GPIO 21
#define PIN_I2C_SCL          22    // MPU-6500 SCL → ESP32 GPIO 22
#define PIN_SD_MOSI          23
#define PIN_SD_MISO          19
#define PIN_SD_SCK           18
#define PIN_SD_CS            5
#define PIN_MPU_INT          4     // optional data-ready interrupt

// Sampling
#define IMU_SAMPLE_RATE_HZ   100   // normal rate
#define IMU_LOW_POWER_RATE_HZ 50   // low-power rate

// Ring buffer (must be power-of-two)
#define RING_BUFFER_SIZE     256

// SD
#define SD_MAX_FILE_SIZE_BYTES (4UL * 1024 * 1024)  // 4 MB rotation

// BLE
#define BLE_DEVICE_NAME      "IMU"

// Power-save thresholds
#define LP_ACCEL_THRESHOLD_G  1.00f
#define LP_WAKE_THRESHOLD_G   1.05f
```

---

## IMU sensor notes

The code targets the **MPU-6050** (I2C address `0x68`, WHO\_AM\_I `0x70`) using raw register access:

| Register | Purpose |
|----------|---------|
| `0x6B`   | Power management — write `0x00` to wake |
| `0x1A`   | DLPF config |
| `0x1B`   | Gyro full-scale (±500 °/s → 65.5 LSB/°/s) |
| `0x1C`   | Accel full-scale (±4 g → 8192 LSB/g) |
| `0x3B–0x48` | Accel + gyro data (big-endian int16) |

Factory bias corrections are applied at startup via the values in `config.h`.

---

## Dependencies

| Library                   | Version   | Purpose                          |
|---------------------------|-----------|----------------------------------|
| `h2zero/NimBLE-Arduino`   | ^2.3.6    | BLE stack (smaller than Bluedroid) |
| ESP32 Arduino core        | ≥ 2.0.14  | FreeRTOS, esp_timer, SPI, Wire   |

SD and Wire are bundled with the ESP32 Arduino core; no additional library install is required for those peripherals.

---

## Runtime resource usage

Measured on hardware during a typical run:

| Resource | Value |
|----------|-------|
| Free heap at startup | 193,484 bytes |
| Free heap at steady-state | 143,524 bytes |
| Heap consumed by BLE stack | ~50 KB |
| SD card capacity (test run) | 14,874 MB total / 14,868 MB free |
| Log file on boot | `/imu/imu_0038.csv` (file index persists across power cycles) |

---

## Troubleshooting

| Symptom | Likely cause | Fix |
|---------|-------------|-----|
| `MPU init retry` loops | Wrong SDA/SCL wiring or missing pull-ups | Check GPIO 21/22; add 4.7 kΩ pull-ups to 3.3 V |
| `sd_ok=0` for first 10–15 s | Normal — SD filesystem enumeration takes time | No action needed; `sdTask` retries every 2 s automatically |
| SD never mounts past 30 s | Wrong SPI pins or SD not formatted FAT32 | Check GPIO 23/19/18/5; reformat SD card as FAT32 |
| `W NimBLEDescriptor: Manually created 2902 …` | NimBLE 2.x handles CCCD internally | Harmless warning; remove `pNotifyCh->createDescriptor("2902")` from `task_ble.cpp` to suppress |
| BLE not visible in scanner | NimBLE init failed | Check serial for error logs; ensure no conflicting BT init elsewhere |
| Device enters low-power immediately | Device is stationary — RMS ≈ 0.996 g (gravity) < 1.00 g threshold | Expected. Move or shake the device to trigger `EVT_LOW_POWER_EXIT` |
| High jitter / dropped samples | Core 0 CPU contention | Confirm `imuTask` is pinned to Core 1 in `main.cpp` |
