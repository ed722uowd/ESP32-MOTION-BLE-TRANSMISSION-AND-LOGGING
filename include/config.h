#pragma once

// ── GPIO ──────────────────────────────────────────────────────────────────────
#define PIN_I2C_SDA         21     // MPU-6050 SDA
#define PIN_I2C_SCL         22     // MPU-6050 SCL
#define PIN_SD_MOSI         23
#define PIN_SD_MISO         19
#define PIN_SD_SCK          18
#define PIN_SD_CS           5
#define PIN_MPU_INT         4     // MPU-6050 INT (data-ready)

// ── IMU sampling ──────────────────────────────────────────────────────────────
#define IMU_SAMPLE_RATE_HZ          100      // Normal operating rate
#define IMU_LOW_POWER_RATE_HZ       50      // Rate when in power-save mode
#define IMU_PERIOD_MS               (1000 / IMU_SAMPLE_RATE_HZ)
#define IMU_LP_PERIOD_MS            (1000 / IMU_LOW_POWER_RATE_HZ)
#define gyro_bias_x                 (-92)
#define gyro_bias_y                 (52)
#define gyro_bias_z                 (10)
#define accel_bias_x                (-224)
#define accel_bias_y                448
#define accel_bias_z                (8749 - 8192)
// ── Ring buffer ───────────────────────────────────────────────────────────────
// Must be a power-of-two for the lock-free index masking trick.
#define RING_BUFFER_SIZE            256     // Raw IMU samples
#define RING_BUFFER_MASK            (RING_BUFFER_SIZE - 1)

// ── Feature / packet ─────────────────────────────────────────────────────────
#define FEATURE_WINDOW_SAMPLES      50      // 1 s window @ 50 Hz
#define STEP_ACCEL_THRESHOLD_G      0.15f   // Peak detection threshold
#define STEP_MIN_INTERVAL_MS        250     // Anti-double-count guard

// ── Power management ─────────────────────────────────────────────────────────
// If RMS accel stays below this for LP_HOLD_WINDOWS consecutive windows,
// switch to low-power mode.
#define LP_ACCEL_THRESHOLD_G        1.00f
#define LP_HOLD_WINDOWS             3
// Wake up immediately once RMS crosses this.
#define LP_WAKE_THRESHOLD_G         1.05f

// ── BLE ───────────────────────────────────────────────────────────────────────
#define BLE_DEVICE_NAME             "IMU"
// Custom 128-bit service UUID
#define BLE_SERVICE_UUID            "4FAFC201-1FB5-459E-8FCC-C5C9C331914B"
// Notify characteristic: carries the BLE payload struct
#define BLE_CHAR_NOTIFY_UUID        "BEB5483E-36E1-4688-B7F5-EA07361B26A8"
// Write characteristic: host can request rate change etc.
#define BLE_CHAR_CMD_UUID           "1C95D5E3-D8F7-413A-BF3D-7A2E5D7BE87E"
#define BLE_NOTIFY_INTERVAL_MS      100     // max notify rate (10 Hz)
#define BLE_NOTIFY_INTERVAL_MS_LP   1000      // max notify rate (1 Hz)
#define BLE_RECONNECT_DELAY_MS      500

// ── SD logging ────────────────────────────────────────────────────────────────
#define SD_LOG_DIR                  "/imu"
#define SD_MAX_FILE_SIZE_BYTES      (4UL * 1024 * 1024)  // 4 MB rotate
#define SD_WRITE_QUEUE_DEPTH        64      // log records buffered in RTOS queue
#define SD_FLUSH_INTERVAL_MS        2000    // fsync period

// ── RTOS task priorities (higher = more urgent) ───────────────────────────────
#define TASK_PRIO_IMU               5
#define TASK_PRIO_FEATURE           3
#define TASK_PRIO_BLE               2
#define TASK_PRIO_SD                2

// ── RTOS task stack sizes (words = 4 bytes each) ─────────────────────────────
#define STACK_IMU                   3072
#define STACK_FEATURE               4096
#define STACK_BLE                   5120
#define STACK_SD                    4096

// ── RTOS queue depths ─────────────────────────────────────────────────────────
#define QUEUE_FEATURE_DEPTH         8       // feature packets to BLE task
#define QUEUE_SD_DEPTH              SD_WRITE_QUEUE_DEPTH

// ── Timing / jitter measurement ──────────────────────────────────────────────
#define JITTER_TRACK_SAMPLES        200     // rolling window for jitter stats
