#pragma once

#include <stdint.h>
#include <stdbool.h>

// ── Raw IMU sample ────────────────────────────────────────────────────────────
// Written by IMU task into the ring buffer; read by Feature task.
typedef struct {
    int64_t  timestamp_us;   // esp_timer_get_time() monotonic µs
    int16_t  ax, ay, az;     // raw accelerometer (LSB)
    int16_t  gx, gy, gz;     // raw gyroscope    (LSB)
} ImuSample_t;

// ── Orientation (Euler angles, degrees, float) ────────────────────────────────
typedef struct {
    float pitch;   // degrees, −180 … +180
    float roll;
    float yaw;     // integrated, NOT absolute without magnetometer
} Orientation_t;

// ── BLE payload packet ────────────────────────────────────────────────────────
// Kept ≤ 20 bytes so it fits in a single BLE notification MTU.
// Packed to guarantee no platform-specific padding.
#pragma pack(push, 1)
typedef struct {
    uint8_t  magic;           // 0xA5 – framing sentinel
    uint32_t seq;             // monotonic packet counter
    uint32_t timestamp_s;     // wall-clock seconds (or uptime)
    int16_t  rms_accel_mg;    // RMS acceleration in milli-g
    int16_t  pitch_10;        // pitch * 10  (0.1° resolution)
    int16_t  roll_10;         // roll  * 10
    uint16_t steps;           // cumulative step count (wraps at 65535)
    uint8_t  flags;           // bit0=BLE_OK, bit1=SD_OK, bit2=LOW_POWER
    uint8_t  crc8;            // CRC-8 of bytes [0..17]
} BlePayload_t;               // sizeof == 19 bytes
#pragma pack(pop)

static_assert(sizeof(BlePayload_t) == 19, "BlePayload_t must be 19 bytes");

// ── SD log record ─────────────────────────────────────────────────────────────
// Human-readable CSV line is composed in the Feature task and enqueued
// as a fixed-size buffer to avoid heap fragmentation.
#define SD_LOG_LINE_MAX 96

typedef struct {
    char line[SD_LOG_LINE_MAX];
    uint8_t len;
} SdLogRecord_t;

// ── Shared system state flags (atomic bit-field) ──────────────────────────────
// Consumers read these; only the owning task writes its own bit.
typedef struct {
    volatile bool imu_ok;
    volatile bool sd_ok;
    volatile bool ble_connected;
    volatile bool low_power_mode;
} SystemState_t;

// ── Power-save mode ───────────────────────────────────────────────────────────
typedef enum {
    POWER_NORMAL  = 0,
    POWER_LOW     = 1,
} PowerMode_t;

// ── BLE internal state machine ────────────────────────────────────────────────
typedef enum {
    BLE_STATE_IDLE         = 0,
    BLE_STATE_ADVERTISING  = 1,
    BLE_STATE_CONNECTED    = 2,
    BLE_STATE_DISCONNECTED = 3,
    BLE_STATE_ERROR        = 4,
} BleState_t;

// ── SD internal state machine ─────────────────────────────────────────────────
typedef enum {
    SD_STATE_UNINIT   = 0,
    SD_STATE_READY    = 1,
    SD_STATE_ERROR    = 2,
    SD_STATE_REMOVED  = 3,
} SdState_t;

// ── Event group bits (used with xEventGroupSetBits) ───────────────────────────
#define EVT_IMU_SAMPLE_READY   (1 << 0)
#define EVT_BLE_CONNECTED      (1 << 1)
#define EVT_BLE_DISCONNECTED   (1 << 2)
#define EVT_SD_ERROR           (1 << 3)
#define EVT_SD_RECOVERED       (1 << 4)
#define EVT_LOW_POWER_ENTER    (1 << 5)
#define EVT_LOW_POWER_EXIT     (1 << 6)

// ── CRC-8 (Dallas/Maxim polynomial 0x31) ─────────────────────────────────────
static inline uint8_t crc8_calc(const uint8_t *data, uint8_t len)
{
    uint8_t crc = 0x00;
    while (len--) {
        crc ^= *data++;
        for (uint8_t i = 0; i < 8; i++)
            crc = (crc & 0x80) ? ((crc << 1) ^ 0x31) : (crc << 1);
    }
    return crc;
}
