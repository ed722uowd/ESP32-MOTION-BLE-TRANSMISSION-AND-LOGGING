#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <freertos/event_groups.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <math.h>

#include "config.h"
#include "types.h"
#include "ring_buffer.h"

extern RingBuffer_t       g_imu_ring;
extern QueueHandle_t      g_feature_queue;
extern QueueHandle_t      g_sd_queue;
extern EventGroupHandle_t g_events;
extern SystemState_t      g_sys;

static const char *TAG = "FEATURE";


// ±4 g range → sensitivity = 8192 LSB/g
static constexpr float ACCEL_SCALE = 1.0f / 8192.0f;  // LSB → g
// ±500 °/s  → sensitivity = 65.5 LSB/(°/s)
static constexpr float GYRO_SCALE  = 1.0f / 65.5f;     // LSB → °/s

static constexpr float COMP_ALPHA  = 0.96f;  // gyro weight

static ImuSample_t  window[FEATURE_WINDOW_SAMPLES];
static uint32_t     win_idx   = 0;

static uint32_t     pkt_seq   = 0;
static uint32_t     steps_total = 0;

// Step detection state
static float        accel_prev_mag   = 0.0f;
static bool         step_above       = false;
static uint32_t     last_step_ms     = 0;

// Complementary filter state (degrees)
static float        pitch_cf = 0.0f;
static float        roll_cf  = 0.0f;
static int64_t      cf_last_us = 0;

// Power-save state machine
static uint8_t      lp_below_count = 0;
static PowerMode_t  cur_power_mode = POWER_NORMAL;


static float compute_rms_accel_mg(const ImuSample_t *samples, uint32_t n)
{
    double sum_sq = 0.0;
    for (uint32_t i = 0; i < n; i++) {
        float ax = samples[i].ax * ACCEL_SCALE;
        float ay = samples[i].ay * ACCEL_SCALE;
        float az = samples[i].az * ACCEL_SCALE;
        double mag = sqrt((double)(ax*ax + ay*ay + az*az));
        sum_sq += mag * mag;
    }
    // RMS of magnitude, convert to milli-g
    return (float)(sqrt(sum_sq / n) * 1000.0);
}

// Threshold-based step counter: detect positive peak crossings.
// Each peak that is > STEP_ACCEL_THRESHOLD_G above 1g and is separated
// by at least STEP_MIN_INTERVAL_MS is counted as one step.
static void detect_steps(const ImuSample_t *samples, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) {
        float ax = samples[i].ax * ACCEL_SCALE;
        float ay = samples[i].ay * ACCEL_SCALE;
        float az = samples[i].az * ACCEL_SCALE;
        float mag = sqrtf(ax*ax + ay*ay + az*az);  // total accel magnitude (g)

        // Remove gravity to get dynamic component
        float dynamic = fabsf(mag - 1.0f);

        bool above = (dynamic > STEP_ACCEL_THRESHOLD_G);
        if (above && !step_above) {
            // Rising edge
            uint32_t now_ms = (uint32_t)(samples[i].timestamp_us / 1000);
            if (now_ms - last_step_ms >= STEP_MIN_INTERVAL_MS) {
                steps_total++;
                last_step_ms = now_ms;
            }
        }
        step_above = above;
        accel_prev_mag = mag;
    }
}

// Complementary filter: integrate gyro + correct with accelerometer.
// Updates pitch_cf, roll_cf.
static void update_orientation(const ImuSample_t *samples, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) {
        int64_t ts = samples[i].timestamp_us;
        float dt = (cf_last_us == 0) ? 0.0f
                                     : (float)(ts - cf_last_us) * 1e-6f;
        cf_last_us = ts;
        if (dt <= 0.0f || dt > 0.5f) continue;  // skip invalid intervals

        float ax = samples[i].ax * ACCEL_SCALE;
        float ay = samples[i].ay * ACCEL_SCALE;
        float az = samples[i].az * ACCEL_SCALE;
        float gx = samples[i].gx * GYRO_SCALE;  // °/s
        float gy = samples[i].gy * GYRO_SCALE;

        // Accelerometer-derived angles (degrees)
        float accel_pitch = atan2f(ay, sqrtf(ax*ax + az*az)) * (180.0f / M_PI);
        float accel_roll  = atan2f(-ax, az)                  * (180.0f / M_PI);

        // Complementary filter
        pitch_cf = COMP_ALPHA * (pitch_cf + gx * dt) + (1.0f - COMP_ALPHA) * accel_pitch;
        roll_cf  = COMP_ALPHA * (roll_cf  + gy * dt) + (1.0f - COMP_ALPHA) * accel_roll;
    }
}

// Drain ring buffer into local window; return number of new samples.
static uint32_t drain_to_window()
{
    uint32_t added = 0;
    while (win_idx < FEATURE_WINDOW_SAMPLES) {
        ImuSample_t s;
        if (!rb_pop(&g_imu_ring, &s)) break;
        window[win_idx++] = s;
        added++;
    }
    return added;
}

// Push to queue with explicit drop of oldest if full.
template<typename T>
static void enqueue_or_drop(QueueHandle_t q, const T *item, const char *qname)
{
    if (xQueueSend(q, item, 0) != pdTRUE) {
        T dummy;
        xQueueReceive(q, &dummy, 0);   // discard oldest
        xQueueSend(q, item, 0);
        ESP_LOGD(TAG, "Queue %s full – oldest item dropped", qname);
    }
}

// Power-save state machine update
static void update_power_mode(float rms_g)
{
    if (cur_power_mode == POWER_NORMAL) {
        if (rms_g < LP_ACCEL_THRESHOLD_G) {
            lp_below_count++;
            if (lp_below_count >= LP_HOLD_WINDOWS) {
                cur_power_mode    = POWER_LOW;
                g_sys.low_power_mode = true;
                lp_below_count    = 0;
                xEventGroupSetBits(g_events, EVT_LOW_POWER_ENTER);
                ESP_LOGI(TAG, "Entering low-power mode (rms=%.3f g)", rms_g);
            }
        } else {
            lp_below_count = 0;
        }
    } else {  // POWER_LOW
        if (rms_g > LP_WAKE_THRESHOLD_G) {
            cur_power_mode       = POWER_NORMAL;
            g_sys.low_power_mode = false;
            xEventGroupSetBits(g_events, EVT_LOW_POWER_EXIT);
            ESP_LOGI(TAG, "Exiting low-power mode (rms=%.3f g)", rms_g);
        }
    }
}

void featureTask(void *pvParams)
{
    ESP_LOGI(TAG, "Feature task running on Core %d", xPortGetCoreID());

    for (;;) {
        // Wait for at least one sample (100 ms timeout as fallback)
        xEventGroupWaitBits(g_events, EVT_IMU_SAMPLE_READY,
                            pdTRUE,   // clear on exit
                            pdFALSE,  // any bit
                            pdMS_TO_TICKS(100));

        // Drain whatever is available into our window
        drain_to_window();

        // Window not full yet → keep accumulating
        if (win_idx < FEATURE_WINDOW_SAMPLES) continue;

        // ── Process full window ───────────────────────────────────────────────
        uint32_t n = win_idx;
        win_idx = 0;   // reset for next window (slide-by-replacement)

        float rms_mg = compute_rms_accel_mg(window, n);
        detect_steps(window, n);
        update_orientation(window, n);

        float rms_g = rms_mg / 1000.0f;
        update_power_mode(rms_g);

        // Timestamp from last sample in window
        uint32_t ts_s = (uint32_t)(window[n-1].timestamp_us / 1000000LL);

        BlePayload_t pkt = {};
        pkt.magic        = 0xA5;
        pkt.seq          = pkt_seq++;
        pkt.timestamp_s  = ts_s;
        pkt.rms_accel_mg = (int16_t)rms_mg;
        pkt.pitch_10     = (int16_t)(pitch_cf * 10.0f);
        pkt.roll_10      = (int16_t)(roll_cf  * 10.0f);
        pkt.steps        = (uint16_t)(steps_total & 0xFFFF);
        pkt.flags        = (g_sys.ble_connected  ? 0x01 : 0x00)
                         | (g_sys.sd_ok           ? 0x02 : 0x00)
                         | (g_sys.low_power_mode  ? 0x04 : 0x00);
        pkt.crc8         = crc8_calc((uint8_t *)&pkt, sizeof(pkt) - 1);

        enqueue_or_drop(g_feature_queue, &pkt, "feature");

        // ── Build SD log line (CSV)
        // Format: seq,ts_s,rms_mg,pitch,roll,steps,lp
        SdLogRecord_t rec = {};
        rec.len = (uint8_t)snprintf(rec.line, SD_LOG_LINE_MAX,
            "%lu,%lu,%.1f,%.1f,%.1f,%lu,%d\n",
            (unsigned long)pkt.seq,
            (unsigned long)ts_s,
            rms_mg,
            pitch_cf,
            roll_cf,
            (unsigned long)steps_total,
            (int)g_sys.low_power_mode);

        enqueue_or_drop(g_sd_queue, &rec, "sd");
    }
}
