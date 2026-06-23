// =============================================================================
//  task_imu.cpp  –  IMU sampling task
//
//  Uses raw I2C to read MPU-6050 registers directly (no external library).
//  This is more portable across ESP32 variants than pre-compiled libraries.
//
//  MPU-6050 I2C address: 0x68 (default, with AD0 pin to GND)
//  Registers used:
//    0x3B–0x40: accel X/Y/Z (6 bytes, big-endian int16)
//    0x43–0x48: gyro X/Y/Z (6 bytes, big-endian int16)
//    0x6B: power management (write 0x00 to wake up)
//    0x1A: DLPF config
//    0x1B: gyro full-scale range
//    0x1C: accel full-scale range
// =============================================================================

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/event_groups.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <Wire.h>
#include "imu.h"

#include "config.h"
#include "types.h"
#include "ring_buffer.h"
#include "jitter.h"

extern RingBuffer_t       g_imu_ring;
extern EventGroupHandle_t g_events;
extern SystemState_t      g_sys;

static const char *TAG = "IMU";

// ── Task entry point ──────────────────────────────────────────────────────────
void imuTask(void *pvParams)
{
    // Attempt MPU init with retries
    uint8_t retries = 0;
    while (!init_mpu()) {
        retries++;
        ESP_LOGW(TAG, "MPU init retry %u…", retries);
        vTaskDelay(pdMS_TO_TICKS(500));
        if (retries >= 10) {
            ESP_LOGE(TAG, "MPU-6050 permanently failed, suspending imuTask");
            g_sys.imu_ok = false;
            vTaskSuspend(nullptr);
        }
    }
    g_sys.imu_ok = true;

    // ── Jitter tracker ────────────────────────────────────────────────────────
    JitterTracker_t jitter;
    jitter_init(&jitter, IMU_SAMPLE_RATE_HZ);

    // ── Timing ────────────────────────────────────────────────────────────────
    TickType_t period_ticks = pdMS_TO_TICKS(IMU_PERIOD_MS);
    TickType_t last_wake    = xTaskGetTickCount();

    uint32_t  seq           = 0;
    uint32_t  jitter_print  = 0;

    ESP_LOGI(TAG, "IMU task running at %d Hz on Core %d",
             IMU_SAMPLE_RATE_HZ, xPortGetCoreID());

    for (;;) {
        // ── Fixed-rate sleep ──────────────────────────────────────────────────
        vTaskDelayUntil(&last_wake, period_ticks); // sleep from the last tick until the next sampling interval (in terms of ticks)

        // ── Timestamp ─────────────────────────────────────────────────────────
        int64_t now_us = esp_timer_get_time();
        jitter_record(&jitter, now_us);

        // ── Read IMU ───────────────────────────────────────────────────────────
        ImuSample_t sample;
        sample.timestamp_us = now_us;

        if (!read_imu(&sample.ax, &sample.ay, &sample.az,
                      &sample.gx, &sample.gy, &sample.gz)) {
            ESP_LOGW(TAG, "I2C read failed, skipping sample");
            continue;
        }

        // ── Push to ring buffer ────────────────────────────────────────────────
        bool ok = rb_push(&g_imu_ring, &sample);
        (void)ok;  // suppress unused warning

        // ── Signal feature task ────────────────────────────────────────────────
        xEventGroupSetBits(g_events, EVT_IMU_SAMPLE_READY);

        seq++;

        // ── Check for power-mode change ────────────────────────────────────────
        EventBits_t evts = xEventGroupGetBits(g_events);
        if (evts & EVT_LOW_POWER_ENTER) {
            period_ticks = pdMS_TO_TICKS(IMU_LP_PERIOD_MS);
            jitter_init(&jitter, IMU_LOW_POWER_RATE_HZ);
            xEventGroupClearBits(g_events, EVT_LOW_POWER_ENTER);
            ESP_LOGI(TAG, "Switched to low-power rate (%d Hz)", IMU_LOW_POWER_RATE_HZ);
        }
        if (evts & EVT_LOW_POWER_EXIT) {
            period_ticks = pdMS_TO_TICKS(IMU_PERIOD_MS);
            jitter_init(&jitter, IMU_SAMPLE_RATE_HZ);
            xEventGroupClearBits(g_events, EVT_LOW_POWER_EXIT);
            ESP_LOGI(TAG, "Restored normal rate (%d Hz)", IMU_SAMPLE_RATE_HZ);
        }

        // ── Periodic jitter report ─────────────────────────────────────────────
        jitter_print++;
        if (jitter_print >= (uint32_t)(IMU_SAMPLE_RATE_HZ * 5)) {
            jitter_print = 0;
            ESP_LOGI(TAG,
                "Timing stats: MAD=%ld µs  peak=%ld µs  min_dev=%ld  max_dev=%ld  "
                "dropped=%lu  seq=%lu",
                (long)jitter_mad(&jitter),
                (long)jitter_peak(&jitter),
                (long)jitter.min_dev,
                (long)jitter.max_dev,
                (unsigned long)g_imu_ring.dropped,
                (unsigned long)seq);
        }
    }
}