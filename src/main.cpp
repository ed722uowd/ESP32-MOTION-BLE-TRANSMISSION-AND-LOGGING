#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <freertos/event_groups.h>
#include <esp_log.h>
#include <Wire.h>

#include "config.h"
#include "types.h"
#include "ring_buffer.h"

void imuTask    (void *pvParams);
void featureTask(void *pvParams);
void bleTask    (void *pvParams);
void sdTask     (void *pvParams);

// Declared extern in each task file; defined once here.
RingBuffer_t       g_imu_ring;
QueueHandle_t      g_feature_queue;   // BlePayload_t items
QueueHandle_t      g_sd_queue;        // SdLogRecord_t items
EventGroupHandle_t g_events;
SystemState_t      g_sys = {};

static const char *TAG = "MAIN";

void setup()
{
    Serial.begin(115200);
    delay(400);   // let USB CDC settle
    ESP_LOGI(TAG, "ESP32-S3 IMU BLE Logger starting…");

    // Initialise I2C for MPU-6050
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000UL);  // 400 kHz fast-mode
    rb_init(&g_imu_ring);

    g_feature_queue = xQueueCreate(QUEUE_FEATURE_DEPTH, sizeof(BlePayload_t));
    configASSERT(g_feature_queue);

    g_sd_queue = xQueueCreate(QUEUE_SD_DEPTH, sizeof(SdLogRecord_t));
    configASSERT(g_sd_queue);

    g_events = xEventGroupCreate();
    configASSERT(g_events);

    // IMU task on Core 1 for deterministic timing
    xTaskCreatePinnedToCore(
        imuTask, "imu",
        STACK_IMU, nullptr,
        TASK_PRIO_IMU, nullptr,
        1   // Core 1
    );

    // Feature/packet task on Core 0
    xTaskCreatePinnedToCore(
        featureTask, "feature",
        STACK_FEATURE, nullptr,
        TASK_PRIO_FEATURE, nullptr,
        0
    );

    // BLE task on Core 0 (same core as the BT stack)
    xTaskCreatePinnedToCore(
        bleTask, "ble",
        STACK_BLE, nullptr,
        TASK_PRIO_BLE, nullptr,
        0
    );

    // SD task on Core 0
    xTaskCreatePinnedToCore(
        sdTask, "sd",
        STACK_SD, nullptr,
        TASK_PRIO_SD, nullptr,
        0
    );

    ESP_LOGI(TAG, "All tasks launched.  Free heap: %lu bytes",
             (unsigned long)esp_get_free_heap_size());
}

void loop()
{
    static uint32_t last_print = 0;
    uint32_t now = millis();
    if (now - last_print >= 5000) {
        last_print = now;
        ESP_LOGI(TAG,
            "Heap free=%lu  imu_ok=%d  sd_ok=%d  ble=%d  lp=%d  dropped=%lu",
            (unsigned long)esp_get_free_heap_size(),
            (int)g_sys.imu_ok,
            (int)g_sys.sd_ok,
            (int)g_sys.ble_connected,
            (int)g_sys.low_power_mode,
            (unsigned long)g_imu_ring.dropped);
    }
    vTaskDelay(pdMS_TO_TICKS(1000));
}
