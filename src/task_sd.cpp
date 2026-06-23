#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <freertos/event_groups.h>
#include <esp_log.h>
#include <SD.h>
#include <SPI.h>

#include "config.h"
#include "types.h"
#include "sd_import.h"

extern QueueHandle_t      g_sd_queue;
extern EventGroupHandle_t g_events;
extern SystemState_t      g_sys;

static const char *TAG = "SD";


SdState_t  sd_state      = SD_STATE_UNINIT;
uint16_t   file_index    = 1;
uint32_t   bytes_written = 0;
File       log_file;



void sdTask(void *pvParams)
{
    ESP_LOGI(TAG, "SD task starting on Core %d", xPortGetCoreID());

    TickType_t flush_last  = xTaskGetTickCount();
    TickType_t retry_last  = xTaskGetTickCount();

    for (;;) {
        
        if (sd_state == SD_STATE_UNINIT || sd_state == SD_STATE_REMOVED ||
            sd_state == SD_STATE_ERROR)
        {
            TickType_t now = xTaskGetTickCount();
            if ((now - retry_last) >= pdMS_TO_TICKS(2000)) {
                retry_last = now;
                if (mount_sd()) {
                    sd_state    = SD_STATE_READY;
                    g_sys.sd_ok = true;
                    xEventGroupSetBits(g_events, EVT_SD_RECOVERED);
                }
            }
            // While not mounted, drain queue to prevent backpressure on
            // featureTask; records are simply discarded.
            SdLogRecord_t discard;
            while (xQueueReceive(g_sd_queue, &discard, 0) == pdTRUE) {}
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        if (!SD.exists("/")){

            handle_SD_removed();
	    continue;

        }
        
        SdLogRecord_t rec;
        
        if (xQueueReceive(g_sd_queue, &rec, pdMS_TO_TICKS(20)) == pdTRUE) {

            size_t written = log_file.write((uint8_t *)rec.line, rec.len);
            if (written != rec.len) {
                handle_write_error();
                continue;
            }
            bytes_written += written;

            
            if (bytes_written >= SD_MAX_FILE_SIZE_BYTES) {
                ESP_LOGI(TAG, "Rotating log file (%.1f MB written)",
                         bytes_written / (float)(1024*1024));
                close_file();
                file_index++;
                if (!open_next_file()) {
                    handle_write_error();
                    continue;
                }
            }
        }

        
        TickType_t now = xTaskGetTickCount();
        if ((now - flush_last) >= pdMS_TO_TICKS(SD_FLUSH_INTERVAL_MS)) {
            flush_last = now;
            if (log_file) {
                log_file.flush();
            }
        }
    }
}
