#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/event_groups.h>
#include <SPI.h>
#include <SD.h>
#include <esp_log.h>

#include "config.h"
#include "types.h"
#include "sd_import.h"


const char *TAG = "SD_TEST";

EventGroupHandle_t g_events;
SystemState_t      g_sys = {};


SdState_t  sd_state      = SD_STATE_UNINIT;
uint16_t   file_index       = 1;
uint32_t   bytes_written    = 0;
File       log_file;

static uint32_t evts = 0;
static uint8_t  rand_val = 2;
static int count = 0;

bool gen_data(SdLogRecord_t &rec, int type){

    if (type == 1){

        rec.len = (uint8_t)snprintf(
            rec.line,
            SD_LOG_LINE_MAX,
            "%lu,%lu,%.1f,%.1f,%.1f,%lu,%d\n",
            (unsigned long)(rand() % 10000),              // seq
            (unsigned long)(rand() % 3600),               // timestamp
            (float)(rand() % 4000) / 10.0f,              // rms_mg: 0.0-399.9
            ((float)(rand() % 1800) / 10.0f) - 90.0f,    // pitch: -90.0 to +89.9
            ((float)(rand() % 1800) / 10.0f) - 90.0f,    // roll: -90.0 to +89.9
            (unsigned long)(rand() % 100000),            // steps
            rand() % 2                                   // low_power_mode
        );
    }
    else if(type == 2){

        rec.len = (uint8_t)snprintf(
            rec.line,
            SD_LOG_LINE_MAX,
            "%lu,%lu,%.1f,%.1f,%.1f,%lu,%d\n",
            (unsigned long)(rand() % 10000),              // seq
            (unsigned long)(rand() % 3600),               // timestamp
            (float)(rand() % 4000) / 10.0f,              // rms_mg: 0.0-399.9
            ((float)(rand() % 1800) / 10.0f) - 90.0f,    // pitch: -90.0 to +89.9
            ((float)(rand() % 1800) / 10.0f) - 90.0f,    // roll: -90.0 to +89.9
            (unsigned long)(rand() % 100000),            // steps
            rand() % 2                                   // low_power_mode
        );

        rec.len = rec.len/2;

    }

    return true;

}

void state_rand(SdLogRecord_t &rec) {

    if (rand_val == 2){
        rand_val = rand() % 2;
    }

    if (rand_val == 1){
        sd_state = SD_STATE_ERROR;
        rand_val = 0;
        ++count;
        ESP_LOGI(TAG, "Error State");
    }
    else if (rand_val == 0){
        gen_data(rec, 2);
        rand_val = 1;
        ++count;
        ESP_LOGI(TAG, "Corrupted data Generated");
    }

    
}

void setup() {
    Serial.begin(115200);

    g_events = xEventGroupCreate();
    configASSERT(g_events);
    
    

}

void loop() {

    TickType_t flush_last  = xTaskGetTickCount();
    TickType_t retry_last  = xTaskGetTickCount();
    TickType_t induce_error_time_last  = xTaskGetTickCount();

    SdLogRecord_t rec = {};

    for (;;){

        //ESP_LOGI(TAG, "Entering loop");
        vTaskDelay(pdMS_TO_TICKS(20));

        if (!gen_data(rec, 1)){

            ESP_LOGI(TAG,"Data could'nt be generated");
            continue;

        }

        
        TickType_t induce_error_time_now = xTaskGetTickCount();
        if (induce_error_time_now - induce_error_time_last >= pdMS_TO_TICKS(4000) && count < 2){
            induce_error_time_last = induce_error_time_now;
            ESP_LOGI(TAG, "Inducing error %d", count);
            state_rand(rec);
        }
        
        



        if (sd_state == SD_STATE_UNINIT || sd_state == SD_STATE_REMOVED ||
            sd_state == SD_STATE_ERROR)
        {
            TickType_t now = xTaskGetTickCount();
            if ((now - retry_last) >= pdMS_TO_TICKS(2000)) {
                retry_last = now;
                ESP_LOGI(TAG, "Attempting mount");
                if (mount_sd()) {
                    sd_state    = SD_STATE_READY;
                    g_sys.sd_ok = true;
                    evts |= EVT_SD_RECOVERED;
                    ESP_LOGI(TAG, "State shifted back to normal");
                    
                }
            }

            continue;

        }

        if (!SD.exists("/") && sd_state == SD_STATE_READY){

            handle_SD_removed();

        }        

        size_t written = log_file.write((uint8_t *)rec.line, rec.len);

        if (rand_val == 1 && count <= 2){
            rec.len = rec.len/2;
            ++count;
            ESP_LOGI(TAG, "Data corrupted\n Handling error\n Writing record len=%u   Written record len=%u", rec.len, written);
        }

        if (written != rec.len) {
            ESP_LOGI(TAG, "Data corrupted\n Handling error\n Writing record len=%u   Written record len=%u", rec.len, written);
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

        TickType_t now = xTaskGetTickCount();
        if ((now - flush_last) >= pdMS_TO_TICKS(SD_FLUSH_INTERVAL_MS)) {
            flush_last = now;
            if (log_file) {
                log_file.flush();
            }
        }
        

    }


    

}