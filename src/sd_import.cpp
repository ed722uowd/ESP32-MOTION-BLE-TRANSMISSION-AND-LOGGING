#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/event_groups.h>

#include <esp_log.h>
#include <SD.h>
#include <SPI.h>

#include "config.h"
#include "types.h"
#include "sd_import.h"

static const char *TAG = "SD";

extern EventGroupHandle_t g_events;
extern SystemState_t      g_sys;


extern SdState_t  sd_state;
extern uint16_t   file_index ;
extern uint32_t   bytes_written;
extern File       log_file;

static SPIClass   spi_sd(HSPI);

void close_file()
{
    if (log_file) {
        log_file.flush(); //clear the buffer to the SD card
        log_file.close();
    }
}

bool open_next_file()
{
    char path[32];
    
    while (true) {
        snprintf(path, sizeof(path), SD_LOG_DIR "/imu_%04u.csv", file_index);
        if (!SD.exists(path)) break;
        file_index++;
        if (file_index > 9999) file_index = 1;
    }

    log_file = SD.open(path, FILE_WRITE);
    if (!log_file) {
        ESP_LOGE(TAG, "Failed to open %s", path);
        return false;
    }

    // Write CSV header
    log_file.println("seq,ts_s,rms_mg,pitch_deg,roll_deg,steps,low_power");
    log_file.flush();
    bytes_written = 0;
    ESP_LOGI(TAG, "Opened log file: %s", path);
    vTaskDelay(pdMS_TO_TICKS(10000));
    return true;
}

uint16_t count_files()
{
    uint16_t highest = 0;
    File dir = SD.open(SD_LOG_DIR);

    if (!dir || !dir.isDirectory()) {
        return 0;
    }

    File file = dir.openNextFile();

    while (file) {

        if (!file.isDirectory()) {

            uint16_t idx = 0;

            if (sscanf(file.name(), "imu_%hu.csv", &idx) == 1) {

                if (idx > highest) {
                    highest = idx;
                }
            }
        }

        file = dir.openNextFile();
    }

    return highest;
}

bool mount_sd()
{
    spi_sd.begin(PIN_SD_SCK, PIN_SD_MISO, PIN_SD_MOSI, PIN_SD_CS);
    ESP_LOGI(TAG,
         "SCK=%d MISO=%d MOSI=%d CS=%d",
         PIN_SD_SCK,
         PIN_SD_MISO,
         PIN_SD_MOSI,
         PIN_SD_CS);

    Serial.println("Starting SD");

    if (!SD.begin(PIN_SD_CS, spi_sd, 400000UL)) {
        Serial.println("SD.begin failed");
    } else {
        Serial.printf("Card type: %d\n", SD.cardType());
    }
    // Ensure log directory exists
    if (!SD.exists(SD_LOG_DIR)) {
        if (!SD.mkdir(SD_LOG_DIR)) {
            ESP_LOGE(TAG, "Cannot create " SD_LOG_DIR);
            return false;
        }

        file_index = 1;
    }
    else{

        file_index = count_files();
    }

    if (!open_next_file()) return false;

    ESP_LOGI(TAG, "SD ready – %llu MB total  %llu MB free",
             (unsigned long long)(SD.totalBytes() / (1024*1024)),
             (unsigned long long)((SD.totalBytes() - SD.usedBytes()) / (1024*1024)));
    return true;
}

void handle_write_error()
{
    ESP_LOGE(TAG, "SD write error – assuming card removed");
    close_file();
    SD.end();
    sd_state        = SD_STATE_ERROR;
    g_sys.sd_ok     = false;
    xEventGroupSetBits(g_events, EVT_SD_ERROR);
}

void handle_SD_removed()
{
    ESP_LOGE(TAG, "SD write error – assuming card removed");
    close_file();
    SD.end();
    sd_state        = SD_STATE_REMOVED;
    g_sys.sd_ok     = false;
    xEventGroupSetBits(g_events, EVT_SD_ERROR);
}