#include <Arduino.h>
#include <Wire.h>
#include <stdint.h>
#include <esp_timer.h>
#include <esp_log.h>

#include "../include/imu.h"
#include "../include/config.h"
#include "../include/types.h"
#include "../include/jitter.h"

static const char *TAG = "TEST_IMU";

SystemState_t   g_sys;
JitterTracker_t jitter;

uint32_t  jitter_print  = 0;

void reset_state(){
    while (true){}
}


void setup() {

    uint8_t retries = 0;

    while(!init_mpu()){
        ++retries;
        ESP_LOGW(TAG, "Initialize IMU try %u", retries);
        vTaskDelay(pdMS_TO_TICKS(500));

        if (retries >= 10){
            ESP_LOGW(TAG, "Failed to initialise IMU, suspending IMU");
            g_sys.imu_ok = false;
            while(true){}
        }
    }

    g_sys.imu_ok = true;

    jitter_init(&jitter, IMU_SAMPLE_RATE_HZ);


    

}


void loop() {

    ImuSample_t sample;
    bool sample_read = true;
    esp_rom_delay_us(IMU_PERIOD_MS*1000);

    if (!read_imu(&sample.ax, &sample.ay, &sample.az, 
        &sample.gx, &sample.gy, &sample.gz)){

            ESP_LOGW(TAG, "COULD NOT READ DATA FROM I2C BUS,");
            sample_read = false;
        }
    

    if (sample_read){
        uint64_t now_us    = esp_timer_get_time();
        jitter_record(&jitter, now_us);

        ++jitter_print;

        if (jitter_print >= (uint32_t)(IMU_SAMPLE_RATE_HZ * 5)) {

            jitter_print = 0;
            ESP_LOGI(TAG,
                "Timing stats: MAD=%ld µs  peak=%ld µs  min_dev=%ld  max_dev=%ld  ",
                (long)jitter_mad(&jitter),
                (long)jitter_peak(&jitter),
                (long)jitter.min_dev,
                (long)jitter.max_dev);
        }
    }




}