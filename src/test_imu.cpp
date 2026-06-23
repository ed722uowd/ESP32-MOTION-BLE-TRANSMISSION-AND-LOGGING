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

static uint16_t count = 0;
float sum_ax = 0.0;
float sum_ay = 0.0;
float sum_az = 0.0;

float sum_gx = 0.0;
float sum_gy = 0.0;
float sum_gz = 0.0;

bool calibrat_complete = false;

void reset_state(){
    while (true){}
}

void callibrate (ImuSample_t &sample){

    ++count;

        ESP_LOGI(TAG, "Count %d", count);

        if (count <= 100){

            sum_ax += sample.ax;
            sum_ay += sample.ay;
            sum_az += sample.az;

            sum_gx += sample.gx;
            sum_gy += sample.gy;
            sum_gz += sample.gz;

        }
        else if (count > 100){

            sum_ax /= 100.0;
            sum_ay /= 100.0;
            sum_az /= 100.0;

            sum_gx /= 100.0;
            sum_gy /= 100.0;
            sum_gz /= 100.0;

            ESP_LOGI(TAG,
            "sum_ax =%f  sum_ay =%f  sum_az =%f  sum_gx =%f  sum_gy =%f  sum_gz =%f",
                sum_ax,
                sum_ay,
                sum_az,
                sum_gx,
                sum_gy,
                sum_gz);


            esp_rom_delay_us(20*1000000);

            count = 0;

            count = 0.0;
            sum_ax = 0.0;
            sum_ay = 0.0;
            sum_az = 0.0;

            sum_gx = 0.0;
            sum_gy = 0.0;
            sum_gz = 0.0;

            calibrat_complete = true;

        }


}


void setup() {

    Serial.begin(115200);
    delay(400);   // let USB CDC settle
    ESP_LOGI(TAG, "ESP32-S3 IMU BLE Logger starting…");

    // Initialise I2C for MPU-6050
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 400000UL);  // 400 kHz fast-mode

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
    else{

        if (!calibrat_complete){
            callibrate(sample);
        }

    }
    

    if (sample_read){
        uint64_t now_us    = esp_timer_get_time();
        jitter_record(&jitter, now_us);

        ++jitter_print;

        int16_t ax_corr = sample.ax - accel_bias_x;
        int16_t ay_corr = sample.ay - accel_bias_y;
        int16_t az_corr = sample.az - accel_bias_z;

        int16_t gx_corr = sample.gx - gyro_bias_x;
        int16_t gy_corr = sample.gy - gyro_bias_y;
        int16_t gz_corr = sample.gz - gyro_bias_z;

        if (jitter_print >= (uint32_t)(IMU_SAMPLE_RATE_HZ * 5)) {

            ESP_LOGI(TAG,
                "RAW: AX=%d AY=%d AZ=%d GX=%d GY=%d GZ=%d",
                sample.ax,
                sample.ay,
                sample.az,
                sample.gx,
                sample.gy,
                sample.gz);

            ESP_LOGI(TAG,
                "CORR: AX=%d AY=%d AZ=%d GX=%d GY=%d GZ=%d",
                ax_corr,
                ay_corr,
                az_corr,
                gx_corr,
                gy_corr,
                gz_corr);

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