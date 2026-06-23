#include <Arduino.h>
#include <NimBLEDevice.h>
#include <esp_log.h>

#include "config.h"
#include "types.h"

static const char* TAG = "BLE";

SystemState_t      g_sys = {};

NimBLECharacteristic *pNotifyCh = nullptr;
NimBLEServer *pServer = nullptr;
NimBLECharacteristic *pCmdCh    = nullptr;

BleState_t ble_state = BLE_STATE_IDLE;
BleState_t prev_ble_state = BLE_STATE_IDLE;

u_int32_t   BLE_NOTIFY_INTERVAL = BLE_NOTIFY_INTERVAL_MS;
uint32_t    evts = 0;
uint32_t    prev_evts = 0;


TickType_t notify_last;

class ServerCallbacks : public NimBLEServerCallbacks {
    public:
    void onConnect (NimBLEServer * pSvr, NimBLEConnInfo &ConnInfo) {

        ESP_LOGI(TAG, "Client Connected");
        pSvr->updateConnParams(ConnInfo.getConnHandle(), 12, 25, 0, 400);
        evts |= EVT_BLE_CONNECTED;
        //evts &= ~EVT_BLE_DISCONNECTED;

    }

    void onDisconnect(NimBLEServer *pSvr, NimBLEConnInfo &ConnInfo, int reason) {
        ESP_LOGI(TAG, "Client Disconnected %d", reason);
        evts |= EVT_BLE_DISCONNECTED;
        //evts &= ~EVT_BLE_CONNECTED;
        //NimBLEDevice::startAdvertising();
    }

};

class cmdCallbacks : public NimBLECharacteristicCallbacks {
    
    public:
    void onWrite (NimBLECharacteristic *pCh, NimBLEConnInfo &ConnInfo){

         std::string val = pCh->getValue();
        if (val.empty()) return;
        uint8_t cmd = (uint8_t)val[0];
        switch (cmd) {
            case 0x01:
                ESP_LOGI(TAG, "CMD: request normal rate");
                evts |= EVT_LOW_POWER_EXIT;
                BLE_NOTIFY_INTERVAL = BLE_NOTIFY_INTERVAL_MS;
                pServer->updateConnParams(ConnInfo.getConnHandle(), 12, 25, 0, 400);
                break;
            case 0x02:
                ESP_LOGI(TAG, "CMD: request low-power rate");
                evts |= EVT_LOW_POWER_ENTER;
                BLE_NOTIFY_INTERVAL = BLE_NOTIFY_INTERVAL_MS_LP;
                pServer->updateConnParams(ConnInfo.getConnHandle(), 80, 120, 4, 400);
                break;
            default:
                ESP_LOGW(TAG, "Unknown BLE command 0x%02X", cmd);
                break;
        }

    }

    

};

ServerCallbacks serverCB;
cmdCallbacks    cmdCB;

bool ble_init()
{
    NimBLEDevice::init(BLE_DEVICE_NAME);
    NimBLEDevice::setPower(ESP_PWR_LVL_P9);   // max TX power

    pServer = NimBLEDevice::createServer();
    if (!pServer) return false;
    pServer->setCallbacks(&serverCB);

    NimBLEService *pService = pServer->createService(BLE_SERVICE_UUID);
    if (!pService) return false;

    // Notify characteristic (read + notify)
    pNotifyCh = pService->createCharacteristic(
        BLE_CHAR_NOTIFY_UUID,
        NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);
    if (!pNotifyCh) return false;
    // Add CCCD descriptor so clients can enable notifications
    pNotifyCh->createDescriptor("2902");

    // Command characteristic (write without response)
    pCmdCh = pService->createCharacteristic(
        BLE_CHAR_CMD_UUID,
        NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
    if (!pCmdCh) return false;
    pCmdCh->setCallbacks(&cmdCB);

    pService->start();

    NimBLEAdvertising *pAdv = NimBLEDevice::getAdvertising();
    pAdv->addServiceUUID(BLE_SERVICE_UUID);
    pAdv->enableScanResponse(true);
    pAdv->setPreferredParams(0x06, 0x12);

    return true;
}

void start_advertising()
{
    NimBLEDevice::startAdvertising();
    ble_state = BLE_STATE_ADVERTISING;
    ESP_LOGI(TAG, "Advertising as \"%s\"", BLE_DEVICE_NAME);
}


uint32_t pkt_seq = 0;

void set_pkt (BlePayload_t &pkt) {

    pkt.magic        = 0xA5;
    pkt.seq          = pkt_seq++;
    pkt.timestamp_s  = esp_random() % 3600;          // 0-3599 s;
    pkt.rms_accel_mg = (int16_t) esp_random() % 4000;          // 0-3999 mg
    pkt.pitch_10     = (int16_t) (esp_random() % 1801) - 900;  // -90.0° to +90.0°
    pkt.roll_10      = (int16_t) (esp_random() % 1801) - 900;  // -90.0° to +90.0°
    pkt.steps        = (uint16_t) esp_random() % 10000;         // 0-9999
    pkt.flags        = (esp_random() & 0x01 ? 0x01 : 0x00)
                        | (esp_random() & 0x01 ? 0x02 : 0x00)
                        | (esp_random() & 0x01 ? 0x04 : 0x00);
    pkt.crc8         = crc8_calc((uint8_t *)&pkt, sizeof(pkt) - 1);

}

void setup() {

    Serial.begin(115200);
    delay(400);   // let USB CDC settle
    ESP_LOGI(TAG, "ESP32-S3 IMU BLE Logger starting…");

    uint8_t retries = 0;
    while (!ble_init()) {
        ESP_LOGE(TAG, "NimBLE init failed, retry %u…", ++retries);
        vTaskDelay(pdMS_TO_TICKS(1000));
        if (retries >= 5) {
            ESP_LOGE(TAG, "NimBLE permanently failed");
            vTaskSuspend(nullptr);
        }
    }

    start_advertising();

    notify_last = xTaskGetTickCount();

}

void loop() {   
    
    if (evts != prev_evts){
        ESP_LOGI(TAG, "evts = 0x%08lx", evts);
    }

    prev_evts = evts;


    if (evts & EVT_BLE_CONNECTED) {
        evts &= ~EVT_BLE_CONNECTED;
        ble_state         = BLE_STATE_CONNECTED;
        g_sys.ble_connected = true;
        ESP_LOGI(TAG, "ble_state=%d", ble_state);
        ESP_LOGI(TAG, "BLE CONNECTED: %d", g_sys.ble_connected);
    }

    if (evts & EVT_BLE_DISCONNECTED) {
        evts &= ~EVT_BLE_DISCONNECTED;
        ble_state           = BLE_STATE_DISCONNECTED;
        g_sys.ble_connected = false;
        ESP_LOGI(TAG, "ble_state=%d", ble_state);
        ESP_LOGI(TAG, "BLE CONNECTED: %d", g_sys.ble_connected);
        ESP_LOGI(TAG, "Reconnecting in %d ms…", BLE_RECONNECT_DELAY_MS);
        vTaskDelay(pdMS_TO_TICKS(BLE_RECONNECT_DELAY_MS));
        start_advertising();
    }

    if (ble_state != prev_ble_state){

        ESP_LOGI(TAG, "ble_state=%d notify_interval=%lu", ble_state, BLE_NOTIFY_INTERVAL);

    }

    prev_ble_state = ble_state;

    // Send notifications if connected
    if (ble_state == BLE_STATE_CONNECTED) {
        TickType_t now = xTaskGetTickCount();
        if ((now - notify_last) >= pdMS_TO_TICKS(BLE_NOTIFY_INTERVAL)) {
            notify_last = now;

            BlePayload_t pkt;
            
            set_pkt(pkt);
            
            pNotifyCh->setValue((uint8_t *)&pkt, sizeof(pkt));
            pNotifyCh->notify();
            ESP_LOGD(TAG, "Notify seq=%lu rms=%d mg pitch=%.1f steps=%u",
                        (unsigned long)pkt.seq,
                        (int)pkt.rms_accel_mg,
                        pkt.pitch_10 / 10.0f,
                        (unsigned)pkt.steps);
            
        }
    } else {
        // Not connected – drain queue to prevent build-up
        //ESP_LOGI(TAG, "Not Connected");
    }
    


}