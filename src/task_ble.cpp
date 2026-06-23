#include <Arduino.h>
#include <esp_log.h>
#include <NimBLEDevice.h>

#include "config.h"
#include "types.h"

static const char* TAG = "BLE";

extern QueueHandle_t      g_feature_queue;
extern EventGroupHandle_t g_events;
extern SystemState_t      g_sys;

NimBLEServer *pServer = nullptr;
static NimBLECharacteristic *pNotifyCh = nullptr;
static NimBLECharacteristic *pCmdCh    = nullptr;

static BleState_t ble_state = BLE_STATE_IDLE;
static char msg[128];

class ServerCallbacks : public NimBLEServerCallbacks {
    public:
    void onConnect (NimBLEServer * pSvr, NimBLEConnInfo &ConnInfo) {

        ESP_LOGI(TAG, "Client Connected");
        pSvr->updateConnParams(ConnInfo.getConnHandle(), 12, 25, 0, 400);
        xEventGroupSetBits(g_events, EVT_BLE_CONNECTED);

    }

    void onDisconnect(NimBLEServer *pSvr, NimBLEConnInfo &ConnInfo, int reason) {
        ESP_LOGI(TAG, "Client Disconnected");
        xEventGroupSetBits(g_events, EVT_BLE_DISCONNECTED);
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
                xEventGroupSetBits(g_events, EVT_LOW_POWER_EXIT);
                g_sys.low_power_mode = false;
                pServer->updateConnParams(ConnInfo.getConnHandle(), 12, 25, 0, 400);
                break;
            case 0x02:
                ESP_LOGI(TAG, "CMD: request low-power rate");
                xEventGroupSetBits(g_events, EVT_LOW_POWER_ENTER);
                g_sys.low_power_mode = true;
                pServer->updateConnParams(ConnInfo.getConnHandle(), 80, 120, 4, 400);
                break;
            default:
                ESP_LOGW(TAG, "Unknown BLE command 0x%02X", cmd);
                break;
        }

    }

    

};

static ServerCallbacks serverCB;
static cmdCallbacks    cmdCB;

static bool ble_init()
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

    NimBLEDevice::setMTU(247);  

    return true;
}

static void start_advertising()
{
    NimBLEDevice::startAdvertising();
    ble_state = BLE_STATE_ADVERTISING;
    ESP_LOGI(TAG, "Advertising as \"%s\"", BLE_DEVICE_NAME);
}

void bleTask(void *pvParams)
{
    ESP_LOGI(TAG, "BLE task starting on Core %d", xPortGetCoreID());

    // Init with retries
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

    TickType_t notify_last = xTaskGetTickCount();
    u_int32_t BLE_NOTIFY_INTERVAL;

    for (;;) {
        
        EventBits_t evts = xEventGroupWaitBits(
            g_events,
            EVT_BLE_CONNECTED | EVT_BLE_DISCONNECTED,
            pdTRUE,    // clear on exit
            pdFALSE,   // any bit
            pdMS_TO_TICKS(BLE_NOTIFY_INTERVAL_MS));

        if (evts & EVT_BLE_CONNECTED) {
            ble_state         = BLE_STATE_CONNECTED;
            g_sys.ble_connected = true;
        }

        if (evts & EVT_BLE_DISCONNECTED) {
            ble_state           = BLE_STATE_DISCONNECTED;
            g_sys.ble_connected = false;
            ESP_LOGI(TAG, "Reconnecting in %d ms…", BLE_RECONNECT_DELAY_MS);
            vTaskDelay(pdMS_TO_TICKS(BLE_RECONNECT_DELAY_MS));
            start_advertising();
        }

        if (evts & EVT_LOW_POWER_ENTER){
            BLE_NOTIFY_INTERVAL = BLE_NOTIFY_INTERVAL_MS_LP;
        }
        else if (evts & EVT_LOW_POWER_EXIT){
            BLE_NOTIFY_INTERVAL = BLE_NOTIFY_INTERVAL_MS;
        }

        // Send notifications if connected
        if (ble_state == BLE_STATE_CONNECTED) {
            TickType_t now = xTaskGetTickCount();
            if ((now - notify_last) >= pdMS_TO_TICKS(BLE_NOTIFY_INTERVAL)) {
                notify_last = now;

                BlePayload_t pkt;
                // Drain all available packets; send the most-recent one
                bool got = false;
                while (xQueueReceive(g_feature_queue, &pkt, 0) == pdTRUE)
                    got = true;

                if (got) {
                    
                    snprintf(msg,
                            sizeof(msg),
                            "rms=%lu steps=%u ts=%lu seq=%d pitch=%.1f roll=%.1f" ,
                            (unsigned long)pkt.rms_accel_mg,
                            (unsigned)pkt.steps,
                            (unsigned long)pkt.timestamp_s,
                            (int)pkt.seq,
                            pkt.pitch_10 / 10.0f,
                            pkt.roll_10 / 10.0f);
                    

                    pNotifyCh->setValue(msg);
                    //pNotifyCh->setValue((uint8_t *)&pkt, sizeof(pkt));
                    pNotifyCh->notify();
                    ESP_LOGD(TAG, "Notify seq=%lu rms=%d mg pitch=%.1f steps=%u",
                             (unsigned long)pkt.seq,
                             (int)pkt.rms_accel_mg,
                             pkt.pitch_10 / 10.0f,
                             (unsigned)pkt.steps);
                }
            }
        } else {
            // Not connected – drain queue to prevent build-up
            BlePayload_t dummy;
            while (xQueueReceive(g_feature_queue, &dummy, 0) == pdTRUE) {}
        }
    }
}
