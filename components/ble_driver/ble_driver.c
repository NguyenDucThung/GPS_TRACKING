#include "ble_driver.h"
#include <string.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// NimBLE core libraries
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

static const char *s_pszTag = "BLE_DRIVER";
static uint8_t s_u8BleAddressType;

// global owner authentication state
static bool s_bIsPairedSuccessfully = false;

// forward declarations
static void AdvertiseBleApplication(void);
static void SynchronizeBleApplication(void);
static void RunBleHostTask(void *pvParam);
static int HandleBleGapEvent(struct ble_gap_event *pEvent, void *pvArg);
static int HandleBleGattAccess(uint16_t u16ConnectionHandle, uint16_t u16AttributeHandle, struct ble_gatt_access_ctxt *pAccessContext, void *pvArg);

// secure GATT service definition
#define CUSTOM_SERVICE_UUID 0x78, 0x56, 0x34, 0x12, 0x34, 0x12, 0x78, 0x56, 0x34, 0x12, 0x34, 0x12, 0x78, 0x56, 0x34, 0x12
#define CUSTOM_CHARACTERISTIC_UUID 0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF

static const struct ble_gatt_svc_def s_astBleCustomServices[] = {
    {.type = BLE_GATT_SVC_TYPE_PRIMARY,
     .uuid = BLE_UUID128_DECLARE(CUSTOM_SERVICE_UUID),
     .characteristics = (struct ble_gatt_chr_def[]){
         {
             .uuid = BLE_UUID128_DECLARE(CUSTOM_CHARACTERISTIC_UUID),
             .access_cb = HandleBleGattAccess,
             .flags = BLE_GATT_CHR_F_WRITE,
         },
         {0}}},
    {0}};

// configure BLE advertising data
static void AdvertiseBleApplication(void)
{
    struct ble_hs_adv_fields stAdvFields;
    int nResult;

    memset(&stAdvFields, 0, sizeof(stAdvFields));

    // 1. set public advertising flags
    stAdvFields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;

    // 2. add the custom 128-bit UUID to the advertising packet
    ble_uuid128_t stUuid = BLE_UUID128_INIT(CUSTOM_SERVICE_UUID);
    stAdvFields.uuids128 = &stUuid;
    stAdvFields.num_uuids128 = 1;
    stAdvFields.uuids128_is_complete = 1;

    nResult = ble_gap_adv_set_fields(&stAdvFields);
    if (nResult != 0)
    {
        ESP_LOGE(s_pszTag, "Loi cau hinh goi tin Adv; rc=%d", nResult);
        return;
    }

    // 3. set the scan response name
    struct ble_hs_adv_fields stResponseFields;
    memset(&stResponseFields, 0, sizeof(stResponseFields));

    const char *pszDeviceName = "Vario-Smartkey";
    stResponseFields.name = (uint8_t *)pszDeviceName;
    stResponseFields.name_len = strlen(pszDeviceName);
    stResponseFields.name_is_complete = 1;

    nResult = ble_gap_adv_rsp_set_fields(&stResponseFields);
    if (nResult != 0)
    {
        ESP_LOGE(s_pszTag, "Loi cau hinh goi tin Scan Response; rc=%d", nResult);
        return;
    }

    // 4. configure advertising parameters and GAP event handling
    struct ble_gap_adv_params stAdvParams;
    memset(&stAdvParams, 0, sizeof(stAdvParams));
    stAdvParams.conn_mode = BLE_GAP_CONN_MODE_UND;
    stAdvParams.disc_mode = BLE_GAP_DISC_MODE_GEN;

    nResult = ble_gap_adv_start(s_u8BleAddressType, NULL, BLE_HS_FOREVER, &stAdvParams, HandleBleGapEvent, NULL);
    if (nResult != 0)
    {
        ESP_LOGE(s_pszTag, "Loi bat dau phat BLE; rc=%d", nResult);
        return;
    }
    ESP_LOGI(s_pszTag, "BLE dang phat UUID va ten: %s thanh cong!", pszDeviceName);
}

// handle Bluetooth GAP events
static int HandleBleGapEvent(struct ble_gap_event *pEvent, void *pvArg)
{
    switch (pEvent->type)
    {
    case BLE_GAP_EVENT_CONNECT:
        ESP_LOGI(s_pszTag, "⚡ Co thiet bi ket noi vao mang! Cho chuoi key tu App Flutter...");
        break;

    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGW(s_pszTag, "❌ Thiet bi da ngat ket noi BLE.");
        s_bIsPairedSuccessfully = false;
        break;

    case BLE_GAP_EVENT_ADV_COMPLETE:
        ESP_LOGI(s_pszTag, "Chu ky phat quang ba ket thuc.");
        break;
    }
    return 0;
}

// process the security key written by the Flutter app
static int HandleBleGattAccess(uint16_t u16ConnectionHandle, uint16_t u16AttributeHandle, struct ble_gatt_access_ctxt *pAccessContext, void *pvArg)
{
    if (pAccessContext->op == BLE_GATT_ACCESS_OP_WRITE_CHR)
    {
        char szReceivedKey[32] = {0};
        uint16_t u16BytesReceived = OS_MBUF_PKTLEN(pAccessContext->om);

        if (u16BytesReceived < sizeof(szReceivedKey) - 1)
        {
            ble_hs_mbuf_to_flat(pAccessContext->om, szReceivedKey, u16BytesReceived, NULL);
            szReceivedKey[u16BytesReceived] = '\0';

            ESP_LOGI(s_pszTag, "Nhan duoc mat ma tu App: %s", szReceivedKey);

            // compare the received key
            if (strcmp(szReceivedKey, "ThuanAn_Vario_2026") == 0)
            {
                ESP_LOGI(s_pszTag, "==> CHÍNH XÁC: DA XAC THUC CHU XE THANH CONG!");
                s_bIsPairedSuccessfully = true;

                // trigger the relay bridge to unlock the vehicle briefly
                void NotifyMainSystemAuthSuccess(void);
                NotifyMainSystemAuthSuccess();

                return 0;
            }
            else
            {
                s_bIsPairedSuccessfully = false;
                ESP_LOGE(s_pszTag, "==> CANH BAO: SAI MAT MA BAO MAT!");
                return BLE_ATT_ERR_WRITE_NOT_PERMITTED;
            }
        }
        return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    }
    return BLE_ATT_ERR_REQ_NOT_SUPPORTED;
}

// handle successful NimBLE host synchronization
static void SynchronizeBleApplication(void)
{
    ble_hs_id_infer_auto(0, &s_u8BleAddressType);
    ESP_LOGI(s_pszTag, "NimBLE Stack da dong bo hoa san sang nhan lenh phat.");
}

// FreeRTOS task that runs the BLE host
static void RunBleHostTask(void *pvParam)
{
    ESP_LOGI(s_pszTag, "BLE Host Task dang chay...");
    nimble_port_run();
    nimble_port_freertos_deinit();
}

// public function implementations

void InitializeBleDriver(void)
{
    ESP_ERROR_CHECK(nimble_port_init());

    ble_svc_gap_device_name_set("Vario-Smartkey");

    ble_svc_gatt_init();
    int nResult = ble_gatts_count_cfg(s_astBleCustomServices);
    if (nResult == 0)
    {
        nResult = ble_gatts_add_svcs(s_astBleCustomServices);
    }
    if (nResult != 0)
    {
        ESP_LOGE(s_pszTag, "Loi dang ky GATT Service; rc=%d", nResult);
        return;
    }

    ble_hs_cfg.sync_cb = SynchronizeBleApplication;
    nimble_port_freertos_init(RunBleHostTask);
}

void StartBleAdvertising(void)
{
    s_bIsPairedSuccessfully = false;
    ESP_LOGI(s_pszTag, "Kich hoat lenh phat quang ba tu Luong Dieu Khien...");
    ble_hs_id_infer_auto(0, &s_u8BleAddressType);
    AdvertiseBleApplication();
}

void StopBleAdvertising(void)
{
    ble_gap_adv_stop();
    ESP_LOGW(s_pszTag, "Da chu dong dung phat quang ba BLE de chuan bi di ngu an toan.");
}

bool IsAppPairedSuccessfully(void)
{
    return s_bIsPairedSuccessfully;
}