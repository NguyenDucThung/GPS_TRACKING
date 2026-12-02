#include <stdio.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_sleep.h"
#include "driver/gpio.h"
#include "driver/i2c.h"
#include "driver/uart.h"
#include "nvs_flash.h"
#include "nvs.h"


#define SIM_UART_NUM UART_NUM_1 
#define DEFAULT_OWNER_PHONE "xxxxxxxxxx"
#define DEFAULT_RELATIVE_PHONE "xxxxxxxxxx"
#define SIM_SLEEP_PIN 3 // pin that controls the SIM PWR pin


#include "mpu6050.h"
#include "sim_a7600e.h"
#include "neo6m.h"
#include "ble_driver.h"
#include "buzzer.h"
#include "relay.h"

static const char *s_pszTag = "MAIN_SYSTEM";

typedef enum
{
    STATE_SLEEPING,
    STATE_VERIFYING,
    STATE_OWNER_CONNECTED,
    STATE_REMOTE_FINDING,
    STATE_ALARM
} system_state_t;

// global system state
static system_state_t s_eSystemState = STATE_SLEEPING;

SemaphoreHandle_t g_hStateMutex;
SemaphoreHandle_t g_hSimMutex;

SemaphoreHandle_t g_hWakeSemaphore;
SemaphoreHandle_t g_hAuthSemaphore;
SemaphoreHandle_t g_hCallSemaphore;
SemaphoreHandle_t g_hRemoteWakeSemaphore;
SemaphoreHandle_t g_hSleepAgainSemaphore;
SemaphoreHandle_t g_hFirebaseDoneSemaphore;


static char s_szOwnerPhone[16] = DEFAULT_OWNER_PHONE;       // owner's phone number
static char s_szRelativePhone[16] = DEFAULT_RELATIVE_PHONE; // relative's phone number


static double s_dbLastSavedLatitude = 0.0;
static double s_dbLastSavedLongitude = 0.0;

// task declarations
void MonitorMpuTask(void *pvTaskParameters);
void ControlSystemTask(void *pvTaskParameters);
void RunSimGpsNetworkTask(void *pvTaskParameters);
void AuthenticateBleTask(void *pvTaskParameters);
void FindVehicleRemotelyTask(void *pvTaskParameters);
void DetectFallTask(void *pvTaskParameters);


// save phone numbers to NVS flash
void SavePhoneNumbersToNvs(const char *pszOwnerPhone, const char *pszRelativePhone)
{
    nvs_handle_t hNvs;
    if (nvs_open("storage", NVS_READWRITE, &hNvs) == ESP_OK)
    {
        nvs_set_str(hNvs, "own_phone", pszOwnerPhone);
        nvs_set_str(hNvs, "rel_phone", pszRelativePhone);
        nvs_commit(hNvs);
        nvs_close(hNvs);
        ESP_LOGI(s_pszTag, "Đã lưu SĐT vào Flash: Chủ xe=%s | Người thân=%s", pszOwnerPhone, pszRelativePhone);
    }
}

void LoadPhoneNumbersFromNvs(void)
{
    nvs_handle_t hNvs;
    if (nvs_open("storage", NVS_READONLY, &hNvs) == ESP_OK)
    {
        size_t cbOwnerPhone = sizeof(s_szOwnerPhone);
        size_t cbRelativePhone = sizeof(s_szRelativePhone); 

        nvs_get_str(hNvs, "own_phone", s_szOwnerPhone, &cbOwnerPhone);
        nvs_get_str(hNvs, "rel_phone", s_szRelativePhone, &cbRelativePhone);

        ESP_LOGI(s_pszTag, "Đã nạp SĐT từ NVS Flash: Chủ xe=%s | Người thân=%s", s_szOwnerPhone, s_szRelativePhone);
        nvs_close(hNvs);
    }
}

// synchronize phone numbers

static bool FetchSimNode(const char *pszNodeName, char *pszOutputPhone, size_t cbMaxLength)
{
    uint8_t au8RxBuffer[256] = {0};
    char szUrl[160];

    SendSimCommand("AT+HTTPTERM", "OK", 300);

    if (SendSimCommand("AT+HTTPINIT", "OK", 1000) != ESP_OK)
    {
        return false;
    }

    snprintf(szUrl, sizeof(szUrl), "AT+HTTPPARA=\"URL\",\"https://gps-tracking-a01d3-default-rtdb.asia-southeast1.firebasedatabase.app/vehicle/%s.json\"", pszNodeName);
    SendSimCommand(szUrl, "OK", 1000);

    uart_flush_input(SIM_UART_NUM);
    uart_write_bytes(SIM_UART_NUM, "AT+HTTPACTION=0\r\n", 17);

    bool bSuccess = false;
    TickType_t tickStart = xTaskGetTickCount();
    while ((xTaskGetTickCount() - tickStart) < pdMS_TO_TICKS(5000))
    {
        memset(au8RxBuffer, 0, sizeof(au8RxBuffer));
        int nBytesRead = uart_read_bytes(SIM_UART_NUM, au8RxBuffer, sizeof(au8RxBuffer) - 1, pdMS_TO_TICKS(400));
        if (nBytesRead > 0)
        {
            au8RxBuffer[nBytesRead] = '\0';
            if (strstr((char *)au8RxBuffer, "+HTTPACTION: 0,200") != NULL || strstr((char *)au8RxBuffer, "+HTTPACTION: 0, 200") != NULL)
            {
                bSuccess = true;
                break;
            }
            else if (strstr((char *)au8RxBuffer, "+HTTPACTION:") != NULL)
            {
                break;
            }
        }
    }

    if (bSuccess)
    {
        uart_flush_input(SIM_UART_NUM);
        uart_write_bytes(SIM_UART_NUM, "AT+HTTPREAD=0,64\r\n", 18);
        vTaskDelay(pdMS_TO_TICKS(300));

        memset(au8RxBuffer, 0, sizeof(au8RxBuffer));
        int nBytesRead = uart_read_bytes(SIM_UART_NUM, au8RxBuffer, sizeof(au8RxBuffer) - 1, pdMS_TO_TICKS(1000));
        if (nBytesRead > 0)
        {
            au8RxBuffer[nBytesRead] = '\0';
            char *pszFirstQuote = strchr((char *)au8RxBuffer, '"');
            if (pszFirstQuote)
            {
                pszFirstQuote++;
                char *pszSecondQuote = strchr(pszFirstQuote, '"');
                if (pszSecondQuote)
                {
                    *pszSecondQuote = '\0';
                    if (strlen(pszFirstQuote) >= 9 && strlen(pszFirstQuote) < cbMaxLength)
                    {
                        strncpy(pszOutputPhone, pszFirstQuote, cbMaxLength - 1);
                        pszOutputPhone[cbMaxLength - 1] = '\0';
                        SendSimCommand("AT+HTTPTERM", "OK", 300);
                        return true;
                    }
                }
            }
        }
    }

    SendSimCommand("AT+HTTPTERM", "OK", 300);
    return false;
}

void SyncPhoneNumbersFromFirebase(void)
{
    ESP_LOGI(s_pszTag, "Bắt đầu kiểm tra sóng 4G ...");

    // 1. wait for the SIM to register on the 4G network
    bool bNetworkReady = false;
    uint8_t au8NetworkBuffer[64] = {0};

    for (int iSecond = 0; iSecond < 12; iSecond++) // wait up to 12 seconds
    {
        uart_flush_input(SIM_UART_NUM);
        uart_write_bytes(SIM_UART_NUM, "AT+CGATT?\r\n", 11);
        memset(au8NetworkBuffer, 0, sizeof(au8NetworkBuffer));
        int nBytesRead = uart_read_bytes(SIM_UART_NUM, au8NetworkBuffer, sizeof(au8NetworkBuffer) - 1, pdMS_TO_TICKS(500));

        if (nBytesRead > 0 && strstr((char *)au8NetworkBuffer, "+CGATT: 1") != NULL)
        {
            bNetworkReady = true;
            ESP_LOGI(s_pszTag, "SIM đã bat mạng 4G thành công!");
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(1000));
    }

    if (!bNetworkReady)
    {
        ESP_LOGE(s_pszTag, "SIM chưa có sóng 4G lúc Boot.");
        return;
    }

    // 2. open the network connection
    SendSimCommand("AT+CGDCONT=1,\"IP\",\"v-internet\"", "OK", 1000);
    SendSimCommand("AT+NETOPEN", "OK", 2000);
    vTaskDelay(pdMS_TO_TICKS(1000));

    // 3. fetch phone numbers from Firebase
    char szFetchedOwner[16] = {0};
    char szFetchedRelative[16] = {0};

    bool bOwnerFetchSucceeded = FetchSimNode("owner_phone", szFetchedOwner, sizeof(szFetchedOwner));
    vTaskDelay(pdMS_TO_TICKS(1000)); 

    bool bRelativeFetchSucceeded = FetchSimNode("relative_phone", szFetchedRelative, sizeof(szFetchedRelative));
    vTaskDelay(pdMS_TO_TICKS(1000));

    // 4. compare values and update NVS flash
    bool bPhoneNumbersUpdated = false;

    if (bOwnerFetchSucceeded && strlen(szFetchedOwner) >= 9 && strcmp(s_szOwnerPhone, szFetchedOwner) != 0)
    {
        ESP_LOGI(s_pszTag, "Cập nhật SĐT CHỦ XE từ Firebase: %s -> %s", s_szOwnerPhone, szFetchedOwner);
        snprintf(s_szOwnerPhone, sizeof(s_szOwnerPhone), "%s", szFetchedOwner);
        bPhoneNumbersUpdated = true;
    }

    if (bRelativeFetchSucceeded && strlen(szFetchedRelative) >= 9 && strcmp(s_szRelativePhone, szFetchedRelative) != 0)
    {
        ESP_LOGI(s_pszTag, "Cập nhật SĐT NGƯỜI THÂN từ Firebase: %s -> %s", s_szRelativePhone, szFetchedRelative);
        snprintf(s_szRelativePhone, sizeof(s_szRelativePhone), "%s", szFetchedRelative);
        bPhoneNumbersUpdated = true;
    }

    if (bPhoneNumbersUpdated)
    {
        SavePhoneNumbersToNvs(s_szOwnerPhone, s_szRelativePhone);
    }

    ESP_LOGI(s_pszTag, "Khóa đồng bộ SĐT!");
}

// handle a successful BLE authentication
void NotifyMainSystemAuthSuccess(void)
{
    if (g_hAuthSemaphore != NULL)
    {
        xSemaphoreGive(g_hAuthSemaphore);
        ESP_LOGI(s_pszTag, "Đã tiếp nhận tín hiệu từ BLE! Mở khóa xe cấp tốc...");
    }
}

// send an SMS with a Google Maps link
void SendSimSms(const char *pszPhoneNumber, const char *pszMessage)
{
    char szCommand[64];

    snprintf(szCommand, sizeof(szCommand), "AT+CMGF=1\r\n");
    uart_write_bytes(SIM_UART_NUM, szCommand, strlen(szCommand));
    vTaskDelay(pdMS_TO_TICKS(300));

    snprintf(szCommand, sizeof(szCommand), "AT+CMGS=\"%s\"\r\n", pszPhoneNumber);
    uart_write_bytes(SIM_UART_NUM, szCommand, strlen(szCommand));
    vTaskDelay(pdMS_TO_TICKS(500));

    uart_write_bytes(SIM_UART_NUM, pszMessage, strlen(pszMessage));

    uint8_t u8CtrlZ = 0x1A;
    uart_write_bytes(SIM_UART_NUM, (const char *)&u8CtrlZ, 1);
    vTaskDelay(pdMS_TO_TICKS(3000));

    ESP_LOGI(s_pszTag, "Đã gửi tin nhắn SMS: %s", pszPhoneNumber);
}

// stabilize the SIM UART after wake-up
void StabilizeSimUart(void)
{
    uart_flush_input(SIM_UART_NUM);

    for (int iAttempt = 0; iAttempt < 3; iAttempt++)
    {
        uart_write_bytes(SIM_UART_NUM, "AT\r\n", 4);
        vTaskDelay(pdMS_TO_TICKS(150));
    }

    uart_flush_input(SIM_UART_NUM);
    ESP_LOGI("SIM_UTIL", "Đường truyền UART với SIM đã sạch sẽ và sẵn sàng!");
}

// SIM power-on sequence
void PowerOnSim(void)
{
    ESP_LOGI(s_pszTag, "KHỞI ĐỘNG KÍCH NGUỒN MODULE SIM");

    gpio_set_level(SIM_SLEEP_PIN, 0);
    vTaskDelay(pdMS_TO_TICKS(500));

    ESP_LOGI(s_pszTag, "-> Chân PWR lên HIGH (Giữ 3s)...", SIM_SLEEP_PIN);
    gpio_set_level(SIM_SLEEP_PIN, 1);
    vTaskDelay(pdMS_TO_TICKS(3000));

    gpio_set_level(SIM_SLEEP_PIN, 0);
    ESP_LOGI(s_pszTag, "-> Đã thả chân PWR về LOW SIM bám mạng ổn định trong 5s...");
    vTaskDelay(pdMS_TO_TICKS(5000));
}

void app_main(void)
{
    esp_err_t eResult = nvs_flash_init();
    if (eResult == ESP_ERR_NVS_NO_FREE_PAGES || eResult == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        eResult = nvs_flash_init();
    }
    ESP_ERROR_CHECK(eResult);

    // 1. load both phone numbers from NVS flash into RAM
    LoadPhoneNumbersFromNvs();

    g_hStateMutex = xSemaphoreCreateMutex();
    g_hSimMutex = xSemaphoreCreateMutex();

    g_hWakeSemaphore = xSemaphoreCreateBinary();
    g_hAuthSemaphore = xSemaphoreCreateBinary();
    g_hCallSemaphore = xSemaphoreCreateBinary();
    g_hRemoteWakeSemaphore = xSemaphoreCreateBinary();
    g_hSleepAgainSemaphore = xSemaphoreCreateBinary();
    g_hFirebaseDoneSemaphore = xSemaphoreCreateBinary();

    InitializeBuzzer();
    InitializeRelay();

    gpio_config_t stWakeupIoConfig = {
        .pin_bit_mask = (1ULL << WAKEUP_GPIO_PIN),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type = GPIO_INTR_HIGH_LEVEL};
    gpio_config(&stWakeupIoConfig);
    gpio_wakeup_enable(WAKEUP_GPIO_PIN, GPIO_INTR_HIGH_LEVEL);

    gpio_config_t stSleepPinConfig = {
        .pin_bit_mask = (1ULL << SIM_SLEEP_PIN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE};
    gpio_config(&stSleepPinConfig);

    esp_sleep_enable_gpio_wakeup();

    PowerOnSim();
    InitializeMpu6050();
    InitializeBleDriver();
    InitializeSimA7600E(); // initialize the SIM on UART 1

  
    // synchronize phone numbers
  
    xSemaphoreTake(g_hSimMutex, portMAX_DELAY);
    SyncPhoneNumbersFromFirebase();
    xSemaphoreGive(g_hSimMutex);

    // initialize the NEO-6M GPS on UART 0
    ESP_ERROR_CHECK(InitializeNeo6mDefault());

    ESP_LOGI(s_pszTag, " HE THONG TASK HOAN THANH");

    // create system tasks
    xTaskCreate(FindVehicleRemotelyTask, "Find_Task", 4096, NULL, 5, NULL);
    xTaskCreate(MonitorMpuTask, "MPU_Task", 3072, NULL, 5, NULL);
    xTaskCreate(DetectFallTask, "Fall_Task", 4096, NULL, 5, NULL);
    xTaskCreate(ControlSystemTask, "Control_Task", 4096, NULL, 4, NULL);
    xTaskCreate(RunSimGpsNetworkTask, "SIM_Task", 6144, NULL, 4, NULL);
    xTaskCreate(AuthenticateBleTask, "BLE_Task", 4096, NULL, 3, NULL);
}

// task 1: manage timer-based sleep
void MonitorMpuTask(void *pvTaskParameters)
{
    float flPitch = 0.0;
    int nConsecutiveTiltCount = 0;
    const int nTiltThresholdCount = 13;

    vTaskDelay(pdMS_TO_TICKS(1000));

    while (1)
    {
        if (GetMpu6050Pitch(&flPitch) == ESP_OK)
        {
            xSemaphoreTake(g_hStateMutex, portMAX_DELAY);
            system_state_t eCurrentState = s_eSystemState;
            xSemaphoreGive(g_hStateMutex);

            if (fabs(flPitch) > 10.0 && fabs(flPitch) <= 30.0)
            {
                nConsecutiveTiltCount++;
                ESP_LOGW(s_pszTag, "Xe nghieng! Dem thoi gian: %d/%d (Pitch: %.2f)", nConsecutiveTiltCount, nTiltThresholdCount, flPitch);

                if (nConsecutiveTiltCount >= nTiltThresholdCount)
                {
                    if (xSemaphoreTake(g_hSimMutex, 0) == pdTRUE)
                    {
                        xSemaphoreGive(g_hSimMutex);

                        xSemaphoreTake(g_hStateMutex, portMAX_DELAY);
                        s_eSystemState = STATE_SLEEPING;
                        xSemaphoreGive(g_hStateMutex);

                        TurnRelayOff();
                        TurnBuzzerOff();
                        StopBleAdvertising();

                        esp_sleep_enable_timer_wakeup(3 * 1000000ULL);
                        gpio_set_level(SIM_SLEEP_PIN, 0);

                        ESP_LOGE(s_pszTag, "HỆ THỐNG VÀO GIẤC NGỦ LIGHT SLEEP (TIMER 3S)...");

                        esp_light_sleep_start();

                        // check the call state with AT+CPAS
                        xSemaphoreTake(g_hSimMutex, portMAX_DELAY);
                        uart_flush_input(SIM_UART_NUM);
                        uart_write_bytes(SIM_UART_NUM, "AT+CPAS\r\n", 9);

                        uint8_t au8CpasBuffer[64] = {0};
                        int nBytesRead = uart_read_bytes(SIM_UART_NUM, au8CpasBuffer, sizeof(au8CpasBuffer) - 1, pdMS_TO_TICKS(200));
                        xSemaphoreGive(g_hSimMutex);

                        if (nBytesRead > 0)
                        {
                            au8CpasBuffer[nBytesRead] = '\0';
                            if (strstr((char *)au8CpasBuffer, "+CPAS: 3") != NULL || strstr((char *)au8CpasBuffer, "RING") != NULL)
                            {
                                ESP_LOGW(s_pszTag, "Phát hiện nháy máy tìm xe! Kích hoạt Task 5...");

                                xSemaphoreGive(g_hRemoteWakeSemaphore);
                                xSemaphoreTake(g_hSleepAgainSemaphore, portMAX_DELAY);

                                nConsecutiveTiltCount = nTiltThresholdCount;
                                continue;
                            }
                        }

                        nConsecutiveTiltCount = nTiltThresholdCount;
                        continue;
                    }
                    else
                    {
                        ESP_LOGW(s_pszTag, "[MPU] SIM đang bận, hoãn giấc ngủ...");
                        nConsecutiveTiltCount = nTiltThresholdCount - 3;
                    }
                }
            }
            else if (fabs(flPitch) <= 10.0)
            {
                nConsecutiveTiltCount = 0;
                if (eCurrentState == STATE_SLEEPING)
                {
                    xSemaphoreTake(g_hStateMutex, portMAX_DELAY);
                    s_eSystemState = STATE_VERIFYING;
                    xSemaphoreGive(g_hStateMutex);

                    xSemaphoreGive(g_hWakeSemaphore);
                    ESP_LOGI(s_pszTag, "Xe dựng thẳng! Kích hoạt TIẾN TRÌNH XÁC THỰC...");
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(400));
    }
}

// task: detect a fall or crash above 30 degrees, then alert the relative
void DetectFallTask(void *pvTaskParameters)
{
    float flPitch = 0.0;
    bool bFallAlertSent = false;
    neo6m_gps_data_t stGpsData = {0};

    vTaskDelay(pdMS_TO_TICKS(2000));

    while (1)
    {
        if (GetMpu6050Pitch(&flPitch) == ESP_OK)
        {
            if (fabs(flPitch) > 30.0)
            {
                if (!bFallAlertSent)
                {
                    ESP_LOGW(s_pszTag, "Phát hiện xe nghiêng ngã (Pitch: %.2f°)! Đếm ngược 20s xác nhận...", flPitch);

                    bool bStillFallen = true;

                    // wait 20 seconds to filter out false alarms
                    for (int iSecond = 0; iSecond < 200; iSecond++)
                    {
                        vTaskDelay(pdMS_TO_TICKS(100));

                        if (GetMpu6050Pitch(&flPitch) == ESP_OK)
                        {
                            if (fabs(flPitch) < 20.0)
                            {
                                bStillFallen = false;
                                ESP_LOGI(s_pszTag, "Xe đã được dựng dậy (Pitch: %.2f°)! HỦY BÁO ĐỘNG GIẢ.", flPitch);
                                break;
                            }
                        }
                    }

                    if (bStillFallen)
                    {
                        ESP_LOGE(s_pszTag, "Gửi SMS và gọi điện cho SĐT NGƯỜI THÂN: %s", s_szRelativePhone);

                        if (xSemaphoreTake(g_hSimMutex, pdMS_TO_TICKS(5000)) == pdTRUE)
                        {
                            ReadNeo6mGps(&stGpsData);
                            double dbLatitude = stGpsData.bValid ? (double)stGpsData.flLatitude : s_dbLastSavedLatitude;
                            double dbLongitude = stGpsData.bValid ? (double)stGpsData.flLongitude : s_dbLastSavedLongitude;

                            char szSmsMessage[160];
                            snprintf(szSmsMessage, sizeof(szSmsMessage),
                                     "CANH BAO TAI NAN: Xe bi nga! Vi tri hien tai: https://maps.google.com/?q=%.6f,%.6f",
                                     dbLatitude, dbLongitude);

                            // send SMS to the relative
                            SendSimSms(s_szRelativePhone, szSmsMessage);
                            vTaskDelay(pdMS_TO_TICKS(1000));

                            ESP_LOGE(s_pszTag, "Đang gọi điện báo động cứu hộ tới NGƯỜI THÂN: %s", s_szRelativePhone);
                            MakeSimCall(s_szRelativePhone);
                            vTaskDelay(pdMS_TO_TICKS(8000));
                            HangUpSimCall();

                            xSemaphoreGive(g_hSimMutex);
                            bFallAlertSent = true;
                        }
                    }
                }
            }
            else if (fabs(flPitch) < 15.0)
            {
                bFallAlertSent = false;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

// task 5: hang up and trigger the Firebase location update
void FindVehicleRemotelyTask(void *pvTaskParameters)
{
    while (1)
    {
        if (xSemaphoreTake(g_hRemoteWakeSemaphore, portMAX_DELAY) == pdTRUE)
        {
            ESP_LOGI(s_pszTag, "[TASK 5] Nhận lệnh cập nhật vị trí từ xa (Nháy máy)...");

            if (xSemaphoreTake(g_hSimMutex, pdMS_TO_TICKS(2000)) == pdTRUE)
            {
                ESP_LOGI(s_pszTag, "[ATH] Tiến hành dập cuộc gọi...");
                uart_write_bytes(SIM_UART_NUM, "ATH\r\n", 5);
                vTaskDelay(pdMS_TO_TICKS(500));
                uart_flush_input(SIM_UART_NUM);
                xSemaphoreGive(g_hSimMutex);
            }

            vTaskDelay(pdMS_TO_TICKS(1000));
            xSemaphoreTake(g_hFirebaseDoneSemaphore, 0);

            xSemaphoreTake(g_hStateMutex, portMAX_DELAY);
            s_eSystemState = STATE_REMOTE_FINDING;
            xSemaphoreGive(g_hStateMutex);

            ESP_LOGI(s_pszTag, "Đang đợi Task 3 bắn tọa độ nóng lên Firebase (Tối đa 15s)...");
            if (xSemaphoreTake(g_hFirebaseDoneSemaphore, pdMS_TO_TICKS(15000)) == pdTRUE)
            {
                ESP_LOGI(s_pszTag, "Task 3 đã Push Firebase THÀNH CÔNG!");
            }
            else
            {
                ESP_LOGE(s_pszTag, "Timeout! Mạng quá yếu.");
            }

            xSemaphoreTake(g_hStateMutex, portMAX_DELAY);
            s_eSystemState = STATE_SLEEPING;
            xSemaphoreGive(g_hStateMutex);

            xSemaphoreGive(g_hSleepAgainSemaphore);
        }
    }
}

// task 2: central control
void ControlSystemTask(void *pvTaskParameters)
{
    while (1)
    {
        if (xSemaphoreTake(g_hWakeSemaphore, portMAX_DELAY) == pdTRUE)
        {
            TurnRelayOff();
            ESP_LOGW(s_pszTag, "Mach thuc giac! Da khoa cung he thong danh lua de cho xac thuc...");

            xSemaphoreTake(g_hStateMutex, portMAX_DELAY);
            s_eSystemState = STATE_VERIFYING;
            xSemaphoreGive(g_hStateMutex);

            ESP_LOGI(s_pszTag, "Dang cho App Flutter ket noi xac thuc trong 15s...");

            if (xSemaphoreTake(g_hAuthSemaphore, pdMS_TO_TICKS(15000)) == pdTRUE)
            {
                ESP_LOGI(s_pszTag, "Xac thuc thanh cong! Chao mung chu xe.");
                TurnRelayOn();

                xSemaphoreTake(g_hStateMutex, portMAX_DELAY);
                s_eSystemState = STATE_OWNER_CONNECTED;
                xSemaphoreGive(g_hStateMutex);
            }
            else
            {
                ESP_LOGE(s_pszTag, "CANH BAO: PAIRED THAT BAI! KICH HOAT BAO DONG.");
                TurnRelayOff();

                ESP_LOGW(s_pszTag, "Dang hu coi canh bao trong 5 giay...");
                TurnBuzzerOn();
                vTaskDelay(pdMS_TO_TICKS(5000));
                TurnBuzzerOff();

                ESP_LOGE(s_pszTag, "Da hu coi xong 5s. Chuyen sang STATE_ALARM va quay so khan cap...");

                xSemaphoreTake(g_hStateMutex, portMAX_DELAY);
                s_eSystemState = STATE_ALARM;
                xSemaphoreGive(g_hStateMutex);

                xSemaphoreGive(g_hCallSemaphore);
            }
        }
    }
}

// task 3: push location data to Firebase
void RunSimGpsNetworkTask(void *pvTaskParameters)
{
    char szGpsPayload[128];
    uint8_t au8NetworkBuffer[64];
    neo6m_gps_data_t stGpsData = {0};

    while (1)
    {
        xSemaphoreTake(g_hStateMutex, portMAX_DELAY);
        system_state_t eCurrentState = s_eSystemState;
        xSemaphoreGive(g_hStateMutex);

        if (eCurrentState == STATE_SLEEPING || eCurrentState == STATE_VERIFYING)
        {
            vTaskDelay(pdMS_TO_TICKS(500));
        }
        else if (eCurrentState == STATE_REMOTE_FINDING)
        {
            ReadNeo6mGps(&stGpsData);
            if (stGpsData.bValid)
            {
                s_dbLastSavedLatitude = (double)stGpsData.flLatitude;
                s_dbLastSavedLongitude = (double)stGpsData.flLongitude;
            }

            double dbCurrentLatitude = stGpsData.bValid ? (double)stGpsData.flLatitude : s_dbLastSavedLatitude;
            double dbCurrentLongitude = stGpsData.bValid ? (double)stGpsData.flLongitude : s_dbLastSavedLongitude;

            xSemaphoreTake(g_hSimMutex, portMAX_DELAY);

            uart_flush_input(SIM_UART_NUM);
            uart_write_bytes(SIM_UART_NUM, "AT+NETOPEN?\r\n", 13);
            memset(au8NetworkBuffer, 0, sizeof(au8NetworkBuffer));
            int nBytesRead = uart_read_bytes(SIM_UART_NUM, au8NetworkBuffer, sizeof(au8NetworkBuffer) - 1, pdMS_TO_TICKS(500));

            if (nBytesRead <= 0 || strstr((char *)au8NetworkBuffer, "+NETOPEN: 1") == NULL)
            {
                SendSimCommand("AT+CGDCONT=1,\"IP\",\"v-internet\"", "OK", 1000);
                SendSimCommand("AT+NETOPEN", "OK", 2000);
                vTaskDelay(pdMS_TO_TICKS(1000));
            }

            snprintf(szGpsPayload, sizeof(szGpsPayload),
                     "{\"latitude\":%.6f,\"longitude\":%.6f,\"status\":\"PARKING_FIND\"}",
                     dbCurrentLatitude, dbCurrentLongitude);

            ESP_LOGI(s_pszTag, "Push JSON lên Firebase: %s", szGpsPayload);

            SendSimDataToFirebase(szGpsPayload);
            xSemaphoreGive(g_hSimMutex);

            if (g_hFirebaseDoneSemaphore != NULL)
            {
                g_hFirebaseDoneSemaphore = xSemaphoreCreateBinary();
                xSemaphoreGive(g_hFirebaseDoneSemaphore);
            }

            vTaskDelay(pdMS_TO_TICKS(1000));
        }
        else if (eCurrentState == STATE_OWNER_CONNECTED)
        {
            ReadNeo6mGps(&stGpsData);
            if (stGpsData.bValid)
            {
                s_dbLastSavedLatitude = (double)stGpsData.flLatitude;
                s_dbLastSavedLongitude = (double)stGpsData.flLongitude;
            }

            double dbCurrentLatitude = stGpsData.bValid ? (double)stGpsData.flLatitude : s_dbLastSavedLatitude;
            double dbCurrentLongitude = stGpsData.bValid ? (double)stGpsData.flLongitude : s_dbLastSavedLongitude;

            xSemaphoreTake(g_hSimMutex, portMAX_DELAY);

            uart_flush_input(SIM_UART_NUM);
            uart_write_bytes(SIM_UART_NUM, "AT+NETOPEN?\r\n", 13);
            memset(au8NetworkBuffer, 0, sizeof(au8NetworkBuffer));
            int nBytesRead = uart_read_bytes(SIM_UART_NUM, au8NetworkBuffer, sizeof(au8NetworkBuffer) - 1, pdMS_TO_TICKS(500));

            if (nBytesRead <= 0 || strstr((char *)au8NetworkBuffer, "+NETOPEN: 1") == NULL)
            {
                SendSimCommand("AT+CGDCONT=1,\"IP\",\"v-internet\"", "OK", 1000);
                SendSimCommand("AT+NETOPEN", "OK", 2000);
                vTaskDelay(pdMS_TO_TICKS(1000));
            }

            snprintf(szGpsPayload, sizeof(szGpsPayload),
                     "{\"latitude\":%.6f,\"longitude\":%.6f,\"status\":\"OWNER_DRIVING\"}",
                     dbCurrentLatitude, dbCurrentLongitude);

            ESP_LOGI(s_pszTag, "Push JSON: %s", szGpsPayload);

            SendSimDataToFirebase(szGpsPayload);
            xSemaphoreGive(g_hSimMutex);

            vTaskDelay(pdMS_TO_TICKS(5000));
        }
        else if (eCurrentState == STATE_ALARM)
        {
            xSemaphoreTake(g_hSimMutex, portMAX_DELAY);

            if (xSemaphoreTake(g_hCallSemaphore, 0) == pdTRUE)
            {
                ESP_LOGE(s_pszTag, "GỌI ĐIỆN BÁO ĐỘNG BẢO VỆ XE CHO CHỦ XE (%s)!", s_szOwnerPhone);
                MakeSimCall(s_szOwnerPhone);

                vTaskDelay(pdMS_TO_TICKS(6000));

                ESP_LOGI(s_pszTag, "[TRỘM] Dập cuộc gọi thoại (ATH)...");
                HangUpSimCall();
                vTaskDelay(pdMS_TO_TICKS(2000));
            }

            uart_flush_input(SIM_UART_NUM);
            uart_write_bytes(SIM_UART_NUM, "AT+NETOPEN?\r\n", 13);
            memset(au8NetworkBuffer, 0, sizeof(au8NetworkBuffer));
            int nBytesRead = uart_read_bytes(SIM_UART_NUM, au8NetworkBuffer, sizeof(au8NetworkBuffer) - 1, pdMS_TO_TICKS(500));

            if (nBytesRead <= 0 || strstr((char *)au8NetworkBuffer, "+NETOPEN: 1") == NULL)
            {
                SendSimCommand("AT+CGDCONT=1,\"IP\",\"v-internet\"", "OK", 1000);
                SendSimCommand("AT+NETOPEN", "OK", 2000);
                vTaskDelay(pdMS_TO_TICKS(1000));
            }

            ReadNeo6mGps(&stGpsData);
            if (stGpsData.bValid)
            {
                s_dbLastSavedLatitude = (double)stGpsData.flLatitude;
                s_dbLastSavedLongitude = (double)stGpsData.flLongitude;
            }

            double dbCurrentLatitude = stGpsData.bValid ? (double)stGpsData.flLatitude : s_dbLastSavedLatitude;
            double dbCurrentLongitude = stGpsData.bValid ? (double)stGpsData.flLongitude : s_dbLastSavedLongitude;

            snprintf(szGpsPayload, sizeof(szGpsPayload),
                     "{\"latitude\":%.6f,\"longitude\":%.6f,\"status\":\"THEFT_ALARM\"}",
                     dbCurrentLatitude, dbCurrentLongitude);

            ESP_LOGE(s_pszTag, "Push JSON: %s", szGpsPayload);

            SendSimDataToFirebase(szGpsPayload);
            xSemaphoreGive(g_hSimMutex);

            vTaskDelay(pdMS_TO_TICKS(3000));
        }
    }
}

// task 4: manage BLE advertising
void AuthenticateBleTask(void *pvTaskParameters)
{
    system_state_t eLastState = STATE_SLEEPING;

    while (1)
    {
        xSemaphoreTake(g_hStateMutex, portMAX_DELAY);
        system_state_t eCurrentState = s_eSystemState;
        xSemaphoreGive(g_hStateMutex);

        if (eCurrentState == STATE_VERIFYING)
        {
            if (eLastState != STATE_VERIFYING)
            {
                StartBleAdvertising();
                ESP_LOGI(s_pszTag, "Anten BLE đang phát quảng bá tìm điện thoại...");
            }
        }

        eLastState = eCurrentState;
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}