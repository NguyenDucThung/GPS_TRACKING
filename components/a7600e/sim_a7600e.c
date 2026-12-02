#include "sim_a7600e.h"
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

static const char *s_pszTag = "SIM_A7600E";

// perform the hard power-on sequence
void PowerOnSimA7600E(void)
{
    gpio_config_t stIoConfig = {
        .pin_bit_mask = (1ULL << SIM_PWR_PIN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&stIoConfig);

    // 1. release the power button first
    gpio_set_level(SIM_PWR_PIN, 0);
    vTaskDelay(pdMS_TO_TICKS(500));

    // 2. hold the power button
    ESP_LOGI(s_pszTag, "Bat dau kich nguon: Keo PWRKEY xuong GND (Kich Transistor)...");
    gpio_set_level(SIM_PWR_PIN, 1);
    vTaskDelay(pdMS_TO_TICKS(3000));

    // 3. release the power button
    ESP_LOGI(s_pszTag, "Buong nut nguon: Tha nổi chân PWRKEY an toan...");
    gpio_set_level(SIM_PWR_PIN, 0); 

    vTaskDelay(pdMS_TO_TICKS(5000));
    ESP_LOGI(s_pszTag, "Xung kich nguon hoan tat. Cho module on dinh dinh vao he thong.");
}

// initialize the UART
void InitializeSimA7600E(void)
{
    uart_config_t stUartConfig = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_param_config(SIM_UART_NUM, &stUartConfig));
    ESP_ERROR_CHECK(uart_set_pin(SIM_UART_NUM, SIM_TX_PIN, SIM_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(uart_driver_install(SIM_UART_NUM, BUF_SIZE * 2, 0, 0, NULL, 0));

    ESP_LOGI(s_pszTag, "Khoi tao UART1 (TX=%d, RX=%d) thanh cong.", SIM_TX_PIN, SIM_RX_PIN);
}

// send an AT command and check the response
esp_err_t SendSimCommand(const char *pszCommand, const char *pszExpectedResponse, uint32_t u32TimeoutMs)
{
    char szData[BUF_SIZE];
    memset(szData, 0, BUF_SIZE);

    uart_flush_input(SIM_UART_NUM);
    uart_write_bytes(SIM_UART_NUM, pszCommand, strlen(pszCommand));
    uart_write_bytes(SIM_UART_NUM, "\r\n", 2);

    int nBytesRead = uart_read_bytes(SIM_UART_NUM, (uint8_t *)szData, BUF_SIZE - 1, pdMS_TO_TICKS(u32TimeoutMs));

    if (nBytesRead > 0)
    {
        szData[nBytesRead] = '\0';
        ESP_LOGI(s_pszTag, "Sent: %s -> Received:\n%s", pszCommand, szData);
        if (strstr(szData, pszExpectedResponse) != NULL)
        {
            return ESP_OK;
        }
    }
    else
    {
        ESP_LOGE(s_pszTag, "Sent: %s -> [TIMEOUT] Khong nhan duoc phan hoi trong %d ms", pszCommand, (int)u32TimeoutMs);
    }
    return ESP_FAIL;
}

// make a phone call
esp_err_t MakeSimCall(const char *pszPhoneNumber)
{
    char szCommand[64];
    snprintf(szCommand, sizeof(szCommand), "ATD%s;", pszPhoneNumber);
    return SendSimCommand(szCommand, "OK", 3000);
}

// hang up
void HangUpSimCall(void)
{
    SendSimCommand("ATH", "OK", 2000);
}

// send a JSON payload to Firebase through the SIM
esp_err_t SendSimDataToFirebase(const char *pszJsonPayload)
{
    char szCommand[256];
    char szRxBuffer[BUF_SIZE];
    int nBytesRead;

    SendSimCommand("AT+HTTPTERM", "OK", 500);

    if (SendSimCommand("AT+HTTPINIT", "OK", 2000) != ESP_OK) return ESP_FAIL;

    snprintf(szCommand, sizeof(szCommand), "AT+HTTPPARA=\"URL\",\"%s\"", FIREBASE_URL);
    if (SendSimCommand(szCommand, "OK", 2000) != ESP_OK) {
        SendSimCommand("AT+HTTPTERM", "OK", 1000);
        return ESP_FAIL;
    }

    if (SendSimCommand("AT+HTTPPARA=\"CONTENT\",\"application/json\"", "OK", 2000) != ESP_OK) {
        SendSimCommand("AT+HTTPTERM", "OK", 1000);
        return ESP_FAIL;
    }

    int nPayloadBytes = strlen(pszJsonPayload);
    snprintf(szCommand, sizeof(szCommand), "AT+HTTPDATA=%d,5000", nPayloadBytes);

    uart_flush_input(SIM_UART_NUM);
    uart_write_bytes(SIM_UART_NUM, szCommand, strlen(szCommand));
    uart_write_bytes(SIM_UART_NUM, "\r\n", 2);

    nBytesRead = uart_read_bytes(SIM_UART_NUM, (uint8_t *)szRxBuffer, BUF_SIZE - 1, pdMS_TO_TICKS(2000));
    if (nBytesRead > 0) {
        szRxBuffer[nBytesRead] = '\0';
        if (strstr(szRxBuffer, "DOWNLOAD") != NULL || strstr(szRxBuffer, ">") != NULL) {
            uart_write_bytes(SIM_UART_NUM, pszJsonPayload, nPayloadBytes);
            vTaskDelay(pdMS_TO_TICKS(500));
        } else {
            SendSimCommand("AT+HTTPTERM", "OK", 1000);
            return ESP_FAIL;
        }
    } else {
        SendSimCommand("AT+HTTPTERM", "OK", 1000);
        return ESP_FAIL;
    }

    uart_flush_input(SIM_UART_NUM);
    uart_write_bytes(SIM_UART_NUM, "AT+HTTPACTION=1\r\n", 17);

    nBytesRead = uart_read_bytes(SIM_UART_NUM, (uint8_t *)szRxBuffer, BUF_SIZE - 1, pdMS_TO_TICKS(8000));
    if (nBytesRead > 0) {
        szRxBuffer[nBytesRead] = '\0';
        if (strstr(szRxBuffer, ",200,") != NULL || strstr(szRxBuffer, ",201,") != NULL) {
            ESP_LOGI(s_pszTag, "==> FIREBASE: PUSH DATA SUCCESS!");
            SendSimCommand("AT+HTTPTERM", "OK", 2000);
            return ESP_OK;
        }
    }

    SendSimCommand("AT+HTTPTERM", "OK", 2000);
    return ESP_FAIL;
}