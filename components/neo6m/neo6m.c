#include "neo6m.h"
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include "esp_log.h"
#include "esp_err.h"
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *s_pszTag = "NEO6M_DRIVER";
static uart_port_t s_eUartPort = CONFIG_NEO6M_UART_PORT;
static char s_szLineBuffer[128];

static float ConvertNmeaToDecimal(const char *pszRawCoordinate, const char *pszDirection)
{
    if (!pszRawCoordinate || strlen(pszRawCoordinate) == 0)
        return 0.0f;

    float flRawValue = atof(pszRawCoordinate);
    int nDegrees = (int)(flRawValue / 100);
    float flMinutes = flRawValue - (nDegrees * 100);
    float flDecimal = nDegrees + (flMinutes / 60.0f);

    if (pszDirection && (pszDirection[0] == 'S' || pszDirection[0] == 'W'))
    {
        flDecimal = -flDecimal;
    }
    return flDecimal;
}

static bool ParseGgaLine(char *pszLine, neo6m_gps_data_t *pGpsData)
{
    if (strstr(pszLine, "$GPGGA") == NULL && strstr(pszLine, "$GNGGA") == NULL)
    {
        return false;
    }

    char *apszTokens[15];
    int nTokenCount = 0;
    char *pszCursor = pszLine;

    while (pszCursor && nTokenCount < 15)
    {
        apszTokens[nTokenCount++] = pszCursor;
        char *pszComma = strchr(pszCursor, ',');
        if (pszComma)
        {
            *pszComma = '\0';
            pszCursor = pszComma + 1;
        }
        else
        {
            break;
        }
    }

    if (nTokenCount < 10)
        return false;

    int nFixQuality = atoi(apszTokens[6]);
    pGpsData->nSatellites = atoi(apszTokens[7]);

    if (nFixQuality == 0)
    {
        pGpsData->bValid = false;
        return false;
    }

    pGpsData->flLatitude = ConvertNmeaToDecimal(apszTokens[2], apszTokens[3]);
    pGpsData->flLongitude = ConvertNmeaToDecimal(apszTokens[4], apszTokens[5]);
    pGpsData->flAltitude = atof(apszTokens[9]);
    pGpsData->bValid = true;

    return true;
}

esp_err_t InitializeNeo6m(uart_port_t eUartPort, int nTxPin, int nRxPin, int nBaudRate)
{
    s_eUartPort = eUartPort;

    uart_config_t stUartConfig = {
        .baud_rate = nBaudRate,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_param_config(s_eUartPort, &stUartConfig));
    ESP_ERROR_CHECK(uart_set_pin(s_eUartPort, nTxPin, nRxPin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    esp_err_t eResult = uart_driver_install(s_eUartPort, NEO6M_BUF_SIZE * 2, 0, 0, NULL, 0);
    if (eResult == ESP_OK)
    {
        ESP_LOGI(s_pszTag, "Init NEO-6M UART%d (TX:%d, RX:%d, Baud:%d) -> READY 24/24", s_eUartPort, nTxPin, nRxPin, nBaudRate);
    }
    return eResult;
}

esp_err_t InitializeNeo6mDefault(void)
{
    return InitializeNeo6m(CONFIG_NEO6M_UART_PORT, CONFIG_NEO6M_TX_PIN, CONFIG_NEO6M_RX_PIN, CONFIG_NEO6M_BAUDRATE);
}

// read GPS coordinates directly from UART
bool ReadNeo6mGps(neo6m_gps_data_t *pGpsData)
{
    int iLineIndex = 0;
    TickType_t tickStart = xTaskGetTickCount();
    
    // scan UART for up to one second for a GPGGA sentence
    while ((xTaskGetTickCount() - tickStart) < pdMS_TO_TICKS(1000))
    {
        uint8_t u8Character;
        if (uart_read_bytes(s_eUartPort, &u8Character, 1, pdMS_TO_TICKS(10)) > 0)
        {
            if (u8Character == '\n' || u8Character == '\r')
            {
                if (iLineIndex > 0)
                {
                    s_szLineBuffer[iLineIndex] = '\0';
                    if (ParseGgaLine(s_szLineBuffer, pGpsData))
                    {
                        if (pGpsData->bValid)
                        {
                            return true;
                        }
                    }
                    iLineIndex = 0;
                }
            }
            else
            {
                if (iLineIndex < sizeof(s_szLineBuffer) - 1)
                {
                    s_szLineBuffer[iLineIndex++] = (char)u8Character;
                }
                else
                {
                    iLineIndex = 0;
                }
            }
        }
    }
    return false;
}