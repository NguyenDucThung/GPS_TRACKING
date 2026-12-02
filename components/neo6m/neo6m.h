#ifndef NEO6M_H
#define NEO6M_H

#include "esp_err.h"
#include "driver/uart.h"


#define CONFIG_NEO6M_UART_PORT   UART_NUM_0 
#define CONFIG_NEO6M_TX_PIN      7
#define CONFIG_NEO6M_RX_PIN      6
#define CONFIG_NEO6M_BAUDRATE    9600
#define NEO6M_BUF_SIZE           256

typedef struct {
    float flLatitude;
    float flLongitude;
    float flAltitude;
    int nSatellites;
    bool bValid;
} neo6m_gps_data_t;

// driver function declarations
esp_err_t InitializeNeo6m(uart_port_t eUartPort, int nTxPin, int nRxPin, int nBaudRate);
esp_err_t InitializeNeo6mDefault(void);
bool ReadNeo6mGps(neo6m_gps_data_t *pGpsData);

#endif