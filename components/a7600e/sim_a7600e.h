#ifndef SIM_A7600E_H_
#define SIM_A7600E_H_

#include <stdint.h>
#include "esp_err.h"
#include "driver/gpio.h"
#include "driver/uart.h"

#define SIM_UART_NUM UART_NUM_1
#define SIM_TX_PIN GPIO_NUM_4  // ESP TX -> SIM RX
#define SIM_RX_PIN GPIO_NUM_5  // ESP RX -> SIM TX
#define SIM_PWR_PIN GPIO_NUM_3 // pin that controls the PWRKEY input
#define BUF_SIZE 1024

#define FIREBASE_URL "https://gps-tracking-a01d3-default-rtdb.asia-southeast1.firebasedatabase.app/vehicle.json?x-http-method-override=PATCH"

// function declarations
void PowerOnSimA7600E(void);
void InitializeSimA7600E(void);
esp_err_t SendSimCommand(const char *pszCommand, const char *pszExpectedResponse, uint32_t u32TimeoutMs);
esp_err_t MakeSimCall(const char *pszPhoneNumber);
void HangUpSimCall(void);
esp_err_t SendSimDataToFirebase(const char *pszJsonPayload);


#endif /* SIM_A7600E_H_ */