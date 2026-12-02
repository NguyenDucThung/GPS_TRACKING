#ifndef BLE_DRIVER_H
#define BLE_DRIVER_H

#include <stdbool.h>

// public functions
void InitializeBleDriver(void);
void StartBleAdvertising(void);
bool IsAppPairedSuccessfully(void);


void StopBleAdvertising(void);
#endif // BLE_DRIVER_H