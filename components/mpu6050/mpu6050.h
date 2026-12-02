#pragma once

#include "esp_err.h"
#include "driver/gpio.h"


#define I2C_MASTER_SCL_IO     9
#define I2C_MASTER_SDA_IO     8
#define WAKEUP_GPIO_PIN       GPIO_NUM_2  

#define I2C_MASTER_NUM        I2C_NUM_0
#define I2C_MASTER_FREQ_HZ    400000
#define MPU6050_ADDR          0x68

// register definitions
#define MPU6050_PWR_MGMT_1    0x6B
#define MPU6050_ACCEL_XOUT_H  0x3B
#define MPU6050_INT_STATUS    0x3A
#define MPU6050_INT_PIN_CFG   0x37
#define MPU6050_INT_ENABLE    0x38
#define MPU6050_MOT_THR       0x1F
#define MPU6050_MOT_DUR       0x20
#define MPU6050_ACCEL_CONFIG  0x1C


/**
 * @brief 
 * @return ESP_OK on success
 */
esp_err_t InitializeMpu6050(void);

/**
 * @brief read sensor data and calculate the pitch angle
 * @param pitch pointer for the calculated angle
 * @return ESP_OK on success
 */
esp_err_t GetMpu6050Pitch(float *pflPitch);

/**
 * @brief clear the interrupt flag in register 0x3A
 */
void ClearMpu6050Interrupt(void);