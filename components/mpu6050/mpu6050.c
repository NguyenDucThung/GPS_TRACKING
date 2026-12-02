#include "mpu6050.h"
#include <math.h>
#include "driver/i2c.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *s_pszTag = "MPU6050_DRIVER";


static esp_err_t InitializeI2cMaster(void)
{
    i2c_config_t stI2cConfig = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_MASTER_FREQ_HZ,
    };
    i2c_param_config(I2C_MASTER_NUM, &stI2cConfig);
    return i2c_driver_install(I2C_MASTER_NUM, stI2cConfig.mode, 0, 0, 0);
}

static esp_err_t WriteMpu6050Register(uint8_t u8RegisterAddress, uint8_t u8Data)
{
    uint8_t au8WriteBuffer[2] = {u8RegisterAddress, u8Data};
    return i2c_master_write_to_device(I2C_MASTER_NUM, MPU6050_ADDR, au8WriteBuffer, sizeof(au8WriteBuffer), pdMS_TO_TICKS(1000));
}

static esp_err_t ReadMpu6050Bytes(uint8_t u8StartRegister, uint8_t *pu8Buffer, size_t cbLength)
{
    return i2c_master_write_read_device(I2C_MASTER_NUM, MPU6050_ADDR, &u8StartRegister, 1, pu8Buffer, cbLength, pdMS_TO_TICKS(1000));
}



esp_err_t InitializeMpu6050(void)
{
    // 1. initialize the hardware I2C bus
    ESP_ERROR_CHECK(InitializeI2cMaster());
    vTaskDelay(pdMS_TO_TICKS(50));

    // 2. configure the MPU6050 interrupt registers
    WriteMpu6050Register(MPU6050_PWR_MGMT_1, 0x00);
    vTaskDelay(pdMS_TO_TICKS(10));

    WriteMpu6050Register(MPU6050_ACCEL_CONFIG, 0x01);
    WriteMpu6050Register(MPU6050_MOT_THR, 10); 
    WriteMpu6050Register(MPU6050_MOT_DUR, 1);

    // configure the INT pin
    WriteMpu6050Register(MPU6050_INT_PIN_CFG, 0x00);
    WriteMpu6050Register(MPU6050_INT_ENABLE, 0x40);

    ESP_LOGI(s_pszTag, "MPU6050 I2C & Interrupt initialized successfully.");
    return ESP_OK;
}

esp_err_t GetMpu6050Pitch(float *pflPitch)
{
    uint8_t au8SensorData[6];
    if (ReadMpu6050Bytes(MPU6050_ACCEL_XOUT_H, au8SensorData, 6) == ESP_OK)
    {
        int16_t i16AccelY = (int16_t)((au8SensorData[2] << 8) | au8SensorData[3]);
        int16_t i16AccelZ = (int16_t)((au8SensorData[4] << 8) | au8SensorData[5]);

        // calculate the pitch angle
        *pflPitch = atan2((float)i16AccelY, (float)i16AccelZ) * 180.0 / M_PI;
        return ESP_OK;
    }
    return ESP_FAIL;
}

void ClearMpu6050Interrupt(void)
{
    uint8_t u8InterruptStatus;
    ReadMpu6050Bytes(MPU6050_INT_STATUS, &u8InterruptStatus, 1);
}