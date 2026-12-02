#include "buzzer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

static const char *s_pszTag = "BUZZER_DRIVER";

// initialize the GPIO pin
void InitializeBuzzer(void) {
    gpio_config_t stIoConfig = {
        .pin_bit_mask = (1ULL << BUZZER_PIN),
        .mode = GPIO_MODE_OUTPUT,            // configure as an output
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE, 
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&stIoConfig);
    
    // start with the buzzer off
    gpio_set_level(BUZZER_PIN, 0);
    ESP_LOGI(s_pszTag, "Khoi tao GPIO %d cho coi 5V thanh cong.", BUZZER_PIN);
}

// turn the buzzer on
void TurnBuzzerOn(void) {
    gpio_set_level(BUZZER_PIN, 1);
}

// turn the buzzer off
void TurnBuzzerOff(void) {
    gpio_set_level(BUZZER_PIN, 0);
}


void BeepBuzzer(uint32_t u32DurationMs) {
    TurnBuzzerOn();
    vTaskDelay(pdMS_TO_TICKS(u32DurationMs));
    TurnBuzzerOff();
}