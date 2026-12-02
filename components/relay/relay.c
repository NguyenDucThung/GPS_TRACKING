#include "relay.h"
#include "esp_log.h"

static const char *s_pszTag = "RELAY_DRIVER";
static bool s_bRelayState = false; // track the relay state

// initialize the relay GPIO
void InitializeRelay(void) {
    gpio_config_t stIoConfig = {
        .pin_bit_mask = (1ULL << RELAY_PIN),
        .mode = GPIO_MODE_INPUT_OUTPUT,       // allow output and input reads
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&stIoConfig);
    
    // start with the relay off
    gpio_set_level(RELAY_PIN, RELAY_OFF_LEVEL);
    s_bRelayState = false;
    
    ESP_LOGI(s_pszTag, "Khoi tao GPIO %d cho Relay thanh cong.", RELAY_PIN);
}

// turn the relay on
void TurnRelayOn(void) {
    gpio_set_level(RELAY_PIN, RELAY_ON_LEVEL);
    s_bRelayState = true;
    ESP_LOGD(s_pszTag, "Relay -> ON");
}

// turn the relay off
void TurnRelayOff(void) {
    gpio_set_level(RELAY_PIN, RELAY_OFF_LEVEL);
    s_bRelayState = false;
    ESP_LOGD(s_pszTag, "Relay -> OFF");
}

// toggle the relay
void ToggleRelay(void) {
    if (s_bRelayState) {
        TurnRelayOff();
    } else {
        TurnRelayOn();
    }
}