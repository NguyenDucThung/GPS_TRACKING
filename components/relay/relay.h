#ifndef RELAY_H_
#define RELAY_H_

#include "driver/gpio.h"


#define RELAY_PIN         GPIO_NUM_10


#define RELAY_ON_LEVEL    1  
#define RELAY_OFF_LEVEL   0  

// public functions
void InitializeRelay(void);
void TurnRelayOn(void);
void TurnRelayOff(void);
void ToggleRelay(void);

#endif /* RELAY_H_ */