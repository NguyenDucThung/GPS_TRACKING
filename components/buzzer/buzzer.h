#ifndef BUZZER_H_
#define BUZZER_H_

#include "driver/gpio.h"


#define BUZZER_PIN    GPIO_NUM_1


void InitializeBuzzer(void);
void TurnBuzzerOn(void);
void TurnBuzzerOff(void);
void BeepBuzzer(uint32_t u32DurationMs);

#endif /* BUZZER_H_ */

