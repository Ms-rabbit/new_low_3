#ifndef __PUMP_FAN_H
#define __PUMP_FAN_H

#include "main.h"

void PWM_FAN_Init(void);
void PWM_FAN_SetDuty(uint16_t duty_val);

#endif /* __PUMP_FAN_H */
