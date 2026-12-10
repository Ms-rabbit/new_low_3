#include "pump_fan.h"
#include "tim.h"

/**
 * @brief  Initialize TIM3 CH3 PWM for Fan
 */
void PWM_FAN_Init(void)
{
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, 100);
}

/**
 * @brief  Set PWM duty cycle for Fan
 * @param  duty_val: Duty cycle value
 */
void PWM_FAN_SetDuty(uint16_t duty_val)
{
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, duty_val);
}
