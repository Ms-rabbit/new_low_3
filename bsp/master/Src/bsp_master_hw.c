/**
  ******************************************************************************
  * @file    bsp_master_hw.c
  * @brief   主控板极薄 STM32G474 硬件适配层实现（Layer 3 BSP）
  * @details 实现 TIM3 CH3 风扇 PWM 占空比写入、RGB 三色 GPIO 电平控制与 HAL_GetTick 时基。
  * @note    用法说明：实现 bsp_master_hw.h 声明的接口，供 app/master/main.c 注入 MasterApp_Bridge。
  ******************************************************************************
  */

#include "bsp_master_hw.h"

#include "gpio.h"
#include "main.h"
#include "tim.h"

static Status_t masterSetFanDuty(void *ctx, uint16_t duty_permille) {
    (void)ctx;
    const uint16_t clamped = (duty_permille > 1000U) ? 1000U : duty_permille;
    const uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&htim3);
    const uint32_t ccr = ((uint32_t)clamped * arr) / 1000U;
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, ccr);
    return STATUS_OK;
}

static Status_t masterSetRgb(void *ctx, uint8_t r, uint8_t g, uint8_t b) {
    (void)ctx;
    HAL_GPIO_WritePin(RGB_R_GPIO_Port, RGB_R_Pin, (r != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(RGB_G_GPIO_Port, RGB_G_Pin, (g != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(RGB_B_GPIO_Port, RGB_B_Pin, (b != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    return STATUS_OK;
}

static uint32_t masterGetTickMs(void *ctx) {
    (void)ctx;
    return HAL_GetTick();
}

static const Master_HwOps_t kMasterHwOps = {
    .set_fan_duty = masterSetFanDuty,
    .set_rgb = masterSetRgb,
    .get_tick_ms = masterGetTickMs,
};

void BspMaster_FanPwmStart(void) {
    (void)HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
}

const Master_HwOps_t *BspMaster_GetHwOps(void) {
    return &kMasterHwOps;
}
