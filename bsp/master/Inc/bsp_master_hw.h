/**
  ******************************************************************************
  * @file    bsp_master_hw.h
  * @brief   主控板极薄 STM32G474 硬件适配层接口（Layer 3 BSP）
  * @details 架构职责：
  *          - 将 STM32G474 底层外设封装为 Master_HwOps_t 硬件原语；
  *          - 仅实现 TIM3 CH3 风扇 PWM 与 RGB 三色 GPIO 硬件操作，温控策略与灯色状态机
  *            均由 Layer 2 sdk::periph（PwmFan / RgbLed）承担。
  * @note    用法说明：由 app/master/main.c 初始化后调用 BspMaster_GetHwOps() 注入桥接层。
  ******************************************************************************
  */
#ifndef LOW3_BSP_MASTER_HW_ADAPTER_H
#define LOW3_BSP_MASTER_HW_ADAPTER_H

#include "master_hw.h"

#ifdef __cplusplus
extern "C" {
#endif

void BspMaster_FanPwmStart(void);
const Master_HwOps_t *BspMaster_GetHwOps(void);

#ifdef __cplusplus
}
#endif

#endif /* LOW3_BSP_MASTER_HW_ADAPTER_H */
