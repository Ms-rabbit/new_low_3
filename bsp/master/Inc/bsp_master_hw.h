/**
  ******************************************************************************
  * @file    bsp_master_hw.h
  * @brief   low_master 极薄 STM32G474 硬件适配层（Layer 3 BSP）
  * @details 仅实现纯 STM32 硬件原语（TIM3 CH3 风扇 PWM 与 RGB 三色 GPIO 控制），
  *          所有温控曲线与颜色映射逻辑均位于 Layer 2 sdk::periph。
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
