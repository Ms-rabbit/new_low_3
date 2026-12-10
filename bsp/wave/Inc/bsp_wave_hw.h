/**
  ******************************************************************************
  * @file    bsp_wave_hw.h
  * @brief   low_finger_wave 极薄 STM32G431 硬件适配层（Layer 3 BSP）
  * @details 仅实现纯 STM32 硬件原语（SPI1 磁编读取、TIM15 PWM/DIR/FG 测速、
  *          ADC2 温度读取与 Page 63 零点 Flash 读写），不包含任何 PID 或滤波算法。
  ******************************************************************************
  */
#ifndef LOW3_BSP_WAVE_HW_ADAPTER_H
#define LOW3_BSP_WAVE_HW_ADAPTER_H

#include <stdbool.h>
#include <stdint.h>

#include "wave_hw.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BSP_WAVE_ZERO_FLASH_PAGE  63U
#define BSP_WAVE_ZERO_FLASH_ADDR  0x0801F800U

void BspWave_BindTempAdcBuf(volatile uint16_t *temp_adc_buf);

uint16_t BspWave_ZeroOffset_ReadFlash(void);
void     BspWave_ZeroOffset_WriteFlash(uint16_t offset);

const Wave_HwOps_t *BspWave_GetHwOps(void);
float               BspWave_GetRealRpm(void);

#ifdef __cplusplus
}
#endif

#endif /* LOW3_BSP_WAVE_HW_ADAPTER_H */
