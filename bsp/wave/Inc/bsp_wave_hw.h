/**
  ******************************************************************************
  * @file    bsp_wave_hw.h
  * @brief   侧摆指极薄 STM32G431 硬件适配层接口（Layer 3 BSP）
  * @details 架构职责：
  *          - 将 CubeMX 生成的 STM32G431 外设封装为 Wave_HwOps_t 硬件原语；
  *          - 仅实现 SPI1 磁编读取、TIM15 PWM/DIR/FG 输出测速、ADC2 温度采样与 Page 63
  *            零点 Flash 读写，不包含任何 PID 或滤波算法。
  * @note    用法说明：由 app/wave/main.c 在外设初始化后调用 BspWave_GetHwOps() 注入桥接层。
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
