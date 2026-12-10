/**
  ******************************************************************************
  * @file    bsp_bend_hw.h
  * @brief   low_finger_bend 极薄 STM32G431 硬件适配层（Layer 3 BSP）
  * @details 仅实现纯 STM32 硬件原语（SPI1 极性切换收发、ADC/DAC 乒乓采样、
  *          DRV_EN 引脚与 Page 63 零点 Flash 读写），不包含任何滤波、PID 或状态机。
  ******************************************************************************
  */
#ifndef LOW3_BSP_BEND_HW_ADAPTER_H
#define LOW3_BSP_BEND_HW_ADAPTER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "plat/base/status.h"
#include "sdk/encoder/kth7823_hw.h"
#include "sdk/motor/tmc6460_hw.h"
#include "sdk/strain/strain_hw.h"

#ifdef __cplusplus
extern "C" {
#endif

/* STM32G431 Flash Page 63：霍尔/磁编零点标定页（严禁被 OTA 覆盖） */
#define BSP_BEND_ZERO_FLASH_PAGE  63U
#define BSP_BEND_ZERO_FLASH_ADDR  0x0801F800U

/* 绑定主循环 DMA 温度缓冲指针 */
void BspBend_BindTempAdcBuf(volatile uint16_t *temp_adc_buf);

/* Page 63 磁编零点 Flash 读写 */
uint16_t BspBend_ZeroOffset_ReadFlash(void);
void     BspBend_ZeroOffset_WriteFlash(uint16_t offset);

/* 应变片 DAC 乒乓控制与查询（供校准前后开关 ISR 切换及 CAN 遥测） */
void     BspBend_StrainSetCalibDone(bool done);
uint16_t BspBend_StrainGetDacBias(uint8_t ch);

/* 获取标准 SDK 硬件操作表（const 驻留 Flash） */
const Kth7823HwOps_t *BspBend_GetKth7823HwOps(void);
const StrainHwOps_t  *BspBend_GetStrainHwOps(void);
const Tmc6460HwOps_t *BspBend_GetTmc6460HwOps(void);

/* 通用温度 ADC 读取与系统毫秒时间戳 */
Status_t BspBend_ReadTempAdc(void *ctx, uint16_t *out_raw);
uint32_t BspBend_GetTickMs(void *ctx);

#ifdef __cplusplus
}
#endif

#endif /* LOW3_BSP_BEND_HW_ADAPTER_H */
