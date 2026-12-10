/*!
    \file       wave_hw.h
    \brief      low_finger_wave 板级硬件操作表契约（纯 C11，零芯片头文件依赖）
    \details    由 bsp/ 下的 STM32G4 HAL 适配层实现并注入 app/；PC 单测可注入 fake 实现。
*/
#ifndef LOW3_BSP_WAVE_HW_H
#define LOW3_BSP_WAVE_HW_H

#include <stdbool.h>
#include <stdint.h>

#include "plat/base/status.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    /*! \brief 读取霍尔/磁编码器 16 位原始角度（SPI） */
    Status_t (*read_hall_raw)(void *ctx, uint16_t *out_raw_angle);

    /*! \brief 读取温度传感器 ADC 原始码值 */
    Status_t (*read_temp_adc)(void *ctx, uint16_t *out_raw_adc);

    /*! \brief 电机使能 / 失能 */
    Status_t (*motor_enable)(void *ctx, bool enable);

    /*! \brief 设置电机方向（0: 正向, 1: 反向）与 PWM 占空比（0..pwm_max） */
    Status_t (*motor_set_output)(void *ctx, uint8_t dir, uint16_t pwm);

    /*! \brief 读取当前系统毫秒时间戳（防 32 位回绕用无符号减法） */
    uint32_t (*get_tick_ms)(void *ctx);
} Wave_HwOps_t;

#ifdef __cplusplus
}
#endif

#endif /* LOW3_BSP_WAVE_HW_H */
