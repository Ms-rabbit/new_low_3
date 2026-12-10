/**
  ******************************************************************************
  * @file    wave_hw.h
  * @brief   侧摆指板级硬件操作表契约（Layer 3 抽象接口，纯 C11，零芯片头文件依赖）
  * @details 架构职责：
  *          - 定义侧摆指应用层（app/wave/）访问底层外设的唯一函数指针表 Wave_HwOps_t；
  *          - 封装磁编码器 SPI、PWM/方向输出、温度 ADC、零点 Flash 读写与毫秒时基，
  *            实现业务逻辑与 STM32 HAL 的完全解耦。
  * @note    用法说明：
  *          - 实板实现位于 bsp/wave/Src/bsp_wave_hw.c；
  *          - PC 单测实现位于 tests/test_wave_app.cpp 与 tests/test_bridges_e2e.cpp。
  ******************************************************************************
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
