/*!
    \file       bend_hw.h
    \brief      low_finger_bend 板级硬件操作表契约（纯 C11，零芯片头文件依赖）
    \details    封装 KTH7823 磁编码器、TMC6460 FOC 驱动、双路应变片 ADC/DAC 与温度 ADC，
                由 bsp/ 下的 STM32G4 HAL 适配层实现并注入 app/。
*/
#ifndef LOW3_BSP_BEND_HW_H
#define LOW3_BSP_BEND_HW_H

#include <stdbool.h>
#include <stdint.h>

#include "plat/base/status.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    int32_t motor_pos;
    int32_t motor_vel;
    int32_t motor_torque;
} Bend_MotorFeedback_t;

typedef struct {
    /*! \brief 读取 KTH7823 16 位原始角度（SPI） */
    Status_t (*read_kth7823_raw)(void *ctx, uint16_t *out_raw_angle);

    /*! \brief 读取双路应变片原始 ADC 值（ch: 0 或 1） */
    Status_t (*read_strain_adc)(void *ctx, uint8_t ch, uint16_t *out_raw_adc);

    /*! \brief 设置应变片调零 DAC 值（ch: 0 或 1） */
    Status_t (*write_strain_dac)(void *ctx, uint8_t ch, uint16_t dac_code);

    /*! \brief 读取温度传感器 ADC 原始码值 */
    Status_t (*read_temp_adc)(void *ctx, uint16_t *out_raw_adc);

    /*! \brief 向 TMC6460 下发速度指令（单位: 电机 RPM） */
    Status_t (*tmc_set_velocity_rpm)(void *ctx, float speed_rpm);

    /*! \brief 向 TMC6460 下发停机指令 */
    Status_t (*tmc_stop)(void *ctx);

    /*! \brief 读取 TMC6460 内部电机位置/速度/力矩反馈 */
    Status_t (*tmc_get_feedback)(void *ctx, Bend_MotorFeedback_t *out_fb);

    /*! \brief 读取当前系统毫秒时间戳 */
    uint32_t (*get_tick_ms)(void *ctx);
} Bend_HwOps_t;

#ifdef __cplusplus
}
#endif

#endif /* LOW3_BSP_BEND_HW_H */
