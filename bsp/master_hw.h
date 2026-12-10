/**
  ******************************************************************************
  * @file    master_hw.h
  * @brief   主控板板级硬件操作表契约（Layer 3 抽象接口，纯 C11，零芯片头文件依赖）
  * @details 架构职责：
  *          - 定义主控应用层（app/master/）访问底层外设的唯一函数指针表 Master_HwOps_t；
  *          - 封装 FDCAN 下发、USB 上报、散热风扇/气泵 PWM、RGB 状态灯与毫秒时基，
  *            使主控业务逻辑可在 PC 宿主机无硬件运行单元测试。
  * @note    用法说明：
  *          - 实板实现位于 bsp/master/Src/bsp_master_hw.c；
  *          - PC 单测实现位于 tests/test_master_app.cpp 与 tests/test_bridges_e2e.cpp。
  ******************************************************************************
  */
#ifndef LOW3_BSP_MASTER_HW_H
#define LOW3_BSP_MASTER_HW_H

#include <stddef.h>
#include <stdint.h>

#include "plat/base/status.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    /*! \brief 向指定 CAN-FD 标准 ID 发送一帧报文 */
    Status_t (*can_send)(void *ctx, uint16_t std_id, const uint8_t *data, size_t len);

    /*! \brief 向上位机 USB 发送遥测/应答报文 */
    Status_t (*usb_send)(void *ctx, const uint8_t *data, size_t len);

    /*! \brief 设置散热风扇/水泵 PWM 占空比 */
    Status_t (*set_fan_duty)(void *ctx, uint16_t duty);

    /*! \brief 设置板载 RGB 状态灯（R/G/B: 0~255） */
    Status_t (*set_rgb)(void *ctx, uint8_t r, uint8_t g, uint8_t b);

    /*! \brief 读取当前系统毫秒时间戳 */
    uint32_t (*get_tick_ms)(void *ctx);
} Master_HwOps_t;

#ifdef __cplusplus
}
#endif

#endif /* LOW3_BSP_MASTER_HW_H */
