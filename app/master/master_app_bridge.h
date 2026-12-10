/**
  ******************************************************************************
  * @file    master_app_bridge.h
  * @brief   主控板（low_master）全 SDK 业务桥接层 C 接口（Layer 3）
  * @details 架构职责：
  *          - 为 FreeRTOS 任务（app_freertos.c）与协议层（admittance.c）提供 C11 API；
  *          - 内部通过零堆静态存储装配 MasterApp、PwmFan 与 RgbLed。
  * @note    典型调用顺序：
  *          1. 启动初始化：MasterApp_BridgeInit() 注入 Master_HwOps_t 硬件操作表；
  *          2. 10ms 规划任务：调用 MasterApp_BridgeStepAdmittance() 解算柔顺退让角；
  *          3. 监控任务：调用 MasterApp_BridgeUpdateThermalFan() 与 MasterApp_BridgeUpdateLed()
  *             驱动散热风扇与 RGB 状态指示灯。
  ******************************************************************************
  */
#ifndef LOW3_APP_MASTER_APP_BRIDGE_H
#define LOW3_APP_MASTER_APP_BRIDGE_H

#include <stdint.h>

#include "master_hw.h"
#include "plat/base/status.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    MASTER_RGB_OFF     = 0U,
    MASTER_RGB_RED     = 1U,
    MASTER_RGB_GREEN   = 2U,
    MASTER_RGB_BLUE    = 3U,
    MASTER_RGB_YELLOW  = 4U,
    MASTER_RGB_MAGENTA = 5U,
    MASTER_RGB_CYAN    = 6U,
    MASTER_RGB_WHITE   = 7U
} MasterBridge_RgbColor_t;

Status_t MasterApp_Bridge_Init(const Master_HwOps_t *hw, void *hw_ctx);
void     MasterApp_Bridge_ResetAdmittance(uint8_t joint_idx, uint32_t now_ms);
void     MasterApp_Bridge_FreezeAdmittance(uint8_t joint_idx, uint32_t now_ms);
float    MasterApp_Bridge_StepAdmittance(uint8_t joint_idx, float f_meas_n, float f_ref_n, uint32_t now_ms);
float    MasterApp_Bridge_GetAdmittanceOffset(uint8_t joint_idx);
Status_t MasterApp_Bridge_SetFanDuty(uint16_t duty_permille);
uint16_t MasterApp_Bridge_UpdateFanByTemp(float max_temp_deg_c);
Status_t MasterApp_Bridge_SetRgbColor(MasterBridge_RgbColor_t color);

#ifdef __cplusplus
}
#endif

#endif /* LOW3_APP_MASTER_APP_BRIDGE_H */
