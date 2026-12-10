/**
  ******************************************************************************
  * @file    master_app_bridge.h
  * @brief   low_master 全 SDK 业务桥接层（C11 契约，供 MCU 与 PC 单测共用）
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
