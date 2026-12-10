/**
  ******************************************************************************
  * @file    master_app_bridge.h
  * @brief   low_master MCU C 入口到 Layer 3 MasterHandApp (C++) 的零堆桥接层
  ******************************************************************************
  */
#ifndef LOW3_APP_MASTER_APP_BRIDGE_H
#define LOW3_APP_MASTER_APP_BRIDGE_H

#include <stdint.h>

#include "plat/base/status.h"

#ifdef __cplusplus
extern "C" {
#endif

void MasterApp_Bridge_Init(void);
void MasterApp_Bridge_ResetAdmittance(uint8_t joint_idx, uint32_t now_ms);
void MasterApp_Bridge_FreezeAdmittance(uint8_t joint_idx, uint32_t now_ms);
float MasterApp_Bridge_StepAdmittance(uint8_t joint_idx, float f_meas_n, float f_ref_n, uint32_t now_ms);
float MasterApp_Bridge_GetAdmittanceOffset(uint8_t joint_idx);
uint16_t MasterApp_Bridge_UpdateFanByTemp(float max_temp_deg_c);

#ifdef __cplusplus
}
#endif

#endif /* LOW3_APP_MASTER_APP_BRIDGE_H */
