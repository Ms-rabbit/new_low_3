/**
  ******************************************************************************
  * @file    wave_app_bridge.h
  * @brief   low_finger_wave 全 SDK 业务桥接层（C11 契约，供 MCU 与 PC 单测共用）
  * @details 统一装配 Layer 2 组件：Kth7823 + PwmMotorDriver + NtcSensor + Sdk_PidController。
  ******************************************************************************
  */
#ifndef LOW3_APP_WAVE_APP_BRIDGE_H
#define LOW3_APP_WAVE_APP_BRIDGE_H

#include <stdbool.h>
#include <stdint.h>

#include "plat/base/status.h"
#include "wave_hw.h"

#ifdef __cplusplus
extern "C" {
#endif

Status_t WaveApp_Bridge_Init(uint8_t node_id,
                             const Wave_HwOps_t *hw,
                             void *hw_ctx,
                             uint16_t zero_offset_lsb);

void     WaveApp_Bridge_SetTargetAngle(float target_deg);
void     WaveApp_Bridge_SetMotorEnable(bool enable);
void     WaveApp_Bridge_ClearFaults(void);
void     WaveApp_Bridge_SetZeroOffset(uint16_t offset_lsb);
uint16_t WaveApp_Bridge_GetZeroOffset(void);

Status_t WaveApp_Bridge_Step1kHz(void);

uint16_t WaveApp_Bridge_GetRawAngle(void);
float    WaveApp_Bridge_GetRelAngleDeg(float angle_sign);
float    WaveApp_Bridge_GetTempDegC(void);
uint16_t WaveApp_Bridge_GetTempAdc(void);
uint8_t  WaveApp_Bridge_GetHallFaultMask(void);

#ifdef __cplusplus
}
#endif

#endif /* LOW3_APP_WAVE_APP_BRIDGE_H */
