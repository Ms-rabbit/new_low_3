/**
  ******************************************************************************
  * @file    wave_app_bridge.h
  * @brief   侧摆指（low_finger_wave）全 SDK 业务桥接层 C 接口（Layer 3）
  * @details 架构职责：
  *          - 为 C 语言入口（app/wave/main.c、protocol/wave/can_app.c）提供稳定 C11 API；
  *          - 内部使用零堆静态存储装配 Kth7823、PwmMotorDriver、NtcSensor、
  *            Sdk_PidController 与 WaveFingerApp。
  * @note    典型调用顺序：
  *          1. 上电调用 WaveApp_BridgeInit() 注入 Wave_HwOps_t 硬件操作表；
  *          2. 1kHz 主循环调用 WaveApp_BridgeStep1kHz() 驱动位置闭环；
  *          3. CAN 协议回调调用 WaveApp_BridgeSetTargetAngle() / WaveApp_BridgeGetSnapshot()
  *             交互目标值与遥测数据。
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
