/**
  ******************************************************************************
  * @file    wave_app_bridge.h
  * @brief   low_finger_wave MCU C 入口到 Layer 3 WaveFingerApp (C++) 的零堆桥接层
  ******************************************************************************
  */
#ifndef LOW3_APP_WAVE_APP_BRIDGE_H
#define LOW3_APP_WAVE_APP_BRIDGE_H

#include <stdint.h>

#include "plat/base/status.h"

#ifdef __cplusplus
extern "C" {
#endif

void WaveApp_Bridge_Init(uint8_t node_id);
Status_t WaveApp_Bridge_Step1kHz(uint16_t raw_hall, uint16_t raw_temp_adc);
float WaveApp_Bridge_LastTempDegC(void);
uint8_t WaveApp_Bridge_LastFaultMask(void);

#ifdef __cplusplus
}
#endif

#endif /* LOW3_APP_WAVE_APP_BRIDGE_H */
