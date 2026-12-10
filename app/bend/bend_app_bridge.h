/**
  ******************************************************************************
  * @file    bend_app_bridge.h
  * @brief   low_finger_bend MCU C 入口到 Layer 3 BendFingerApp (C++) 的零堆桥接层
  ******************************************************************************
  */
#ifndef LOW3_APP_BEND_APP_BRIDGE_H
#define LOW3_APP_BEND_APP_BRIDGE_H

#include <stdbool.h>
#include <stdint.h>

#include "plat/base/status.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
  * @brief  在静态存储区构造 BendFingerApp 并加载板级默认配置
  * @param  node_id: 弯曲指节点 ID (1..3)
  */
void BendApp_Bridge_Init(uint8_t node_id);

/**
  * @brief  将本周期采样的原始硬件快照喂给 Layer 3 BendFingerApp 并执行 1kHz 步进
  * @param  raw_kth7823:  KTH7823 16 位原始码值
  * @param  raw_temp_adc: NTC 温度原始 ADC 值
  * @param  strain0_adc:  应变片通道 0 原始 ADC 值
  * @param  strain1_adc:  应变片通道 1 原始 ADC 值
  * @retval STATUS_OK / STATUS_ERR_FAULT / STATUS_ERR_HARDWARE / STATUS_ERR_RANGE
  */
Status_t BendApp_Bridge_Step1kHz(uint16_t raw_kth7823,
                                 uint16_t raw_temp_adc,
                                 uint16_t strain0_adc,
                                 uint16_t strain1_adc);

/**
  * @brief  读取 Layer 3 BendFingerApp 最近一次解算的温度 (°C) 与故障掩码
  */
float BendApp_Bridge_LastTempDegC(void);
uint8_t BendApp_Bridge_LastFaultMask(void);

#ifdef __cplusplus
}
#endif

#endif /* LOW3_APP_BEND_APP_BRIDGE_H */
