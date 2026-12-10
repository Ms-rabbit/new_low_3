/**
  ******************************************************************************
  * @file    bend_app_bridge.h
  * @brief   弯曲指（low_finger_bend）全 SDK 业务桥接层 C 接口（Layer 3）
  * @details 架构职责：
  *          - 为 C 语言入口（app/bend/main.c、protocol/bend/can_app.c）提供稳定 C11 API；
  *          - 内部使用零堆静态存储装配 Kth7823、NtcSensor、StrainBridge<2>、
  *            Tmc6460MotorDriver 与 BendFingerApp。
  * @note    典型调用顺序：
  *          1. 上电阶段：调用 BendApp_BridgeInit() 注入 Bend_HwOps_t 硬件操作表；
  *          2. 启动阶段：调用 BendApp_BridgeStartStrainCalib() 触发应变片二分调零；
  *          3. 运行阶段：1kHz 主循环调用 BendApp_BridgeStep1kHz() 与 BendApp_BridgeServiceMotor()；
  *          4. 通信交互：CAN 回调通过 BendApp_BridgeSetTargetAngle() / BendApp_BridgeGetSnapshot()
  *             读写目标角度、遥测快照与故障标志。
  ******************************************************************************
  */
#ifndef LOW3_APP_BEND_APP_BRIDGE_H
#define LOW3_APP_BEND_APP_BRIDGE_H

#include <stdbool.h>
#include <stdint.h>

#include "plat/base/status.h"
#include "sdk/encoder/kth7823_hw.h"
#include "sdk/motor/tmc6460_hw.h"
#include "sdk/strain/strain_hw.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    BEND_CMD_MODE_STOP     = 0U,
    BEND_CMD_MODE_TORQUE   = 1U,
    BEND_CMD_MODE_VELOCITY = 2U,
    BEND_CMD_MODE_POSITION = 3U,
    BEND_CMD_MODE_ZEROING  = 4U
} BendBridge_MotorMode_t;

typedef struct {
    const Kth7823HwOps_t *kth_ops;
    const StrainHwOps_t  *strain_ops;
    const Tmc6460HwOps_t *tmc_ops;
    Status_t (*read_temp_adc)(void *ctx, uint16_t *out_raw);
    uint32_t (*get_tick_ms)(void *ctx);
    void *hw_ctx;
} BendBridge_HwBundle_t;

/* 初始化并实例化全部 Layer 2/3 组件（零堆分配） */
Status_t BendApp_Bridge_Init(uint8_t node_id,
                             const BendBridge_HwBundle_t *hw,
                             uint16_t zero_offset_lsb);

/* 应变片硬件二分调零与软件去皮 */
bool BendApp_Bridge_CalibrateStrains(void);
void BendApp_Bridge_TareStrains(void);

/* 磁编零点偏置与清故障 */
void     BendApp_Bridge_SetZeroOffset(uint16_t offset_lsb);
uint16_t BendApp_Bridge_GetZeroOffset(void);
void     BendApp_Bridge_ClearEncoderFault(void);

/* 电机控制命令入口（CAN 接收中断/主循环调用） */
void BendApp_Bridge_SetMotorCmd(BendBridge_MotorMode_t mode, float value);
void BendApp_Bridge_SetDualStageTarget(float base_deg, float mid_deg);

/* 1kHz 周期主步进：采集编码器/应变片/温度 -> 闭环控制 -> 更新遥测 */
Status_t BendApp_Bridge_Step1kHz(void);

/* 遥测与故障只读查询接口（供 CAN 上报与单测断言） */
uint16_t BendApp_Bridge_GetRawAngle(void);
float    BendApp_Bridge_GetAngleDeg(void);
uint8_t  BendApp_Bridge_GetHallFaultMask(void);
int16_t  BendApp_Bridge_GetStrainFiltered(uint8_t ch);
uint16_t BendApp_Bridge_GetStrainZero(uint8_t ch);
uint8_t  BendApp_Bridge_GetStrainFaultMask(void);
float    BendApp_Bridge_GetTempDegC(void);
uint16_t BendApp_Bridge_GetTempAdc(void);
uint8_t  BendApp_Bridge_GetFingerStage(void);
float    BendApp_Bridge_GetMidActualDeg(void);
void     BendApp_Bridge_GetMotorState(int32_t *out_pos, int32_t *out_vel, int32_t *out_tqe);

#ifdef __cplusplus
}
#endif

#endif /* LOW3_APP_BEND_APP_BRIDGE_H */
