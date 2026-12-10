/**
  ******************************************************************************
  * @file    low3_can_protocol.h
  * @brief   灵巧手板间 FDCAN 通信协议公共契约（Layer 3，纯 C11，零 HAL 依赖）
  * @details 架构职责：
  *          - 从各板卡 can_app.h 抽离公共 FDCAN 帧 ID 规则、指令码、故障位与缩放常量；
  *          - 零 STM32 HAL 依赖，供 low_master / low_finger_bend / low_finger_wave 与 PC 单测共用。
  * @note    用法说明：报文格式与周期说明详见 docs/can_communication_specification.md。
  ******************************************************************************
  */
#ifndef LOW3_PROTOCOL_CAN_PROTOCOL_H
#define LOW3_PROTOCOL_CAN_PROTOCOL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 方向位（Bit 10） */
#define LOW3_CAN_DIR_HOST_TO_BOARD (1U << 10U)
#define LOW3_CAN_DIR_BOARD_TO_HOST (0U << 10U)

/* 报文类型位（Bit 7..9） */
#define LOW3_CAN_MSG_MOTOR_CTRL    (1U << 7U)
#define LOW3_CAN_MSG_SENSOR_STATE  (2U << 7U)
#define LOW3_CAN_MSG_ZEROING       (3U << 7U)
#define LOW3_CAN_MSG_FAULT_CODE    (4U << 7U)
#define LOW3_CAN_MSG_ERROR_CODE    (5U << 7U)
#define LOW3_CAN_MSG_VERSION_PARAM (6U << 7U)

/* 霍尔传感器故障子状态位掩码 */
#define LOW3_HALL_FAULT_NONE          0x00U
#define LOW3_HALL_FAULT_NO_FEEDBACK   0x01U
#define LOW3_HALL_FAULT_DISCONNECT    0x02U
#define LOW3_HALL_FAULT_DATA_ABNORMAL 0x04U
#define LOW3_HALL_FAULT_ZERO_OFFSET   0x08U

static inline uint16_t Low3_CanMakeId(uint16_t dir_bit, uint16_t msg_type, uint8_t device_id) {
    return (uint16_t)(dir_bit | msg_type | (uint16_t)(device_id & 0x7FU));
}

#ifdef __cplusplus
}
#endif

#endif /* LOW3_PROTOCOL_CAN_PROTOCOL_H */
