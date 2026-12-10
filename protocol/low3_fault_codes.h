/**
  ******************************************************************************
  * @file    low3_fault_codes.h
  * @brief   灵巧手全局错误码（3.12）与故障码（3.14）统一枚举（Layer 3，纯 C11，零 HAL 依赖）
  * @details 架构职责：
  *          - 对齐官方重构仓 hand_low3_fw 的 fault_codes.h，统一通信、编码器、过温、
  *            电机、软限位及 OTA 升级错误码定义（含 Low3_ErrorCode_t 兼容别名）；
  *          - 供主控、弯曲指、侧摆指、Bootloader 与上位机端共用。
  * @note    用法说明：全工程上报或判定故障/错误时一律引用本文件枚举，禁止硬编码魔数。
  ******************************************************************************
  */
#ifndef LOW3_PROTOCOL_FAULT_CODES_H
#define LOW3_PROTOCOL_FAULT_CODES_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    LOW3_FAULT_LEVEL_INFO  = 0U,
    LOW3_FAULT_LEVEL_WARN  = 1U,
    LOW3_FAULT_LEVEL_FAULT = 2U,
    LOW3_FAULT_LEVEL_FATAL = 3U
} Low3_FaultLevel_t;

typedef enum {
    LOW3_ERR_OK                 = 0x0000U,
    LOW3_ERR_INVALID_ARG        = 0x0101U,
    LOW3_ERR_JOINT_OUT_LIMIT    = 0x0102U,
    LOW3_ERR_TORQUE_LIMIT       = 0x0103U,
    LOW3_ERR_MODE_CONFLICT      = 0x0201U,
    LOW3_ERR_DEVICE_LOCKED      = 0x0202U,
    LOW3_ERR_HW_EMERGENCY_STOP  = 0x0203U,
    LOW3_ERR_NOT_IN_OTA_MODE    = 0x0204U,
    LOW3_ERR_MOTOR_OVER_CURRENT = 0x0301U,
    LOW3_ERR_MOTOR_TEMP_OVER    = 0x0302U,
    LOW3_ERR_MOTOR_TEMP_WARN    = 0x0303U,
    LOW3_ERR_MOTOR_DRIVER_FAULT = 0x0304U,
    LOW3_ERR_HALL_DISCONNECT    = 0x0401U,
    LOW3_ERR_STRAIN_DISCONNECT  = 0x0402U,
    LOW3_ERR_STRAIN_SATURATE    = 0x0403U,
    LOW3_ERR_TEMP_SENSOR_ERR    = 0x0404U,
    LOW3_ERR_FORCE_LIMIT_LATCH  = 0x0407U,
    LOW3_ERR_FAN_NO_SPEED       = 0x0501U,
    LOW3_ERR_COOLING_SYS_FAULT  = 0x0502U,
    LOW3_ERR_CAN_BUS_OFF        = 0x0601U,
    LOW3_ERR_CMD_TIMEOUT        = 0x0602U,
    LOW3_ERR_CRC_CHECK_FAIL     = 0x0603U,
    LOW3_ERR_OTA_HW_MISMATCH    = 0x0701U,
    LOW3_ERR_OTA_CRC_FAIL       = 0x0702U,
    LOW3_ERR_OTA_FLASH_WRITE    = 0x0703U,
    LOW3_ERR_OTA_BOOT_ROLLBACK  = 0x0704U,
    LOW3_ERR_OTA_NOT_ALLOW      = 0x0705U,
    LOW3_ERR_OTA_SIZE_INVALID   = 0x0706U,
    LOW3_ERR_FLASH_READ_WRITE   = 0x0801U
} Low3_GlobalErrorCode_t;

/* 兼容 hand_low3_fw modules/low3-protocol 的类型别名 */
typedef Low3_GlobalErrorCode_t Low3_ErrorCode_t;

typedef enum {
    LOW3_FAULT_NONE             = 0x0000U,
    LOW3_FAULT_HALL_OPEN        = 0x0101U,
    LOW3_FAULT_HALL_ZERO_OFFSET = 0x0102U,
    LOW3_FAULT_STRAIN_OPEN      = 0x0103U,
    LOW3_FAULT_STRAIN_DRIFT     = 0x0104U,
    LOW3_FAULT_CAN_TIMEOUT      = 0x0201U,
    LOW3_FAULT_PACKET_CRC       = 0x0202U,
    LOW3_FAULT_TEMP_WARN        = 0x0301U,
    LOW3_FAULT_TEMP_DERATE      = 0x0302U,
    LOW3_FAULT_TEMP_CUTOFF      = 0x0303U,
    LOW3_FAULT_POS_OVERLIMIT    = 0x0401U,
    LOW3_FAULT_STALL_OVERLOAD   = 0x0402U,
    LOW3_FAULT_CALIB_CRC        = 0x0501U,
    LOW3_FAULT_NVM_RW_FAIL      = 0x0502U,
    LOW3_FAULT_OTA_ABORT        = 0x0601U,
    LOW3_FAULT_SYS_RESET        = 0x0602U
} Low3_GlobalFaultCode_t;

#ifdef __cplusplus
}
#endif

#endif /* LOW3_PROTOCOL_FAULT_CODES_H */
