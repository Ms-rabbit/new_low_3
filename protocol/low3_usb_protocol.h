/**
  ******************************************************************************
  * @file    low3_usb_protocol.h
  * @brief   上位机 USB CustomHID 通信指令集与参数 ID 字典（Layer 3 契约，纯 C11，零 HAL 依赖）
  * @details 架构职责：
  *          - 定义上位机（PC/ROS/C#）与主控板之间的 64 字节 HID 帧命令码、控制模式枚举、
  *            读写参数 ID 与状态上报字段；
  *          - 零 HAL 依赖，供主控协议栈（protocol/master/protocol.c）与 PC 单测共用。
  * @note    用法说明：详细帧格式与校验和算法见 docs/usb_communication_specification.md。
  ******************************************************************************
  */
#ifndef LOW3_PROTOCOL_USB_PROTOCOL_H
#define LOW3_PROTOCOL_USB_PROTOCOL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LOW3_USB_HEADER_VALUE        0x55AAU

/* 上位机指令集 */
#define LOW3_CMD_SYS_CTRL            0x01U
#define LOW3_CMD_TARGET_CTRL         0x02U
#define LOW3_CMD_FORCE_CTRL          0x03U
#define LOW3_CMD_ZERO_CALIB          0x04U
#define LOW3_CMD_GRASP_CTRL          0x05U
#define LOW3_CMD_PARAM_READ          0x06U
#define LOW3_CMD_PARAM_WRITE         0x07U
#define LOW3_CMD_VERSION_QUERY       0x10U
#define LOW3_CMD_CALIB_ACK           0x11U
#define LOW3_CMD_STATUS_FEEDBACK     0x12U
#define LOW3_CMD_FAULT_LIST_REPORT   0x13U
#define LOW3_CMD_FAULT_SNAPSHOT_READ 0x14U
#define LOW3_CMD_RAW_DEBUG_FEEDBACK  0x15U
#define LOW3_CMD_PARAM_ACK           0x16U

/* OTA 升级指令集 */
#define LOW3_CMD_OTA_START           0x20U
#define LOW3_CMD_OTA_DATA            0x21U
#define LOW3_CMD_OTA_VERIFY          0x22U
#define LOW3_CMD_OTA_REBOOT          0x23U
#define LOW3_CMD_OTA_ACK             0x24U

/* 参数 ID 枚举（完整保留原 protocol.h 参数表） */
#define LOW3_PARAM_TELEMETRY_PERIOD    0x01U
#define LOW3_PARAM_TELEMETRY_MODE      0x02U
#define LOW3_PARAM_COMM_TIMEOUT_LIMIT  0x03U
#define LOW3_PARAM_TIMEOUT_POLICY      0x04U
#define LOW3_PARAM_STRAIN_FAULT_POLICY 0x05U
#define LOW3_PARAM_FAULT_OVERRIDE_MASK 0x06U

#define LOW3_PARAM_FORCE_LIMIT_ALL     0x10U
#define LOW3_PARAM_FORCE_KP_ALL        0x11U
#define LOW3_PARAM_FORCE_SENS_ALL      0x12U
#define LOW3_PARAM_FORCE_DAMP_ALL      0x13U
#define LOW3_PARAM_FORCE_MASS_ALL      0x14U
#define LOW3_PARAM_ADM_ENABLE          0x15U
#define LOW3_PARAM_ADM_MAX_OFFSET      0x16U

#define LOW3_PARAM_BEND_LIMIT_MIN      0x20U
#define LOW3_PARAM_BEND_LIMIT_MAX      0x21U
#define LOW3_PARAM_WAVE_LIMIT_MIN      0x22U
#define LOW3_PARAM_WAVE_LIMIT_MAX      0x23U
#define LOW3_PARAM_BEND_MAX_VEL        0x24U
#define LOW3_PARAM_WAVE_PID_KP         0x25U

#define LOW3_PARAM_STRAIN_ZERO_OFFSET  0x30U
#define LOW3_PARAM_STRAIN_SCALE        0x31U
#define LOW3_PARAM_STRAIN_CALIB_J1_S1  0x32U
#define LOW3_PARAM_STRAIN_CALIB_J1_S2  0x33U
#define LOW3_PARAM_STRAIN_CALIB_J2_S1  0x34U
#define LOW3_PARAM_STRAIN_CALIB_J2_S2  0x35U
#define LOW3_PARAM_STRAIN_CALIB_J3_S1  0x36U
#define LOW3_PARAM_STRAIN_CALIB_J3_S2  0x37U

#define LOW3_PARAM_HALL_ZERO_J1        0x40U
#define LOW3_PARAM_HALL_ZERO_J2        0x41U
#define LOW3_PARAM_HALL_ZERO_J3        0x42U
#define LOW3_PARAM_HALL_ZERO_J4        0x43U
#define LOW3_PARAM_HALL_ZERO_J5        0x44U

#define LOW3_PARAM_FILTER_ALPHA_WAVE   0x50U
#define LOW3_PARAM_FILTER_ALPHA_KTH    0x51U
#define LOW3_PARAM_FILTER_ALPHA_TEMP   0x52U
#define LOW3_PARAM_FILTER_EKF_Q        0x53U
#define LOW3_PARAM_FILTER_EKF_R        0x54U

#define LOW3_PARAM_RESTORE_DEFAULT     0xF0U
#define LOW3_PARAM_SAVE_TO_FLASH       0xFFU

#ifdef __cplusplus
}
#endif

#endif /* LOW3_PROTOCOL_USB_PROTOCOL_H */
