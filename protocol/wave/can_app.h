/**
  ******************************************************************************
  * @file    can_app.h
  * @brief   侧摆指节点 FDCAN 通信应用层接口（Layer 3 protocol/wave/）
  * @details 架构职责：
  *          - 定义侧摆指节点与主控板之间的 FDCAN 收发接口、节点动态 ID 宏（读取自
  *            config/wave_node_config）及霍尔零点标定/OTA 跳 Boot 标志。
  * @note    用法说明：
  *          1. 启动阶段由 app/wave/main.c 调用 CAN_App_Init() 初始化滤波与中断；
  *          2. 主循环按节拍上报侧摆角度、温度与故障状态；
  *          3. FDCAN 中断接收主控目标角度、PID 调参、零点标定及 OTA 升级命令。
  ******************************************************************************
  */
#ifndef __CAN_APP_H_
#define __CAN_APP_H_

#include "main.h"
#include "fdcan.h"
#include "wave_node_config.h"

// --- 本机设备 ID: 从独立 Config 模块 (Flash Page 62 / 默认表) 动态读取，支持单固件通刷 OTA ---
#define CAN_DEVICE_ID (g_wave_cfg->can_device_id)

// --- CAN ID 掩码与偏移量 ---
#define CAN_DIR_HOST_TO_BOARD (1 << 10)  // 主控发给板子
#define CAN_DIR_BOARD_TO_HOST (0 << 10)  // 板子发给主控

#define CAN_MSG_TYPE_MOTOR_CTRL   (1 << 7) // 报文类型: 电机控制/状态 (收/发)
#define CAN_MSG_TYPE_SENSOR_STATE (2 << 7) // 报文类型: 传感器状态 (曾经发)
#define CAN_MSG_TYPE_ZEROING      (3 << 7) // 报文类型: 角度置零 (收)
#define CAN_MSG_TYPE_FAULT_CODE   (4 << 7) // 报文类型: 故障码上报 (0x0101/0x0102 等, 对应 3.14)
#define CAN_MSG_TYPE_ERROR_CODE   (5 << 7) // 报文类型: 全局错误码上报 (0x0401 等, 对应 3.12)

// --- 具体组合后的报文 ID ---
// 主控发来的控制电机报文
#define CAN_ID_RX_MOTOR_CTRL  (CAN_DIR_HOST_TO_BOARD | CAN_MSG_TYPE_MOTOR_CTRL | CAN_DEVICE_ID)

// 主控发来的置零报文
#define CAN_ID_RX_ZEROING     (CAN_DIR_HOST_TO_BOARD | CAN_MSG_TYPE_ZEROING | CAN_DEVICE_ID)

// 发给主控的状态反馈
#define CAN_ID_TX_FEEDBACK    (CAN_DIR_BOARD_TO_HOST | CAN_MSG_TYPE_SENSOR_STATE | CAN_DEVICE_ID) // 改为SENSOR_STATE
#define CAN_ID_TX_FAULT_CODE  (CAN_DIR_BOARD_TO_HOST | CAN_MSG_TYPE_FAULT_CODE   | CAN_DEVICE_ID)
#define CAN_MSG_TYPE_VERSION_PARAM (6 << 7) // 报文类型: 版本查询与参数配置同步

#define CAN_ID_TX_ERROR_CODE  (CAN_DIR_BOARD_TO_HOST | CAN_MSG_TYPE_ERROR_CODE   | CAN_DEVICE_ID)

// 供其他模块访问的全局 CAN 控制变量
extern volatile uint8_t can_motor_enable;
extern volatile uint8_t can_motor_dir;
extern volatile uint8_t can_motor_pwm;
extern volatile float can_motor_target_angle;
extern volatile uint8_t g_zero_calib_pending;
extern volatile uint8_t g_ota_enter_boot_pending; // 异步标零请求挂起标志位 (移出中断到前台主循环执行)

// 函数声明
void CAN_App_Init(void);
void CAN_Send_Feedback(void);
void CAN_Send_Fault_Code(uint16_t fault_code, uint8_t fault_level, uint8_t sub_reason);
void CAN_Send_Error_Code(uint16_t error_code, uint8_t fault_level, uint8_t sub_reason);
void CAN_Send_Version_Report(void);

#endif // __CAN_APP_H_
