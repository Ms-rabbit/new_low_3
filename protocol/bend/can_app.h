/**
  ******************************************************************************
  * @file    can_app.h
  * @brief   弯曲指节点 FDCAN 通信应用层接口（Layer 3 protocol/bend/）
  * @details 架构职责：
  *          - 定义弯曲指节点与主控板之间的 FDCAN 收发接口、节点动态 ID 宏（读取自
  *            config/bend_node_config）以及零点标定/OTA 跳 Boot 协同标志。
  * @note    用法说明：
  *          1. 启动阶段由 app/bend/main.c 调用 CAN_App_Init() 配置硬件滤波器并开启 FIFO 中断；
  *          2. 控制循环周期调用 CAN_App_SendStatus() 上报角度、双路应变力、温度与故障状态；
  *          3. FDCAN 接收中断自动分发位置指令、使能控制、零点标定与 OTA 升级命令。
  ******************************************************************************
  */
#ifndef _CAN_APP_H_
#define _CAN_APP_H_

#include "main.h"
#include "fdcan.h"
#include "bend_node_config.h"

/* 自定义设备配置: 从独立 Config 模块 (Flash Page 62 / 默认表) 动态读取，支持单固件通刷 OTA */
#define CAN_DEVICE_ID (g_bend_cfg->can_device_id)

/* CAN ID 位域宏定义 */
#define CAN_ID_DIR_SHIFT       10
#define CAN_ID_MSG_TYPE_SHIFT  7
#define CAN_ID_UPGRADE_SHIFT   6
#define CAN_ID_QUERY_SHIFT     5
#define CAN_ID_DEV_ID_SHIFT    0

#define CAN_DIR_HOST_TO_BOARD  1
#define CAN_DIR_BOARD_TO_HOST  0

/* 报文类型 */
#define MSG_TYPE_MOTOR_CTRL    1  // 控制电机转速
#define MSG_TYPE_SENSOR_FB     2  // 反馈传感器状态
#define MSG_TYPE_ZEROING       3  // 独立置零指令
#define MSG_TYPE_FAULT_CODE    4  // 故障码上报 (0x0101 霍尔断路等, 对应 3.14)
#define MSG_TYPE_ERROR_CODE    5  // 全局错误码上报 (0x0401 霍尔断线等, 对应 3.12)
#define MSG_TYPE_VERSION_PARAM 6  // 版本信息查询与参数配置同步

/* 组装 CAN ID 宏 */
#define MAKE_CAN_ID(dir, msg_type, upgrade, query, dev_id) \
    (((dir) << CAN_ID_DIR_SHIFT) | \
     ((msg_type) << CAN_ID_MSG_TYPE_SHIFT) | \
     ((upgrade) << CAN_ID_UPGRADE_SHIFT) | \
     ((query) << CAN_ID_QUERY_SHIFT) | \
     ((dev_id) << CAN_ID_DEV_ID_SHIFT))

/* API 接口 */
extern volatile uint8_t g_fault_override_active;
extern volatile uint8_t g_ota_enter_boot_pending;
void CAN_App_Init(void);
void CAN_Send_Sensor_FB(void);
void CAN_Send_Motor_State_FB(void);
void CAN_Send_Fault_Code(uint16_t fault_code, uint8_t fault_level, uint8_t sub_reason);
void CAN_Send_Error_Code(uint16_t error_code, uint8_t fault_level, uint8_t sub_reason);
void CAN_Send_Version_Report(void);

#endif /* _CAN_APP_H_ */
