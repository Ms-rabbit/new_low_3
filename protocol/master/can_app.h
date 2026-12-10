/**
  ******************************************************************************
  * @file    can_app.h
  * @brief   主控板 FDCAN 通信管理层接口（Layer 3 protocol/master/）
  * @details 架构职责：
  *          - 管理主控与 5 个手指关节节点（Bend 1~3、Wave 4~5）的 FDCAN 双向通信；
  *          - 维护各节点在线心跳、原始遥测缓存及控制指令下发队列。
  * @note    用法说明：
  *          1. 启动阶段调用 Master_CAN_Init() 启动 FDCAN1 及接收中断；
  *          2. MotionPlanTask 周期调用下发函数广播 5 轴目标值与使能状态；
  *          3. 接收中断解析各关节上报帧并更新节点反馈与故障监控器。
  ******************************************************************************
  */
#ifndef __CAN_APP_H
#define __CAN_APP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stdint.h"
#include "fdcan.h"
#include "fault_error.h"

/* 
 * 11位 CAN 标准 ID 的位域划分 (根据你提供的 bend 下位机代码)：
 * Bit 10: DIR (1: Host->Board, 0: Board->Host)
 * Bit 7~9: MSG_TYPE (3 bits, 0~7)
 * Bit 6: UPGRADE (1 bit)
 * Bit 5: QUERY (1 bit)
 * Bit 0~4: DEV_ID (5 bits, 0~31)
 */
#define CAN_ID_DIR_SHIFT       10
#define CAN_ID_MSG_TYPE_SHIFT  7
#define CAN_ID_UPGRADE_SHIFT   6
#define CAN_ID_QUERY_SHIFT     5
#define CAN_ID_DEV_ID_SHIFT    0

#define CAN_DIR_HOST_TO_BOARD  1
#define CAN_DIR_BOARD_TO_HOST  0

/* 消息类型定义 (Bit 7~9, 3 bits, 取值 0~7) */
#define MSG_TYPE_MOTOR_CTRL    1  /* 控制电机转速 / 电机状态反馈 */
#define MSG_TYPE_SENSOR_FB     2  /* 反馈传感器状态 */
#define MSG_TYPE_ZEROING       3  /* 独立置零指令 */
#define MSG_TYPE_FAULT_CODE    4  /* 新增：故障码报文 (3.14 BR-GL-063 ~ BR-GL-078) */
#define MSG_TYPE_ERROR_CODE    5  /* 新增：全局错误码报文 (3.12 IR-12-ENUM-001) */
#define MSG_TYPE_VERSION_PARAM 6  /* 新增：版本查询与参数配置同步报文 */

/* 节点版本信息缓存结构体 */
typedef struct {
    uint8_t  valid;
    uint8_t  hw_ver[3];
    uint8_t  fw_ver[3];
    uint8_t  dev_type;
    uint8_t  chip_uid[12];
    char     build_date[12];
    char     build_time[9];
} NodeVersionInfo_t;

extern NodeVersionInfo_t g_node_version_table[6];
extern volatile uint8_t g_version_push_pending_mask;
extern volatile uint8_t g_strain_calib_push_pending_mask;

void CAN_SendVersionQuery(uint8_t target_node);
void CAN_SendStrainTare(uint8_t target_node);
void CAN_BroadcastParamSync(uint8_t param_id, int32_t val);
void CAN_BroadcastSaveToFlash(void);
void CAN_GetNodeVersionInfo(uint8_t target_node, void *out_ver);

#define MAKE_CAN_ID(dir, msg_type, upgrade, query, dev_id) \
    (((dir) << CAN_ID_DIR_SHIFT) | \
     ((msg_type) << CAN_ID_MSG_TYPE_SHIFT) | \
     ((upgrade) << CAN_ID_UPGRADE_SHIFT) | \
     ((query) << CAN_ID_QUERY_SHIFT) | \
     ((dev_id) << CAN_ID_DEV_ID_SHIFT))

/* 解析宏 */
#define GET_DIR(id)       (((id) >> CAN_ID_DIR_SHIFT) & 0x01)
#define GET_MSG_TYPE(id)  (((id) >> CAN_ID_MSG_TYPE_SHIFT) & 0x07)
#define GET_UPGRADE(id)   (((id) >> CAN_ID_UPGRADE_SHIFT) & 0x01)
#define GET_QUERY(id)     (((id) >> CAN_ID_QUERY_SHIFT) & 0x01)
#define GET_DEV_ID(id)    (((id) >> CAN_ID_DEV_ID_SHIFT) & 0x1F)

/* --- 区分 wave 和 bend 节点的映射 ---
 * 物理节点定义: 侧摆(Wave)为 4, 5; 弯曲(Bend)为 1, 2, 3
 */
#define IS_WAVE_NODE(id)  ((id) == 4 || (id) == 5)
#define IS_BEND_NODE(id)  ((id) >= 1 && (id) <= 3)

// ============================================
// Wave 节点反馈数据 (对应先前的解析逻辑)
// ============================================
typedef struct {
    int16_t  Angle;          // 当前角度 (0.01度有符号, 大端传递)
    uint16_t Temperature;    // 温度 (大端传递)
    float    RPM;            // 转速 (float)
    uint32_t LastUpdateTick; // 超时看门狗

    // --- 新增: 节点故障码与错误码状态 ---
    uint16_t LatestFaultCode;
    uint16_t LatestErrorCode;
    uint8_t  FaultLevel;
    uint8_t  LatestStrainSubReason; // 低4位S1(指中), 高4位S2(指尖)故障原因位掩码
} WaveNode_t;

// ============================================
// Bend 节点反馈数据 (对应最新的解析逻辑)
// ============================================
typedef struct {
    int16_t  Strain1;        // 应变片1 (小端传递, 去皮滤波后有符号计数值)
    int16_t  Strain2;        // 应变片2 (小端传递, 去皮滤波后有符号计数值)
    uint16_t Angle;          // 角度 (小端传递)
    uint16_t Temperature;    // 温度 (小端传递)
    uint32_t LastUpdateTick; // 超时看门狗
    
    // --- 新增: TMC6460 底层电机反馈状态 ---
    int32_t  MotorPos;       // 实际位置 (real_pos)
    int32_t  MotorVel;       // 实际速度 (real_vel)
    int32_t  MotorTqe;       // 实际电流/力矩 (real_tqe)
    uint8_t  MotorFault;     // 电机侧故障码
    uint32_t LastMotorUpdateTick; // 状态包看门狗
    uint8_t  Stage;          // 0: 第一阶段基节, 1: 第二阶段指中蜷缩
    float    MidAngle;       // 指中实际蜷缩角度 (0 ~ 60°)

    // --- 新增: 节点故障码与错误码状态 ---
    uint16_t LatestFaultCode;
    uint16_t LatestErrorCode;
    uint8_t  FaultLevel;
    uint8_t  LatestStrainSubReason; // 低4位S1(指中), 高4位S2(指尖)故障原因位掩码

    // --- 新增: 应变片上电/去皮 100 次采样基准值与 DAC 拉低补偿值 ---
    uint16_t Strain1ZeroOffset;
    uint16_t Strain2ZeroOffset;
    uint16_t Strain1Dac;
    uint16_t Strain2Dac;
} BendNode_t;

// 节点数组
#define MAX_WAVE_NODES 5
#define MAX_BEND_NODES 5

extern WaveNode_t g_WaveNodes[MAX_WAVE_NODES];
extern BendNode_t g_BendNodes[MAX_BEND_NODES];
extern FDCAN_HandleTypeDef hfdcan2; // 假设使用 hfdcan2 与下位机通信

void CAN_App_Host_Init(void);
void CAN_Send_Motor_Ctrl(uint8_t node_id, uint8_t enable, uint8_t direction, uint8_t pwm_val);
void CAN_Send_WaveMotor_Position(uint8_t node_id, float position);
void CAN_Send_Zeroing(uint8_t node_id);
// can_app.h
void CAN_Send_BendMotor_Stop(uint8_t node_id);
void CAN_Send_BendMotor_Current(uint8_t node_id, float current_A);
void CAN_Send_BendMotor_Torque(uint8_t node_id, float torque_Nm);
void CAN_Send_BendMotor_Velocity(uint8_t node_id, float velocity);
void CAN_Send_BendMotor_Position(uint8_t node_id, float position);
void CAN_Send_BendMotor_DualPosition(uint8_t node_id, float base_position, float mid_position);

/* --- 新增: 故障码 (MSG_TYPE_FAULT_CODE) 与错误码 (MSG_TYPE_ERROR_CODE) 链路收发接口 --- */
void CAN_Send_Fault_Code(uint8_t node_id, uint16_t fault_code, uint8_t fault_level);
void CAN_Send_Error_Code(uint8_t node_id, uint16_t error_code, uint8_t fault_level);
void CAN_Send_Fault_Snapshot(uint8_t node_id, const Fault_Snapshot_Log_t *snap);
void CAN_Send_MultiFault_List(uint8_t node_id);
void CAN_Query_Node_Fault(uint8_t node_id, uint8_t msg_type);
#ifdef __cplusplus
}
#endif

#endif /* __CAN_APP_H */
