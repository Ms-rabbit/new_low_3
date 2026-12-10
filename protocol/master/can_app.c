/**
  ******************************************************************************
  * @file    can_app.c
  * @brief   主控板 FDCAN 通信管理层实现（Layer 3 protocol/master/）
  * @details 架构职责：
  *          - 实现向 5 个手指关节节点发送目标角度/使能/清错/标定/参数指令，并接收遥测回报；
  *          - 将 OTA 响应帧转发给 ota_master_gw，将关节异常状态同步给 fault_error 管理器。
  * @note    用法说明：接口定义见 protocol/master/can_app.h，总线定义见 docs/can_communication_specification.md。
  ******************************************************************************
  */
#include "can_app.h"
#include "string.h"
#include "main.h"

#include "protocol.h"
#include "ota_master_gw.h"
#include "ota_flash.h"
#define FDCAN_TX_WAIT_TIMEOUT 4000U

extern uint16_t g_hall_zero_offset[5];

// 存储节点的全局数组
WaveNode_t g_WaveNodes[MAX_WAVE_NODES];
BendNode_t g_BendNodes[MAX_BEND_NODES];
NodeVersionInfo_t g_node_version_table[6] = {0};
volatile uint8_t g_version_push_pending_mask = 0;
volatile uint8_t g_strain_calib_push_pending_mask = 0;

// 主机端 CAN 滤波器配置和启动
void CAN_App_Host_Init(void)
{
    FDCAN_FilterTypeDef sFilterConfig;

    // 配置标准 ID 过滤器 (接收所有下位机发给主机的反馈报文)
    sFilterConfig.IdType = FDCAN_STANDARD_ID;
    sFilterConfig.FilterIndex = 0;
    sFilterConfig.FilterType = FDCAN_FILTER_MASK;
    sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    
    // 假设接收所有的标准帧，你可以根据 CAN_ID_TX_FEEDBACK 规则在此处缩小掩码范围
    sFilterConfig.FilterID1 = 0x000;
    sFilterConfig.FilterID2 = 0x000; 

    if (HAL_FDCAN_ConfigFilter(&hfdcan2, &sFilterConfig) != HAL_OK)
    {
        Error_Handler();
    }
    
    // 对于不在过滤器中的报文，一律接收并放到 RX FIFO0（或者根据需要拒绝）
    HAL_FDCAN_ConfigGlobalFilter(&hfdcan2, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_REJECT, FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);

    // =======================================================
    // 开启 TDC (发送延迟补偿)，与下位机保持一致
    // =======================================================
    HAL_FDCAN_ConfigTxDelayCompensation(&hfdcan2, hfdcan2.Init.DataTimeSeg1 * hfdcan2.Init.DataPrescaler, 0);
    HAL_FDCAN_EnableTxDelayCompensation(&hfdcan2);

    // 启动 FDCAN
    if (HAL_FDCAN_Start(&hfdcan2) != HAL_OK)
    {
        Error_Handler();
    }

    // 激活 RX FIFO0 收到新数据时的中断
    if (HAL_FDCAN_ActivateNotification(&hfdcan2, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)
    {
        Error_Handler();
    }
}

// FDCAN 接收中断回调函数 (主控端)
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != RESET)
    {
        FDCAN_RxHeaderTypeDef RxHeader;
        // 【更改点 1】：必须扩大接收数组，以支持 24 字节的数据包，防止内存溢出！
        uint8_t RxData[64] = {0}; 

        /* 关键优化：循环排空 FIFO0，防止多节点并发突发报文超出 3 级深度导致丢包 */
        while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0)
        {
            if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader, RxData) != HAL_OK)
            {
                break;
            }
            if (RxHeader.IdType == FDCAN_STANDARD_ID)
            {
                uint32_t id = RxHeader.Identifier;
                
                // 优先分流 Bit 6 UPGRADE == 1 的从节点 Bootloader 应答报文，避免与常规业务码串扰
                if (GET_UPGRADE(id) != 0)
                {
                    Ota_MasterOnCanRx(id, RxData, Ota_FdcanDlcToBytes(RxHeader.DataLength));
                    continue;
                }

                // 提取报文的各个位域
                uint8_t dir = GET_DIR(id);
                uint8_t msg_type = GET_MSG_TYPE(id);
                uint8_t node_id = GET_DEV_ID(id);
                
                // =================================================================
                // 分支 0：版本与参数同步应答报文
                // =================================================================
                if (dir == CAN_DIR_BOARD_TO_HOST && msg_type == MSG_TYPE_VERSION_PARAM)
                {
                    uint8_t subcmd = RxData[0];
                    if (subcmd == 0x01 && node_id >= 1 && node_id <= 5)
                    {
                        g_node_version_table[node_id].valid = 1;
                        memcpy(g_node_version_table[node_id].hw_ver, &RxData[1], 3);
                        memcpy(g_node_version_table[node_id].fw_ver, &RxData[4], 3);
                        g_node_version_table[node_id].dev_type = RxData[7];
                        memcpy(g_node_version_table[node_id].chip_uid, &RxData[8], 12);
                        memcpy(g_node_version_table[node_id].build_date, &RxData[20], 12);
                        memcpy(g_node_version_table[node_id].build_time, &RxData[32], 8);
                        g_node_version_table[node_id].build_time[8] = '\0';

                        /* 提取从机 Flash 中固化的真实物理零位 */
                        uint16_t real_offset = (uint16_t)RxData[42] | ((uint16_t)RxData[43] << 8);
                        g_hall_zero_offset[node_id - 1] = real_offset;

                        /* 关键修复：主动向上位机推送最新的真实版本与 UID */
                        g_version_push_pending_mask |= (1U << node_id);
                    }
                }
                // =================================================================
                // 分支 1：处理来自下位机的传感器反馈报文 (应变片、温度等)
                // =================================================================
                else if (dir == CAN_DIR_BOARD_TO_HOST && msg_type == MSG_TYPE_SENSOR_FB)
                {
                    // 判断是否为 Wave 节点 (大端模式, 有 RPM)
                    if (IS_WAVE_NODE(node_id))
                    {
                        uint8_t idx = (node_id == 4) ? 0 : 1; // 物理 ID 4 存入 0，ID 5 存入 1
                        if (idx < MAX_WAVE_NODES)
                        {
                            g_WaveNodes[idx].Angle = (RxData[0] << 8) | RxData[1];
                            g_WaveNodes[idx].Temperature = (RxData[2] << 8) | RxData[3];
                            
                            float current_rpm = 0.0f;
                            memcpy(&current_rpm, &RxData[4], sizeof(float));
                            g_WaveNodes[idx].RPM = current_rpm;
                            
                            g_WaveNodes[idx].LastUpdateTick = HAL_GetTick();
                        }
                    }
                    // 判断是否为 Bend 节点 (小端模式, 有应变片)
                    else if (IS_BEND_NODE(node_id))
                    {
                        uint8_t idx = node_id - 1; // 物理 ID 1~3 映射到数组索引 0~2
                        if (idx < MAX_BEND_NODES)
                        {
                            uint8_t offset = 0;
                            memcpy(&g_BendNodes[idx].Strain1, &RxData[offset], 2); offset += 2;
                            memcpy(&g_BendNodes[idx].Strain2, &RxData[offset], 2); offset += 2;
                            memcpy(&g_BendNodes[idx].Angle, &RxData[offset], 2); offset += 2;
                            memcpy(&g_BendNodes[idx].Temperature, &RxData[offset], 2);
                            
                            g_BendNodes[idx].LastUpdateTick = HAL_GetTick();
                        }
                    }
                }
                // =================================================================
                // 【更改点 2】：分支 2：处理 TMC6460 电机状态反馈包 (24字节)
                // =================================================================
                else if (dir == CAN_DIR_BOARD_TO_HOST && msg_type == MSG_TYPE_MOTOR_CTRL)
                {
                    if (IS_BEND_NODE(node_id))
                    {
                        uint8_t idx = node_id - 1; // 物理 ID 1~3 映射到数组索引 0~2
                        if (idx < MAX_BEND_NODES)
                        {
                            // 校验特征头，确认是大 MCU 需要的 TINT32 (0x28) 格式
                            if (RxData[0] == 0x28)
                            {
                                // 从指定偏移量直接搬运 32 位原始数据
                                memcpy(&g_BendNodes[idx].MotorPos, &RxData[7],  4);
                                memcpy(&g_BendNodes[idx].MotorVel, &RxData[11], 4);
                                memcpy(&g_BendNodes[idx].MotorTqe, &RxData[15], 4);
                                g_BendNodes[idx].Stage    = RxData[22];
                                g_BendNodes[idx].MidAngle = (float)RxData[23] * 0.5f;
                                
                                // 提取应变片上电/去皮 100 次采样基准 ADC 值与 DAC 拉低补偿值
                                uint16_t z1 = (uint16_t)RxData[1] | ((uint16_t)RxData[2] << 8);
                                uint16_t z2 = (uint16_t)RxData[3] | ((uint16_t)RxData[4] << 8);
                                uint16_t d1 = (uint16_t)RxData[5] | ((uint16_t)RxData[6] << 8);
                                uint16_t d2 = (uint16_t)RxData[19] | ((uint16_t)RxData[20] << 8);
                                if (z1 != 0 || d1 != 0) {
                                    if (z1 != g_BendNodes[idx].Strain1ZeroOffset || d1 != g_BendNodes[idx].Strain1Dac) {
                                        g_BendNodes[idx].Strain1ZeroOffset = z1;
                                        g_BendNodes[idx].Strain1Dac        = d1;
                                        g_strain_calib_push_pending_mask  |= (uint8_t)(1U << (idx * 2));
                                    }
                                }
                                if (z2 != 0 || d2 != 0) {
                                    if (z2 != g_BendNodes[idx].Strain2ZeroOffset || d2 != g_BendNodes[idx].Strain2Dac) {
                                        g_BendNodes[idx].Strain2ZeroOffset = z2;
                                        g_BendNodes[idx].Strain2Dac        = d2;
                                        g_strain_calib_push_pending_mask  |= (uint8_t)(1U << (idx * 2 + 1));
                                    }
                                }

                                // 提取故障码
                                g_BendNodes[idx].MotorFault = RxData[21];
                                
                                // 更新电机状态包的看门狗滴答
                                g_BendNodes[idx].LastMotorUpdateTick = HAL_GetTick();
                            }
                        }
                    }
                }
                // =================================================================
                // 【新增分支 3】：处理下位机上报的故障码 (MSG_TYPE_FAULT_CODE) 与错误码 (MSG_TYPE_ERROR_CODE)
                // 报文格式遵循 IR-12-002: Byte0~1 = code(u16小端), Byte2 = fault_level(u8), Byte3 = joint_ch_id(u8)
                // =================================================================
                else if (dir == CAN_DIR_BOARD_TO_HOST &&
                         (msg_type == MSG_TYPE_FAULT_CODE || msg_type == MSG_TYPE_ERROR_CODE))
                {
                    uint16_t rx_code = (uint16_t)RxData[0] | ((uint16_t)RxData[1] << 8);
                    uint8_t  rx_level = RxData[2];

                    if (IS_BEND_NODE(node_id))
                    {
                        uint8_t idx = node_id - 1;
                        if (idx < MAX_BEND_NODES)
                        {
                            if (msg_type == MSG_TYPE_FAULT_CODE) {
                                g_BendNodes[idx].LatestFaultCode = rx_code;
                            } else {
                                g_BendNodes[idx].LatestErrorCode = rx_code;
                            }
                            g_BendNodes[idx].FaultLevel = rx_level;
                            g_BendNodes[idx].LatestStrainSubReason = RxData[6];
                            g_BendNodes[idx].LastUpdateTick = HAL_GetTick();
                        }
                    }
                    else if (IS_WAVE_NODE(node_id))
                    {
                        uint8_t idx = (node_id == 4) ? 0 : 1;
                        if (idx < MAX_WAVE_NODES)
                        {
                            if (msg_type == MSG_TYPE_FAULT_CODE) {
                                g_WaveNodes[idx].LatestFaultCode = rx_code;
                            } else {
                                g_WaveNodes[idx].LatestErrorCode = rx_code;
                            }
                            g_WaveNodes[idx].FaultLevel = rx_level;
                            g_WaveNodes[idx].LastUpdateTick = HAL_GetTick();
                        }
                    }

                    /* 汇总进入全局故障码/错误码大类结构体、并发激活列表与历史快照库 */
                    FaultError_OnCanRxMsg(node_id, msg_type, RxData, 8U);
                }
            }
        }
        }
    }


// 主机下发电机控制指令
void CAN_Send_Motor_Ctrl(uint8_t node_id, uint8_t enable, uint8_t direction, uint8_t pwm_val)
{
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t TxData[8] = {0}; // FDCAN即便只发2字节，也可以填充0对齐，但DLC按需设置

    TxHeader.Identifier = MAKE_CAN_ID(CAN_DIR_HOST_TO_BOARD, MSG_TYPE_MOTOR_CTRL, 0, 0, node_id);
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_2; // 下位机主要解析前2个字节
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_ON;   // 开启 CAN-FD 数据段加速
    TxHeader.FDFormat = FDCAN_FD_CAN;        // CAN-FD 格式
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0;

    // 拼装 Byte 0 (ctrl_flags)
    uint8_t ctrl_flags = 0;
    if (enable)    ctrl_flags |= 0x01;  // Bit 0: 使能位
    if (direction) ctrl_flags |= 0x02;  // Bit 1: 方向位
    TxData[0] = ctrl_flags;

    // 拼装 Byte 1 (pwm_val)
    TxData[1] = pwm_val;

    // 发送报文

    // 增加防止 FIFO 满丢包的等待机制
    {
        uint32_t wait_count = FDCAN_TX_WAIT_TIMEOUT;
        while ((HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan2) == 0) && (--wait_count > 0)) { __NOP(); }
    }
    HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &TxHeader, TxData);
}

// 主机下发独立置零指令
void CAN_Send_Zeroing(uint8_t node_id)
{
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t TxData[8] = {0}; 

    TxHeader.Identifier = MAKE_CAN_ID(CAN_DIR_HOST_TO_BOARD, MSG_TYPE_ZEROING, 0, 0, node_id);
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_0; // 置零指令不需要数据段，凭 ID 即可
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_ON;
    TxHeader.FDFormat = FDCAN_FD_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0;

    // 等待 Tx FIFO 有空闲空间，防止连续下发多个节点时丢包
    uint32_t wait_count = FDCAN_TX_WAIT_TIMEOUT;
    while ((HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan2) == 0) && (--wait_count > 0)) {
        __NOP();
    }
    HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &TxHeader, TxData);
}
// ============================================================================
// 弯曲电机 (Bend Motor) 专用 FDCAN 控制报文下发函数
// 对应小 MCU 的解析协议：Float 数据，特定偏移量
// ============================================================================

/**
 * @brief 弯曲电机 - 停止控制
 * @param node_id: 节点/设备 ID
 */
void CAN_Send_BendMotor_Stop(uint8_t node_id)
{
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t TxData[8] = {0}; // 停止指令只需少量字节

    TxHeader.Identifier = MAKE_CAN_ID(CAN_DIR_HOST_TO_BOARD, MSG_TYPE_MOTOR_CTRL, 0, 0, node_id);
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_8; // CAN-FD 长度
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_ON;
    TxHeader.FDFormat = FDCAN_FD_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0;

    TxData[0] = 0x01; // Livelybot 包头
    TxData[1] = 0x00;
    TxData[2] = 0x00; // 0x00 代表停止


    // 增加防止 FIFO 满丢包的等待机制
    {
        uint32_t wait_count = FDCAN_TX_WAIT_TIMEOUT;
        while ((HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan2) == 0) && (--wait_count > 0)) { __NOP(); }
    }
    HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &TxHeader, TxData);
}

/**
 * @brief 弯曲电机 - 电流控制
 * @param node_id: 节点/设备 ID
 * @param current_A: 目标电流，单位：安培(A)
 */
void CAN_Send_BendMotor_Current(uint8_t node_id, float current_A)
{
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t TxData[12] = {0}; // 数据在偏移 5，长度 9 字节，凑 FDCAN 档位 12

    TxHeader.Identifier = MAKE_CAN_ID(CAN_DIR_HOST_TO_BOARD, MSG_TYPE_MOTOR_CTRL, 0, 0, node_id);
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_12; 
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_ON;
    TxHeader.FDFormat = FDCAN_FD_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0;

    TxData[0] = 0x01; // 包头
    TxData[1] = 0x00;
    TxData[2] = 0x09; // 电流控制特征 0x09
    TxData[3] = 0x0E; // 电流控制特征 0x0E

    // 将 float 数据拷入偏移量 5 的位置
    memcpy(&TxData[5], &current_A, sizeof(float));


    // 增加防止 FIFO 满丢包的等待机制
    {
        uint32_t wait_count = FDCAN_TX_WAIT_TIMEOUT;
        while ((HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan2) == 0) && (--wait_count > 0)) { __NOP(); }
    }
    HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &TxHeader, TxData);
}

/**
 * @brief 弯曲电机 - 力矩控制
 * @param node_id: 节点/设备 ID
 * @param torque_Nm: 目标力矩，单位：牛米(Nm)
 */
void CAN_Send_BendMotor_Torque(uint8_t node_id, float torque_Nm)
{
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t TxData[20] = {0}; // 数据在偏移 14，长度 18 字节，凑 FDCAN 档位 20

    TxHeader.Identifier = MAKE_CAN_ID(CAN_DIR_HOST_TO_BOARD, MSG_TYPE_MOTOR_CTRL, 0, 0, node_id);
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_20; 
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_ON;
    TxHeader.FDFormat = FDCAN_FD_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0;

    TxData[0] = 0x01; // 包头
    TxData[1] = 0x00;
    TxData[2] = 0x0A; // 力矩控制特征 0x0A
    TxData[3] = 0x0C; // 力矩控制特征 0x0C

    // 将 float 数据安全拆解为 4 字节放入 TxData
    uint8_t *p_tqe = (uint8_t *)&torque_Nm;
    TxData[14] = p_tqe[0];
    TxData[15] = p_tqe[1];
    TxData[16] = p_tqe[2];
    TxData[17] = p_tqe[3];


    // 增加防止 FIFO 满丢包的等待机制
    {
        uint32_t wait_count = FDCAN_TX_WAIT_TIMEOUT;
        while ((HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan2) == 0) && (--wait_count > 0)) { __NOP(); }
    }
    HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &TxHeader, TxData);
}

/**
 * @brief 弯曲电机 - 速度控制
 * @param node_id: 节点/设备 ID
 * @param velocity: 目标速度 (单位根据你的系统定，比如 r/s)
 */
void CAN_Send_BendMotor_Velocity(uint8_t node_id, float velocity)
{
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t TxData[16] = {0}; // 数据在偏移 9，长度 13 字节，凑 FDCAN 档位 16

    TxHeader.Identifier = MAKE_CAN_ID(CAN_DIR_HOST_TO_BOARD, MSG_TYPE_MOTOR_CTRL, 0, 0, node_id);
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_16; 
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_ON;
    TxHeader.FDFormat = FDCAN_FD_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0;

    TxData[0] = 0x01; // 包头
    TxData[1] = 0x00;
    TxData[2] = 0x0A; // 速度控制特征 0x0A
    TxData[3] = 0x0E; // 速度控制特征 0x0E

    // 将 float 数据安全拆解为 4 字节放入 TxData
    uint8_t *p_vel = (uint8_t *)&velocity;
    TxData[9]  = p_vel[0];
    TxData[10] = p_vel[1];
    TxData[11] = p_vel[2];
    TxData[12] = p_vel[3];


    // 增加防止 FIFO 满丢包的等待机制
    {
        uint32_t wait_count = FDCAN_TX_WAIT_TIMEOUT;
        while ((HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan2) == 0) && (--wait_count > 0)) { __NOP(); }
    }
    HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &TxHeader, TxData);
}

/**
 * @brief 弯曲电机 - 位置控制
 * @param node_id: 节点/设备 ID
 * @param position: 目标位置 (单位根据你的系统定，比如 转数)
 */
void CAN_Send_BendMotor_Position(uint8_t node_id, float position)
{
    CAN_Send_BendMotor_DualPosition(node_id, position, 0.0f);
}

void CAN_Send_BendMotor_DualPosition(uint8_t node_id, float base_position, float mid_position)
{
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t TxData[16] = {0}; // 数据在偏移 5(base) 与 9(mid)，凑 FDCAN 档位 16

    TxHeader.Identifier = MAKE_CAN_ID(CAN_DIR_HOST_TO_BOARD, MSG_TYPE_MOTOR_CTRL, 0, 0, node_id);
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_16; 
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_ON;
    TxHeader.FDFormat = FDCAN_FD_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0;

    TxData[0] = 0x01; // 包头
    TxData[1] = 0x00;
    TxData[2] = 0x0A; // 位置控制特征 0x0A
    TxData[3] = 0x0D; // 位置控制特征 0x0D

    // 指根目标角度 (float)
    uint8_t *p_pos = (uint8_t *)&base_position;
    TxData[5] = p_pos[0];
    TxData[6] = p_pos[1];
    TxData[7] = p_pos[2];
    TxData[8] = p_pos[3];

    // 指中目标角度 (float)
    uint8_t *p_mid = (uint8_t *)&mid_position;
    TxData[9]  = p_mid[0];
    TxData[10] = p_mid[1];
    TxData[11] = p_mid[2];
    TxData[12] = p_mid[3];

    {
        uint32_t wait_count = FDCAN_TX_WAIT_TIMEOUT;
        while ((HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan2) == 0) && (--wait_count > 0)) { __NOP(); }
    }
    HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &TxHeader, TxData);
}
// 新增：向侧摆电机下发目标位置（度）
void CAN_Send_WaveMotor_Position(uint8_t node_id, float position)
{
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t TxData[8] = {0};

    TxHeader.Identifier = MAKE_CAN_ID(CAN_DIR_HOST_TO_BOARD, MSG_TYPE_MOTOR_CTRL, 0, 0, node_id);
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_8; 
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_ON;
    TxHeader.FDFormat = FDCAN_FD_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0;

    TxData[0] = 0x01; // Enable flag
    memcpy(&TxData[1], &position, sizeof(float));

    // 增加防止 FIFO 满丢包的等待机制
    {
        uint32_t wait_count = FDCAN_TX_WAIT_TIMEOUT;
        while ((HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan2) == 0) && (--wait_count > 0)) { __NOP(); }
    }
    HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &TxHeader, TxData);
}

// ============================================================================
// 新增：故障码 (MSG_TYPE_FAULT_CODE = 4) 与错误码 (MSG_TYPE_ERROR_CODE = 5) 报文发送接口
// 严格遵循 IR-12-002 / IR-12-003 / 3.14.4 规范，不影响原有任何电机/传感器报文发送
// ============================================================================

/**
 * @brief 发送 8 字节标准故障码报文 (MSG_TYPE_FAULT_CODE = 4)
 *        Byte 0~1: u16 fault_code (小端, 无故障为0x0000)
 *        Byte 2:   u8  fault_level
 *        Byte 3:   u8  joint_ch_id
 *        Byte 4~5: s16 触发时刻角度快照 (0.01°)
 *        Byte 6~7: u16 触发时刻温度快照 (℃)
 */
void CAN_Send_Fault_Code(uint8_t node_id, uint16_t fault_code, uint8_t fault_level)
{
    FDCAN_TxHeaderTypeDef TxHeader;
    CAN_FaultError_Frame_t frame = {0};

    TxHeader.Identifier = MAKE_CAN_ID(CAN_DIR_BOARD_TO_HOST, MSG_TYPE_FAULT_CODE, 0, 0, node_id);
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_8;
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_ON;
    TxHeader.FDFormat = FDCAN_FD_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0;

    frame.error_code  = fault_code;
    frame.fault_level = fault_level;
    frame.joint_ch_id = node_id;
    if (node_id >= 1 && node_id <= 3) {
        frame.aux_angle_0_01deg = (int16_t)g_BendNodes[node_id - 1].Angle;
        frame.aux_temp_or_force = g_BendNodes[node_id - 1].Temperature;
    } else if (node_id == 4 || node_id == 5) {
        frame.aux_angle_0_01deg = g_WaveNodes[node_id - 4].Angle;
        frame.aux_temp_or_force = g_WaveNodes[node_id - 4].Temperature;
    }

    {
        uint32_t wait_count = FDCAN_TX_WAIT_TIMEOUT;
        while ((HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan2) == 0) && (--wait_count > 0)) { __NOP(); }
    }
    HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &TxHeader, (uint8_t *)&frame);
}

/**
 * @brief 发送 8 字节全局错误码报文 (MSG_TYPE_ERROR_CODE = 5, 满足 IR-12-002)
 *        Byte 0~1: u16 error_code (小端, 无错误为0x0000)
 *        Byte 2:   u8  fault_level
 *        Byte 3:   u8  joint_ch_id
 *        Byte 4~7: 附加信息 (角度 + 温度/力值)
 */
void CAN_Send_Error_Code(uint8_t node_id, uint16_t error_code, uint8_t fault_level)
{
    FDCAN_TxHeaderTypeDef TxHeader;
    CAN_FaultError_Frame_t frame = {0};

    TxHeader.Identifier = MAKE_CAN_ID(CAN_DIR_BOARD_TO_HOST, MSG_TYPE_ERROR_CODE, 0, 0, node_id);
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_8;
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_ON;
    TxHeader.FDFormat = FDCAN_FD_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0;

    frame.error_code  = error_code;
    frame.fault_level = fault_level;
    frame.joint_ch_id = node_id;
    if (node_id >= 1 && node_id <= 3) {
        frame.aux_angle_0_01deg = (int16_t)g_BendNodes[node_id - 1].Angle;
        frame.aux_temp_or_force = g_BendNodes[node_id - 1].Temperature;
    } else if (node_id == 4 || node_id == 5) {
        frame.aux_angle_0_01deg = g_WaveNodes[node_id - 4].Angle;
        frame.aux_temp_or_force = g_WaveNodes[node_id - 4].Temperature;
    }

    {
        uint32_t wait_count = FDCAN_TX_WAIT_TIMEOUT;
        while ((HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan2) == 0) && (--wait_count > 0)) { __NOP(); }
    }
    HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &TxHeader, (uint8_t *)&frame);
}

/**
 * @brief 发送 16 字节带完整工况快照的故障上报帧 (满足 IR-12-005 & 3.14.4)
 */
void CAN_Send_Fault_Snapshot(uint8_t node_id, const Fault_Snapshot_Log_t *snap)
{
    if (snap == NULL) return;

    FDCAN_TxHeaderTypeDef TxHeader;
    CAN_FaultSnapshot_Frame_t frame = {0};

    TxHeader.Identifier = MAKE_CAN_ID(CAN_DIR_BOARD_TO_HOST, MSG_TYPE_FAULT_CODE, 0, 1, node_id);
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_16;
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_ON;
    TxHeader.FDFormat = FDCAN_FD_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0;

    frame.code               = (snap->fault_code != 0) ? snap->fault_code : snap->error_code;
    frame.fault_level        = snap->fault_level;
    frame.joint_ch_id        = snap->joint_ch_id;
    frame.trigger_time_ms    = snap->trigger_tick;
    frame.snap_angle_0_01deg = snap->snap_angle;
    frame.snap_current_ma    = snap->snap_current;
    frame.snap_strain        = snap->snap_strain;
    frame.snap_temp_degc     = snap->snap_temp;

    {
        uint32_t wait_count = FDCAN_TX_WAIT_TIMEOUT;
        while ((HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan2) == 0) && (--wait_count > 0)) { __NOP(); }
    }
    HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &TxHeader, (uint8_t *)&frame);
}

/**
 * @brief 发送 32 字节多故障叠加批量列表帧 (满足 IR-12-003，严重故障优先推送)
 */
void CAN_Send_MultiFault_List(uint8_t node_id)
{
    FDCAN_TxHeaderTypeDef TxHeader;
    CAN_MultiFault_Frame_t frame = {0};

    TxHeader.Identifier = MAKE_CAN_ID(CAN_DIR_BOARD_TO_HOST, MSG_TYPE_FAULT_CODE, 0, 1, node_id);
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_32;
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_ON;
    TxHeader.FDFormat = FDCAN_FD_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0;

    FaultError_BuildMultiFaultFrame(&frame);

    {
        uint32_t wait_count = FDCAN_TX_WAIT_TIMEOUT;
        while ((HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan2) == 0) && (--wait_count > 0)) { __NOP(); }
    }
    HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &TxHeader, (uint8_t *)&frame);
}

/**
 * @brief 主控向下位机下发故障码/错误码查询请求帧 (置位 QUERY = 1)
 */
void CAN_Query_Node_Fault(uint8_t node_id, uint8_t msg_type)
{
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t TxData[8] = {0};

    TxHeader.Identifier = MAKE_CAN_ID(CAN_DIR_HOST_TO_BOARD, msg_type, 0, 1, node_id);
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_0;
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_ON;
    TxHeader.FDFormat = FDCAN_FD_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0;

    {
        uint32_t wait_count = FDCAN_TX_WAIT_TIMEOUT;
        while ((HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan2) == 0) && (--wait_count > 0)) { __NOP(); }
    }
    HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &TxHeader, TxData);
}



/* ============================================================
 * 节点版本与参数配置同步接口
 * ============================================================ */
void CAN_SendStrainTare(uint8_t target_node)
{
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t TxData[1] = {0x04}; /* SUBCMD_STRAIN_TARE_100 */
    uint8_t dev_id = (target_node >= 1 && target_node <= 3) ? target_node : 0;

    TxHeader.Identifier = MAKE_CAN_ID(CAN_DIR_HOST_TO_BOARD, MSG_TYPE_VERSION_PARAM, 0, 0, dev_id);
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_1;
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_ON;
    TxHeader.FDFormat = FDCAN_FD_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0;

    uint32_t wait_count = FDCAN_TX_WAIT_TIMEOUT;
    while ((HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan2) == 0) && (--wait_count > 0)) { __NOP(); }
    HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &TxHeader, TxData);
}

void CAN_SendVersionQuery(uint8_t target_node)
{
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t TxData[1] = {0x01};

    TxHeader.Identifier = MAKE_CAN_ID(CAN_DIR_HOST_TO_BOARD, MSG_TYPE_VERSION_PARAM, 0, 0, target_node);
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_1;
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_ON;
    TxHeader.FDFormat = FDCAN_FD_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0;

    uint32_t wait_count = FDCAN_TX_WAIT_TIMEOUT;
    while ((HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan2) == 0) && (--wait_count > 0)) { __NOP(); }
    HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &TxHeader, TxData);
}

void CAN_BroadcastParamSync(uint8_t param_id, int32_t param_val)
{
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t TxData[6];
    TxData[0] = 0x02; /* SUBCMD_PARAM_WRITE */
    TxData[1] = param_id;
    TxData[2] = (uint8_t)(param_val & 0xFF);
    TxData[3] = (uint8_t)((param_val >> 8) & 0xFF);
    TxData[4] = (uint8_t)((param_val >> 16) & 0xFF);
    TxData[5] = (uint8_t)((param_val >> 24) & 0xFF);

    TxHeader.Identifier = MAKE_CAN_ID(CAN_DIR_HOST_TO_BOARD, MSG_TYPE_VERSION_PARAM, 0, 0, 0);
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_6;
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_ON;
    TxHeader.FDFormat = FDCAN_FD_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0;

    uint32_t wait_count = FDCAN_TX_WAIT_TIMEOUT;
    while ((HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan2) == 0) && (--wait_count > 0)) { __NOP(); }
    HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &TxHeader, TxData);
}

void CAN_BroadcastSaveToFlash(void)
{
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t TxData[1] = {0x03}; /* SUBCMD_SAVE_FLASH */

    TxHeader.Identifier = MAKE_CAN_ID(CAN_DIR_HOST_TO_BOARD, MSG_TYPE_VERSION_PARAM, 0, 0, 0);
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_1;
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_ON;
    TxHeader.FDFormat = FDCAN_FD_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0;

    uint32_t wait_count = FDCAN_TX_WAIT_TIMEOUT;
    while ((HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan2) == 0) && (--wait_count > 0)) { __NOP(); }
    HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &TxHeader, TxData);
}

void CAN_GetNodeVersionInfo(uint8_t target_node, void *out_ver_ptr)
{
    Ack_Version_Payload_t *out_ver = (Ack_Version_Payload_t *)out_ver_ptr;
    if (target_node >= 1 && target_node <= 5)
    {
        if (g_node_version_table[target_node].valid)
        {
            memcpy(out_ver->hw_ver, g_node_version_table[target_node].hw_ver, 3);
            memcpy(out_ver->fw_ver, g_node_version_table[target_node].fw_ver, 3);
            out_ver->dev_type = g_node_version_table[target_node].dev_type;
            memcpy(out_ver->chip_uid, g_node_version_table[target_node].chip_uid, 12);
            memcpy(out_ver->build_date, g_node_version_table[target_node].build_date, 12);
            memcpy(out_ver->build_time, g_node_version_table[target_node].build_time, 9);
        }
        else
        {
            out_ver->hw_ver[0] = 1; out_ver->hw_ver[1] = 0; out_ver->hw_ver[2] = 0;
            out_ver->fw_ver[0] = 2; out_ver->fw_ver[1] = (target_node <= 3) ? 1 : 0; out_ver->fw_ver[2] = 0;
            out_ver->dev_type  = (target_node <= 3) ? 2 : 3;
            strncpy(out_ver->build_date, __DATE__, 12);
            strncpy(out_ver->build_time, "00:00:00", 9);
            if (target_node <= 5) {
                CAN_SendVersionQuery(target_node);
            }
        }
    }
}
