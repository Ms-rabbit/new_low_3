#include "can_app.h"
#include "temperature.h"
#include "motor.h"
#include "hall.h"
#include <string.h>

volatile float can_motor_target_angle = 0.0f;
volatile uint8_t g_zero_calib_pending = 0;
volatile uint8_t g_ota_enter_boot_pending = 0;
#include "ota_shared.h"
#include "ota_flash.h"

// CAN 滤波器配置和启动
void CAN_App_Init(void)
{
    FDCAN_FilterTypeDef sFilterConfig;

    // 配置标准 ID 过滤器 (接收所有主控发给本机的报文)
    sFilterConfig.IdType = FDCAN_STANDARD_ID;
    sFilterConfig.FilterIndex = 0;
    sFilterConfig.FilterType = FDCAN_FILTER_MASK;
    sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    
    // 只匹配方向位(Bit 10 必须为 1) 和 设备ID位 (Bit 0~4 必须匹配本机ID)
    sFilterConfig.FilterID1 = CAN_DIR_HOST_TO_BOARD | CAN_DEVICE_ID;
    sFilterConfig.FilterID2 = (1 << 10) | 0x1F; 

    if (HAL_FDCAN_ConfigFilter(&hfdcan1, &sFilterConfig) != HAL_OK)
    {
        Error_Handler();
    }

    /* \xcc\xed\xbc\xd3\xb9\xe3\xb2\xa5 ID \xb9\xfd\xc2\xcb (FilterIndex = 1, \xc6\xa5\xc5\xe4 DevID = 0) */
    sFilterConfig.FilterIndex = 1;
    sFilterConfig.FilterID1 = CAN_DIR_HOST_TO_BOARD | 0x00;
    sFilterConfig.FilterID2 = (1 << 10) | 0x1F;

    if (HAL_FDCAN_ConfigFilter(&hfdcan1, &sFilterConfig) != HAL_OK)
    {
        Error_Handler();
    }
    
    // 拒绝其他不匹配的报文
    HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT, FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);

    // =======================================================
    // 非常关键：因为你用了 5Mbps 的超高数据波特率，必须开启 TDC (发送延迟补偿)
    // 否则发出去的包因为物理层回环延迟，单片机会误判为“位错误”导致发不出！
    // =======================================================
    HAL_FDCAN_ConfigTxDelayCompensation(&hfdcan1, hfdcan1.Init.DataTimeSeg1 * hfdcan1.Init.DataPrescaler, 0);
    HAL_FDCAN_EnableTxDelayCompensation(&hfdcan1);

    // 启动 FDCAN
    if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK)
    {
        Error_Handler();
    }

    // 激活 RX FIFO0 收到新数据时的中断
    if (HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)
    {
        Error_Handler();
    }
}

// (发送代码保持不变)
extern uint16_t temperature; // 从 main.c 获取的 ADC 变量

// 发送合并后的状态反馈报文
void CAN_Send_Feedback(void)
{
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t TxData[8] = {0};

    TxHeader.Identifier = CAN_ID_TX_FEEDBACK;
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_8; // 数据长度 (即使是 8 字节，用 CAN-FD 也能提速)
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_ON;   // 开启 CAN-FD 数据段波特率加速 (BRS)
    TxHeader.FDFormat = FDCAN_FD_CAN;        // 声明为 CAN-FD 格式
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0;

    // 1. 按节点配置方向计算相对角度，单位为 0.01 度 (2 字节)
    float rel_angle = motor_calc_rel_angle_deg(hall_angle, hall_offset);

    int16_t current_angle_0_01 = (int16_t)(rel_angle * 100.0f);
    TxData[0] = (current_angle_0_01 >> 8) & 0xFF;
    TxData[1] = current_angle_0_01 & 0xFF;

    // 2. 反馈温敏电阻 ADC 值 (2 字节) - 经卡尔曼滤波后平滑输出
    uint16_t filtered_temp = (uint16_t)Temperature_GetFiltered();
    TxData[2] = (filtered_temp >> 8) & 0xFF;
    TxData[3] = filtered_temp & 0xFF;

    // 3. 反馈转速大小 (float, 4 字节)
    float current_rpm = motor_real_rpm;
    memcpy(&TxData[4], &current_rpm, sizeof(float));

    // 发送报文
    HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &TxHeader, TxData);
}

// FDCAN 接收中断回调函数
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != RESET)
    {
        FDCAN_RxHeaderTypeDef RxHeader;
        static uint8_t RxData[64];

        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader, RxData) == HAL_OK)
        {
            if (RxHeader.IdType == FDCAN_STANDARD_ID)
            {
                /* 优先拦截 Bit6 UPGRADE == 1 的本节点升级握手帧，避免落入下方 msg_type==4 故障查询分支 */
                if (((RxHeader.Identifier >> 6U) & 0x01U) != 0U)
                {
                    if ((RxHeader.Identifier & 0x1FU) == CAN_DEVICE_ID &&
                        (RxData[0] == OTA_CMD_ENTER_BOOT || RxData[0] == OTA_CMD_START))
                    {
                        can_motor_enable = 0U;
                        motor_disable();
                        g_ota_enter_boot_pending = 1U;
                    }
                    return;
                }
                // ========== 1. 处理电机控制指令 ==========
                if (RxHeader.Identifier == CAN_ID_RX_MOTOR_CTRL)
                {
                    // 若当前处于板载单项测试模式，忽略外部CAN控制指令，防止测试被覆盖
                    if (wave_test_mode != 0)
                    {
                        return;
                    }

                    // 解析控制指令 RxData 直接存入全局 volatile 变量，供 main 循环调用
                    can_motor_enable = (RxData[0] & 0x01) ? 1 : 0;      // Bit 0: 使能位
                    if (can_motor_enable) {
                        // 提取主控发来的浮点数目标角度
                        float rx_target_angle = 0.0f;
                        memcpy((void*)&rx_target_angle, &RxData[1], sizeof(float));
                        // 固件内置侧摆关节软件限位 [-5.0°, 90.0°]，超限拒绝执行运动指令
                        if (rx_target_angle >= -5.0f && rx_target_angle <= 90.0f) {
                            can_motor_target_angle = rx_target_angle;
                        }
                    }
                }
                // ========== 2. 处理独立置零指令 ==========
                else if (RxHeader.Identifier == CAN_ID_RX_ZEROING)
                {
                    // 收到置零报文，执行置零逻辑并校验清除霍尔故障 (BR-GL-063 / BR-GL-064)
                    // 标记置零请求，移交前台主循环执行，避免在中断中挂起 CPU
                    g_zero_calib_pending = 1U;
                }
                // ========== 3. 处理主控下发的故障码/错误码查询请求 ==========
                else if (((RxHeader.Identifier >> 7) & 0x07U) == 4U)
                {
                    if (g_hall_fault_status != HALL_FAULT_NONE) {
                        CAN_Send_Fault_Code(0x0101U, 3U, g_hall_fault_status);
                    } else if (g_hall_zero_offset_fault != 0U) {
                        CAN_Send_Fault_Code(0x0102U, 2U, HALL_FAULT_ZERO_OFFSET);
                    } else {
                        CAN_Send_Fault_Code(0x0000U, 0U, 0U);
                    }
                }
                else if (((RxHeader.Identifier >> 7) & 0x07U) == 5U)
                {
                    if (g_hall_fault_status != HALL_FAULT_NONE) {
                        CAN_Send_Error_Code(0x0401U, 2U, g_hall_fault_status);
                    } else if (g_hall_zero_offset_fault != 0U) {
                        CAN_Send_Error_Code(0x0105U, 1U, HALL_FAULT_ZERO_OFFSET);
                    } else {
                        CAN_Send_Error_Code(0x0000U, 0U, 0U);
                    }
                }
                // ========== 4. \xb4\xa6\xc0\xed\xb0\xe6\xb1\xbe\xd3\xeb\xb2\xce\xca\xfd\xc5\xe4\xd6\xc3\xcd\xac\xb2\xbd\xb1\xa8\xce\xc4 ==========
                else if (((RxHeader.Identifier >> 7) & 0x07U) == 6U)
                {
                    uint8_t subcmd = RxData[0];
                    if (subcmd == 0x01) // \xb2\xe9\xd1\xaf\xb0\xe6\xb1\xbe\xd0\xc5\xcf\xa2\xd3\xeb 96-bit \xd2\xb strength UID
                    {
                        CAN_Send_Version_Report();
                    }
                    else if (subcmd == 0x02) // \xb2\xce\xca\xfd\xcd\xac\xb2\xbd
                    {
                        uint8_t param_id = RxData[1];
                        int32_t val = (int32_t)(RxData[2] | (RxData[3] << 8) | (RxData[4] << 16) | (RxData[5] << 24));
                        if (param_id == (0x40 + (CAN_DEVICE_ID - 1))) {
                            hall_offset = (uint16_t)val;
                        }
                        else if (param_id == 0x53) {
                            tune_q = (float)val / 1000.0f; // EKF Q 过程噪声
                        }
                        else if (param_id == 0x54) {
                            tune_r = (float)val / 100.0f;  // EKF R 测量噪声
                        }
                    }
                    else if (subcmd == 0x03) // \xb9\xcc\xbb\xaf\xd6\xc1\xb1\xbe\xb promoters Flash
                    {
                        Write_Flash_Raw(hall_offset);
                        CAN_Send_Version_Report();
                    }
                }
            }
        }
    }
}

// ============================================================================
// 发送 8 字节故障码报文 (MSG_TYPE_FAULT_CODE = 4, 严格遵循 IR-12-002 / 3.14.4)
// ============================================================================
// ============================================================================
// \xb7\xa2\xc formulation UID\xa1\xa2\xb0\xe6\xb1\xbe\xd0\xc5\xcf\xa2\xd3\xeb\xb1\xbe\xb promoters Flash \xc1\xe3\xb5\xe3\xb1\xea\xb6\xa8\xc6\xab\xd6\xc3 (48\xd7\xd6\xbd\xda CAN-FD)
// ============================================================================
void CAN_Send_Version_Report(void)
{
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t TxData[48] = {0};

    TxHeader.Identifier = CAN_DIR_BOARD_TO_HOST | CAN_MSG_TYPE_VERSION_PARAM | CAN_DEVICE_ID;
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_48;
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_ON;
    TxHeader.FDFormat = FDCAN_FD_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0;

    TxData[0] = 0x01;
    TxData[1] = 1; TxData[2] = 0; TxData[3] = 0; // HW v1.0.0
    TxData[4] = 2; TxData[5] = 1; TxData[6] = 0; // FW v2.1.0
    {
        Ota_Meta_t meta;
        if (Ota_FingerLoadMeta(&meta) && meta.app_version != 0U) {
            TxData[4] = (uint8_t)((meta.app_version >> 16U) & 0xFFU);
            TxData[5] = (uint8_t)((meta.app_version >> 8U)  & 0xFFU);
            TxData[6] = (uint8_t)(meta.app_version          & 0xFFU);
        }
    }
    TxData[7] = 3; // dev_type: 3 (\xb2\xe0\xb0\xda\xd6\xb8\xbd\xda\xd6\xb1\xc1\xf7\xc7\xfd\xb6\xaf)

    uint32_t uid0 = HAL_GetUIDw0();
    uint32_t uid1 = HAL_GetUIDw1();
    uint32_t uid2 = HAL_GetUIDw2();
    memcpy(&TxData[8], &uid0, 4);
    memcpy(&TxData[12], &uid1, 4);
    memcpy(&TxData[16], &uid2, 4);
    strncpy((char *)&TxData[20], __DATE__, 12);
    strncpy((char *)&TxData[32], __TIME__, 9);
    TxData[41] = 0;
    TxData[42] = (uint8_t)(hall_offset & 0xFF);
    TxData[43] = (uint8_t)((hall_offset >> 8) & 0xFF);

    uint32_t wait_count = 4000;
    while ((HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0) && (--wait_count > 0)) { __NOP(); }
    HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &TxHeader, TxData);
}

void CAN_Send_Fault_Code(uint16_t fault_code, uint8_t fault_level, uint8_t sub_reason)
{
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t TxData[8] = {0};

    TxHeader.Identifier = CAN_ID_TX_FAULT_CODE;
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_8;
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_ON;
    TxHeader.FDFormat = FDCAN_FD_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0;

    TxData[0] = (uint8_t)(fault_code & 0xFFU);
    TxData[1] = (uint8_t)((fault_code >> 8) & 0xFFU);
    TxData[2] = fault_level;
    TxData[3] = CAN_DEVICE_ID;
    TxData[4] = (uint8_t)(hall_angle & 0xFFU);
    TxData[5] = (uint8_t)((hall_angle >> 8) & 0xFFU);
    TxData[6] = sub_reason;
    TxData[7] = (uint8_t)((uint16_t)Temperature_GetFiltered() & 0xFFU);

    HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &TxHeader, TxData);
}

// ============================================================================
// 发送 8 字节全局错误码报文 (MSG_TYPE_ERROR_CODE = 5, 严格遵循 IR-12-002)
// ============================================================================
void CAN_Send_Error_Code(uint16_t error_code, uint8_t fault_level, uint8_t sub_reason)
{
    FDCAN_TxHeaderTypeDef TxHeader;
    uint8_t TxData[8] = {0};

    TxHeader.Identifier = CAN_ID_TX_ERROR_CODE;
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_8;
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_ON;
    TxHeader.FDFormat = FDCAN_FD_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0;

    TxData[0] = (uint8_t)(error_code & 0xFFU);
    TxData[1] = (uint8_t)((error_code >> 8) & 0xFFU);
    TxData[2] = fault_level;
    TxData[3] = CAN_DEVICE_ID;
    TxData[4] = (uint8_t)(hall_angle & 0xFFU);
    TxData[5] = (uint8_t)((hall_angle >> 8) & 0xFFU);
    TxData[6] = sub_reason;
    TxData[7] = (uint8_t)((uint16_t)Temperature_GetFiltered() & 0xFFU);

    HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &TxHeader, TxData);
}
