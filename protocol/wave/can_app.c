/**
  ******************************************************************************
  * @file    can_app.c
  * @brief   侧摆指节点 FDCAN 通信应用层实现（Layer 3 protocol/wave/）
  * @details 架构职责：
  *          - 解析主控下发的目标角度、PID 增益、使能、霍尔零点标定与 OTA 跳 Boot 指令；
  *          - 通过 WaveApp_Bridge 接口驱动侧摆指闭环控制，并回传遥测反馈帧；
  *          - 软限位默认范围 [-5, 90] deg，支持在线改配节点 ID 并落盘 Flash Page 62。
  * @note    用法说明：接口声明见 protocol/wave/can_app.h，协议格式见 docs/can_communication_specification.md。
  ******************************************************************************
  */
#include "can_app.h"

#include <string.h>

#include "bsp_wave_hw.h"
#include "low3_can_protocol.h"
#include "ota_flash.h"
#include "ota_shared.h"
#include "wave_app_bridge.h"

volatile float can_motor_target_angle = 0.0f;
volatile uint8_t g_zero_calib_pending = 0U;
volatile uint8_t g_ota_enter_boot_pending = 0U;

extern volatile uint8_t can_motor_enable;

void CAN_App_Init(void) {
    FDCAN_FilterTypeDef sFilterConfig = {0};

    sFilterConfig.IdType = FDCAN_STANDARD_ID;
    sFilterConfig.FilterIndex = 0U;
    sFilterConfig.FilterType = FDCAN_FILTER_MASK;
    sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    sFilterConfig.FilterID1 = CAN_DIR_HOST_TO_BOARD | CAN_DEVICE_ID;
    sFilterConfig.FilterID2 = (1U << 10U) | 0x1FU;
    if (HAL_FDCAN_ConfigFilter(&hfdcan1, &sFilterConfig) != HAL_OK) {
        Error_Handler();
    }

    sFilterConfig.FilterIndex = 1U;
    sFilterConfig.FilterID1 = CAN_DIR_HOST_TO_BOARD | 0x00U;
    sFilterConfig.FilterID2 = (1U << 10U) | 0x1FU;
    if (HAL_FDCAN_ConfigFilter(&hfdcan1, &sFilterConfig) != HAL_OK) {
        Error_Handler();
    }

    HAL_FDCAN_ConfigGlobalFilter(
        &hfdcan1, FDCAN_REJECT, FDCAN_REJECT, FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);
    HAL_FDCAN_ConfigTxDelayCompensation(
        &hfdcan1, hfdcan1.Init.DataTimeSeg1 * hfdcan1.Init.DataPrescaler, 0U);
    HAL_FDCAN_EnableTxDelayCompensation(&hfdcan1);

    if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK) {
        Error_Handler();
    }
    if (HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0U) != HAL_OK) {
        Error_Handler();
    }
}

void CAN_Send_Feedback(void) {
    FDCAN_TxHeaderTypeDef TxHeader = {0};
    uint8_t TxData[8] = {0};

    TxHeader.Identifier = CAN_ID_TX_FEEDBACK;
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_8;
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_ON;
    TxHeader.FDFormat = FDCAN_FD_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;

    const float rel_angle = WaveApp_Bridge_GetRelAngleDeg(g_wave_cfg->angle_sign);
    const int16_t angle_0_01 = (int16_t)(rel_angle * 100.0f);
    TxData[0] = (uint8_t)((angle_0_01 >> 8) & 0xFF);
    TxData[1] = (uint8_t)(angle_0_01 & 0xFF);

    const uint16_t temp_adc = WaveApp_Bridge_GetTempAdc();
    TxData[2] = (uint8_t)((temp_adc >> 8U) & 0xFFU);
    TxData[3] = (uint8_t)(temp_adc & 0xFFU);

    const float current_rpm = BspWave_GetRealRpm();
    memcpy(&TxData[4], &current_rpm, sizeof(float));

    (void)HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &TxHeader, TxData);
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs) {
    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == RESET) {
        return;
    }
    FDCAN_RxHeaderTypeDef RxHeader;
    static uint8_t RxData[64];
    if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader, RxData) != HAL_OK) {
        return;
    }
    if (RxHeader.IdType != FDCAN_STANDARD_ID) {
        return;
    }

    if (((RxHeader.Identifier >> 6U) & 0x01U) != 0U) {
        if ((RxHeader.Identifier & 0x1FU) == CAN_DEVICE_ID &&
            (RxData[0] == OTA_CMD_ENTER_BOOT || RxData[0] == OTA_CMD_START)) {
            can_motor_enable = 0U;
            WaveApp_Bridge_SetMotorEnable(false);
            g_ota_enter_boot_pending = 1U;
        }
        return;
    }

    if (RxHeader.Identifier == CAN_ID_RX_MOTOR_CTRL) {
        can_motor_enable = (RxData[0] & 0x01U) ? 1U : 0U;
        if (can_motor_enable != 0U) {
            float rx_target_angle = 0.0f;
            memcpy(&rx_target_angle, &RxData[1], sizeof(float));
            if (rx_target_angle >= -5.0f && rx_target_angle <= 90.0f) {
                can_motor_target_angle = rx_target_angle;
            }
        }
    } else if (RxHeader.Identifier == CAN_ID_RX_ZEROING) {
        g_zero_calib_pending = 1U;
    } else if (((RxHeader.Identifier >> 7U) & 0x07U) == 4U) {
        const uint8_t f = WaveApp_Bridge_GetHallFaultMask();
        CAN_Send_Fault_Code((f != LOW3_HALL_FAULT_NONE) ? 0x0101U : 0x0000U,
                            (f != LOW3_HALL_FAULT_NONE) ? 3U : 0U, f);
    } else if (((RxHeader.Identifier >> 7U) & 0x07U) == 5U) {
        const uint8_t f = WaveApp_Bridge_GetHallFaultMask();
        CAN_Send_Error_Code((f != LOW3_HALL_FAULT_NONE) ? 0x0401U : 0x0000U,
                            (f != LOW3_HALL_FAULT_NONE) ? 2U : 0U, f);
    } else if (((RxHeader.Identifier >> 7U) & 0x07U) == 6U) {
        const uint8_t subcmd = RxData[0];
        if (subcmd == 0x01U) {
            CAN_Send_Version_Report();
        } else if (subcmd == 0x02U) {
            const uint8_t param_id = RxData[1];
            const int32_t val = (int32_t)((uint32_t)RxData[2] | ((uint32_t)RxData[3] << 8U) |
                                          ((uint32_t)RxData[4] << 16U) | ((uint32_t)RxData[5] << 24U));
            if (param_id == (uint8_t)(0x40U + (CAN_DEVICE_ID - 1U))) {
                WaveApp_Bridge_SetZeroOffset((uint16_t)val);
            }
        } else if (subcmd == 0x03U) {
            BspWave_ZeroOffset_WriteFlash(WaveApp_Bridge_GetZeroOffset());
            CAN_Send_Version_Report();
        }
    }
}

void CAN_Send_Version_Report(void) {
    FDCAN_TxHeaderTypeDef TxHeader = {0};
    uint8_t TxData[48] = {0};

    TxHeader.Identifier = CAN_DIR_BOARD_TO_HOST | CAN_MSG_TYPE_VERSION_PARAM | CAN_DEVICE_ID;
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_48;
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_ON;
    TxHeader.FDFormat = FDCAN_FD_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;

    TxData[0] = 0x01U;
    TxData[1] = 1U;
    TxData[4] = 3U;
    TxData[5] = 0U;
    TxData[6] = 0U;
    {
        Ota_Meta_t meta;
        if (Ota_FingerLoadMeta(&meta) && meta.app_version != 0U) {
            TxData[4] = (uint8_t)((meta.app_version >> 16U) & 0xFFU);
            TxData[5] = (uint8_t)((meta.app_version >> 8U) & 0xFFU);
            TxData[6] = (uint8_t)(meta.app_version & 0xFFU);
        }
    }
    TxData[7] = 3U;

    const uint32_t uid0 = HAL_GetUIDw0();
    const uint32_t uid1 = HAL_GetUIDw1();
    const uint32_t uid2 = HAL_GetUIDw2();
    memcpy(&TxData[8], &uid0, 4U);
    memcpy(&TxData[12], &uid1, 4U);
    memcpy(&TxData[16], &uid2, 4U);
    memcpy(&TxData[20], __DATE__, 11U);
    memcpy(&TxData[32], __TIME__, 8U);

    const uint16_t off = WaveApp_Bridge_GetZeroOffset();
    TxData[42] = (uint8_t)(off & 0xFFU);
    TxData[43] = (uint8_t)((off >> 8U) & 0xFFU);

    uint32_t wait_count = 4000U;
    while ((HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0U) && (--wait_count > 0U)) {
        __NOP();
    }
    (void)HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &TxHeader, TxData);
}

void CAN_Send_Fault_Code(uint16_t fault_code, uint8_t fault_level, uint8_t sub_reason) {
    FDCAN_TxHeaderTypeDef TxHeader = {0};
    uint8_t TxData[8] = {0};

    TxHeader.Identifier = CAN_ID_TX_FAULT_CODE;
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_8;
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_ON;
    TxHeader.FDFormat = FDCAN_FD_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;

    const uint16_t raw = WaveApp_Bridge_GetRawAngle();
    TxData[0] = (uint8_t)(fault_code & 0xFFU);
    TxData[1] = (uint8_t)((fault_code >> 8U) & 0xFFU);
    TxData[2] = fault_level;
    TxData[3] = CAN_DEVICE_ID;
    TxData[4] = (uint8_t)(raw & 0xFFU);
    TxData[5] = (uint8_t)((raw >> 8U) & 0xFFU);
    TxData[6] = sub_reason;
    TxData[7] = (uint8_t)((int16_t)WaveApp_Bridge_GetTempDegC() & 0xFF);

    (void)HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &TxHeader, TxData);
}

void CAN_Send_Error_Code(uint16_t error_code, uint8_t fault_level, uint8_t sub_reason) {
    FDCAN_TxHeaderTypeDef TxHeader = {0};
    uint8_t TxData[8] = {0};

    TxHeader.Identifier = CAN_ID_TX_ERROR_CODE;
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_8;
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_ON;
    TxHeader.FDFormat = FDCAN_FD_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;

    const uint16_t raw = WaveApp_Bridge_GetRawAngle();
    TxData[0] = (uint8_t)(error_code & 0xFFU);
    TxData[1] = (uint8_t)((error_code >> 8U) & 0xFFU);
    TxData[2] = fault_level;
    TxData[3] = CAN_DEVICE_ID;
    TxData[4] = (uint8_t)(raw & 0xFFU);
    TxData[5] = (uint8_t)((raw >> 8U) & 0xFFU);
    TxData[6] = sub_reason;
    TxData[7] = (uint8_t)((int16_t)WaveApp_Bridge_GetTempDegC() & 0xFF);

    (void)HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &TxHeader, TxData);
}
