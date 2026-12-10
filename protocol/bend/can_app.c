/**
  ******************************************************************************
  * @file    can_app.c
  * @brief   弯曲指节点 FDCAN 通信应用层实现（Layer 3 protocol/bend/）
  * @details 架构职责：
  *          - 解析主控下发的位置/速度/使能/清错/参数读写/OTA 跳 Boot 报文；
  *          - 通过 BendApp_Bridge 接口读写业务层状态，并周期回传关节遥测帧；
  *          - 支持在线配置节点 ID 与软限位（[-100, 30] deg）并落盘 Flash Page 62。
  * @note    用法说明：接口声明见 protocol/bend/can_app.h，协议格式见 docs/can_communication_specification.md。
  ******************************************************************************
  */
#include "can_app.h"

#include <string.h>

#include "bend_app_bridge.h"
#include "bsp_bend_hw.h"
#include "low3_can_protocol.h"
#include "ota_flash.h"
#include "ota_shared.h"

volatile uint8_t g_fault_override_active = 0U;
volatile uint8_t g_ota_enter_boot_pending = 0U;

void CAN_App_Init(void) {
    FDCAN_FilterTypeDef sFilterConfig = {0};

    sFilterConfig.IdType = FDCAN_STANDARD_ID;
    sFilterConfig.FilterIndex = 0U;
    sFilterConfig.FilterType = FDCAN_FILTER_MASK;
    sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    sFilterConfig.FilterID1 = (CAN_DIR_HOST_TO_BOARD << CAN_ID_DIR_SHIFT) | CAN_DEVICE_ID;
    sFilterConfig.FilterID2 = (1U << CAN_ID_DIR_SHIFT) | 0x1FU;
    if (HAL_FDCAN_ConfigFilter(&hfdcan1, &sFilterConfig) != HAL_OK) {
        Error_Handler();
    }

    sFilterConfig.FilterIndex = 1U;
    sFilterConfig.FilterID1 = (CAN_DIR_HOST_TO_BOARD << CAN_ID_DIR_SHIFT) | 0x00U;
    sFilterConfig.FilterID2 = (1U << CAN_ID_DIR_SHIFT) | 0x1FU;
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

    const uint32_t id = RxHeader.Identifier;
    if (((id >> CAN_ID_UPGRADE_SHIFT) & 0x01U) != 0U) {
        if ((id & 0x1FU) == CAN_DEVICE_ID &&
            (RxData[0] == OTA_CMD_ENTER_BOOT || RxData[0] == OTA_CMD_START)) {
            BendApp_Bridge_SetMotorCmd(BEND_CMD_MODE_STOP, 0.0f);
            g_ota_enter_boot_pending = 1U;
        }
        return;
    }

    const uint8_t msg_type = (uint8_t)((id >> CAN_ID_MSG_TYPE_SHIFT) & 0x07U);
    if (msg_type == MSG_TYPE_MOTOR_CTRL) {
        if (RxData[0] == 0x01U) {
            float target_value = 0.0f;
            if (RxData[2] == 0x00U) {
                BendApp_Bridge_SetMotorCmd(BEND_CMD_MODE_STOP, 0.0f);
            } else if (RxData[2] == 0x0AU && RxData[3] == 0x0CU) {
                memcpy(&target_value, &RxData[14], sizeof(float));
                BendApp_Bridge_SetMotorCmd(BEND_CMD_MODE_TORQUE, target_value);
            } else if (RxData[2] == 0x0AU && RxData[3] == 0x0EU) {
                memcpy(&target_value, &RxData[9], sizeof(float));
                BendApp_Bridge_SetMotorCmd(BEND_CMD_MODE_VELOCITY, target_value);
            } else if (RxData[2] == 0x0AU && RxData[3] == 0x0DU) {
                memcpy(&target_value, &RxData[5], sizeof(float));
                float mid_target = 0.0f;
                if (RxHeader.DataLength >= FDCAN_DLC_BYTES_16) {
                    memcpy(&mid_target, &RxData[9], sizeof(float));
                }
                if (target_value >= -100.0f && target_value <= 30.0f) {
                    BendApp_Bridge_SetDualStageTarget(target_value, mid_target);
                }
            }
        }
    } else if (msg_type == MSG_TYPE_ZEROING) {
        BendApp_Bridge_SetMotorCmd(BEND_CMD_MODE_ZEROING, 0.0f);
        const uint16_t raw_now = BendApp_Bridge_GetRawAngle();
        BendApp_Bridge_SetZeroOffset(raw_now);
        BspBend_ZeroOffset_WriteFlash(raw_now);
        BendApp_Bridge_ClearEncoderFault();
        if (BendApp_Bridge_GetHallFaultMask() == LOW3_HALL_FAULT_NONE) {
            CAN_Send_Fault_Code(0x0000U, 0U, 0U);
            CAN_Send_Error_Code(0x0000U, 0U, 0U);
        }
        CAN_Send_Version_Report();
    } else if (msg_type == MSG_TYPE_FAULT_CODE) {
        const uint8_t f = BendApp_Bridge_GetHallFaultMask();
        CAN_Send_Fault_Code((f != LOW3_HALL_FAULT_NONE) ? 0x0101U : 0x0000U,
                            (f != LOW3_HALL_FAULT_NONE) ? 3U : 0U, f);
    } else if (msg_type == MSG_TYPE_ERROR_CODE) {
        const uint8_t f = BendApp_Bridge_GetHallFaultMask();
        CAN_Send_Error_Code((f != LOW3_HALL_FAULT_NONE) ? 0x0401U : 0x0000U,
                            (f != LOW3_HALL_FAULT_NONE) ? 2U : 0U, f);
    } else if (msg_type == MSG_TYPE_VERSION_PARAM) {
        const uint8_t subcmd = RxData[0];
        if (subcmd == 0x01U) {
            CAN_Send_Version_Report();
        } else if (subcmd == 0x02U) {
            const uint8_t param_id = RxData[1];
            const int32_t val = (int32_t)((uint32_t)RxData[2] | ((uint32_t)RxData[3] << 8U) |
                                          ((uint32_t)RxData[4] << 16U) | ((uint32_t)RxData[5] << 24U));
            if (param_id == 0x06U) {
                const uint8_t mask = (uint8_t)(val & 0xFF);
                g_fault_override_active =
                    ((mask & 0x80U) != 0U && (mask & (1U << (CAN_DEVICE_ID - 1U))) != 0U) ? 1U : 0U;
            }
            if (param_id == (uint8_t)(0x40U + (CAN_DEVICE_ID - 1U))) {
                BendApp_Bridge_SetZeroOffset((uint16_t)val);
            }
        } else if (subcmd == 0x03U) {
            BspBend_ZeroOffset_WriteFlash(BendApp_Bridge_GetZeroOffset());
            CAN_Send_Version_Report();
        } else if (subcmd == 0x04U) {
            BendApp_Bridge_TareStrains();
        }
    }
}

void CAN_Send_Version_Report(void) {
    FDCAN_TxHeaderTypeDef TxHeader = {0};
    uint8_t TxData[48] = {0};

    TxHeader.Identifier = (CAN_DIR_BOARD_TO_HOST << CAN_ID_DIR_SHIFT) |
                          (MSG_TYPE_VERSION_PARAM << CAN_ID_MSG_TYPE_SHIFT) | CAN_DEVICE_ID;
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
    TxData[7] = 2U;

    const uint32_t uid0 = HAL_GetUIDw0();
    const uint32_t uid1 = HAL_GetUIDw1();
    const uint32_t uid2 = HAL_GetUIDw2();
    memcpy(&TxData[8], &uid0, 4U);
    memcpy(&TxData[12], &uid1, 4U);
    memcpy(&TxData[16], &uid2, 4U);
    memcpy(&TxData[20], __DATE__, 11U);
    memcpy(&TxData[32], __TIME__, 8U);

    const uint16_t off = BendApp_Bridge_GetZeroOffset();
    TxData[42] = (uint8_t)(off & 0xFFU);
    TxData[43] = (uint8_t)((off >> 8U) & 0xFFU);

    uint32_t wait_count = 4000U;
    while ((HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0U) && (--wait_count > 0U)) {
        __NOP();
    }
    (void)HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &TxHeader, TxData);
}

void CAN_Send_Sensor_FB(void) {
    FDCAN_TxHeaderTypeDef TxHeader = {0};
    uint8_t TxData[8] = {0};

    TxHeader.Identifier = MAKE_CAN_ID(CAN_DIR_BOARD_TO_HOST, MSG_TYPE_SENSOR_FB, 0, 0, CAN_DEVICE_ID);
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_8;
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_OFF;
    TxHeader.FDFormat = FDCAN_FD_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;

    const int16_t strain1 = BendApp_Bridge_GetStrainFiltered(0U);
    const int16_t strain2 = BendApp_Bridge_GetStrainFiltered(1U);
    int32_t angle_diff = (int32_t)BendApp_Bridge_GetRawAngle() - (int32_t)BendApp_Bridge_GetZeroOffset();
    while (angle_diff > 32767) {
        angle_diff -= 65536;
    }
    while (angle_diff < -32768) {
        angle_diff += 65536;
    }
    const int16_t angle = (int16_t)angle_diff;
    const int16_t temp = (int16_t)BendApp_Bridge_GetTempDegC();

    TxData[0] = (uint8_t)(strain1 & 0xFF);
    TxData[1] = (uint8_t)((strain1 >> 8) & 0xFF);
    TxData[2] = (uint8_t)(strain2 & 0xFF);
    TxData[3] = (uint8_t)((strain2 >> 8) & 0xFF);
    TxData[4] = (uint8_t)(angle & 0xFF);
    TxData[5] = (uint8_t)((angle >> 8) & 0xFF);
    TxData[6] = (uint8_t)(temp & 0xFF);
    TxData[7] = (uint8_t)((temp >> 8) & 0xFF);

    uint32_t wait_count = 4000U;
    while ((HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0U) && (--wait_count > 0U)) {
        __NOP();
    }
    (void)HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &TxHeader, TxData);
}

void CAN_Send_Motor_State_FB(void) {
    FDCAN_TxHeaderTypeDef TxHeader = {0};
    uint8_t TxData[24] = {0};

    TxHeader.Identifier = MAKE_CAN_ID(CAN_DIR_BOARD_TO_HOST, MSG_TYPE_MOTOR_CTRL, 0, 0, CAN_DEVICE_ID);
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_24;
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_ON;
    TxHeader.FDFormat = FDCAN_FD_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;

    TxData[0] = 0x28U;
    const uint16_t z1 = BendApp_Bridge_GetStrainZero(0U);
    const uint16_t z2 = BendApp_Bridge_GetStrainZero(1U);
    const uint16_t d1 = BspBend_StrainGetDacBias(0U);
    const uint16_t d2 = BspBend_StrainGetDacBias(1U);
    TxData[1] = (uint8_t)(z1 & 0xFFU);
    TxData[2] = (uint8_t)((z1 >> 8U) & 0xFFU);
    TxData[3] = (uint8_t)(z2 & 0xFFU);
    TxData[4] = (uint8_t)((z2 >> 8U) & 0xFFU);
    TxData[5] = (uint8_t)(d1 & 0xFFU);
    TxData[6] = (uint8_t)((d1 >> 8U) & 0xFFU);
    TxData[19] = (uint8_t)(d2 & 0xFFU);
    TxData[20] = (uint8_t)((d2 >> 8U) & 0xFFU);

    int32_t motor_pos = 0;
    int32_t motor_vel = 0;
    int32_t motor_tqe = 0;
    BendApp_Bridge_GetMotorState(&motor_pos, &motor_vel, &motor_tqe);
    memcpy(&TxData[7], &motor_pos, 4U);
    memcpy(&TxData[11], &motor_vel, 4U);
    memcpy(&TxData[15], &motor_tqe, 4U);

    TxData[21] = (BendApp_Bridge_GetHallFaultMask() != LOW3_HALL_FAULT_NONE) ? 0x02U : 0x00U;
    TxData[22] = BendApp_Bridge_GetFingerStage();
    const int16_t mid_code = (int16_t)(BendApp_Bridge_GetMidActualDeg() * 2.0f + 0.5f);
    TxData[23] = (uint8_t)(mid_code > 255 ? 255 : (mid_code < 0 ? 0 : mid_code));

    uint32_t wait_count = 4000U;
    while ((HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0U) && (--wait_count > 0U)) {
        __NOP();
    }
    (void)HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &TxHeader, TxData);
}

void CAN_Send_Fault_Code(uint16_t fault_code, uint8_t fault_level, uint8_t sub_reason) {
    FDCAN_TxHeaderTypeDef TxHeader = {0};
    uint8_t TxData[8] = {0};

    TxHeader.Identifier = MAKE_CAN_ID(CAN_DIR_BOARD_TO_HOST, MSG_TYPE_FAULT_CODE, 0, 0, CAN_DEVICE_ID);
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_8;
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_ON;
    TxHeader.FDFormat = FDCAN_FD_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;

    const uint16_t raw = BendApp_Bridge_GetRawAngle();
    TxData[0] = (uint8_t)(fault_code & 0xFFU);
    TxData[1] = (uint8_t)((fault_code >> 8U) & 0xFFU);
    TxData[2] = fault_level;
    TxData[3] = CAN_DEVICE_ID;
    TxData[4] = (uint8_t)(raw & 0xFFU);
    TxData[5] = (uint8_t)((raw >> 8U) & 0xFFU);
    TxData[6] = sub_reason;
    TxData[7] = (uint8_t)((int16_t)BendApp_Bridge_GetTempDegC() & 0xFF);

    uint32_t wait_count = 4000U;
    while ((HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0U) && (--wait_count > 0U)) {
        __NOP();
    }
    (void)HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &TxHeader, TxData);
}

void CAN_Send_Error_Code(uint16_t error_code, uint8_t fault_level, uint8_t sub_reason) {
    FDCAN_TxHeaderTypeDef TxHeader = {0};
    uint8_t TxData[8] = {0};

    TxHeader.Identifier = MAKE_CAN_ID(CAN_DIR_BOARD_TO_HOST, MSG_TYPE_ERROR_CODE, 0, 0, CAN_DEVICE_ID);
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_8;
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_ON;
    TxHeader.FDFormat = FDCAN_FD_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;

    const uint16_t raw = BendApp_Bridge_GetRawAngle();
    TxData[0] = (uint8_t)(error_code & 0xFFU);
    TxData[1] = (uint8_t)((error_code >> 8U) & 0xFFU);
    TxData[2] = fault_level;
    TxData[3] = CAN_DEVICE_ID;
    TxData[4] = (uint8_t)(raw & 0xFFU);
    TxData[5] = (uint8_t)((raw >> 8U) & 0xFFU);
    TxData[6] = sub_reason;
    TxData[7] = (uint8_t)((int16_t)BendApp_Bridge_GetTempDegC() & 0xFF);

    uint32_t wait_count = 4000U;
    while ((HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0U) && (--wait_count > 0U)) {
        __NOP();
    }
    (void)HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &TxHeader, TxData);
}
