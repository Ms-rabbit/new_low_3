/**
  ******************************************************************************
  * @file    fault_error.c
  * @brief   主控板全局故障与错误码管理器实现（Layer 3 protocol/master/）
  * @details 实现整机/关节故障汇总、掉线超时判定、故障锁存与上位机清错逻辑。
  * @note    用法说明：对外接口见 protocol/master/fault_error.h，全局实例为 g_FaultErrMgr。
  ******************************************************************************
  */
#include "fault_error.h"
#include "can_app.h"
#include "protocol.h"
#include "string.h"
#include "main.h"

/* 全局错误码与故障码总控实例 */
FaultError_Manager_t g_FaultErrMgr;

extern Fb_Snapshot_t g_sys_feedback;

/* ============================================================================
 * 内部辅助函数声明
 * ============================================================================ */
static void Update_ErrorCategoryStruct(uint16_t error_code, uint8_t joint_ch_id, uint8_t set_flag);
static void Update_FaultCategoryStruct(uint16_t fault_code, uint8_t joint_ch_id, uint8_t set_flag);
static void Refresh_TopPriorityAndSort(void);
static void Capture_WorkSnapshot(uint8_t joint_ch_id, Fault_Snapshot_Log_t *entry);
static uint8_t Is_EntryAutoClearable(uint16_t error_code, uint16_t fault_code, Fault_Level_t level);
static void Record_HistoryLog(const Fault_Snapshot_Log_t *entry);

/* ============================================================================
 * 1. 初始化
 * ============================================================================ */
void FaultError_Init(void)
{
    memset(&g_FaultErrMgr, 0, sizeof(FaultError_Manager_t));
    g_FaultErrMgr.top_error_code = ERR_OK;
    g_FaultErrMgr.top_fault_code = FAULT_CODE_NONE;
    g_FaultErrMgr.top_fault_level = FAULT_LEVEL_INFO;
    for (int i = 0; i < 5; i++) {
        g_FaultErrMgr.fault_cat_sensor.hall_data_valid[i] = 1U;
    }
    for (int i = 0; i < 3; i++) {
        g_FaultErrMgr.fault_cat_sensor.strain_data_valid[i] = 1U;
        g_FaultErrMgr.fault_cat_sensor.strain_sub_reason[i] = 0U;
        g_BendNodes[i].LatestFaultCode = FAULT_CODE_NONE;
        g_BendNodes[i].LatestErrorCode = ERR_OK;
    }
    for (int i = 0; i < 2; i++) {
        g_WaveNodes[i].LatestFaultCode = FAULT_CODE_NONE;
        g_WaveNodes[i].LatestErrorCode = ERR_OK;
    }
    for (int i = 0; i < MAX_WAVE_NODES; i++) {
        g_WaveNodes[i].LatestFaultCode = FAULT_CODE_NONE;
        g_WaveNodes[i].LatestErrorCode = ERR_OK;
    }
}

/* ============================================================================
 * 2. 错误码与故障码等级查询及映射
 * ============================================================================ */
Fault_Level_t FaultError_GetErrorLevel(uint16_t error_code)
{
    switch (error_code) {
        case ERR_OK:
            return FAULT_LEVEL_INFO;

        /* WARN 级别 */
        case ERR_TIMEOUT_CFG:
        case ERR_CALIB_DATA_INVALID:
        case ERR_MOTOR_TEMP_WARN:
        case ERR_STRAIN_SATURATE:
        case ERR_FORCE_LIMIT_LATCH:
        case ERR_TEMP_SENSOR_ERR:
        case ERR_TACTILE_CH_ERR:
        case ERR_FAN_NO_SPEED:
        case ERR_CMD_TIMEOUT:
        case ERR_CRC_CHECK_FAIL:
        case ERR_FRAME_PARSE_ERR:
        case ERR_OTA_BOOT_ROLLBACK:
        case ERR_ESD_SURGE_DETECT:
            return FAULT_LEVEL_WARN;

        /* FAULT 级别 */
        case ERR_INVALID_ARG:
        case ERR_JOINT_OUT_LIMIT:
        case ERR_TORQUE_LIMIT:
        case ERR_MODE_CONFLICT:
        case ERR_NOT_IN_OTA_MODE:
        case ERR_RESET_FAIL:
        case ERR_MOTOR_ENABLE_FAIL:
        case ERR_HALL_DISCONNECT:
        case ERR_STRAIN_DISCONNECT:
        case ERR_TENSION_SENSOR_ERR:
        case ERR_COOLING_SYS_FAULT:
        case ERR_OTA_HW_MISMATCH:
        case ERR_OTA_CRC_FAIL:
        case ERR_OTA_NOT_ALLOW:
        case ERR_FLASH_READ_WRITE:
        case ERR_DEBUG_NO_PERMISSION:
            return FAULT_LEVEL_FAULT;

        /* FATAL 级别 */
        case ERR_DEVICE_LOCKED:
        case ERR_HW_EMERGENCY_STOP:
        case ERR_MOTOR_OVER_CURRENT:
        case ERR_MOTOR_TEMP_OVER:
        case ERR_MOTOR_DRIVER_FAULT:
        case ERR_CAN_BUS_OFF:
        case ERR_OTA_FLASH_WRITE:
        case ERR_SYS_UNKNOWN:
        default:
            return FAULT_LEVEL_FATAL;
    }
}

Fault_Level_t FaultError_GetFaultLevel(uint16_t fault_code)
{
    switch (fault_code) {
        case FAULT_CODE_NONE:
            return FAULT_LEVEL_INFO;

        /* 三级告警 -> WARN (P1非严重故障，按FRSAF005退回位置控制放行手部行动) */
        case FAULT_PACKET_CRC_ERR:
        case FAULT_MOTOR_TEMP_WARN:
        case FAULT_STRAIN_OPEN_SHORT:
            return FAULT_LEVEL_WARN;

        /* 二级一般 (P1) -> FAULT */
        case FAULT_HALL_ZERO_OFFSET:
        case FAULT_STRAIN_ZERO_DRIFT:
        case FAULT_CAN_COMM_TIMEOUT:
        case FAULT_BUS_VOLTAGE_ABNORMAL:
        case FAULT_CALIB_CRC_INVALID:
        case FAULT_NVM_RW_FAIL:
        case FAULT_SYS_ABNORMAL_RESET:
            return FAULT_LEVEL_FAULT;

        /* 一级严重 (P0) -> FATAL */
        case FAULT_HALL_OPEN_CIRCUIT:
        case FAULT_MOTOR_TEMP_DERATE:
        case FAULT_MOTOR_TEMP_CUTOFF:
        case FAULT_JOINT_POS_OVERLIMIT:
        case FAULT_MOTOR_STALL_OVERLOAD:
        case FAULT_OTA_ABORT_FAIL:
        default:
            return FAULT_LEVEL_FATAL;
    }
}

uint16_t FaultError_MapFaultToError(uint16_t fault_code)
{
    switch (fault_code) {
        case FAULT_CODE_NONE:           return ERR_OK;
        case FAULT_HALL_OPEN_CIRCUIT:   return ERR_HALL_DISCONNECT;
        case FAULT_HALL_ZERO_OFFSET:    return ERR_CALIB_DATA_INVALID;
        case FAULT_STRAIN_OPEN_SHORT:   return ERR_STRAIN_DISCONNECT;
        case FAULT_STRAIN_ZERO_DRIFT:   return ERR_CALIB_DATA_INVALID;
        case FAULT_CAN_COMM_TIMEOUT:    return ERR_CMD_TIMEOUT;
        case FAULT_PACKET_CRC_ERR:      return ERR_CRC_CHECK_FAIL;
        case FAULT_MOTOR_TEMP_WARN:     return ERR_MOTOR_TEMP_WARN;
        case FAULT_MOTOR_TEMP_DERATE:   return ERR_MOTOR_TEMP_OVER;
        case FAULT_MOTOR_TEMP_CUTOFF:   return ERR_MOTOR_TEMP_OVER;
        case FAULT_BUS_VOLTAGE_ABNORMAL:return ERR_ESD_SURGE_DETECT;
        case FAULT_JOINT_POS_OVERLIMIT: return ERR_JOINT_OUT_LIMIT;
        case FAULT_MOTOR_STALL_OVERLOAD:return ERR_MOTOR_OVER_CURRENT;
        case FAULT_CALIB_CRC_INVALID:   return ERR_CALIB_DATA_INVALID;
        case FAULT_NVM_RW_FAIL:         return ERR_FLASH_READ_WRITE;
        case FAULT_OTA_ABORT_FAIL:      return ERR_OTA_BOOT_ROLLBACK;
        case FAULT_SYS_ABNORMAL_RESET:  return ERR_SYS_UNKNOWN;
        default:                        return ERR_SYS_UNKNOWN;
    }
}

static uint16_t MapErrorToFault(uint16_t error_code)
{
    switch (error_code) {
        case ERR_JOINT_OUT_LIMIT:       return FAULT_JOINT_POS_OVERLIMIT;
        case ERR_MOTOR_OVER_CURRENT:    return FAULT_MOTOR_STALL_OVERLOAD;
        case ERR_MOTOR_TEMP_OVER:       return FAULT_MOTOR_TEMP_CUTOFF;
        case ERR_MOTOR_TEMP_WARN:       return FAULT_MOTOR_TEMP_WARN;
        case ERR_HALL_DISCONNECT:       return FAULT_HALL_OPEN_CIRCUIT;
        case ERR_STRAIN_DISCONNECT:     return FAULT_STRAIN_OPEN_SHORT;
        case ERR_STRAIN_SATURATE:       return FAULT_STRAIN_OPEN_SHORT;
        case ERR_CAN_BUS_OFF:           return FAULT_CAN_COMM_TIMEOUT;
        case ERR_CMD_TIMEOUT:           return FAULT_CAN_COMM_TIMEOUT;
        case ERR_CRC_CHECK_FAIL:        return FAULT_PACKET_CRC_ERR;
        case ERR_CALIB_DATA_INVALID:    return FAULT_CALIB_CRC_INVALID;
        case ERR_FLASH_READ_WRITE:      return FAULT_NVM_RW_FAIL;
        case ERR_ESD_SURGE_DETECT:      return FAULT_BUS_VOLTAGE_ABNORMAL;
        case ERR_OTA_CRC_FAIL:
        case ERR_OTA_FLASH_WRITE:
        case ERR_OTA_BOOT_ROLLBACK:     return FAULT_OTA_ABORT_FAIL;
        default:                        return FAULT_CODE_NONE;
    }
}

/* ============================================================================
 * 3. 更新各个大类的独立结构体
 * ============================================================================ */
static void Update_ErrorCategoryStruct(uint16_t error_code, uint8_t joint_ch_id, uint8_t set_flag)
{
    uint8_t bit_mask = (joint_ch_id >= 1 && joint_ch_id <= 5) ? (uint8_t)(1U << (joint_ch_id - 1)) : 0x01U;
    uint8_t cat = (uint8_t)((error_code >> 8) & 0xFFU);

    switch (cat) {
        case 0x01: /* 0x01XX 通用参数类 */
            if (error_code == ERR_INVALID_ARG)        g_FaultErrMgr.err_cat_param.invalid_arg = set_flag;
            if (error_code == ERR_JOINT_OUT_LIMIT) {
                if (set_flag) g_FaultErrMgr.err_cat_param.joint_out_limit |= bit_mask;
                else          g_FaultErrMgr.err_cat_param.joint_out_limit &= (uint8_t)~bit_mask;
            }
            if (error_code == ERR_TORQUE_LIMIT)       g_FaultErrMgr.err_cat_param.torque_limit = set_flag;
            if (error_code == ERR_TIMEOUT_CFG)        g_FaultErrMgr.err_cat_param.timeout_cfg = set_flag;
            if (error_code == ERR_CALIB_DATA_INVALID) g_FaultErrMgr.err_cat_param.calib_data_invalid = set_flag;
            if (set_flag) {
                g_FaultErrMgr.err_cat_param.last_joint_id = joint_ch_id;
                g_FaultErrMgr.err_cat_param.active_code = error_code;
            } else if (!g_FaultErrMgr.err_cat_param.invalid_arg &&
                       !g_FaultErrMgr.err_cat_param.joint_out_limit &&
                       !g_FaultErrMgr.err_cat_param.torque_limit &&
                       !g_FaultErrMgr.err_cat_param.timeout_cfg &&
                       !g_FaultErrMgr.err_cat_param.calib_data_invalid) {
                g_FaultErrMgr.err_cat_param.active_code = ERR_OK;
            }
            break;

        case 0x02: /* 0x02XX 模式与状态类 */
            if (error_code == ERR_MODE_CONFLICT)      g_FaultErrMgr.err_cat_mode.mode_conflict = set_flag;
            if (error_code == ERR_DEVICE_LOCKED)      g_FaultErrMgr.err_cat_mode.device_locked = set_flag;
            if (error_code == ERR_HW_EMERGENCY_STOP)  g_FaultErrMgr.err_cat_mode.hw_emergency_stop = set_flag;
            if (error_code == ERR_NOT_IN_OTA_MODE)    g_FaultErrMgr.err_cat_mode.not_in_ota_mode = set_flag;
            if (error_code == ERR_RESET_FAIL)         g_FaultErrMgr.err_cat_mode.reset_fail = set_flag;
            if (set_flag) {
                g_FaultErrMgr.err_cat_mode.active_code = error_code;
            } else if (!g_FaultErrMgr.err_cat_mode.mode_conflict &&
                       !g_FaultErrMgr.err_cat_mode.device_locked &&
                       !g_FaultErrMgr.err_cat_mode.hw_emergency_stop &&
                       !g_FaultErrMgr.err_cat_mode.not_in_ota_mode &&
                       !g_FaultErrMgr.err_cat_mode.reset_fail) {
                g_FaultErrMgr.err_cat_mode.active_code = ERR_OK;
            }
            break;

        case 0x03: /* 0x03XX 电机硬件故障类 */
            if (error_code == ERR_MOTOR_OVER_CURRENT) {
                if (set_flag) g_FaultErrMgr.err_cat_motor.motor_over_current |= bit_mask;
                else          g_FaultErrMgr.err_cat_motor.motor_over_current &= (uint8_t)~bit_mask;
            }
            if (error_code == ERR_MOTOR_TEMP_OVER)    g_FaultErrMgr.err_cat_motor.motor_temp_over = set_flag;
            if (error_code == ERR_MOTOR_TEMP_WARN)    g_FaultErrMgr.err_cat_motor.motor_temp_warn = set_flag;
            if (error_code == ERR_MOTOR_DRIVER_FAULT) g_FaultErrMgr.err_cat_motor.motor_driver_fault = set_flag;
            if (error_code == ERR_MOTOR_ENABLE_FAIL)  g_FaultErrMgr.err_cat_motor.motor_enable_fail = set_flag;
            if (set_flag) {
                g_FaultErrMgr.err_cat_motor.last_joint_id = joint_ch_id;
                g_FaultErrMgr.err_cat_motor.active_code = error_code;
            } else if (!g_FaultErrMgr.err_cat_motor.motor_over_current &&
                       !g_FaultErrMgr.err_cat_motor.motor_temp_over &&
                       !g_FaultErrMgr.err_cat_motor.motor_temp_warn &&
                       !g_FaultErrMgr.err_cat_motor.motor_driver_fault &&
                       !g_FaultErrMgr.err_cat_motor.motor_enable_fail) {
                g_FaultErrMgr.err_cat_motor.active_code = ERR_OK;
            }
            break;

        case 0x04: /* 0x04XX 传感器故障类 */
            if (error_code == ERR_HALL_DISCONNECT) {
                if (set_flag) g_FaultErrMgr.err_cat_sensor.hall_disconnect |= bit_mask;
                else          g_FaultErrMgr.err_cat_sensor.hall_disconnect &= (uint8_t)~bit_mask;
            }
            if (error_code == ERR_STRAIN_DISCONNECT)  g_FaultErrMgr.err_cat_sensor.strain_disconnect = set_flag;
            if (error_code == ERR_STRAIN_SATURATE)    g_FaultErrMgr.err_cat_sensor.strain_saturate = set_flag;
            if (error_code == ERR_TEMP_SENSOR_ERR)    g_FaultErrMgr.err_cat_sensor.temp_sensor_err = set_flag;
            if (error_code == ERR_TACTILE_CH_ERR)     g_FaultErrMgr.err_cat_sensor.tactile_ch_err = set_flag;
            if (error_code == ERR_TENSION_SENSOR_ERR) g_FaultErrMgr.err_cat_sensor.tension_sensor_err = set_flag;
            if (set_flag) {
                g_FaultErrMgr.err_cat_sensor.last_joint_id = joint_ch_id;
                g_FaultErrMgr.err_cat_sensor.active_code = error_code;
            } else if (!g_FaultErrMgr.err_cat_sensor.hall_disconnect &&
                       !g_FaultErrMgr.err_cat_sensor.strain_disconnect &&
                       !g_FaultErrMgr.err_cat_sensor.strain_saturate &&
                       !g_FaultErrMgr.err_cat_sensor.temp_sensor_err &&
                       !g_FaultErrMgr.err_cat_sensor.tactile_ch_err &&
                       !g_FaultErrMgr.err_cat_sensor.tension_sensor_err) {
                g_FaultErrMgr.err_cat_sensor.active_code = ERR_OK;
            }
            break;

        case 0x05: /* 0x05XX 散热系统故障类 */
            if (error_code == ERR_FAN_NO_SPEED)       g_FaultErrMgr.err_cat_cooling.fan_no_speed = set_flag;
            if (error_code == ERR_COOLING_SYS_FAULT)  g_FaultErrMgr.err_cat_cooling.cooling_sys_fault = set_flag;
            g_FaultErrMgr.err_cat_cooling.active_code = set_flag ? error_code : ERR_OK;
            break;

        case 0x06: /* 0x06XX 通信故障类 */
            if (error_code == ERR_CAN_BUS_OFF)        g_FaultErrMgr.err_cat_comm.can_bus_off = set_flag;
            if (error_code == ERR_CMD_TIMEOUT)        g_FaultErrMgr.err_cat_comm.cmd_timeout = set_flag;
            if (error_code == ERR_CRC_CHECK_FAIL)     g_FaultErrMgr.err_cat_comm.crc_check_fail = set_flag;
            if (error_code == ERR_FRAME_PARSE_ERR)    g_FaultErrMgr.err_cat_comm.frame_parse_err = set_flag;
            if (set_flag) {
                g_FaultErrMgr.err_cat_comm.last_node_id = joint_ch_id;
                g_FaultErrMgr.err_cat_comm.active_code = error_code;
            } else if (!g_FaultErrMgr.err_cat_comm.can_bus_off &&
                       !g_FaultErrMgr.err_cat_comm.cmd_timeout &&
                       !g_FaultErrMgr.err_cat_comm.crc_check_fail &&
                       !g_FaultErrMgr.err_cat_comm.frame_parse_err) {
                g_FaultErrMgr.err_cat_comm.active_code = ERR_OK;
            }
            break;

        case 0x07: /* 0x07XX OTA升级相关类 */
            if (error_code == ERR_OTA_HW_MISMATCH)    g_FaultErrMgr.err_cat_ota.ota_hw_mismatch = set_flag;
            if (error_code == ERR_OTA_CRC_FAIL)       g_FaultErrMgr.err_cat_ota.ota_crc_fail = set_flag;
            if (error_code == ERR_OTA_FLASH_WRITE)    g_FaultErrMgr.err_cat_ota.ota_flash_write = set_flag;
            if (error_code == ERR_OTA_BOOT_ROLLBACK)  g_FaultErrMgr.err_cat_ota.ota_boot_rollback = set_flag;
            if (error_code == ERR_OTA_NOT_ALLOW)      g_FaultErrMgr.err_cat_ota.ota_not_allow = set_flag;
            g_FaultErrMgr.err_cat_ota.active_code = set_flag ? error_code : ERR_OK;
            break;

        case 0x08: /* 0x08XX 存储与系统故障类 */
            if (error_code == ERR_FLASH_READ_WRITE)   g_FaultErrMgr.err_cat_storage.flash_read_write = set_flag;
            if (error_code == ERR_ESD_SURGE_DETECT)   g_FaultErrMgr.err_cat_storage.esd_surge_detect = set_flag;
            if (error_code == ERR_SYS_UNKNOWN)        g_FaultErrMgr.err_cat_storage.sys_unknown = set_flag;
            g_FaultErrMgr.err_cat_storage.active_code = set_flag ? error_code : ERR_OK;
            break;

        case 0x09: /* 0x09XX 调试权限类 */
            if (error_code == ERR_DEBUG_NO_PERMISSION) g_FaultErrMgr.err_cat_debug.debug_no_permission = set_flag;
            g_FaultErrMgr.err_cat_debug.active_code = set_flag ? error_code : ERR_OK;
            break;

        default:
            break;
    }
}

static void Update_FaultCategoryStruct(uint16_t fault_code, uint8_t joint_ch_id, uint8_t set_flag)
{
    uint8_t bit_mask;
    if (joint_ch_id >= 11U && joint_ch_id <= 32U) {
        uint8_t j_idx = (joint_ch_id / 10U) - 1U;
        bit_mask = (uint8_t)(1U << j_idx);
    } else if (joint_ch_id >= 1U && joint_ch_id <= 5U) {
        bit_mask = (uint8_t)(1U << (joint_ch_id - 1U));
    } else {
        bit_mask = 0x01U;
    }
    uint8_t cat = (uint8_t)((fault_code >> 8) & 0xFFU);

    switch (cat) {
        case 0x01: /* 0x01XX 传感器故障大类 */
            if (fault_code == FAULT_HALL_OPEN_CIRCUIT) {
                if (set_flag) g_FaultErrMgr.fault_cat_sensor.hall_open_circuit |= bit_mask;
                else          g_FaultErrMgr.fault_cat_sensor.hall_open_circuit &= (uint8_t)~bit_mask;
            }
            if (fault_code == FAULT_HALL_ZERO_OFFSET) {
                if (set_flag) g_FaultErrMgr.fault_cat_sensor.hall_zero_offset |= bit_mask;
                else          g_FaultErrMgr.fault_cat_sensor.hall_zero_offset &= (uint8_t)~bit_mask;
            }
            if (fault_code == FAULT_STRAIN_OPEN_SHORT) {
                if (set_flag) g_FaultErrMgr.fault_cat_sensor.strain_open_short |= bit_mask;
                else          g_FaultErrMgr.fault_cat_sensor.strain_open_short &= (uint8_t)~bit_mask;
            }
            if (fault_code == FAULT_STRAIN_ZERO_DRIFT) {
                if (set_flag) g_FaultErrMgr.fault_cat_sensor.strain_zero_drift |= bit_mask;
                else          g_FaultErrMgr.fault_cat_sensor.strain_zero_drift &= (uint8_t)~bit_mask;
            }
            if (set_flag) {
                g_FaultErrMgr.fault_cat_sensor.last_joint_id = joint_ch_id;
                g_FaultErrMgr.fault_cat_sensor.active_fault_code = fault_code;
            } else if (!g_FaultErrMgr.fault_cat_sensor.hall_open_circuit &&
                       !g_FaultErrMgr.fault_cat_sensor.hall_zero_offset &&
                       !g_FaultErrMgr.fault_cat_sensor.strain_open_short &&
                       !g_FaultErrMgr.fault_cat_sensor.strain_zero_drift) {
                g_FaultErrMgr.fault_cat_sensor.active_fault_code = FAULT_CODE_NONE;
            }
            break;

        case 0x02: /* 0x02XX 通信故障大类 */
            if (fault_code == FAULT_CAN_COMM_TIMEOUT) {
                if (set_flag) g_FaultErrMgr.fault_cat_comm.can_comm_timeout |= (uint8_t)(1U << (joint_ch_id & 0x07U));
                else          g_FaultErrMgr.fault_cat_comm.can_comm_timeout &= (uint8_t)~(1U << (joint_ch_id & 0x07U));
            }
            if (fault_code == FAULT_PACKET_CRC_ERR) {
                g_FaultErrMgr.fault_cat_comm.packet_crc_err = set_flag;
            }
            if (set_flag) {
                g_FaultErrMgr.fault_cat_comm.last_node_id = joint_ch_id;
                g_FaultErrMgr.fault_cat_comm.active_fault_code = fault_code;
            } else if (!g_FaultErrMgr.fault_cat_comm.can_comm_timeout &&
                       !g_FaultErrMgr.fault_cat_comm.packet_crc_err) {
                g_FaultErrMgr.fault_cat_comm.active_fault_code = FAULT_CODE_NONE;
            }
            break;

        case 0x03: /* 0x03XX 电机温控与电源大类 */
            if (fault_code == FAULT_MOTOR_TEMP_WARN) {
                if (set_flag) g_FaultErrMgr.fault_cat_thermal.motor_temp_warn |= bit_mask;
                else          g_FaultErrMgr.fault_cat_thermal.motor_temp_warn &= (uint8_t)~bit_mask;
            }
            if (fault_code == FAULT_MOTOR_TEMP_DERATE) {
                if (set_flag) g_FaultErrMgr.fault_cat_thermal.motor_temp_derate |= bit_mask;
                else          g_FaultErrMgr.fault_cat_thermal.motor_temp_derate &= (uint8_t)~bit_mask;
                g_FaultErrMgr.power_derate_active = (g_FaultErrMgr.fault_cat_thermal.motor_temp_derate != 0) ? 1U : 0U;
            }
            if (fault_code == FAULT_MOTOR_TEMP_CUTOFF) {
                if (set_flag) g_FaultErrMgr.fault_cat_thermal.motor_temp_cutoff |= bit_mask;
                else          g_FaultErrMgr.fault_cat_thermal.motor_temp_cutoff &= (uint8_t)~bit_mask;
            }
            if (fault_code == FAULT_BUS_VOLTAGE_ABNORMAL) {
                g_FaultErrMgr.fault_cat_thermal.bus_voltage_abnormal = set_flag;
            }
            if (set_flag) {
                g_FaultErrMgr.fault_cat_thermal.last_joint_id = joint_ch_id;
                g_FaultErrMgr.fault_cat_thermal.active_fault_code = fault_code;
            } else if (!g_FaultErrMgr.fault_cat_thermal.motor_temp_warn &&
                       !g_FaultErrMgr.fault_cat_thermal.motor_temp_derate &&
                       !g_FaultErrMgr.fault_cat_thermal.motor_temp_cutoff &&
                       !g_FaultErrMgr.fault_cat_thermal.bus_voltage_abnormal) {
                g_FaultErrMgr.fault_cat_thermal.active_fault_code = FAULT_CODE_NONE;
            }
            break;

        case 0x04: /* 0x04XX 运动超程与过载大类 */
            if (fault_code == FAULT_JOINT_POS_OVERLIMIT) {
                if (set_flag) g_FaultErrMgr.fault_cat_motion.joint_pos_overlimit |= bit_mask;
                else          g_FaultErrMgr.fault_cat_motion.joint_pos_overlimit &= (uint8_t)~bit_mask;
            }
            if (fault_code == FAULT_MOTOR_STALL_OVERLOAD) {
                if (set_flag) g_FaultErrMgr.fault_cat_motion.motor_stall_overload |= bit_mask;
                else          g_FaultErrMgr.fault_cat_motion.motor_stall_overload &= (uint8_t)~bit_mask;
            }
            if (set_flag) {
                g_FaultErrMgr.fault_cat_motion.last_joint_id = joint_ch_id;
                g_FaultErrMgr.fault_cat_motion.active_fault_code = fault_code;
            } else if (!g_FaultErrMgr.fault_cat_motion.joint_pos_overlimit &&
                       !g_FaultErrMgr.fault_cat_motion.motor_stall_overload) {
                g_FaultErrMgr.fault_cat_motion.active_fault_code = FAULT_CODE_NONE;
            }
            break;

        case 0x05: /* 0x05XX 参数与非易失存储大类 */
            if (fault_code == FAULT_CALIB_CRC_INVALID) g_FaultErrMgr.fault_cat_param.calib_crc_invalid = set_flag;
            if (fault_code == FAULT_NVM_RW_FAIL)       g_FaultErrMgr.fault_cat_param.nvm_rw_fail = set_flag;
            g_FaultErrMgr.fault_cat_param.active_fault_code = set_flag ? fault_code : FAULT_CODE_NONE;
            break;

        case 0x06: /* 0x06XX 固件升级与系统复位大类 */
            if (fault_code == FAULT_OTA_ABORT_FAIL)     g_FaultErrMgr.fault_cat_sys.ota_abort_fail = set_flag;
            if (fault_code == FAULT_SYS_ABNORMAL_RESET) g_FaultErrMgr.fault_cat_sys.sys_abnormal_reset = set_flag;
            g_FaultErrMgr.fault_cat_sys.active_fault_code = set_flag ? fault_code : FAULT_CODE_NONE;
            break;

        default:
            break;
    }
}

/* ============================================================================
 * 4. 快照采集、自动清除判定、优先级排序 (IR-12-003 / IR-12-004 / IR-12-005 / 3.14)
 * ============================================================================ */
static uint8_t Is_EntryAutoClearable(uint16_t error_code, uint16_t fault_code, Fault_Level_t level)
{
    /* IR-12-004: 告警 WARN 可自动清除 */
    if (level <= FAULT_LEVEL_WARN) {
        return 1U;
    }
    /* 3.14 表中明确规定条件恢复后自动清除的故障项：
     * - 0x0201 CAN总线通信超时 (总线通信连续稳定3s自动清除)
     * - 0x0202 报文CRC校验错误 (新正确报文覆盖告警状态)
     * - 0x0301 电机预警高温 (温度回落至安全区间自动消除)
     * - 0x0304 母线电压异常 (电压回归正常范围自动清除)
     * - 0x0401 关节正向超程限位 (反向退回安全区间后清除)
     */
    if (fault_code == FAULT_CAN_COMM_TIMEOUT ||
        fault_code == FAULT_PACKET_CRC_ERR ||
        fault_code == FAULT_MOTOR_TEMP_WARN ||
        fault_code == FAULT_BUS_VOLTAGE_ABNORMAL ||
        fault_code == FAULT_JOINT_POS_OVERLIMIT ||
        fault_code == FAULT_MOTOR_STALL_OVERLOAD ||
        error_code == ERR_MOTOR_OVER_CURRENT ||
        error_code == ERR_STRAIN_SATURATE ||
        error_code == ERR_JOINT_OUT_LIMIT) {
        return 1U;
    }
    return 0U;
}

static void Capture_WorkSnapshot(uint8_t joint_ch_id, Fault_Snapshot_Log_t *entry)
{
    entry->trigger_tick = HAL_GetTick();
    entry->clear_tick = 0U;

    if (joint_ch_id >= 11U && joint_ch_id <= 32U) {
        uint8_t idx = (joint_ch_id / 10U) - 1U;
        uint8_t ch  = joint_ch_id % 10U;
        entry->snap_angle   = g_sys_feedback.cur_p[idx];
        entry->snap_current = g_sys_feedback.cur_i[idx];
        entry->snap_strain  = (ch == 2U) ? g_BendNodes[idx].Strain2 : g_BendNodes[idx].Strain1;
        entry->snap_temp    = g_BendNodes[idx].Temperature;
    } else if (joint_ch_id >= 1U && joint_ch_id <= 3U) {
        uint8_t idx = joint_ch_id - 1U;
        entry->snap_angle   = g_sys_feedback.cur_p[idx];
        entry->snap_current = g_sys_feedback.cur_i[idx];
        entry->snap_strain  = g_BendNodes[idx].Strain1;
        entry->snap_temp    = g_BendNodes[idx].Temperature;
    } else if (joint_ch_id == 4U || joint_ch_id == 5U) {
        uint8_t idx = joint_ch_id - 4U;
        entry->snap_angle   = g_WaveNodes[idx].Angle;
        entry->snap_current = 0;
        entry->snap_strain  = 0;
        entry->snap_temp    = g_WaveNodes[idx].Temperature;
    } else {
        /* 整机级故障：采集当前最高温度与 J1 基准状态 */
        uint16_t max_temp = 0U;
        for (int i = 0; i < 3; i++) {
            if (g_BendNodes[i].Temperature > max_temp) max_temp = g_BendNodes[i].Temperature;
        }
        for (int i = 0; i < 2; i++) {
            if (g_WaveNodes[i].Temperature > max_temp) max_temp = g_WaveNodes[i].Temperature;
        }
        entry->snap_angle   = g_sys_feedback.cur_p[0];
        entry->snap_current = g_sys_feedback.cur_i[0];
        entry->snap_strain  = g_BendNodes[0].Strain1;
        entry->snap_temp    = max_temp;
    }
}

static void Record_HistoryLog(const Fault_Snapshot_Log_t *entry)
{
    /* 3.14.4: 日志逐条独立存储 */
    uint16_t idx = g_FaultErrMgr.history_write_idx;
    g_FaultErrMgr.history_log[idx] = *entry;
    g_FaultErrMgr.history_write_idx = (uint16_t)((idx + 1U) % FAULT_HISTORY_LOG_MAX);
    if (g_FaultErrMgr.history_total_count < FAULT_HISTORY_LOG_MAX) {
        g_FaultErrMgr.history_total_count++;
    }
}

static void Refresh_TopPriorityAndSort(void)
{
    /* 按 fault_level 从高到低排序 active_list (FATAL > FAULT > WARN > INFO) */
    uint8_t n = g_FaultErrMgr.active_count;
    for (uint8_t i = 0; i < n; i++) {
        for (uint8_t j = (uint8_t)(i + 1U); j < n; j++) {
            if (g_FaultErrMgr.active_list[j].fault_level > g_FaultErrMgr.active_list[i].fault_level) {
                Fault_Snapshot_Log_t tmp = g_FaultErrMgr.active_list[i];
                g_FaultErrMgr.active_list[i] = g_FaultErrMgr.active_list[j];
                g_FaultErrMgr.active_list[j] = tmp;
            }
        }
    }

    if (n > 0U) {
        g_FaultErrMgr.top_error_code  = g_FaultErrMgr.active_list[0].error_code;
        g_FaultErrMgr.top_fault_code  = g_FaultErrMgr.active_list[0].fault_code;
        g_FaultErrMgr.top_fault_level = g_FaultErrMgr.active_list[0].fault_level;
        g_FaultErrMgr.top_joint_id    = g_FaultErrMgr.active_list[0].joint_ch_id;

        /* 若最高致命等级达到 FATAL (一级严重 P0)，立即置位电机输出锁止标志 */
        if (g_FaultErrMgr.top_fault_level >= FAULT_LEVEL_FATAL) {
            g_FaultErrMgr.motor_output_locked = 1U;
            g_FaultErrMgr.err_cat_mode.device_locked = 1U;
        }
    } else {
        g_FaultErrMgr.top_error_code  = ERR_OK;
        g_FaultErrMgr.top_fault_code  = FAULT_CODE_NONE;
        g_FaultErrMgr.top_fault_level = FAULT_LEVEL_INFO;
        g_FaultErrMgr.top_joint_id    = 0U;
        g_FaultErrMgr.motor_output_locked = 0U;
        g_FaultErrMgr.err_cat_mode.device_locked = 0U;
    }
}

/* ============================================================================
 * 5. 错误码 / 故障码触发上报与清除实现
 * ============================================================================ */
void FaultError_ReportError(uint16_t error_code, uint8_t joint_ch_id, uint8_t send_can_now)
{
    if (error_code == ERR_OK || error_code == ERR_COOLING_SYS_FAULT || error_code == ERR_FAN_NO_SPEED) {
        return;
    }

    Fault_Level_t level = FaultError_GetErrorLevel(error_code);
    uint16_t mapped_fault = MapErrorToFault(error_code);

    /* 1. 更新对应错误大类与映射故障大类结构体 */
    Update_ErrorCategoryStruct(error_code, joint_ch_id, 1U);
    if (mapped_fault != FAULT_CODE_NONE) {
        Update_FaultCategoryStruct(mapped_fault, joint_ch_id, 1U);
    }

    /* 2. 检查是否已在并发激活列表中 (去重) */
    for (uint8_t i = 0; i < g_FaultErrMgr.active_count; i++) {
        if (g_FaultErrMgr.active_list[i].error_code == error_code &&
            g_FaultErrMgr.active_list[i].joint_ch_id == joint_ch_id) {
            if (send_can_now) {
                CAN_Send_Error_Code(joint_ch_id, error_code, (uint8_t)level);
            }
            return;
        }
    }

    /* 3. 新增激活记录并采集工况快照 (IR-12-005: 发生 FAULT/FATAL 写入故障快照) */
    Fault_Snapshot_Log_t new_entry;
    memset(&new_entry, 0, sizeof(new_entry));
    new_entry.error_code     = error_code;
    new_entry.fault_code     = mapped_fault;
    new_entry.fault_level    = (uint8_t)level;
    new_entry.joint_ch_id    = joint_ch_id;
    new_entry.is_cleared     = 0U;
    new_entry.auto_clearable = Is_EntryAutoClearable(error_code, mapped_fault, level);
    Capture_WorkSnapshot(joint_ch_id, &new_entry);

    if (g_FaultErrMgr.active_count < FAULT_ACTIVE_LIST_MAX) {
        g_FaultErrMgr.active_list[g_FaultErrMgr.active_count++] = new_entry;
    } else {
        /* 列表满时覆盖最低优先级项 */
        g_FaultErrMgr.active_list[FAULT_ACTIVE_LIST_MAX - 1U] = new_entry;
    }

    if (level >= FAULT_LEVEL_FAULT || error_code == ERR_ESD_SURGE_DETECT) {
        Record_HistoryLog(&new_entry);
    }

    Refresh_TopPriorityAndSort();

    /* 4. 实时 CAN FD 链路推送 */
    if (send_can_now) {
        CAN_Send_Error_Code(joint_ch_id, error_code, (uint8_t)level);
    }
}

void FaultError_ReportFault(uint16_t fault_code, uint8_t joint_ch_id, uint8_t send_can_now)
{
    if (fault_code == FAULT_CODE_NONE) {
        return;
    }

    Fault_Level_t level = FaultError_GetFaultLevel(fault_code);
    uint16_t mapped_err = FaultError_MapFaultToError(fault_code);

    /* 1. 更新对应故障大类与错误大类结构体 */
    Update_FaultCategoryStruct(fault_code, joint_ch_id, 1U);
    if (mapped_err != ERR_OK) {
        Update_ErrorCategoryStruct(mapped_err, joint_ch_id, 1U);
    }

    /* 2. 检查是否已在激活列表中 */
    for (uint8_t i = 0; i < g_FaultErrMgr.active_count; i++) {
        if (g_FaultErrMgr.active_list[i].fault_code == fault_code &&
            g_FaultErrMgr.active_list[i].joint_ch_id == joint_ch_id) {
            if (send_can_now) {
                CAN_Send_Fault_Code(joint_ch_id, fault_code, (uint8_t)level);
            }
            return;
        }
    }

    /* 3. 生成故障快照并写入本地历史日志 (3.14.4 / 3.14.5) */
    Fault_Snapshot_Log_t new_entry;
    memset(&new_entry, 0, sizeof(new_entry));
    new_entry.error_code     = mapped_err;
    new_entry.fault_code     = fault_code;
    new_entry.fault_level    = (uint8_t)level;
    new_entry.joint_ch_id    = joint_ch_id;
    new_entry.is_cleared     = 0U;
    new_entry.auto_clearable = Is_EntryAutoClearable(mapped_err, fault_code, level);
    Capture_WorkSnapshot(joint_ch_id, &new_entry);

    if (g_FaultErrMgr.active_count < FAULT_ACTIVE_LIST_MAX) {
        g_FaultErrMgr.active_list[g_FaultErrMgr.active_count++] = new_entry;
    } else {
        g_FaultErrMgr.active_list[FAULT_ACTIVE_LIST_MAX - 1U] = new_entry;
    }

    Record_HistoryLog(&new_entry);
    Refresh_TopPriorityAndSort();

    /* 4. 故障触发瞬间通过 CAN 总线主动推送故障帧 */
    if (send_can_now) {
        CAN_Send_Fault_Code(joint_ch_id, fault_code, (uint8_t)level);
    }
}

void FaultError_AutoClearIfRecovered(uint16_t error_code, uint16_t fault_code, uint8_t joint_ch_id)
{
    uint8_t changed = 0U;
    uint32_t now_tick = HAL_GetTick();

    for (uint8_t i = 0; i < g_FaultErrMgr.active_count; ) {
        Fault_Snapshot_Log_t *item = &g_FaultErrMgr.active_list[i];
        uint8_t match_err   = (error_code != 0U && (error_code == 0xFFFFU || item->error_code == error_code));
        uint8_t match_fault = (fault_code != 0U && (fault_code == 0xFFFFU || item->fault_code == fault_code));
        uint8_t match_joint = (joint_ch_id == 0U || item->joint_ch_id == joint_ch_id);

        if ((match_err || match_fault) && match_joint && (item->auto_clearable || error_code == ERR_STRAIN_SATURATE || fault_code == 0xFFFFU || error_code == 0xFFFFU)) {
            /* 记录清除时间到历史日志 (3.14.5) */
            for (uint16_t h = 0; h < g_FaultErrMgr.history_total_count; h++) {
                if (g_FaultErrMgr.history_log[h].trigger_tick == item->trigger_tick &&
                    g_FaultErrMgr.history_log[h].error_code == item->error_code &&
                    g_FaultErrMgr.history_log[h].is_cleared == 0U) {
                    g_FaultErrMgr.history_log[h].is_cleared = 1U;
                    g_FaultErrMgr.history_log[h].clear_tick = now_tick;
                }
            }

            Update_ErrorCategoryStruct(item->error_code, item->joint_ch_id, 0U);
            Update_FaultCategoryStruct(item->fault_code, item->joint_ch_id, 0U);

            /* 从激活表中移除 */
            for (uint8_t k = i; k + 1U < g_FaultErrMgr.active_count; k++) {
                g_FaultErrMgr.active_list[k] = g_FaultErrMgr.active_list[k + 1U];
            }
            g_FaultErrMgr.active_count--;
            changed = 1U;
        } else {
            i++;
        }
    }

    if (changed) {
        Refresh_TopPriorityAndSort();
    }
}

uint16_t FaultError_ManualReset(uint8_t fault_source_present)
{
    /* IR-12-004: 必须调用复位接口，且故障源已经消失，FAULT/FATAL 故障才可清除；
     * 若故障源未消除，上报 0x0205 ERR_RESET_FAIL
     */
    if (fault_source_present) {
        FaultError_ReportError(ERR_RESET_FAIL, 0U, 1U);
        return ERR_RESET_FAIL;
    }

    uint32_t now_tick = HAL_GetTick();
    for (uint16_t h = 0; h < g_FaultErrMgr.history_total_count; h++) {
        if (g_FaultErrMgr.history_log[h].is_cleared == 0U) {
            g_FaultErrMgr.history_log[h].is_cleared = 1U;
            g_FaultErrMgr.history_log[h].clear_tick = now_tick;
        }
    }

    /* 清空所有大类激活状态与激活列表，但保留历史故障快照日志 (3.14.4) */
    memset(&g_FaultErrMgr.err_cat_param,   0, sizeof(ErrCat_01_Param_t));
    memset(&g_FaultErrMgr.err_cat_mode,    0, sizeof(ErrCat_02_ModeState_t));
    memset(&g_FaultErrMgr.err_cat_motor,   0, sizeof(ErrCat_03_MotorHw_t));
    memset(&g_FaultErrMgr.err_cat_sensor,  0, sizeof(ErrCat_04_Sensor_t));
    memset(&g_FaultErrMgr.err_cat_cooling, 0, sizeof(ErrCat_05_Cooling_t));
    memset(&g_FaultErrMgr.err_cat_comm,    0, sizeof(ErrCat_06_Comm_t));
    memset(&g_FaultErrMgr.err_cat_ota,     0, sizeof(ErrCat_07_Ota_t));
    memset(&g_FaultErrMgr.err_cat_storage, 0, sizeof(ErrCat_08_StorageSys_t));
    memset(&g_FaultErrMgr.err_cat_debug,   0, sizeof(ErrCat_09_DebugPerm_t));

    memset(&g_FaultErrMgr.fault_cat_sensor,  0, sizeof(FaultCat_01_Sensor_t));
    for (int i = 0; i < 5; i++) {
        g_FaultErrMgr.fault_cat_sensor.hall_data_valid[i] = 1U;
    }
    for (int i = 0; i < 3; i++) {
        g_FaultErrMgr.fault_cat_sensor.strain_data_valid[i] = 1U;
        g_FaultErrMgr.fault_cat_sensor.strain_sub_reason[i] = 0U;
        g_BendNodes[i].LatestFaultCode = FAULT_CODE_NONE;
        g_BendNodes[i].LatestErrorCode = ERR_OK;
    }
    for (int i = 0; i < 2; i++) {
        g_WaveNodes[i].LatestFaultCode = FAULT_CODE_NONE;
        g_WaveNodes[i].LatestErrorCode = ERR_OK;
    }
    memset(&g_FaultErrMgr.fault_cat_comm,    0, sizeof(FaultCat_02_Comm_t));
    memset(&g_FaultErrMgr.fault_cat_thermal, 0, sizeof(FaultCat_03_ThermalPower_t));
    memset(&g_FaultErrMgr.fault_cat_motion,  0, sizeof(FaultCat_04_MotionOverload_t));
    memset(&g_FaultErrMgr.fault_cat_param,   0, sizeof(FaultCat_05_ParamStorage_t));
    memset(&g_FaultErrMgr.fault_cat_sys,     0, sizeof(FaultCat_06_SystemOta_t));

    memset(g_FaultErrMgr.active_list, 0, sizeof(g_FaultErrMgr.active_list));
    g_FaultErrMgr.active_count = 0U;
    g_FaultErrMgr.power_derate_active = 0U;

    Refresh_TopPriorityAndSort();
    return ERR_OK;
}

/* ============================================================================
 * 6. CAN FD 接收下位机故障码/错误码报文解析及帧构造
 * ============================================================================ */
void FaultError_OnCanRxMsg(uint8_t node_id, uint8_t msg_type, const uint8_t *rx_data, uint8_t rx_len)
{
    if (rx_data == NULL || rx_len < 2U) {
        FaultError_ReportError(ERR_FRAME_PARSE_ERR, node_id, 0U);
        return;
    }

    /* 解析 IR-12-002 通用头: Byte0~1 = code (小端), Byte2 = fault_level, Byte3 = joint_ch_id, Byte6 = sub_reason */
    uint16_t code = (uint16_t)rx_data[0] | ((uint16_t)rx_data[1] << 8);
    uint8_t joint_id = (rx_len >= 4U && rx_data[3] != 0U) ? rx_data[3] : node_id;
    uint8_t sub_reason = (rx_len >= 7U) ? rx_data[6] : 0U;

    if (msg_type == MSG_TYPE_FAULT_CODE) {
        if (code == FAULT_CODE_NONE) {
            /* 下位机上报 0x0000 空故障码 (如零点标定校验通过或采样自愈后上报正常)，清除该节点霍尔、应变片与可自愈故障 */
            FaultError_ClearHallFaultOnZeroing(joint_id);
            if (joint_id >= 1U && joint_id <= 3U) {
                g_BendNodes[joint_id - 1U].LatestFaultCode = FAULT_CODE_NONE;
                g_FaultErrMgr.fault_cat_sensor.strain_sub_reason[joint_id - 1U] = 0U;
                g_FaultErrMgr.fault_cat_sensor.strain_data_valid[joint_id - 1U] = 1U;

                Update_FaultCategoryStruct(FAULT_STRAIN_OPEN_SHORT, joint_id, 0U);
                Update_FaultCategoryStruct(FAULT_STRAIN_ZERO_DRIFT, joint_id, 0U);
                Update_ErrorCategoryStruct(ERR_STRAIN_DISCONNECT, joint_id, 0U);
                Update_ErrorCategoryStruct(ERR_STRAIN_SATURATE, joint_id, 0U);
            } else if (joint_id >= 4U && joint_id <= 5U) {
                g_WaveNodes[joint_id - 4U].LatestFaultCode = FAULT_CODE_NONE;
                g_WaveNodes[joint_id - 4U].LatestErrorCode = ERR_OK;
            }
            FaultError_AutoClearIfRecovered(0U, 0xFFFFU, joint_id);
        } else {
            if (joint_id >= 1U && joint_id <= 5U) {
                if (code == FAULT_HALL_OPEN_CIRCUIT) {
                    g_FaultErrMgr.fault_cat_sensor.hall_sub_reason[joint_id - 1U] |=
                        (sub_reason != 0U) ? sub_reason : HALL_SUB_FAULT_DISCONNECT;
                    g_FaultErrMgr.fault_cat_sensor.hall_data_valid[joint_id - 1U] = 0U;
                } else if (code == FAULT_HALL_ZERO_OFFSET) {
                    g_FaultErrMgr.fault_cat_sensor.hall_sub_reason[joint_id - 1U] |= HALL_SUB_FAULT_ZERO_OFFSET;
                }
            }
            if (joint_id >= 1U && joint_id <= 3U) {
                if (code == FAULT_STRAIN_OPEN_SHORT) {
                    g_FaultErrMgr.fault_cat_sensor.strain_sub_reason[joint_id - 1U] |=
                        (sub_reason != 0U) ? sub_reason : 0x01U;
                    g_FaultErrMgr.fault_cat_sensor.strain_data_valid[joint_id - 1U] = 0U;
                } else if (code == FAULT_STRAIN_ZERO_DRIFT) {
                    g_FaultErrMgr.fault_cat_sensor.strain_sub_reason[joint_id - 1U] |=
                        (sub_reason != 0U) ? sub_reason : 0x04U;
                }
            }
            /* 方案 B 解耦：应变片故障由 FaultError_CheckStrainSensors 统一细化到具体通道 (11~32) 上报，
             * 严禁在此处将整个关节 (joint_id = 1~3) 重复登记到 active_list 中，防止出现 J2 与 J21 同时显示的重复项 */
            if (code != FAULT_STRAIN_OPEN_SHORT && code != FAULT_STRAIN_ZERO_DRIFT) {
                FaultError_ReportFault(code, joint_id, 0U);
            }
        }
    } else if (msg_type == MSG_TYPE_ERROR_CODE) {
        if (code == ERR_OK) {
            FaultError_ClearHallFaultOnZeroing(joint_id);
            if (joint_id >= 1U && joint_id <= 3U) {
                g_BendNodes[joint_id - 1U].LatestErrorCode = ERR_OK;
                g_FaultErrMgr.fault_cat_sensor.strain_sub_reason[joint_id - 1U] = 0U;
                g_FaultErrMgr.fault_cat_sensor.strain_data_valid[joint_id - 1U] = 1U;

                Update_FaultCategoryStruct(FAULT_STRAIN_OPEN_SHORT, joint_id, 0U);
                Update_FaultCategoryStruct(FAULT_STRAIN_ZERO_DRIFT, joint_id, 0U);
                Update_ErrorCategoryStruct(ERR_STRAIN_DISCONNECT, joint_id, 0U);
                Update_ErrorCategoryStruct(ERR_STRAIN_SATURATE, joint_id, 0U);
            } else if (joint_id >= 4U && joint_id <= 5U) {
                g_WaveNodes[joint_id - 4U].LatestErrorCode = ERR_OK;
            }
            FaultError_AutoClearIfRecovered(0xFFFFU, 0U, joint_id);
        } else {
            if (joint_id >= 1U && joint_id <= 5U && code == ERR_HALL_DISCONNECT) {
                g_FaultErrMgr.fault_cat_sensor.hall_sub_reason[joint_id - 1U] |=
                    (sub_reason != 0U) ? sub_reason : HALL_SUB_FAULT_DISCONNECT;
                g_FaultErrMgr.fault_cat_sensor.hall_data_valid[joint_id - 1U] = 0U;
            }
            if (joint_id >= 1U && joint_id <= 3U) {
                if (code == ERR_STRAIN_DISCONNECT) {
                    g_FaultErrMgr.fault_cat_sensor.strain_sub_reason[joint_id - 1U] |=
                        (sub_reason != 0U) ? sub_reason : 0x01U;
                    g_FaultErrMgr.fault_cat_sensor.strain_data_valid[joint_id - 1U] = 0U;
                } else if (code == ERR_STRAIN_SATURATE) {
                    g_FaultErrMgr.fault_cat_sensor.strain_sub_reason[joint_id - 1U] |=
                        (sub_reason != 0U) ? sub_reason : 0x02U;
                }
            }
            /* 应变片错误码同样由 FaultError_CheckStrainSensors 统一细化到具体通道，避免整关节重复登记 */
            if (code != ERR_STRAIN_DISCONNECT && code != ERR_STRAIN_SATURATE) {
                FaultError_ReportError(code, joint_id, 0U);
            }
        }
    }
}

void FaultError_BuildReportFrame(CAN_FaultError_Frame_t *out_frame, uint8_t is_fault_code)
{
    if (out_frame == NULL) return;
    memset(out_frame, 0, sizeof(CAN_FaultError_Frame_t));

    if (g_FaultErrMgr.active_count > 0U) {
        const Fault_Snapshot_Log_t *top = &g_FaultErrMgr.active_list[0];
        out_frame->error_code        = is_fault_code ? top->fault_code : top->error_code;
        out_frame->fault_level       = top->fault_level;
        out_frame->joint_ch_id       = top->joint_ch_id;
        out_frame->aux_angle_0_01deg = top->snap_angle;
        out_frame->aux_temp_or_force = top->snap_temp;
    } else {
        /* IR-12-002 & 3.14.4: 常规无故障时报文携带 0x0000 空故障码 */
        out_frame->error_code        = 0x0000U;
        out_frame->fault_level       = (uint8_t)FAULT_LEVEL_INFO;
        out_frame->joint_ch_id       = 0U;
        out_frame->aux_angle_0_01deg = 0;
        out_frame->aux_temp_or_force = 0U;
    }
}

void FaultError_BuildMultiFaultFrame(CAN_MultiFault_Frame_t *out_frame)
{
    if (out_frame == NULL) return;
    memset(out_frame, 0, sizeof(CAN_MultiFault_Frame_t));

    out_frame->active_count  = g_FaultErrMgr.active_count;
    out_frame->highest_level = g_FaultErrMgr.top_fault_level;
    out_frame->primary_err   = g_FaultErrMgr.top_error_code;

    uint8_t count = (g_FaultErrMgr.active_count > CAN_BATCH_FAULT_MAX_ITEMS)
                    ? CAN_BATCH_FAULT_MAX_ITEMS
                    : g_FaultErrMgr.active_count;
    for (uint8_t i = 0; i < count; i++) {
        out_frame->items[i].code        = (g_FaultErrMgr.active_list[i].fault_code != FAULT_CODE_NONE)
                                          ? g_FaultErrMgr.active_list[i].fault_code
                                          : g_FaultErrMgr.active_list[i].error_code;
        out_frame->items[i].fault_level = g_FaultErrMgr.active_list[i].fault_level;
        out_frame->items[i].joint_ch_id = g_FaultErrMgr.active_list[i].joint_ch_id;
    }
}

uint8_t FaultError_GetHistorySnapshot(uint16_t index, Fault_Snapshot_Log_t *out_snapshot)
{
    if (out_snapshot == NULL || index >= g_FaultErrMgr.history_total_count) {
        return 0U;
    }
    *out_snapshot = g_FaultErrMgr.history_log[index];
    return 1U;
}

/* ============================================================================
 * 7. 霍尔传感器断线、数据异常、无反馈专项巡检与零点校准清错链路
 *    (满足 FR-TAC-009 / FRSAF004 / BRGL020 / BRGL026 / BR-GL-063 / BR-GL-064)
 * ============================================================================ */
#define MASTER_HALL_FB_TIMEOUT_MS       1000U /* 节点上线后超过 1000ms 未收到传感反馈判定无反馈 */
#define MASTER_HALL_STUCK_THRESHOLD     20U   /* 传感器已激活后连续 20 次(100ms)为 0xFFFF 判定断线 */
#define MASTER_HALL_JUMP_THRESHOLD      10U   /* 连续 10 次(50ms)角度异常突变判定数据异常 */
#define MASTER_BEND_JUMP_RAW_LIMIT      16384U/* 弯曲指霍尔原始值单周期最大合理跳变 (90°) */
#define MASTER_WAVE_JUMP_001DEG_LIMIT   9000  /* 侧摆指霍尔角度(0.01°)单周期最大合理跳变 (90.00°) */

uint8_t FaultError_CheckHallSensors(uint32_t current_tick)
{
    static uint8_t  s_bend_hall_online[3] = {0, 0, 0};
    static uint8_t  s_bend_stuck_cnt[3]   = {0, 0, 0};
    static uint8_t  s_bend_jump_cnt[3]    = {0, 0, 0};
    static uint16_t s_bend_last_raw[3]    = {0, 0, 0};
    static uint16_t s_bend_prev_raw[3]    = {0, 0, 0};

    static uint8_t  s_wave_jump_cnt[2]    = {0, 0};
    static int16_t  s_wave_last_ang[2]    = {0, 0};
    static int16_t  s_wave_prev_ang[2]    = {0, 0};
    static uint8_t  s_wave_inited[2]      = {0, 0};

    /* --- 1. 巡检弯曲关节 J1 ~ J3 (Node 1 ~ 3) --- */
    for (uint8_t i = 0; i < 3U; i++) {
        uint8_t joint_id = (uint8_t)(i + 1U);
        uint8_t sub_fault = HALL_SUB_FAULT_NONE;

        /* (a) 检查下位机主动上报的霍尔故障码 (0x0101 / 0x0401 或 MotorFault Bit1) */
        if (g_BendNodes[i].LatestFaultCode == FAULT_HALL_OPEN_CIRCUIT ||
            g_BendNodes[i].LatestErrorCode == ERR_HALL_DISCONNECT ||
            (g_BendNodes[i].MotorFault & 0x02U) != 0U) {
            sub_fault |= HALL_SUB_FAULT_DISCONNECT;
        }

        /* (b) 节点已上线后的主控端二次监测：
         * 注意：弯曲指电机位置来自 TMC6460 (MotorPos)，hspi2 (Angle) 未挂载时读数为 0x0000。
         * 因此仅当 Angle 曾出现过有效非零/非全F读数 (s_bend_hall_online[i] == 1) 时才对其进行断线/突变监测。 */
        if (g_BendNodes[i].LastUpdateTick != 0U) {
            if (current_tick - g_BendNodes[i].LastUpdateTick > MASTER_HALL_FB_TIMEOUT_MS) {
                /* 节点通信超时：归类为 CAN 通信超时 (0x0201)，不误判为霍尔硬件损坏 (0x0101) */
                FaultError_ReportFault(FAULT_CAN_COMM_TIMEOUT, joint_id, 0U);
                FaultError_ReportError(ERR_CMD_TIMEOUT, joint_id, 0U);
            } else {
                /* 通信正常，自动消除之前可能产生的临时超时记录 */
                FaultError_AutoClearIfRecovered(ERR_CMD_TIMEOUT, FAULT_CAN_COMM_TIMEOUT, joint_id);
                uint16_t raw = g_BendNodes[i].Angle;
                if (raw != 0x0000U && raw != 0xFFFFU) {
                    if (!s_bend_hall_online[i]) {
                        s_bend_hall_online[i] = 1U;
                        s_bend_last_raw[i] = raw;
                    } else {
                        int16_t diff = (int16_t)(raw - s_bend_last_raw[i]);
                        uint16_t abs_diff = (diff >= 0) ? (uint16_t)diff : (uint16_t)(-diff);
                        if (abs_diff > MASTER_BEND_JUMP_RAW_LIMIT) {
                            int16_t step_diff = (int16_t)(raw - s_bend_prev_raw[i]);
                            uint16_t abs_step = (step_diff >= 0) ? (uint16_t)step_diff : (uint16_t)(-step_diff);
                            if (abs_step <= MASTER_BEND_JUMP_RAW_LIMIT) {
                                s_bend_jump_cnt[i] = 0U;
                                s_bend_last_raw[i] = raw;
                            } else {
                                if (s_bend_jump_cnt[i] < 255U) s_bend_jump_cnt[i]++;
                                if (s_bend_jump_cnt[i] >= MASTER_HALL_JUMP_THRESHOLD) {
                                    sub_fault |= HALL_SUB_FAULT_DATA_ABNORMAL;
                                }
                            }
                        } else {
                            s_bend_jump_cnt[i] = 0U;
                            s_bend_last_raw[i] = raw;
                        }
                    }
                    s_bend_prev_raw[i] = raw;
                    s_bend_stuck_cnt[i] = 0U;
                } else if (s_bend_hall_online[i] && raw == 0xFFFFU) {
                    if (s_bend_stuck_cnt[i] < 255U) s_bend_stuck_cnt[i]++;
                    if (s_bend_stuck_cnt[i] >= MASTER_HALL_STUCK_THRESHOLD) {
                        sub_fault |= HALL_SUB_FAULT_DISCONNECT;
                    }
                }
            }
        }

        /* (c) 触发霍尔故障上报与无效数据拦截 (BR-GL-063 / BRGL026) */
        if (sub_fault != HALL_SUB_FAULT_NONE) {
            g_FaultErrMgr.fault_cat_sensor.hall_sub_reason[i] |= sub_fault;
            g_FaultErrMgr.fault_cat_sensor.hall_data_valid[i] = 0U;
            FaultError_ReportFault(FAULT_HALL_OPEN_CIRCUIT, joint_id, 1U);
            FaultError_ReportError(ERR_HALL_DISCONNECT, joint_id, 0U);
        } else {
            g_FaultErrMgr.fault_cat_sensor.hall_data_valid[i] = 1U;
            /* 自愈恢复联动：当从机节点在线(<=1000ms)、采样正常、未上报 0x0101 且 MotorFault 无霍尔故障时，自动解除霍尔故障锁定 */
            if (g_BendNodes[i].LastUpdateTick != 0U &&
                (current_tick - g_BendNodes[i].LastUpdateTick <= MASTER_HALL_FB_TIMEOUT_MS) &&
                g_BendNodes[i].LatestFaultCode != FAULT_HALL_OPEN_CIRCUIT &&
                (g_BendNodes[i].MotorFault & 0x02U) == 0U) {
                if ((g_FaultErrMgr.fault_cat_sensor.hall_open_circuit & (1U << i)) != 0U ||
                    g_BendNodes[i].LatestErrorCode == ERR_HALL_DISCONNECT) {
                    FaultError_ClearHallFaultOnZeroing(joint_id);
                }
            }

        }
    }

    /* --- 2. 巡检侧摆关节 J4 ~ J5 (Node 4 ~ 5) --- */
    for (uint8_t i = 0; i < 2U; i++) {
        uint8_t joint_id = (uint8_t)(i + 4U);
        uint8_t mgr_idx  = (uint8_t)(i + 3U);
        uint8_t sub_fault = HALL_SUB_FAULT_NONE;

        /* (a) 检查下位机主动上报的霍尔故障码 (0x0101 / 0x0401) */
        if (g_WaveNodes[i].LatestFaultCode == FAULT_HALL_OPEN_CIRCUIT ||
            g_WaveNodes[i].LatestErrorCode == ERR_HALL_DISCONNECT) {
            sub_fault |= HALL_SUB_FAULT_DISCONNECT;
        }
        /* 检查零点偏移超限 (0x0102) */
        if (g_WaveNodes[i].LatestFaultCode == FAULT_HALL_ZERO_OFFSET) {
            g_FaultErrMgr.fault_cat_sensor.hall_sub_reason[mgr_idx] |= HALL_SUB_FAULT_ZERO_OFFSET;
            FaultError_ReportFault(FAULT_HALL_ZERO_OFFSET, joint_id, 0U);
        }

        /* (b) 节点已上线后的主控端二次监测：无反馈、数据越界/异常跳变 */
        if (g_WaveNodes[i].LastUpdateTick != 0U) {
            if (current_tick - g_WaveNodes[i].LastUpdateTick > MASTER_HALL_FB_TIMEOUT_MS) {
                /* 侧摆节点通信超时：归类为 CAN 通信超时 (0x0201)，不误判为霍尔硬件损坏 (0x0101) */
                FaultError_ReportFault(FAULT_CAN_COMM_TIMEOUT, joint_id, 0U);
                FaultError_ReportError(ERR_CMD_TIMEOUT, joint_id, 0U);
            } else {
                /* 通信正常，自动消除之前可能产生的临时超时记录 */
                FaultError_AutoClearIfRecovered(ERR_CMD_TIMEOUT, FAULT_CAN_COMM_TIMEOUT, joint_id);
                int16_t ang = g_WaveNodes[i].Angle;
                /* 侧摆有效相对角度范围为 [-18000, +18000] (即 -180.00° ~ +180.00°) */
                if (ang < -18000 || ang > 18000) {
                    sub_fault |= HALL_SUB_FAULT_DATA_ABNORMAL;
                } else if (s_wave_inited[i]) {
                    /* 计算环形跨周期角度差 (考虑 +/-180.00° 循环跳变，防止边界误触发) */
                    int32_t diff = (int32_t)ang - (int32_t)s_wave_last_ang[i];
                    while (diff > 18000)  diff -= 36000;
                    while (diff < -18000) diff += 36000;
                    if (diff < 0) diff = -diff;
                    if (diff > MASTER_WAVE_JUMP_001DEG_LIMIT) {
                        int32_t step_diff = (int32_t)ang - (int32_t)s_wave_prev_ang[i];
                        while (step_diff > 18000)  step_diff -= 36000;
                        while (step_diff < -18000) step_diff += 36000;
                        if (step_diff < 0) step_diff = -step_diff;
                        if (step_diff <= MASTER_WAVE_JUMP_001DEG_LIMIT) {
                            s_wave_jump_cnt[i] = 0U;
                            s_wave_last_ang[i] = ang;
                        } else {
                            if (s_wave_jump_cnt[i] < 255U) s_wave_jump_cnt[i]++;
                            if (s_wave_jump_cnt[i] >= MASTER_HALL_JUMP_THRESHOLD) {
                                sub_fault |= HALL_SUB_FAULT_DATA_ABNORMAL;
                            }
                        }
                    } else {
                        s_wave_jump_cnt[i] = 0U;
                        s_wave_last_ang[i] = ang;
                    }
                    s_wave_prev_ang[i] = ang;
                } else {
                    s_wave_last_ang[i] = ang;
                    s_wave_prev_ang[i] = ang;
                    s_wave_inited[i] = 1U;
                }
            }
        }

        /* (c) 触发霍尔故障上报与无效数据拦截 */
        if (sub_fault != HALL_SUB_FAULT_NONE) {
            g_FaultErrMgr.fault_cat_sensor.hall_sub_reason[mgr_idx] |= sub_fault;
            g_FaultErrMgr.fault_cat_sensor.hall_data_valid[mgr_idx] = 0U;
            FaultError_ReportFault(FAULT_HALL_OPEN_CIRCUIT, joint_id, 1U);
            FaultError_ReportError(ERR_HALL_DISCONNECT, joint_id, 0U);
        } else {
            g_FaultErrMgr.fault_cat_sensor.hall_data_valid[mgr_idx] = 1U;
            /* 自愈恢复联动：当侧摆节点在线(<=1000ms)、采样正常且未上报 0x0101 故障时，自动解除霍尔故障锁定 */
            if (g_WaveNodes[i].LastUpdateTick != 0U &&
                (current_tick - g_WaveNodes[i].LastUpdateTick <= MASTER_HALL_FB_TIMEOUT_MS) &&
                g_WaveNodes[i].LatestFaultCode != FAULT_HALL_OPEN_CIRCUIT) {
                if ((g_FaultErrMgr.fault_cat_sensor.hall_open_circuit & (1U << mgr_idx)) != 0U ||
                    g_WaveNodes[i].LatestErrorCode == ERR_HALL_DISCONNECT) {
                    FaultError_ClearHallFaultOnZeroing(joint_id);
                }
            }

        }
    }

    return g_FaultErrMgr.fault_cat_sensor.hall_open_circuit;
}

void FaultError_ClearHallFaultOnZeroing(uint8_t joint_ch_id)
{
    uint32_t now_tick = HAL_GetTick();
    uint8_t start_j = (joint_ch_id >= 1U && joint_ch_id <= 5U) ? joint_ch_id : 1U;
    uint8_t end_j   = (joint_ch_id >= 1U && joint_ch_id <= 5U) ? joint_ch_id : 5U;

    for (uint8_t j = start_j; j <= end_j; j++) {
        uint8_t idx = (uint8_t)(j - 1U);
        g_FaultErrMgr.fault_cat_sensor.hall_sub_reason[idx] = HALL_SUB_FAULT_NONE;
        g_FaultErrMgr.fault_cat_sensor.hall_data_valid[idx] = 1U;
        Update_FaultCategoryStruct(FAULT_HALL_OPEN_CIRCUIT, j, 0U);
        Update_FaultCategoryStruct(FAULT_HALL_ZERO_OFFSET,  j, 0U);
        Update_ErrorCategoryStruct(ERR_HALL_DISCONNECT,     j, 0U);
        Update_ErrorCategoryStruct(ERR_CALIB_DATA_INVALID,  j, 0U);

        if (j <= 3U) {
            g_BendNodes[idx].LatestFaultCode = FAULT_CODE_NONE;
            g_BendNodes[idx].LatestErrorCode = ERR_OK;
            g_BendNodes[idx].MotorFault &= (uint8_t)~0x02U;
        } else {
            g_WaveNodes[j - 4U].LatestFaultCode = FAULT_CODE_NONE;
            g_WaveNodes[j - 4U].LatestErrorCode = ERR_OK;
        }

        /* 从激活列表中移除该关节的霍尔相关故障项并记录清除时间戳 */
        for (uint8_t i = 0; i < g_FaultErrMgr.active_count; ) {
            Fault_Snapshot_Log_t *item = &g_FaultErrMgr.active_list[i];
            if (item->joint_ch_id == j &&
                (item->fault_code == FAULT_HALL_OPEN_CIRCUIT ||
                 item->fault_code == FAULT_HALL_ZERO_OFFSET ||
                 item->error_code == ERR_HALL_DISCONNECT)) {
                for (uint16_t h = 0; h < g_FaultErrMgr.history_total_count; h++) {
                    if (g_FaultErrMgr.history_log[h].trigger_tick == item->trigger_tick &&
                        g_FaultErrMgr.history_log[h].joint_ch_id == j &&
                        g_FaultErrMgr.history_log[h].is_cleared == 0U) {
                        g_FaultErrMgr.history_log[h].is_cleared = 1U;
                        g_FaultErrMgr.history_log[h].clear_tick = now_tick;
                    }
                }
                for (uint8_t k = i; k + 1U < g_FaultErrMgr.active_count; k++) {
                    g_FaultErrMgr.active_list[k] = g_FaultErrMgr.active_list[k + 1U];
                }
                g_FaultErrMgr.active_count--;
            } else {
                i++;
            }
        }
    }

    Refresh_TopPriorityAndSort();
}

#define MASTER_STRAIN_DISCONNECT_DEBOUNCE_CNT   40U  /* 连续 40 次 (40*5ms=200ms) 持续异常判定断线/失衡，消除瞬时毛刺 */

uint8_t FaultError_CheckStrainSensors(uint32_t current_tick)
{
    static uint8_t s_strain_saturate_cnt_s1[3] = {0};
    static uint8_t s_strain_saturate_cnt_s2[3] = {0};
    static uint8_t s_strain_disconnect_cnt_s1[3] = {0};
    static uint8_t s_strain_disconnect_cnt_s2[3] = {0};
    uint8_t severe_mask = 0U;

    for (uint8_t i = 0; i < 3U; i++) {
        uint8_t joint_id = (uint8_t)(i + 1U);
        /* 方案 B: joint_ch_id 拓展为 6 个通道 ID: (joint_id * 10 + 1) 为指中S1, (joint_id * 10 + 2) 为指尖S2 */
        uint8_t ch_s1 = (uint8_t)(joint_id * 10U + 1U); /* 11=J1-S1, 21=J2-S1, 31=J3-S1 */
        uint8_t ch_s2 = (uint8_t)(joint_id * 10U + 2U); /* 12=J1-S2, 22=J2-S2, 32=J3-S2 */

        uint8_t s1_disconnect = 0U;
        uint8_t s2_disconnect = 0U;
        uint8_t s1_saturate   = 0U;
        uint8_t s2_saturate   = 0U;
        uint8_t s1_zero_drift = 0U;
        uint8_t s2_zero_drift = 0U;

        /* 获取从机上报的子原因位掩码 (低4位S1, 高4位S2) */
        uint8_t sub_reason = g_BendNodes[i].LatestStrainSubReason;
        if (sub_reason == 0U) {
            sub_reason = g_FaultErrMgr.fault_cat_sensor.strain_sub_reason[i];
        }

        /* 1. 检查从机主动上报的故障码和子原因 */
        if (g_BendNodes[i].LatestFaultCode == FAULT_STRAIN_OPEN_SHORT ||
            g_BendNodes[i].LatestErrorCode == ERR_STRAIN_DISCONNECT ||
            ((g_FaultErrMgr.fault_cat_sensor.strain_open_short & (1U << i)) != 0U)) {
            
            uint8_t f1 = sub_reason & 0x0FU;
            uint8_t f2 = (sub_reason >> 4U) & 0x0FU;

            /* 若掩码明确则分别置位；若全为0(旧版兼容)则两片均标识为异常 */
            if ((f1 & 0x05U) != 0U || (f1 == 0U && f2 == 0U)) {
                s1_disconnect = 1U;
            }
            if ((f2 & 0x05U) != 0U || (f1 == 0U && f2 == 0U)) {
                s2_disconnect = 1U;
            }
        }
        if (g_BendNodes[i].LatestErrorCode == ERR_STRAIN_SATURATE) {
            uint8_t f1 = sub_reason & 0x0FU;
            uint8_t f2 = (sub_reason >> 4U) & 0x0FU;
            if ((f1 & 0x02U) != 0U || (f1 == 0U && f2 == 0U)) s1_saturate = 1U;
            if ((f2 & 0x02U) != 0U || (f1 == 0U && f2 == 0U)) s2_saturate = 1U;
        }
        if (g_BendNodes[i].LatestFaultCode == FAULT_STRAIN_ZERO_DRIFT) {
            uint8_t f1 = sub_reason & 0x0FU;
            uint8_t f2 = (sub_reason >> 4U) & 0x0FU;
            if ((f1 & 0x08U) != 0U || (f1 == 0U && f2 == 0U)) s1_zero_drift = 1U;
            if ((f2 & 0x08U) != 0U || (f1 == 0U && f2 == 0U)) s2_zero_drift = 1U;
        }

        /* 2. 主控端双重校验：当节点在线时，独立校验 S1 和 S2 实际采样计数值以及硬件 DAC 轨饱和 */
        if (g_BendNodes[i].LastUpdateTick != 0U && (current_tick - g_BendNodes[i].LastUpdateTick <= 2000U)) {
            int16_t s1 = g_BendNodes[i].Strain1;
            int16_t s2 = g_BendNodes[i].Strain2;
            int16_t abs_s1 = (s1 >= 0) ? s1 : -s1;
            int16_t abs_s2 = (s2 >= 0) ? s2 : -s2;

            /* S1 (指中) 异常防抖检测 */
            if (abs_s1 >= 3800) {
                if (s_strain_saturate_cnt_s1[i] < 20U) s_strain_saturate_cnt_s1[i]++;
                if (s_strain_saturate_cnt_s1[i] >= 10U) s1_saturate = 1U;
            } else {
                s_strain_saturate_cnt_s1[i] = 0U;
            }

            /* S2 (指尖) 异常防抖检测 */
            if (abs_s2 >= 3800) {
                if (s_strain_saturate_cnt_s2[i] < 20U) s_strain_saturate_cnt_s2[i]++;
                if (s_strain_saturate_cnt_s2[i] >= 10U) s2_saturate = 1U;
            } else {
                s_strain_saturate_cnt_s2[i] = 0U;
            }

            /* 硬件 DAC 补偿轨饱和或零点失衡检查 (带 200ms 防抖时间窗过滤，防止瞬态毛刺与上电瞬间误判) */
            uint8_t s1_dac_abnormal = 0U;
            if (g_BendNodes[i].Strain1Dac >= 4090U || (g_BendNodes[i].Strain1Dac <= 10U && g_BendNodes[i].Strain1Dac != 0U) ||
                (g_BendNodes[i].Strain1ZeroOffset != 0U && (g_BendNodes[i].Strain1ZeroOffset <= 40U || g_BendNodes[i].Strain1ZeroOffset >= 4060U))) {
                s1_dac_abnormal = 1U;
            }
            if (s1_dac_abnormal) {
                if (s_strain_disconnect_cnt_s1[i] < 255U) s_strain_disconnect_cnt_s1[i]++;
                if (s_strain_disconnect_cnt_s1[i] >= MASTER_STRAIN_DISCONNECT_DEBOUNCE_CNT) {
                    s1_disconnect = 1U;
                }
            } else {
                s_strain_disconnect_cnt_s1[i] = 0U;
            }

            uint8_t s2_dac_abnormal = 0U;
            if (g_BendNodes[i].Strain2Dac >= 4090U || (g_BendNodes[i].Strain2Dac <= 10U && g_BendNodes[i].Strain2Dac != 0U) ||
                (g_BendNodes[i].Strain2ZeroOffset != 0U && (g_BendNodes[i].Strain2ZeroOffset <= 40U || g_BendNodes[i].Strain2ZeroOffset >= 4060U))) {
                s2_dac_abnormal = 1U;
            }
            if (s2_dac_abnormal) {
                if (s_strain_disconnect_cnt_s2[i] < 255U) s_strain_disconnect_cnt_s2[i]++;
                if (s_strain_disconnect_cnt_s2[i] >= MASTER_STRAIN_DISCONNECT_DEBOUNCE_CNT) {
                    s2_disconnect = 1U;
                }
            } else {
                s_strain_disconnect_cnt_s2[i] = 0U;
            }
        }

        /* 3. 逐片独立上报与维护 (独立 Channel ID, 支持单独放行) */
        /* --- 通道 1: S1 (指中) --- */
        if (s1_disconnect) {
            severe_mask |= (uint8_t)(1U << i);
            FaultError_ReportFault(FAULT_STRAIN_OPEN_SHORT, ch_s1, 0U);
            FaultError_ReportError(ERR_STRAIN_DISCONNECT, ch_s1, 0U);
        } else if (s1_saturate) {
            FaultError_ReportError(ERR_STRAIN_SATURATE, ch_s1, 0U);
        } else if (s1_zero_drift) {
            FaultError_ReportFault(FAULT_STRAIN_ZERO_DRIFT, ch_s1, 0U);
        } else {
            FaultError_AutoClearIfRecovered(ERR_STRAIN_SATURATE, 0U, ch_s1);
        }

        /* --- 通道 2: S2 (指尖) --- */
        if (s2_disconnect) {
            severe_mask |= (uint8_t)(1U << i);
            FaultError_ReportFault(FAULT_STRAIN_OPEN_SHORT, ch_s2, 0U);
            FaultError_ReportError(ERR_STRAIN_DISCONNECT, ch_s2, 0U);
        } else if (s2_saturate) {
            FaultError_ReportError(ERR_STRAIN_SATURATE, ch_s2, 0U);
        } else if (s2_zero_drift) {
            FaultError_ReportFault(FAULT_STRAIN_ZERO_DRIFT, ch_s2, 0U);
        } else {
            FaultError_AutoClearIfRecovered(ERR_STRAIN_SATURATE, 0U, ch_s2);
        }

        /* 4. 双通道健康度融合：双片全坏才阻断力控；单片损坏记录掩码以便力解算屏蔽坏片 */
        if (s1_disconnect) sub_reason |= 0x01U;
        if (s2_disconnect) sub_reason |= 0x10U;
        g_FaultErrMgr.fault_cat_sensor.strain_data_valid[i] = (s1_disconnect && s2_disconnect) ? 0U : 1U;
        g_FaultErrMgr.fault_cat_sensor.strain_sub_reason[i] = sub_reason;
    }

    return severe_mask;
}

uint8_t FaultError_CheckCoolingSystem(uint32_t current_tick, uint8_t fan_running, uint16_t max_temp_0_1c)
{
    (void)current_tick;
    (void)fan_running;
    (void)max_temp_0_1c;
    /* 硬件无实际水冷系统，彻底关闭水冷与风扇异常故障上报，禁止力矩降额 */
    g_FaultErrMgr.power_derate_active = 0U;
    g_cooling_derate_active = 0U;
    return 0U;
}

void FaultError_ClearNonFatalFaults(void)
{
    uint32_t now_tick = HAL_GetTick();
    uint8_t changed = 0U;

    for (uint8_t i = 0; i < g_FaultErrMgr.active_count; ) {
        Fault_Snapshot_Log_t *item = &g_FaultErrMgr.active_list[i];

        /* 非严重故障等级: FAULT_LEVEL_WARN(1) 或 非锁定型 FAULT(2)，或显式清故障指令解除 FAULT_STRAIN_OPEN_SHORT */
        if (item->fault_level < FAULT_LEVEL_FATAL || item->fault_code == FAULT_STRAIN_OPEN_SHORT) {
            /* 记录历史快照清除时间戳 */
            for (uint16_t h = 0; h < g_FaultErrMgr.history_total_count; h++) {
                if (g_FaultErrMgr.history_log[h].trigger_tick == item->trigger_tick &&
                    g_FaultErrMgr.history_log[h].is_cleared == 0U) {
                    g_FaultErrMgr.history_log[h].is_cleared = 1U;
                    g_FaultErrMgr.history_log[h].clear_tick = now_tick;
                }
            }

            /* 清除大类结构体中的对应项 */
            Update_ErrorCategoryStruct(item->error_code, item->joint_ch_id, 0U);
            Update_FaultCategoryStruct(item->fault_code, item->joint_ch_id, 0U);

            if (item->joint_ch_id >= 1U && item->joint_ch_id <= 3U) {
                uint8_t idx = item->joint_ch_id - 1U;
                if (item->fault_code == FAULT_STRAIN_OPEN_SHORT || item->error_code == ERR_STRAIN_DISCONNECT) {
                    g_BendNodes[idx].LatestFaultCode = FAULT_CODE_NONE;
                    g_BendNodes[idx].LatestErrorCode = ERR_OK;
                    g_FaultErrMgr.fault_cat_sensor.strain_data_valid[idx] = 1U;
                    g_FaultErrMgr.fault_cat_sensor.strain_sub_reason[idx] = 0U;
                }
            }

            /* 从激活列表移除 */
            for (uint8_t k = i; k + 1U < g_FaultErrMgr.active_count; k++) {
                g_FaultErrMgr.active_list[k] = g_FaultErrMgr.active_list[k + 1U];
            }
            g_FaultErrMgr.active_count--;
            changed = 1U;
        } else {
            i++;
        }
    }

    /* 恢复降额标志 */
    g_FaultErrMgr.power_derate_active = 0U;
    g_cooling_derate_active = 0U;

    if (changed) {
        Refresh_TopPriorityAndSort();
    }
}
