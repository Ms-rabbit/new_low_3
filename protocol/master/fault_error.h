/**
  ******************************************************************************
  * @file    fault_error.h
  * @brief   主控板全局故障与错误码管理器接口（Layer 3 protocol/master/）
  * @details 架构职责：
  *          - 集中管理灵巧手整机与 5 个关节的故障等级（警告/可恢复/致命）、故障锁存位图
  *            与错误事件记录（字典引用 protocol/low3_fault_codes.h）；
  *          - 驱动系统安全降级（停机/导纳冻结）及 RGB 状态灯报警策略。
  * @note    用法说明：
  *          1. 上电初始化 FaultError_Init()；
  *          2. 各模块（CAN/USB/OTA/温控）发生异常时调用上报接口置位故障码；
  *          3. 上位机查询状态或下发清错指令时，由 protocol/master/protocol.c 读写本模块。
  ******************************************************************************
  */
#ifndef __FAULT_ERROR_H
#define __FAULT_ERROR_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stdint.h"
#include "stddef.h"

/* ============================================================================
 * 1. 致命等级 / 故障等级定义 (对应 3.12 & 3.14)
 * ============================================================================
 * - INFO  (0): 提示信息，非错误
 * - WARN  (1): 告警 (对应 3.14 三级告警)，可继续运行，可自动清除
 * - FAULT (2): 一般故障 (对应 3.14 二级一般 P1)，需干预复位
 * - FATAL (3): 致命故障 (对应 3.14 一级严重 P0)，立即锁止电机输出，消除故障源后方可复位
 */
typedef enum {
    FAULT_LEVEL_INFO  = 0U,
    FAULT_LEVEL_WARN  = 1U, /* 告警 / 三级告警 */
    FAULT_LEVEL_FAULT = 2U, /* 一般故障 / 二级一般(P1) */
    FAULT_LEVEL_FATAL = 3U  /* 致命故障 / 一级严重(P0) */
} Fault_Level_t;

/* ============================================================================
 * 2. 全局错误码枚举表 (3.12 IR-12-ENUM-001)
 * ============================================================================ */
typedef enum {
    /* 0x0000 正常 */
    ERR_OK                      = 0x0000U, /* [INFO]  执行成功，无错误 */

    /* 0x01XX 通用参数类 */
    ERR_INVALID_ARG             = 0x0101U, /* [FAULT] 输入参数非法，参数越界 */
    ERR_JOINT_OUT_LIMIT         = 0x0102U, /* [FAULT] 关节目标超出软限位 */
    ERR_TORQUE_LIMIT            = 0x0103U, /* [FAULT] 目标力矩超过固件硬上限 */
    ERR_TIMEOUT_CFG             = 0x0104U, /* [WARN]  配置参数非法（上报周期、超时阈值等） */
    ERR_CALIB_DATA_INVALID      = 0x0105U, /* [WARN]  标定参数无效、未标定 */

    /* 0x02XX 模式与状态类 */
    ERR_MODE_CONFLICT           = 0x0201U, /* [FAULT] 模式互斥，当前模式不允许该指令 */
    ERR_DEVICE_LOCKED           = 0x0202U, /* [FATAL] 设备故障锁止，拒绝控制指令 */
    ERR_HW_EMERGENCY_STOP       = 0x0203U, /* [FATAL] 硬件急停触发，禁止运动 */
    ERR_NOT_IN_OTA_MODE         = 0x0204U, /* [FAULT] 非OTA状态，拒绝升级指令 */
    ERR_RESET_FAIL              = 0x0205U, /* [FAULT] 故障复位失败，故障源未消除 */

    /* 0x03XX 电机硬件故障 */
    ERR_MOTOR_OVER_CURRENT      = 0x0301U, /* [FATAL] 电机过流/堵转保护触发，对应通道关闭输出 */
    ERR_MOTOR_TEMP_OVER         = 0x0302U, /* [FATAL] 电机温度超三级保护阈值，切断输出 */
    ERR_MOTOR_TEMP_WARN         = 0x0303U, /* [WARN]  电机温度一级告警，仅告警不切断输出 */
    ERR_MOTOR_DRIVER_FAULT      = 0x0304U, /* [FATAL] 电机驱动芯片故障 */
    ERR_MOTOR_ENABLE_FAIL       = 0x0305U, /* [FAULT] 电机使能失败 */

    /* 0x04XX 传感器故障 */
    ERR_HALL_DISCONNECT         = 0x0401U, /* [FAULT] 霍尔传感器断线/采样异常 */
    ERR_STRAIN_DISCONNECT       = 0x0402U, /* [FAULT] 应变片力传感器断线 */
    ERR_STRAIN_SATURATE         = 0x0403U, /* [WARN]  应变片信号溢出饱和 */
    ERR_TEMP_SENSOR_ERR         = 0x0404U, /* [WARN]  温度传感器异常 */
    ERR_TACTILE_CH_ERR          = 0x0405U, /* [WARN]  【20DoF绳驱】电子皮肤通道故障 */
    ERR_TENSION_SENSOR_ERR      = 0x0406U, /* [FAULT] 【20DoF绳驱】张力传感器故障 */
    ERR_FORCE_LIMIT_LATCH       = 0x0407U, /* [WARN]  应变片力控超限触发位置锁存 */

    /* 0x05XX 散热系统故障 */
    ERR_FAN_NO_SPEED            = 0x0501U, /* [WARN]  【水冷机型】风扇无转速反馈 */
    ERR_COOLING_SYS_FAULT       = 0x0502U, /* [FAULT] 【水冷机型】水冷系统异常，触发降功率保护 */

    /* 0x06XX 通信故障 */
    ERR_CAN_BUS_OFF             = 0x0601U, /* [FATAL] CAN总线离线 */
    ERR_CMD_TIMEOUT             = 0x0602U, /* [WARN]  指令应答超时 */
    ERR_CRC_CHECK_FAIL          = 0x0603U, /* [WARN]  报文CRC校验错误，丢弃报文 */
    ERR_FRAME_PARSE_ERR         = 0x0604U, /* [WARN]  报文解析错误，格式非法 */

    /* 0x07XX OTA升级相关 */
    ERR_OTA_HW_MISMATCH         = 0x0701U, /* [FAULT] 固件与硬件版本不匹配，拒绝刷写 */
    ERR_OTA_CRC_FAIL            = 0x0702U, /* [FAULT] 固件镜像总CRC校验失败 */
    ERR_OTA_FLASH_WRITE         = 0x0703U, /* [FATAL] Flash写入失败 */
    ERR_OTA_BOOT_ROLLBACK       = 0x0704U, /* [WARN]  启动失败，Bootloader自动回滚旧版本 */
    ERR_OTA_NOT_ALLOW           = 0x0705U, /* [FAULT] 当前状态不允许OTA升级 */

    /* 0x08XX 存储与系统故障 */
    ERR_FLASH_READ_WRITE        = 0x0801U, /* [FAULT] 非易失存储读写异常 */
    ERR_ESD_SURGE_DETECT        = 0x0802U, /* [WARN]  检测ESD/电压浪涌事件，记录快照 */
    ERR_SYS_UNKNOWN             = 0x0803U, /* [FATAL] 系统未知异常 */

    /* 0x09XX 调试权限 */
    ERR_DEBUG_NO_PERMISSION     = 0x0901U  /* [FAULT] 未解锁调试权限，拒绝调试指令 */
} Global_ErrorCode_t;

/* ============================================================================
 * 3. 全局故障码枚举表 (3.14 BR-GL-063 ~ BR-GL-078)
 * ============================================================================ */
typedef enum {
    FAULT_CODE_NONE             = 0x0000U, /* 无故障 */

    /* 0x01XX 传感器故障大类 */
    FAULT_HALL_OPEN_CIRCUIT     = 0x0101U, /* [BR-GL-063][一级严重P0] 单轴霍尔传感器断路 */
    FAULT_HALL_ZERO_OFFSET      = 0x0102U, /* [BR-GL-064][二级一般P1] 霍尔零点偏移超限 */
    FAULT_STRAIN_OPEN_SHORT     = 0x0103U, /* [BR-GL-065][一级严重P0] 应变片力传感断路/短路 */
    FAULT_STRAIN_ZERO_DRIFT     = 0x0104U, /* [BR-GL-066][二级一般P1] 力传感零点漂移超标 */

    /* 0x02XX 通信故障大类 */
    FAULT_CAN_COMM_TIMEOUT      = 0x0201U, /* [BR-GL-067][二级一般P1] CAN总线通信超时 */
    FAULT_PACKET_CRC_ERR        = 0x0202U, /* [BR-GL-068][三级告警]   报文CRC校验错误 */

    /* 0x03XX 电机温控与电源故障大类 */
    FAULT_MOTOR_TEMP_WARN       = 0x0301U, /* [BR-GL-069][三级告警]   电机预警高温 (绕组≥110℃) */
    FAULT_MOTOR_TEMP_DERATE     = 0x0302U, /* [BR-GL-070][一级严重P0] 电机降额高温 (绕组≥120℃) */
    FAULT_MOTOR_TEMP_CUTOFF     = 0x0303U, /* [BR-GL-071][一级严重P0] 电机切断超温 (绕组≥130℃) */
    FAULT_BUS_VOLTAGE_ABNORMAL  = 0x0304U, /* [BR-GL-072][二级一般P1] 母线电压异常 */

    /* 0x04XX 运动超程与堵转过载大类 */
    FAULT_JOINT_POS_OVERLIMIT   = 0x0401U, /* [BR-GL-073][一级严重P0] 关节正向超程限位 */
    FAULT_MOTOR_STALL_OVERLOAD  = 0x0402U, /* [BR-GL-074][一级严重P0] 电机堵转过载 */

    /* 0x05XX 参数与非易失存储故障大类 */
    FAULT_CALIB_CRC_INVALID     = 0x0501U, /* [BR-GL-075][二级一般P1] 标定参数校验失效 */
    FAULT_NVM_RW_FAIL           = 0x0502U, /* [BR-GL-076][二级一般P1] 非易失存储读写失败 */

    /* 0x06XX 固件升级与系统复位大类 */
    FAULT_OTA_ABORT_FAIL        = 0x0601U, /* [BR-GL-077][一级严重P0] 固件升级中断失败 */
    FAULT_SYS_ABNORMAL_RESET    = 0x0602U  /* [BR-GL-078][二级一般P1] 系统异常复位 */
} Global_FaultCode_t;

/* ============================================================================
 * 4. 错误码各大类独立结构体定义 (0x01XX ~ 0x09XX，共9个大类结构体)
 * ============================================================================ */

/* [错误大类 0x01XX] 通用参数类结构体 */
typedef struct {
    uint8_t  invalid_arg;           /* 0x0101 输入参数非法 [FAULT] */
    uint8_t  joint_out_limit;       /* 0x0102 关节目标超出软限位 (Bit0~4对应J1~J5) [FAULT] */
    uint8_t  torque_limit;          /* 0x0103 目标力矩超过固件硬上限 [FAULT] */
    uint8_t  timeout_cfg;           /* 0x0104 配置参数非法 [WARN] */
    uint8_t  calib_data_invalid;    /* 0x0105 标定参数无效、未标定 [WARN] */
    uint8_t  last_joint_id;         /* 最近触发该类错误的关节/通道ID */
    uint16_t active_code;           /* 当前激活的最高优先级错误码 */
} ErrCat_01_Param_t;

/* [错误大类 0x02XX] 模式与状态类结构体 */
typedef struct {
    uint8_t  mode_conflict;         /* 0x0201 模式互斥 [FAULT] */
    uint8_t  device_locked;         /* 0x0202 设备故障锁止 [FATAL] */
    uint8_t  hw_emergency_stop;     /* 0x0203 硬件急停触发 [FATAL] */
    uint8_t  not_in_ota_mode;       /* 0x0204 非OTA状态拒绝升级 [FAULT] */
    uint8_t  reset_fail;            /* 0x0205 故障复位失败，故障源未消除 [FAULT] */
    uint16_t active_code;           /* 当前激活的最高优先级错误码 */
} ErrCat_02_ModeState_t;

/* [错误大类 0x03XX] 电机硬件故障类结构体 */
typedef struct {
    uint8_t  motor_over_current;    /* 0x0301 电机过流/堵转保护 (Bit0~4对应J1~J5) [FATAL] */
    uint8_t  motor_temp_over;       /* 0x0302 电机温度超三级保护阈值 [FATAL] */
    uint8_t  motor_temp_warn;       /* 0x0303 电机温度一级告警 [WARN] */
    uint8_t  motor_driver_fault;    /* 0x0304 电机驱动芯片故障 [FATAL] */
    uint8_t  motor_enable_fail;     /* 0x0305 电机使能失败 [FAULT] */
    uint8_t  last_joint_id;         /* 最近触发故障的电机关节ID (1~5) */
    uint16_t active_code;           /* 当前激活的最高优先级错误码 */
} ErrCat_03_MotorHw_t;

/* [错误大类 0x04XX] 传感器故障类结构体 */
typedef struct {
    uint8_t  hall_disconnect;       /* 0x0401 霍尔传感器断线/采样异常 [FAULT] */
    uint8_t  strain_disconnect;     /* 0x0402 应变片力传感器断线 [FAULT] */
    uint8_t  strain_saturate;       /* 0x0403 应变片信号溢出饱和 [WARN] */
    uint8_t  temp_sensor_err;       /* 0x0404 温度传感器异常 [WARN] */
    uint8_t  tactile_ch_err;        /* 0x0405 电子皮肤通道故障 [WARN] */
    uint8_t  tension_sensor_err;    /* 0x0406 张力传感器故障 [FAULT] */
    uint8_t  last_joint_id;         /* 最近触发的传感器通道/关节ID */
    uint16_t active_code;           /* 当前激活的最高优先级错误码 */
} ErrCat_04_Sensor_t;

/* [错误大类 0x05XX] 散热系统故障类结构体 */
typedef struct {
    uint8_t  fan_no_speed;          /* 0x0501 风扇无转速反馈 [WARN] */
    uint8_t  cooling_sys_fault;     /* 0x0502 水冷系统异常，降功率保护 [FAULT] */
    uint16_t active_code;           /* 当前激活的最高优先级错误码 */
} ErrCat_05_Cooling_t;

/* [错误大类 0x06XX] 通信故障类结构体 */
typedef struct {
    uint8_t  can_bus_off;           /* 0x0601 CAN总线离线 [FATAL] */
    uint8_t  cmd_timeout;           /* 0x0602 指令应答超时 [WARN] */
    uint8_t  crc_check_fail;        /* 0x0603 报文CRC校验错误 [WARN] */
    uint8_t  frame_parse_err;       /* 0x0604 报文解析错误，格式非法 [WARN] */
    uint8_t  last_node_id;          /* 发生通信异常的节点ID (0:上位机USB, 1~5:CAN节点) */
    uint16_t active_code;           /* 当前激活的最高优先级错误码 */
} ErrCat_06_Comm_t;

/* [错误大类 0x07XX] OTA升级相关类结构体 */
typedef struct {
    uint8_t  ota_hw_mismatch;       /* 0x0701 固件与硬件版本不匹配 [FAULT] */
    uint8_t  ota_crc_fail;          /* 0x0702 固件镜像总CRC校验失败 [FAULT] */
    uint8_t  ota_flash_write;       /* 0x0703 Flash写入失败 [FATAL] */
    uint8_t  ota_boot_rollback;     /* 0x0704 启动失败，自动回滚旧版本 [WARN] */
    uint8_t  ota_not_allow;         /* 0x0705 当前状态不允许OTA升级 [FAULT] */
    uint16_t active_code;           /* 当前激活的最高优先级错误码 */
} ErrCat_07_Ota_t;

/* [错误大类 0x08XX] 存储与系统故障类结构体 */
typedef struct {
    uint8_t  flash_read_write;      /* 0x0801 非易失存储读写异常 [FAULT] */
    uint8_t  esd_surge_detect;      /* 0x0802 检测ESD/电压浪涌事件 [WARN] */
    uint8_t  sys_unknown;           /* 0x0803 系统未知异常 [FATAL] */
    uint16_t active_code;           /* 当前激活的最高优先级错误码 */
} ErrCat_08_StorageSys_t;

/* [错误大类 0x09XX] 调试权限类结构体 */
typedef struct {
    uint8_t  debug_no_permission;   /* 0x0901 未解锁调试权限，拒绝调试指令 [FAULT] */
    uint16_t active_code;           /* 当前激活的最高优先级错误码 */
} ErrCat_09_DebugPerm_t;

/* ============================================================================
 * 5. 故障码各大类独立结构体定义 (0x01XX ~ 0x06XX，共6个大类结构体)
 * ============================================================================ */

/* 霍尔传感器故障子原因位掩码定义 (对应 FR-TAC-009 / BR-GL-063 / BRGL026) */
#define HALL_SUB_FAULT_NONE             0x00U /* 正常无故障 */
#define HALL_SUB_FAULT_NO_FEEDBACK      0x01U /* Bit0: 霍尔传感器无反馈 (SPI超时或节点反馈丢失) */
#define HALL_SUB_FAULT_DISCONNECT       0x02U /* Bit1: 霍尔传感器断线/短路 (原始值持续卡死在 0x0000 或 0xFFFF) */
#define HALL_SUB_FAULT_DATA_ABNORMAL    0x04U /* Bit2: 霍尔传感器数据异常 (单步超限突变或超出物理量程) */
#define HALL_SUB_FAULT_ZERO_OFFSET      0x08U /* Bit3: 霍尔传感器零点偏移超限 (0x0102) */

/* [故障大类 0x01XX] 传感器故障大类结构体 (BR-GL-063 ~ BR-GL-066) */
typedef struct {
    uint8_t  hall_open_circuit;     /* 0x0101 单轴霍尔传感器断路/无反馈/数据异常 (Bit0~4对应J1~J5) [P0] */
    uint8_t  hall_zero_offset;      /* 0x0102 霍尔零点偏移超限 (Bit0~4对应J1~J5) [P1] */
    uint8_t  strain_open_short;     /* 0x0103 应变片力传感断路/短路 (Bit0~2对应J1~J3) [P0] */
    uint8_t  strain_zero_drift;     /* 0x0104 力传感零点漂移超标 (Bit0~2对应J1~J3) [P1] */
    uint8_t  hall_sub_reason[5];    /* J1~J5 各关节霍尔故障具体子原因 (HALL_SUB_FAULT_xxx 位掩码) */
    uint8_t  hall_data_valid[5];    /* J1~J5 各关节霍尔数据有效性标志 (1:有效, 0:异常拦截不参与控制 [BRGL026]) */
    uint8_t  strain_sub_reason[3];  /* J1~J3 各关节应变片故障具体子原因 */
    uint8_t  strain_data_valid[3];  /* J1~J3 各关节应变片数据有效性标志 (1:有效, 0:异常拦截不参与控制 [BRGL026]) */
    uint8_t  last_joint_id;         /* 触发故障的关节/通道号 (1~5) */
    uint16_t active_fault_code;     /* 本大类当前最高优先级故障码 */
} FaultCat_01_Sensor_t;

/* [故障大类 0x02XX] 通信故障大类结构体 (BR-GL-067 ~ BR-GL-068) */
typedef struct {
    uint8_t  can_comm_timeout;      /* 0x0201 CAN总线通信超时 (Bit0:主机, Bit1~5:节点1~5) [P1] */
    uint8_t  packet_crc_err;        /* 0x0202 报文CRC校验错误 [三级告警] */
    uint32_t comm_stable_start_tick;/* 通信恢复稳定计时起点 (用于连续稳定3s自动清除) */
    uint8_t  last_node_id;          /* 异常节点ID */
    uint16_t active_fault_code;     /* 本大类当前最高优先级故障码 */
} FaultCat_02_Comm_t;

/* [故障大类 0x03XX] 电机温控与电源故障大类结构体 (BR-GL-069 ~ BR-GL-072) */
typedef struct {
    uint8_t  motor_temp_warn;       /* 0x0301 电机预警高温 ≥110℃ (Bit0~4) [三级告警] */
    uint8_t  motor_temp_derate;     /* 0x0302 电机降额高温 ≥120℃ (Bit0~4) [P0] */
    uint8_t  motor_temp_cutoff;     /* 0x0303 电机切断超温 ≥130℃ (Bit0~4) [P0] */
    uint8_t  bus_voltage_abnormal;  /* 0x0304 母线电压异常 [P1] */
    uint8_t  last_joint_id;         /* 触发高温的电机ID (1~5) */
    uint16_t active_fault_code;     /* 本大类当前最高优先级故障码 */
} FaultCat_03_ThermalPower_t;

/* [故障大类 0x04XX] 运动超程与堵转过载大类结构体 (BR-GL-073 ~ BR-GL-074) */
typedef struct {
    uint8_t  joint_pos_overlimit;   /* 0x0401 关节正向超程限位 (Bit0~4对应J1~J5) [P0] */
    uint8_t  motor_stall_overload;  /* 0x0402 电机堵转过载 (Bit0~4对应J1~J5) [P0] */
    uint8_t  last_joint_id;         /* 触发超程或堵转的关节ID (1~5) */
    uint16_t active_fault_code;     /* 本大类当前最高优先级故障码 */
} FaultCat_04_MotionOverload_t;

/* [故障大类 0x05XX] 参数与非易失存储故障大类结构体 (BR-GL-075 ~ BR-GL-076) */
typedef struct {
    uint8_t  calib_crc_invalid;     /* 0x0501 标定参数校验失效 [P1] */
    uint8_t  nvm_rw_fail;           /* 0x0502 非易失存储读写失败 [P1] */
    uint16_t active_fault_code;     /* 本大类当前最高优先级故障码 */
} FaultCat_05_ParamStorage_t;

/* [故障大类 0x06XX] 固件升级与系统复位大类结构体 (BR-GL-077 ~ BR-GL-078) */
typedef struct {
    uint8_t  ota_abort_fail;        /* 0x0601 固件升级中断失败 [P0] */
    uint8_t  sys_abnormal_reset;    /* 0x0602 系统异常复位 [P1] */
    uint16_t active_fault_code;     /* 本大类当前最高优先级故障码 */
} FaultCat_06_SystemOta_t;

/* ============================================================================
 * 6. CAN FD 故障码 / 错误码报文结构定义 (严格遵循 IR-12-002 / IR-12-003 / 3.14.4)
 * ============================================================================ */
#pragma pack(push, 1)

/**
 * @brief [IR-12-002] CAN 应答帧、故障/错误实时上报帧通用格式 (8 Bytes, FDCAN_DLC_BYTES_8)
 *        固定字段：u16 error_code; u8 fault_level; u8 joint_ch_id; 附加信息(4 Bytes)
 *        无故障时 error_code = 0x0000
 */
typedef struct {
    uint16_t error_code;            /* Byte 0~1: 错误码(IR-12-ENUM-001) 或 故障码(BR-GL-063~078)，无故障为0 */
    uint8_t  fault_level;           /* Byte 2:   致命等级 (0:INFO, 1:WARN/三级, 2:FAULT/二级P1, 3:FATAL/一级P0) */
    uint8_t  joint_ch_id;           /* Byte 3:   关节/通道 ID (0:整机/主控, 1~3:弯曲指J1~J3, 4~5:侧摆指J4~J5) */
    int16_t  aux_angle_0_01deg;     /* Byte 4~5: 附加信息1 - 触发时刻角度 (0.01°) 或自定义参数 */
    uint16_t aux_temp_or_force;     /* Byte 6~7: 附加信息2 - 触发时刻温度(℃)或力值/电流摘要 */
} CAN_FaultError_Frame_t;

/**
 * @brief [IR-12-005 & 3.14.4] 带完整工况快照的 CAN FD 故障上报帧 (16 Bytes, FDCAN_DLC_BYTES_16)
 *        前4字节与 CAN_FaultError_Frame_t 完全一致，后12字节携带完整触发时间与工况快照
 */
typedef struct {
    uint16_t code;                  /* Byte 0~1: 故障码或错误码 (无故障时为 0x0000) */
    uint8_t  fault_level;           /* Byte 2:   致命等级 (Fault_Level_t) */
    uint8_t  joint_ch_id;           /* Byte 3:   关节/通道 ID (0~5) */
    uint32_t trigger_time_ms;       /* Byte 4~7: 触发时间戳 (HAL_GetTick ms) */
    int16_t  snap_angle_0_01deg;    /* Byte 8~9: 触发时刻关节角度快照 (0.01°) */
    int16_t  snap_current_ma;       /* Byte 10~11: 触发时刻电流/力矩快照 (mA) */
    uint16_t snap_strain;           /* Byte 12~13: 触发时刻应变片力值快照 */
    uint16_t snap_temp_degc;        /* Byte 14~15: 触发时刻温度工况快照 (℃) */
} CAN_FaultSnapshot_Frame_t;

/**
 * @brief [IR-12-003 & 3.14.4] 多故障叠加列表单条记录项 (4 Bytes)
 */
typedef struct {
    uint16_t code;                  /* 错误码 / 故障码 */
    uint8_t  fault_level;           /* 致命等级 */
    uint8_t  joint_ch_id;           /* 关节/通道 ID */
} Fault_ListItem_t;

/**
 * @brief [IR-12-003] CAN FD 多故障批量上报帧 (32 Bytes, FDCAN_DLC_BYTES_32)
 *        按优先级排序：FATAL(P0) > FAULT(P1) > WARN > INFO 依次填充
 */
#define CAN_BATCH_FAULT_MAX_ITEMS   7U
typedef struct {
    uint8_t          active_count;  /* Byte 0: 当前激活故障总条数 */
    uint8_t          highest_level; /* Byte 1: 当前最高致命等级 */
    uint16_t         primary_err;   /* Byte 2~3: 当前主全局错误码 */
    Fault_ListItem_t items[CAN_BATCH_FAULT_MAX_ITEMS]; /* Byte 4~31: 排序后的前7条激活故障 */
} CAN_MultiFault_Frame_t;

#pragma pack(pop)

/* ============================================================================
 * 7. 故障快照与历史日志数据结构 (3.14.4 / 3.14.5 / IR-12-005)
 * ============================================================================ */
#define FAULT_ACTIVE_LIST_MAX       16U /* 支持同一时刻最多 16 条并发激活故障 */
#define FAULT_HISTORY_LOG_MAX       32U /* 本地历史故障快照环形日志容量 (逐条独立存储，互不覆盖) */

typedef struct {
    uint16_t error_code;            /* 关联的全局错误码 (3.12 IR-12-ENUM-001) */
    uint16_t fault_code;            /* 关联的故障码 (3.14 BR-GL-063~078) */
    uint8_t  fault_level;           /* 致命等级 (Fault_Level_t) */
    uint8_t  joint_ch_id;           /* 触发关节/通道 ID (0:整机, 1~5:J1~J5) */
    uint8_t  is_cleared;            /* 生命周期状态: 0-当前激活中, 1-已清除回归正常 */
    uint8_t  auto_clearable;        /* 是否支持条件恢复自动清除: 1-支持, 0-必须人工复位且故障源消失 */
    uint32_t trigger_tick;          /* 故障触发时间节点 (ms) */
    uint32_t clear_tick;            /* 故障清除时间节点 (ms) */
    int16_t  snap_angle;            /* 触发时刻角度工况快照 (0.01°) */
    int16_t  snap_current;          /* 触发时刻电流工况快照 (mA) */
    uint16_t snap_strain;           /* 触发时刻力值(应变片)工况快照 */
    uint16_t snap_temp;             /* 触发时刻温度工况快照 (℃) */
} Fault_Snapshot_Log_t;

/* ============================================================================
 * 8. 全局错误码与故障码总控管理结构体 (聚合所有大类结构体与状态)
 * ============================================================================ */
typedef struct {
    /* --- 3.12 全局错误码 9 大类结构体 --- */
    ErrCat_01_Param_t           err_cat_param;          /* 0x01XX 通用参数类 */
    ErrCat_02_ModeState_t       err_cat_mode;           /* 0x02XX 模式与状态类 */
    ErrCat_03_MotorHw_t         err_cat_motor;          /* 0x03XX 电机硬件故障类 */
    ErrCat_04_Sensor_t          err_cat_sensor;         /* 0x04XX 传感器故障类 */
    ErrCat_05_Cooling_t         err_cat_cooling;        /* 0x05XX 散热系统故障类 */
    ErrCat_06_Comm_t            err_cat_comm;           /* 0x06XX 通信故障类 */
    ErrCat_07_Ota_t             err_cat_ota;            /* 0x07XX OTA升级相关类 */
    ErrCat_08_StorageSys_t      err_cat_storage;        /* 0x08XX 存储与系统故障类 */
    ErrCat_09_DebugPerm_t       err_cat_debug;          /* 0x09XX 调试权限类 */

    /* --- 3.14 故障码 6 大类结构体 --- */
    FaultCat_01_Sensor_t        fault_cat_sensor;       /* 0x01XX 传感器故障大类 */
    FaultCat_02_Comm_t          fault_cat_comm;         /* 0x02XX 通信故障大类 */
    FaultCat_03_ThermalPower_t  fault_cat_thermal;      /* 0x03XX 电机温控与电源大类 */
    FaultCat_04_MotionOverload_t fault_cat_motion;      /* 0x04XX 运动超程与过载大类 */
    FaultCat_05_ParamStorage_t  fault_cat_param;        /* 0x05XX 参数与存储大类 */
    FaultCat_06_SystemOta_t     fault_cat_sys;          /* 0x06XX 固件升级与系统复位大类 */

    /* --- 当前汇总状态 (按 FATAL > FAULT > WARN > INFO 优先级导出) --- */
    uint16_t                    top_error_code;         /* 当前最高优先级全局错误码 (无错误为 ERR_OK 0x0000) */
    uint16_t                    top_fault_code;         /* 当前最高优先级故障码 (无故障为 FAULT_CODE_NONE 0x0000) */
    uint8_t                     top_fault_level;        /* 当前最高致命等级 (Fault_Level_t) */
    uint8_t                     top_joint_id;           /* 最高优先级故障对应的关节/通道 ID */
    uint8_t                     motor_output_locked;    /* FATAL/一级严重故障电机锁止标志 (1:立即锁止输出) */
    uint8_t                     power_derate_active;    /* 降额保护标志 (1:触发限功率) */

    /* --- 多故障并发激活表 (按严重等级降序排列) --- */
    uint8_t                     active_count;
    Fault_Snapshot_Log_t        active_list[FAULT_ACTIVE_LIST_MAX];

    /* --- 历史故障快照库 (用于上位机复盘追溯) --- */
    uint16_t                    history_write_idx;
    uint16_t                    history_total_count;
    Fault_Snapshot_Log_t        history_log[FAULT_HISTORY_LOG_MAX];
} FaultError_Manager_t;

extern FaultError_Manager_t g_FaultErrMgr;

/* ============================================================================
 * 9. 公共链路 API 接口
 * ============================================================================ */

/** 初始化错误码与故障码管理器 */
#define MASTER_HALL_FB_TIMEOUT_MS       1000U /* 霍尔传感器反馈超时阈值 (1000ms) */

void FaultError_Init(void);

/** 根据全局错误码查询其对应的致命等级 (Fault_Level_t) */
Fault_Level_t FaultError_GetErrorLevel(uint16_t error_code);

/** 根据故障码查询其对应的故障等级 (Fault_Level_t) */
Fault_Level_t FaultError_GetFaultLevel(uint16_t fault_code);

/** 根据故障码映射关联的全局错误码 (3.14 -> 3.12 映射) */
uint16_t FaultError_MapFaultToError(uint16_t fault_code);

/**
 * @brief 触发/上报一条全局错误码 (更新对应大类结构体、激活列表、快照，并主动推送到 CAN 总线)
 * @param error_code   3.12 全局错误码 (Global_ErrorCode_t)
 * @param joint_ch_id  关节/通道号 (0:整机, 1~5:关节1~5)
 * @param send_can_now 是否立即通过 CAN FD 推送错误帧 (1:立即推送, 0:仅更新本地链路)
 */
void FaultError_ReportError(uint16_t error_code, uint8_t joint_ch_id, uint8_t send_can_now);

/**
 * @brief 触发/上报一条故障码 (更新对应大类结构体、激活列表、快照，并主动推送到 CAN 总线)
 * @param fault_code   3.14 故障码 (Global_FaultCode_t)
 * @param joint_ch_id  关节/通道号 (0:整机, 1~5:关节1~5)
 * @param send_can_now 是否立即通过 CAN FD 推送故障帧 (1:立即推送, 0:仅更新本地链路)
 */
void FaultError_ReportFault(uint16_t fault_code, uint8_t joint_ch_id, uint8_t send_can_now);

/**
 * @brief 条件恢复时自动清除可自愈的告警/故障 (遵循 IR-12-004 & 3.14 清除规则)
 * @param error_code   要清除的错误码 (0表示不指定)
 * @param fault_code   要清除的故障码 (0表示不指定)
 * @param joint_ch_id  关节/通道号 (0表示匹配所有通道)
 */
void FaultError_AutoClearIfRecovered(uint16_t error_code, uint16_t fault_code, uint8_t joint_ch_id);

/**
 * @brief 人工调用的故障复位接口 (遵循 IR-12-004：仅当故障源已消失时才允许清除 FAULT/FATAL)
 * @param fault_source_present 当前物理故障源是否仍然存在 (1:故障源未消除, 0:故障源已消除)
 * @retval 0: 复位成功; 非0: 复位失败并返回 ERR_RESET_FAIL (0x0205)
 */
uint16_t FaultError_ManualReset(uint8_t fault_source_present);

/**
 * @brief 处理从下位机 CAN FD 接收到的错误码/故障码报文 (在 HAL_FDCAN_RxFifo0Callback 中调用)
 * @param node_id      发送报文的下位机节点 ID (1~5)
 * @param msg_type     MSG_TYPE_FAULT_CODE (4) 或 MSG_TYPE_ERROR_CODE (5)
 * @param rx_data      CAN FD 数据段指针
 * @param rx_len       数据字节长度
 */
void FaultError_OnCanRxMsg(uint8_t node_id, uint8_t msg_type, const uint8_t *rx_data, uint8_t rx_len);

/**
 * @brief 构造 8 字节通用错误/故障上报帧 (满足 IR-12-002)
 */
void FaultError_BuildReportFrame(CAN_FaultError_Frame_t *out_frame, uint8_t is_fault_code);

/**
 * @brief 构造 32 字节多故障批量列表帧 (满足 IR-12-003，按 FATAL 优先排序)
 */
void FaultError_BuildMultiFaultFrame(CAN_MultiFault_Frame_t *out_frame);

/**
 * @brief 获取指定索引的历史故障快照 (满足 3.14.4 历史故障读取)
 * @param index        历史记录索引 (0 ~ history_total_count-1)
 * @param out_snapshot 输出快照结构体指针
 * @retval 1: 获取成功, 0: 索引无效
 */
uint8_t FaultError_GetHistorySnapshot(uint16_t index, Fault_Snapshot_Log_t *out_snapshot);

/**
 * @brief 主控端周期巡检 5 路霍尔传感器状态 (检测断线、数据异常、无反馈及下位机上报标志，满足 FR-TAC-009 / BR-GL-063 / BRGL026)
 * @param current_tick 当前系统滴答 (HAL_GetTick ms)
 * @retval 当前存在霍尔严重故障的关节位掩码 (Bit0~4 对应 J1~J5)
 */
uint8_t FaultError_CheckHallSensors(uint32_t current_tick);

/**
 * @brief 主控端周期巡检 3 路弯曲指应变片力传感器状态 (检测断线、数据异常、超量程饱和及下位机上报标志，满足 BR-GL-065 / BRGL026 / 3.12)
 * @param current_tick 当前系统滴答 (HAL_GetTick ms)
 * @retval 当前存在应变片严重故障的关节位掩码 (Bit0~2 对应 J1~J3)
 */
uint8_t FaultError_CheckStrainSensors(uint32_t current_tick);

/**
 * @brief 零点标定完成且霍尔校验正常后清除对应关节的霍尔故障 (满足 BR-GL-063 / BR-GL-064)
 * @param joint_ch_id 关节 ID (0:全部关节, 1~5:指定关节)
 */
void FaultError_ClearHallFaultOnZeroing(uint8_t joint_ch_id);

/**
 * @brief 散热系统周期巡检 (满足 FRSAF006: 检测风扇工作状态、识别水冷回路异常，散热部件异常时上报故障并限制电机最大输出力矩)
 * @param current_tick   当前系统滴答 (HAL_GetTick ms)
 * @param fan_running    风扇期望工作状态 (1:开启, 0:关闭)
 * @param max_temp_0_1c  当前最高驱动/板载温度 (0.1℃)
 * @retval 1: 散热系统异常 (限制电机最大输出力矩), 0: 正常
 */
uint8_t FaultError_CheckCoolingSystem(uint32_t current_tick, uint8_t fan_running, uint16_t max_temp_0_1c);

/**
 * @brief 清除非严重故障码 (满足需求：非严重故障码可清除，不影响手转动，但保留错误码记录)
 */
void FaultError_ClearNonFatalFaults(void);

#ifdef __cplusplus
}
#endif

#endif /* __FAULT_ERROR_H */
