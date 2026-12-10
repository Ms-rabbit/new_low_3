/**
  ******************************************************************************
  * @file    protocol.h
  * @brief   主控板上位机 USB CustomHID 协议栈接口（Layer 3 protocol/master/）
  * @details 架构职责：
  *          - 定义上位机 64 字节 HID 报文帧头（0x55AA）、命令双缓冲结构体、
  *            反馈快照结构体（Fb_Snapshot_t）及帧解析/组包接口；
  *          - 指令码与参数 ID 契约统一引用 protocol/low3_usb_protocol.h。
  * @note    用法说明：
  *          1. USB CustomHID 接收回调调用协议解析函数（ISR 安全写入双缓冲）；
  *          2. FreeRTOS 任务通过读双缓冲获取最新控制指令，并周期打包遥测快照经 USB 上传。
  ******************************************************************************
  */
#ifndef __PROTOCOL_H
#define __PROTOCOL_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stdint.h"
#include "stddef.h"
#include "fault_error.h"
#include "plat/bus/usb_hid_bus.h"

#define PROTOCOL_HEADER_VALUE   0x55AA

/* Commands */
#define CMD_SYS_CTRL            0x01
#define CMD_TARGET_CTRL         0x02
#define CMD_FORCE_CTRL          0x03
#define CMD_ZERO_CALIB          0x04
#define CMD_ZEROING             0x04
#define CMD_GRASP_CTRL          0x05
#define CMD_PARAM_READ          0x06
#define CMD_PARAM_WRITE         0x07
#define CMD_VERSION_QUERY       0x10
#define CMD_CALIB_ACK           0x11
#define CMD_STATUS_FEEDBACK     0x12
#define CMD_FAULT_LIST_REPORT   0x13 /* 新增：多故障并发列表查询/上报 (IR-12-003) */
#define CMD_FAULT_SNAPSHOT_READ 0x14 /* 新增：历史故障快照读取 (IR-12-005 / 3.14.4) */
#define CMD_RAW_DEBUG_FEEDBACK  0x15 /* 新增：科研调试原始裸数据上报 (46B) */
#define CMD_PARAM_ACK           0x16 /* 新增：参数读写应答帧 */

/* OTA 固件升级指令集 (0x20 ~ 0x24) */
#define CMD_OTA_START           0x20 /* 请求进入升级并擦除目标区 */
#define CMD_OTA_DATA            0x21 /* 下发 48B 对齐固件分片 */
#define CMD_OTA_VERIFY          0x22 /* 触发整包 CRC32 校验与提交 */
#define CMD_OTA_REBOOT          0x23 /* 复位生效 */
#define CMD_OTA_ACK             0x24 /* 统一 OTA 应答包 */

/* 参数 ID 枚举 (CMD_PARAM_READ / CMD_PARAM_WRITE) */
#define PARAM_ID_TELEMETRY_PERIOD   0x01 /* 上报周期 (单位: ms) */
#define PARAM_ID_TELEMETRY_MODE     0x02 /* 上报数据类型 (1:观看, 2:调试, 3:交替) */
#define PARAM_ID_COMM_TIMEOUT_LIMIT 0x03 /* 通信超时判定阈值 (单位: ms, FRSAF007) */
#define PARAM_ID_TIMEOUT_POLICY     0x04 /* 超时安全策略 (0:失能释放, 1:保持姿态, FRSAF007) */
#define PARAM_ID_STRAIN_FAULT_POLICY 0x05 /* 应变片故障策略 (0:停止力控退回位置模式, 1:保持力控, FRSAF005) */
#define PARAM_ID_FAULT_OVERRIDE_MASK 0x06 /* 故障码屏蔽与单指调试模式掩码 (Bit0~4: J1~J5屏蔽位, Bit7: 全局屏蔽使能) */

/* 通信超时策略定义 (FRSAF007) */
#define TIMEOUT_POLICY_DISABLE          0x00 /* 电机失能释放 */
#define TIMEOUT_POLICY_HOLD_POSE        0x01 /* 保持当前姿态就地锁死 */

/* 应变片故障策略定义 (FRSAF005) */
#define STRAIN_FAULT_POLICY_STOP_FORCE  0x00 /* 停止力控模式退回纯位置控制 */
#define STRAIN_FAULT_POLICY_KEEP_FORCE  0x01 /* 维持力控模式继续运行 */
#define PARAM_ID_FORCE_LIMIT_ALL    0x10 /* 最大夹持力上限 (mN) */
#define PARAM_ID_FORCE_KP_ALL       0x11 /* 力控刚度 (0.01 N/°) */
#define PARAM_ID_FORCE_SENS_ALL     0x12 /* 微力灵敏度 (mN) */
#define PARAM_ID_FORCE_DAMP_ALL     0x13 /* 导纳虚拟阻尼 (0.0001 N·s/°) */
#define PARAM_ID_FORCE_MASS_ALL     0x14 /* 导纳虚拟质量 (1e-6 N·s²/°) */
#define PARAM_ID_ADM_ENABLE         0x15 /* 导纳控制使能 (0:禁用, 1:启用) */
#define PARAM_ID_ADM_MAX_OFFSET     0x16 /* 导纳最大退让角度 (0.01°) */
#define PARAM_ID_BEND_LIMIT_MIN     0x20 /* 弯曲关节最小限位 (0.01°) */
#define PARAM_ID_BEND_LIMIT_MAX     0x21 /* 弯曲关节最大限位 (0.01°) */
#define PARAM_ID_WAVE_LIMIT_MIN     0x22 /* 侧摆关节最小限位 (0.01°) */
#define PARAM_ID_WAVE_LIMIT_MAX     0x23 /* 侧摆关节最大限位 (0.01°) */
#define PARAM_ID_BEND_MAX_VEL       0x24 /* 弯曲最大速度 (pulse/s) */
#define PARAM_ID_WAVE_PID_KP        0x25 /* 侧摆位置 PID Kp (0.01) */

#define PARAM_ID_STRAIN_ZERO_OFFSET 0x30 /* 应变片零点基线 Offset (count) */
#define PARAM_ID_STRAIN_SCALE       0x31 /* 应变片力标定系数 (0.0001 N/ct, 默认 85) */
#define PARAM_ID_STRAIN_CALIB_J1_S1 0x32 /* J1 应变片 S1 上电标定值 (低16位:100次采样基准ADC, 高16位:DAC补偿值) */
#define PARAM_ID_STRAIN_CALIB_J1_S2 0x33 /* J1 应变片 S2 上电标定值 (低16位:100次采样基准ADC, 高16位:DAC补偿值) */
#define PARAM_ID_STRAIN_CALIB_J2_S1 0x34 /* J2 应变片 S1 上电标定值 (低16位:100次采样基准ADC, 高16位:DAC补偿值) */
#define PARAM_ID_STRAIN_CALIB_J2_S2 0x35 /* J2 应变片 S2 上电标定值 (低16位:100次采样基准ADC, 高16位:DAC补偿值) */
#define PARAM_ID_STRAIN_CALIB_J3_S1 0x36 /* J3 应变片 S1 上电标定值 (低16位:100次采样基准ADC, 高16位:DAC补偿值) */
#define PARAM_ID_STRAIN_CALIB_J3_S2 0x37 /* J3 应变片 S2 上电标定值 (低16位:100次采样基准ADC, 高16位:DAC补偿值) */

#define CALIB_TYPE_HALL_ZERO        0x01 /* 霍尔机械零点标定 */
#define CALIB_TYPE_STRAIN_TARE      0x02 /* 应变片100次采样去皮基准标定 */

#define PARAM_ID_HALL_ZERO_J1       0x40 /* J1 霍尔绝对零位偏置 */
#define PARAM_ID_HALL_ZERO_J2       0x41 /* J2 霍尔绝对零位偏置 */
#define PARAM_ID_HALL_ZERO_J3       0x42 /* J3 霍尔绝对零位偏置 */
#define PARAM_ID_HALL_ZERO_J4       0x43 /* J4 霍尔绝对零位偏置 */
#define PARAM_ID_HALL_ZERO_J5       0x44 /* J5 霍尔绝对零位偏置 */

#define PARAM_ID_FILTER_ALPHA_WAVE  0x50 /* 侧摆霍尔低通滤波系数 Alpha (0.01, 默认 35) */
#define PARAM_ID_FILTER_ALPHA_KTH   0x51 /* 弯曲磁编码平滑滤波系数 Alpha (0.01, 默认 30) */
#define PARAM_ID_FILTER_ALPHA_TEMP  0x52 /* 温度滤波系数 Alpha (0.01, 默认 15) */
#define PARAM_ID_FILTER_EKF_Q       0x53 /* TinyEKF 过程噪声协方差 Q (0.001, 默认 50) */
#define PARAM_ID_FILTER_EKF_R       0x54 /* TinyEKF 测量噪声协方差 R (0.01, 默认 1012) */

#define PARAM_ID_RESTORE_DEFAULT    0xF0 /* 恢复出厂设置 */
#define PARAM_ID_SAVE_TO_FLASH      0xFF /* 参数固化保存至片上 Flash */
#define PARAM_ID_SAVE_TO_FLASH      0xFF /* 参数固化保存 */

/* 遥测数据流模式 */
#define TELEMETRY_MODE_OBSERVE      1 /* 实际物理数据 (角度°/接触力N/电流mA) */
#define TELEMETRY_MODE_RAW_DEBUG    2 /* 科研调试原始裸数据 (霍尔cts/裸ADC/脉冲) */
#define TELEMETRY_MODE_ALTERNATE    3 /* 双模式交替轮询 */

#define DATA_TYPE_OBSERVE           0x01
#define DATA_TYPE_RAW_DEBUG         0x02

/* System Control Values */
#define SYS_CTRL_DISABLE        0x00
#define SYS_CTRL_ENABLE         0x01
#define SYS_CTRL_CLEAR_FAULT        0x02
#define SYS_CTRL_ESTOP              0x03 /* 急停停止控制 (FR007) */
#define SYS_CTRL_CLEAR_NON_FATAL    0x04 /* 清除非严重故障码 (不影响手转动，保留错误码记录) */
#define SYS_CTRL_SET_FAULT_OVERRIDE 0x05 /* 设置故障码屏蔽/单指测试放行模式 (joint_mask: 关节屏蔽掩码, stop_mode: 1使能/0禁用) */

/* 停止模式配置 (FR007 Stop Mode) */
#define STOP_MODE_SMOOTH        0x00 /* 减速平稳停机 (按受控减速度斜坡平滑降速至0并闭环保持) */
#define STOP_MODE_FAST          0x01 /* 快速停机 (瞬时锁定当前实际位置，高刚度快速抱死制动) */

/* Control Modes */
#define CTRL_MODE_POSITION      0x01
#define CTRL_MODE_COMPLIANT     0x02

/* ============================================================
 * USB 上位机 16 位故障码 Bitfield 定义 (对齐 usb_communication_specification.md 4.3 节)
 * ============================================================ */
#define USB_ERR_BUS_OVER_VOLTAGE     (1U << 0)  /* Bit 0: 母线过压 (>28V) */
#define USB_ERR_BUS_UNDER_VOLTAGE    (1U << 1)  /* Bit 1: 母线欠压 (<20V) */
#define USB_ERR_JOINT0_OVER_CURRENT  (1U << 2)  /* Bit 2: 关节0 (J1) 堵转过流 */
#define USB_ERR_JOINT1_OVER_CURRENT  (1U << 3)  /* Bit 3: 关节1 (J2) 堵转过流 */
#define USB_ERR_JOINT2_OVER_CURRENT  (1U << 4)  /* Bit 4: 关节2 (J3) 堵转过流 */
#define USB_ERR_JOINT3_OVER_CURRENT  (1U << 5)  /* Bit 5: 关节3 (J4) 堵转过流 */
#define USB_ERR_JOINT4_OVER_CURRENT  (1U << 6)  /* Bit 6: 关节4 (J5) 堵转过流 */
#define USB_ERR_TARGET_OUT_OF_RANGE  (1U << 7)  /* Bit 7: 目标角度超出软件限位 */
#define USB_ERR_ESTOP_ACTIVE         (1U << 8)  /* Bit 8: 系统急停锁止 (FR007) */
#define USB_STAT_CONTACT_J1          (1U << 9)  /* Bit 9:  J1 弯曲指尖微力接触触发 (FR-FC-007) */
#define USB_STAT_CONTACT_J2          (1U << 10) /* Bit 10: J2 弯曲指尖微力接触触发 (FR-FC-007) */
#define USB_STAT_CONTACT_J3          (1U << 11) /* Bit 11: J3 弯曲指尖微力接触触发 (FR-FC-007) */
#define USB_STAT_FORCE_SATURATED     (1U << 12) /* Bit 12: 夹持力达到上限进入恒力柔顺锁存 (FR-FC-006) */
#define USB_ERR_STRAIN_FAULT         (1U << 13) /* Bit 13: 指尖应变片力传感故障 (断路/短路/信号饱和) */
#define USB_ERR_OVER_TEMPERATURE     (1U << 14) /* Bit 14: 腔体超温 (>65℃) */
#define USB_ERR_USB_TIMEOUT          (1U << 15) /* Bit 15: USB 离线超时保护 (>1000ms) */

/* 关节角度软件限位 (单位: 0.01度) */
#define JOINT_BEND_MIN_LIMIT_0_01DEG   (-10000) /* J1~J3 弯曲关节最小角度: -100.00° */
#define JOINT_BEND_MAX_LIMIT_0_01DEG   ( 3000)  /* J1~J3 弯曲关节最大角度: +30.00° */
#define JOINT_WAVE_MIN_LIMIT_0_01DEG   (-500)   /* J4~J5 侧摆关节最小角度: -5.00° */
#define JOINT_WAVE_MAX_LIMIT_0_01DEG   ( 9000)  /* J4~J5 侧摆关节最大角度: +90.00° */

/* 关节角度软件限位 (单位: 度, float) */
#define JOINT_BEND_MIN_LIMIT_DEG       (-100.0f)
#define JOINT_BEND_MAX_LIMIT_DEG       ( 30.0f)
#define JOINT_WAVE_MIN_LIMIT_DEG       (-5.0f)
#define JOINT_WAVE_MAX_LIMIT_DEG       ( 90.0f)

#pragma pack(push, 1)

typedef struct {
    uint16_t header;
    uint8_t  length;
    uint8_t  command;
} Protocol_Header_t;

typedef struct {
    uint8_t sys_ctrl;    /* SYS_CTRL_DISABLE / SYS_CTRL_ENABLE / SYS_CTRL_CLEAR_FAULT / SYS_CTRL_ESTOP */
    uint8_t joint_mask;  /* 0x00或0x1F: 全部关节; Bit 0~4: 独立控制 J1~J5 (1:目标控制, 0:保持原状) */
    uint8_t stop_mode;   /* STOP_MODE_SMOOTH (0: 减速平稳停机) / STOP_MODE_FAST (1: 快速停机) */
} Cmd_SysCtrl_Payload_t;

typedef struct {
    uint8_t  ctrl_mode;
    int16_t  target_val0;
    int16_t  target_val1;
    int16_t  target_val2;
    int16_t  target_val3;
    int16_t  target_val4;
} Cmd_TargetCtrl_Payload_t;

typedef struct {
    uint8_t  ctrl_mode;
    int16_t  target_val0;
    int16_t  target_val1;
    int16_t  target_val2;
    int16_t  target_val3;
    int16_t  target_val4;
    int16_t  target_mid0; // J1 弯曲指中蜷缩目标 (0.01°)
    int16_t  target_mid1; // J2 弯曲指中蜷缩目标 (0.01°)
    int16_t  target_mid2; // J3 弯曲指中蜷缩目标 (0.01°)
} Cmd_TargetCtrl_DualStage_Payload_t;

typedef struct {
    uint8_t node_id; /* 0: 所有节点 (1~5), 1~5: 指定节点 */
} Cmd_ZeroCalib_Payload_t;

/* CMD_FORCE_CTRL = 0x03: 力控参数与场景配置载荷 (FR-FC-006 / FR-FC-007) */
typedef struct {
    uint8_t  joint_mask;        /* 目标关节掩码: Bit 0..2 对应 J1..J3, 0x07 为全部弯曲关节 */
    uint16_t max_force_mN;      /* 最大夹持力上限 (单位: mN, 范围 200 ~ 20000 mN, 对应 0.2N ~ 20N) */
    uint16_t stiffness_Kp;      /* 力控虚拟刚度系数 (单位: 0.01 N/°, 范围 10 ~ 500, 即 0.10 ~ 5.00 N/°) */
    uint16_t sensitivity_mN;   /* 微力接触响应灵敏度/死区 (单位: mN, 范围 20 ~ 500 mN, 即 0.02N ~ 0.50N) */
    uint8_t  save_to_flash;     /* 是否持久化保存 (0: 临时生效, 1: 固化保存) */
} Cmd_ForceCtrl_Payload_t;

typedef struct {
    uint8_t  sys_state;  /* 0x00: Disabled, 0x01: Running, 0xFF: Fault */
    uint16_t err_code;   /* [IR-12-002] 全局错误码/故障码 (无故障时为 0x0000) */
    int16_t  cur_p[5];
    int16_t  cur_i[5];
    uint16_t temp[5];    /* 温度 */
    int16_t  strain1[3]; /* 弯曲应变片1 */
    int16_t  strain2[3]; /* 弯曲应变片2 */
    uint8_t  rgb_state;  /* 主控RGB状态 */
    uint8_t  pump_state; /* 主控水泵状态 */
    uint16_t mag_raw[5]; /* 5关节磁编码 (0..2: 弯曲手指 KTH7823 芯片磁编码原始16位计数值; 3..4: 侧摆角度 0.01°) */
} Ack_Status_Payload_t;

/* CMD_RAW_DEBUG_FEEDBACK = 0x15: 科研调试原始数据报文载荷 (定长 52 字节) */
typedef struct {
    uint8_t  data_type;         /* 0x02: 科研调试原始数据区分位 (DataTypeRawDebug) */
    uint8_t  reserved;          /* 预留字节 (0x00) */
    uint16_t raw_hall[5];       /* 5 路原始霍尔 (0..2: Bend KTH7823 raw counts, 3..4: Wave 原始编码) */
    int16_t  raw_strain1[3];    /* 3 弯曲指原始应变片 S1 裸读数 */
    int16_t  raw_strain2[3];    /* 3 弯曲指原始应变片 S2 裸读数 */
    int32_t  motor_pos[3];      /* 3 弯曲指 TMC6460 32位电机内部位置 */
    int16_t  motor_tqe[3];      /* 3 弯曲指 TMC6460 原始力矩 Iq */
    uint16_t raw_temp[5];       /* 5 关节温度传感器 12位裸 ADC 读数 (0..2: Bend, 3..4: Wave) */
} Ack_RawDebug_Payload_t;

/* CMD_PARAM_WRITE = 0x07: 参数写入载荷 (5 字节) */
typedef struct {
    uint8_t param_id;
    int32_t param_val;
} Cmd_ParamWrite_Payload_t;

/* CMD_PARAM_READ = 0x06: 参数读取载荷 (1 字节) */
typedef struct {
    uint8_t param_id;
} Cmd_ParamRead_Payload_t;

/* CMD_PARAM_ACK = 0x16: 参数读写应答载荷 (6 字节) */
typedef struct {
    uint8_t param_id;
    uint8_t status;     /* 0x00: OK, 0x01: Error */
    int32_t param_val;
} Ack_Param_Payload_t;

/* CMD_VERSION_QUERY = 0x10 回包载荷 */
typedef struct {
    uint8_t  hw_ver[3];     /* 硬件版本 [Major, Minor, Patch] */
    uint8_t  fw_ver[3];     /* 固件版本 [Major, Minor, Patch] */
    uint8_t  dev_type;      /* 设备类型 (0x01: Master, 0x02: Bend, 0x03: Wave) */
    char     build_date[12];/* "Mmm dd yyyy" */
    char     build_time[9]; /* "hh:mm:ss" */
    uint8_t  node_id;       /* 节点 ID (0: Master, 1~3: Bend, 4~5: Wave) */
    uint8_t  chip_uid[12];  /* 96位芯片硬件唯一 UID */
} Ack_Version_Payload_t;

#pragma pack(pop)

/* State machine for parsing */
typedef enum {
    STATE_WAIT_HEADER_1 = 0,
    STATE_WAIT_HEADER_2,
    STATE_WAIT_LENGTH,
    STATE_WAIT_COMMAND,
    STATE_WAIT_PAYLOAD,
    STATE_WAIT_CRC_1,
    STATE_WAIT_CRC_2
} Protocol_State_t;

/* ============================================================
 * 双缓冲数据结构
 * ============================================================
 *
 * 系统中存在两个方向的共享数据，两个方向分别用独立的双缓冲保护：
 *
 * 方向 A：USB中断 ──写──> Cmd_Snapshot_t ──读──> 主循环
 *   内容：PC 下发的控制指令（目标角度、控制模式、使能状态）
 *   写入：Protocol_ParseBuffer() 内部（USB中断上下文）
 *   读取：主循环通过 Protocol_GetCmd() 获取
 *
 * 方向 B：主循环 ──写──> Fb_Snapshot_t ──读──> USB中断
 *   内容：实际电机状态（编码器角度、相电流、故障码）
 *   写入：主循环通过 Protocol_UpdateFeedback() 写入
 *   读取：Protocol_SendStatusFeedback() 内部（USB中断上下文）
 *
 * 安全性证明（适用于单核 ARM Cortex-M4）：
 *   - 中断与主循环不会真正并发执行，中断只会抢占主循环
 *   - 双缓冲保证写方和读方始终操作不同的缓冲区（索引互补）
 *   - 缓冲区切换仅需一次字节写入（STRB 指令），ARM 上天然原子
 *   - 切换发生时读方已完成（因为切换由写方在中断退出后执行），
 *     下一次中断/主循环运行时才看到新索引，不存在切换中途读取的情况
 * ============================================================ */

/**
 * @brief 命令快照：由USB中断填写，主循环读取
 *        通过 Protocol_GetCmd() 安全获取
 */
typedef struct {
    uint8_t  sys_ctrl;      /* SYS_CTRL_DISABLE / SYS_CTRL_ENABLE / SYS_CTRL_CLEAR_FAULT / SYS_CTRL_ESTOP */
    uint8_t  joint_mask;    /* 关节掩码 (Bit 0..4 对应 J1..J5, 0x1F 为全部) */
    uint8_t  stop_mode;     /* STOP_MODE_SMOOTH / STOP_MODE_FAST */
    uint8_t  ctrl_mode;     /* CTRL_MODE_POSITION / CTRL_MODE_COMPLIANT */
    int16_t  target_val[5]; /* 目标值（可能是角度0.01°或力矩mA，具体由控制模式/应用决定） */
    int16_t  target_mid[3]; /* 3个弯曲手指的第二阶段 (指中蜷缩) 目标角度 (单位: 0.01°) */
} Cmd_Snapshot_t;

/**
 * @brief 反馈快照：由主循环填写，USB中断读取
 *        通过 Protocol_UpdateFeedback() 安全写入
 */
typedef struct {
    uint8_t  sys_state;      /* 实际系统状态 0x00:停止 0x01:运行 0xFF:故障 */
    uint16_t usb_err_code;   /* 16-bit Bitfield 对齐上位机规范 (usb_communication_specification.md 4.3节) */
    uint16_t err_code;       /* [IR-12-002] 全局错误码 (3.12 IR-12-ENUM-001, 无故障时为 0x0000) */
    int16_t  cur_p[5];       /* 实际关节角度，单位 0.01° */
    int16_t  cur_i[5];       /* 实际关节电流，单位 mA */
    uint16_t temp[5];        /* 温度 */
    int16_t  strain1[3];     /* 弯曲应变片1 */
    int16_t  strain2[3];     /* 弯曲应变片2 */
    uint8_t  rgb_state;      /* 主控RGB状态 */
    uint8_t  pump_state;     /* 主控水泵状态 */
    uint16_t fault_code;     /* [3.14] 当前最高优先级故障码 (BR-GL-063~078) */
    uint8_t  fault_level;    /* [IR-12-002] 致命等级 (0:INFO, 1:WARN, 2:FAULT, 3:FATAL) */
    uint8_t  fault_joint_id; /* [IR-12-002] 故障关节/通道号 (0:整机, 1~5:J1~J5) */
    uint16_t mag_raw[5];     /* 5关节磁编码 (0..2: KTH7823 芯片计数值, 3..4: 侧摆角度) */
    int32_t  motor_pos[3];   /* 3 弯曲指 TMC6460 32位电机原始内部位置 */
    int16_t  motor_tqe[3];   /* 3 弯曲指 TMC6460 原始力矩 Iq */
    uint16_t wave_raw_temp[2];/* 2 侧摆指 NTC 12位裸 ADC 读数 */
    uint16_t raw_temp[5];     /* 5 关节温度传感器 12位裸 ADC 读数 (0..2: Bend, 3..4: Wave) */
    uint8_t  stage[3];        /* 3 弯曲指当前所处阶段 (0: 基节, 1: 指中) */
    int16_t  cur_mid_p[3];    /* 3 弯曲指指中当前实际蜷缩角度 (0.01°) */
} Fb_Snapshot_t;

/* ============================================================
 * 公共接口
 * ============================================================ */

/** Protocol_Init: 初始化协议层及双缓冲区 */
void Protocol_Init(void);

/** Protocol_BindUsbBus: 绑定底层 USB CustomHID 逻辑总线（Layer 1 plat::usb_hid_bus） */
void Protocol_BindUsbBus(UsbHidBus_t *bus);

/** Protocol_ParseBuffer: 喂入原始字节流（在USB中断中调用）*/
void Protocol_ParseByte(uint8_t data);
void Protocol_ParseBuffer(uint8_t *buf, uint16_t len);

/**
 * @brief  Protocol_GetCmd
 *         主循环调用：原子性地读取最新指令快照
 * @param  out  指向主循环提供的本地 Cmd_Snapshot_t 变量
 * @note   内部使用双缓冲，调用时无需关中断
 */
void Protocol_GetCmd(Cmd_Snapshot_t *out);

/**
 * @brief  Protocol_UpdateFeedback
 *         主循环调用：原子性地更新反馈快照（编码器角度、相电流、故障码）
 * @param  snapshot  指向主循环填好的最新 Fb_Snapshot_t 数据
 * @note   内部使用双缓冲，调用时无需关中断
 */
void Protocol_UpdateFeedback(const Fb_Snapshot_t *snapshot);

/** USB发送底层接口（委托已绑定的 plat::usb_hid_bus 发送 64B HID 报文） */
void Protocol_SendPacket(uint8_t *data, uint16_t len);

/** 内部接口：在协议解析完成后自动发送状态回包（USB中断上下文调用）*/
void Protocol_SendStatusFeedback(void);
void Protocol_SendRawDebugFeedback(void);
void Protocol_SendTelemetry(void);
void Protocol_SendParamAck(const Ack_Param_Payload_t *ack);
void Protocol_SendVersionInfo(uint8_t target_node);

/** 遥测上报模式 (1: 观看, 2: 调试, 3: 交替) 与上报周期 (ms) */
extern volatile uint8_t  g_telemetry_mode;
extern volatile uint16_t g_telemetry_period_ms;

/** 置零指令触发标志与目标节点 (由USB接收置位，主循环/运动规划任务读取并清零) */
extern volatile uint8_t g_zero_calib_trigger;
extern volatile uint8_t g_zero_calib_node;
extern volatile uint8_t g_strain_tare_trigger;
extern volatile uint8_t g_strain_tare_node;

/** 使能控制序列与独立关节使能状态 */
extern volatile uint32_t g_sys_ctrl_seq;
extern volatile uint8_t  g_joint_enable[5];

/** 目标角度超出软件限位故障标志 */
extern volatile uint8_t  g_target_out_of_range_err;

/** 急停状态与停止模式 (FR007: 0: 减速平稳停机, 1: 快速停机) */
extern volatile uint8_t  g_estop_active;
extern volatile uint8_t  g_estop_mode;
extern volatile uint16_t g_comm_timeout_limit_ms; /* FRSAF007: 通信超时判定阈值 (ms) */
extern volatile uint8_t  g_fault_override_mask;    /* 故障码屏蔽与单指调试模式掩码 */
extern volatile uint8_t  g_comm_timeout_policy;   /* FRSAF007: 超时策略 (0:失能释放, 1:保持姿态) */
extern volatile uint8_t  g_strain_fault_policy;   /* FRSAF005: 应变片故障策略 (0:停止力控, 1:保持) */
extern volatile uint8_t  g_cooling_derate_active; /* FRSAF006: 散热异常降额限矩生效标志 */

/**
 * @brief 力控参数与实时微力感知结构体 (FR-FC-006 / FR-FC-007)
 */
typedef struct {
    float   max_force_N;        /* 最大夹持力 (单位: N, 例如 5.0N) */
    float   stiffness_Kp;       /* 虚拟力控刚度 (单位: N/°, 例如 0.50 N/°) */
    float   sensitivity_N;      /* 响应灵敏度 / 微力接触判定阈值 (单位: N, 例如 0.05N = 50mN) */
    uint8_t contact_state;      /* 实时微力接触状态 (0: 离空, 1: 轻微接触) */
    float   current_force_N;    /* 实时解算滤波后的指尖实际作用力 (单位: N) */
    float   adm_damp_B;         /* 导纳虚拟阻尼 (单位: N·s/°, 默认 0.05) */
    float   adm_mass_M;         /* 导纳虚拟质量 (单位: N·s²/°, 默认 0.002) */
    uint8_t adm_enable;         /* 导纳控制使能 (0: 禁用, 1: 启用) */
} Joint_ForceConfig_t;

extern Joint_ForceConfig_t g_joint_force_cfg[3];
extern volatile uint8_t    g_force_saturated_flag;

void Protocol_SendOtaAck(const void *ack_payload);

#ifdef __cplusplus
}
#endif

#endif /* __PROTOCOL_H */
