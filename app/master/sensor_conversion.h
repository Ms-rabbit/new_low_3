/**
  ******************************************************************************
  * @file    sensor_conversion.h
  * @brief   主控板产品级传感器标定换算与滤波接口（Layer 3）
  * @details 架构职责：
  *          - 存放本型号三指灵巧手专属的物理量标定系数（霍尔编码器角度、TMC 电机位置、
  *            指尖应变片牛顿力换算、NTC 温度换算）及动态滤波参数；
  *          - 属于产品特性业务层，故放置在 app/master/ 而非 bsp/ 或公共 SDK。
  * @note    用法说明：
  *          1. 上电由 flash_storage 加载滤波与标定参数；
  *          2. CAN 收到关节原始遥测帧后，调用本模块函数转换为物理工程量再上报上位机。
  ******************************************************************************
  */
#ifndef __SENSOR_CONVERSION_H__
#define __SENSOR_CONVERSION_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "stdint.h"
#include "stdbool.h"
#include "math.h"

/* ============================================================
 * 物理常数与转换系数定义
 * ============================================================ */
#define MOTOR_PULSES_PER_REV        1858149.0f  /* TMC6460 电机内部编码器每转脉冲数 */
#define BEND_GEAR_RATIO             40.0f       /* 弯曲手指机构减速比 (40:1) */
#define KTH7823_COUNTS_PER_REV      65536.0f    /* KTH7823 芯片磁编码器 16位全量程计数值 */
#define BEND_TORQUE_TO_MA_RATIO     27.594411f  /* TMC6460 力矩寄存器到物理电流 mA 换算系数 */

/* ============================================================
 * 应变片实测标定参数定义 (物理过原点无截距最小二乘拟合数据)
 * 硬件通道映射:
 * 放大器 3 (OPAMP3) -> ADC1_IN12 (PB1) -> Strain 1 (指尖)
 * 放大器 2 (OPAMP2) -> ADC2_IN3  (PA6) -> Strain 2 (指中)
 * ============================================================ */
/* 指中 (Strain 1 - 对应放大器 3 / ADC1): 受压时 ADC 变小，偏差为负 */
#define STRAIN1_MID_BASELINE_ADC        2069.33f    /* 0N 基准 ADC 均值 */
#define STRAIN1_MID_K_GAIN             -0.073214f   /* 转换增益系数 k (负数，受压ADC减小时产生正向力) */
#define STRAIN1_MID_B_OFFSET            0.0f        /* 零点偏置 b (N) */
#define STRAIN1_MID_SCALE_N_PER_CT      0.073214f   /* 比例绝对值系数 (|k|) */

/* 指尖 (Strain 2 - 对应放大器 2 / ADC2): 受压时 ADC 变大，偏差为正 */
#define STRAIN2_TIP_BASELINE_ADC        2072.27f    /* 0N 基准 ADC 均值 */
#define STRAIN2_TIP_K_GAIN              0.067127f   /* 转换增益系数 k (正数，受压ADC增大时产生正向力) */
#define STRAIN2_TIP_B_OFFSET            0.0f        /* 零点偏置 b (N) */
#define STRAIN2_TIP_SCALE_N_PER_CT      0.067127f   /* 比例绝对值系数 (|k|) */

/* 别名兼容映射 */
#define STRAIN1_TIP_BASELINE_ADC        STRAIN1_MID_BASELINE_ADC
#define STRAIN1_TIP_K_GAIN              STRAIN1_MID_K_GAIN
#define STRAIN1_TIP_B_OFFSET            STRAIN1_MID_B_OFFSET
#define STRAIN1_TIP_SCALE_N_PER_CT      STRAIN1_MID_SCALE_N_PER_CT

#define STRAIN2_MID_BASELINE_ADC        STRAIN2_TIP_BASELINE_ADC
#define STRAIN2_MID_K_GAIN              STRAIN2_TIP_K_GAIN
#define STRAIN2_MID_B_OFFSET            STRAIN2_TIP_B_OFFSET
#define STRAIN2_MID_SCALE_N_PER_CT      STRAIN2_TIP_SCALE_N_PER_CT

#define STRAIN_SCALE_N_PER_COUNT        0.067127f   /* 默认基准比例系数 (以指尖为基准，1 count ≈ 67.13 mN) */
#define STRAIN_FORCE_DEADBAND_N         0.15f       /* 软死区基准门限 (N) */

/* ============================================================
 * 应变片三层高精密滤波与静止自愈参数定义
 * ============================================================ */
#define STRAIN_MEDIAN_WINDOW_SIZE       5           /* 5点滑动窗口中值滤波深度 (剔除DAC瞬变与PWM毛刺) */
#define STRAIN_DRIFT_QUIET_TICKS        150         /* 静止自适应判定门限 (~1.5秒持续无扰动，以10ms周期计) */
#define STRAIN_DRIFT_ABS_FORCE_TH       0.55f       /* 静止判定的微力绝对值上限 (N，高于此判定为真实受力即刻冻结) */
#define STRAIN_DRIFT_DELTA_ADC_TH       2           /* 静止判定的单周期最大跳变 (counts) */
#define STRAIN_DRIFT_LEARN_RATE         0.005f      /* 零点自愈跟踪学习率 (极慢速吸收温漂残余，约1.5s吸收1字) */
#define STRAIN_SOFT_DEADBAND_N          0.15f       /* 连续平滑软死区门限 (N，从 0.00N 平滑无阶跃起步) */



/* 滤波系数默认值定义 (0.0f ~ 1.0f，权重越大响应越快，越小滤波越强) */
#define WAVE_HALL_FILTER_ALPHA      0.35f       /* Wave 侧摆霍尔低通滤波系数 */
#define KTH7823_FILTER_ALPHA        0.30f       /* KTH7823 芯片磁编码平滑滤波系数 */
#define TEMP_FILTER_ALPHA           0.15f       /* NTC 温度缓慢变化低通滤波系数 */

/* 动态可配置滤波与标定变量声明 */
extern float g_wave_hall_filter_alpha;
extern float g_kth7823_filter_alpha;
extern float g_temp_filter_alpha;
extern float g_strain_scale_n_per_ct;

/**
 * @brief  根据全局配置更新内部转换与滤波参数
 */
void SensorConv_UpdateConfig(void);

/**
 * @brief  初始化数据转换与滤波上下文
 */
void SensorConv_Init(void);

/**
 * @brief  TMC6460 电机 32 位原始脉冲转物理实际关节角度 (用于正常电机闭环位置控制)
 * @param  motor_pos: TMC6460 real_pos (32位有符号整数)
 * @retval 物理关节角度 (单位: 度 °)
 */
float SensorConv_BendMotorPosToDeg(int32_t motor_pos);

/**
 * @brief  KTH7823 芯片磁编码 16 位原始码转关节物理角度 (供观测手指实际姿态用，带跳变拦截与滤波)
 * @param  raw_counts: 16位 SPI 采样值 (0~65535)
 * @param  bend_idx: 弯曲指索引 (0~2 对应 J1~J3)
 * @retval 芯片实际测量角度 (单位: 度 °, 0.0° ~ 360.0°)
 */
float SensorConv_BendKth7823ToDeg(uint16_t raw_counts, uint8_t bend_idx);

/**
 * @brief  Wave 侧摆芯片霍尔角度滤波平滑处理 (补齐滤波功能)
 * @param  raw_angle_0_01deg: 小 MCU 上报的相对角度 (单位: 0.01°)
 * @param  wave_idx: 侧摆指索引 (0~1 对应 J4~J5)
 * @retval 滤波平滑后的侧摆角度 (单位: 0.01°)
 */
int16_t SensorConv_WaveHallToDeg001(int16_t raw_angle_0_01deg, uint8_t wave_idx);

/**
 * @brief  NTC 热敏电阻 ADC 采样值转物理摄氏度 (支持 Wave 裸 ADC 与 Bend 统一换算)
 * @param  adc_raw: 12位 ADC 采样原始值 (0~4095)
 * @param  node_idx: 节点索引 (0~4 对应 5 个手指)
 * @retval 物理温度 (单位: 0.1°C，例如 250 代表 25.0°C)
 */
int16_t SensorConv_NtcAdcToDegC01(uint16_t adc_raw, uint8_t node_idx);

/**
 * @brief  指尖 (Strain1 - 放大器3) ADC 读数换算物理力 (N)
 * @param  strain1: S1 通道读数 (去皮后 ADC 偏差值)
 * @retval 指尖物理力 (单位: 牛顿 N)
 */
float SensorConv_ProcessStrain1Mid(int16_t strain1, uint8_t joint_idx);
float SensorConv_ProcessStrain2Tip(int16_t strain2, uint8_t joint_idx);
float SensorConv_ProcessStrain1Tip(int16_t strain1, uint8_t joint_idx);
float SensorConv_ProcessStrain2Mid(int16_t strain2, uint8_t joint_idx);
float SensorConv_Strain1TipToForceN(int16_t strain1);

/**
 * @brief  指中 (Strain2 - 放大器2) ADC 读数换算物理力 (N)
 * @param  strain2: S2 通道读数 (去皮后 ADC 偏差值)
 * @retval 指中物理力 (单位: 牛顿 N)
 */
float SensorConv_Strain2MidToForceN(int16_t strain2);

/* 兼容保留旧函数名称接口 */
float SensorConv_Strain1MidToForceN(int16_t strain1);
float SensorConv_Strain2TipToForceN(int16_t strain2);

/**
 * @brief  应变片双通道采样值融合与物理力 (N) 换算 (含通道健康度隔离与指中/指尖独立标定换算)
 * @param  strain1: S1 通道读数 (指中)
 * @param  strain2: S2 通道读数 (指尖)
 * @param  joint_idx: 关节索引 (0~2 对应 J1~J3)
 * @retval 实际接触力 (单位: 牛顿 N)
 */
float SensorConv_StrainToForceN(int16_t strain1, int16_t strain2, uint8_t joint_idx);

/**
 * @brief  TMC6460 电机实际力矩电流转物理电流 mA (RMS)
 * @param  motor_tqe: 32位力矩寄存器 (高16位为 Iq)
 * @retval 物理电流 (单位: mA)
 */
int16_t SensorConv_BendTorqueToCurrentMa(int32_t motor_tqe);

/**
 * @brief  Wave 侧摆电机等效负载电流估算 (根据位置偏差与转速动态计算)
 * @param  target_deg: 目标角度 (°)
 * @param  actual_deg: 实际角度 (°)
 * @param  rpm: 实测转速 (RPM)
 * @param  is_enabled: 是否使能
 * @retval 估算负载电流 (单位: mA)
 */
int16_t SensorConv_WaveEstimateCurrentMa(float target_deg, float actual_deg, float rpm, uint8_t is_enabled);

#ifdef __cplusplus
}
#endif

#endif /* __SENSOR_CONVERSION_H__ */
