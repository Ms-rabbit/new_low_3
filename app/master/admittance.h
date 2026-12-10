/**
  ******************************************************************************
  * @file    admittance.h
  * @brief   三指五自由度灵巧手 - 弯曲指端导纳柔顺控制器头文件
  * @note    实现二阶动力学导纳方程求解: M*a + B*v + K*x = F_meas - F_ref
  *          在主控 MotionPlanTask 10ms 固定周期中解算顺应退让角
  ******************************************************************************
  */

#ifndef __ADMITTANCE_H__
#define __ADMITTANCE_H__

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ADM_PERIOD_MS          10U      /* 导纳计算周期 (ms), 与手指板应变片 10ms CAN 上报周期同步 */
#define ADM_FORCE_LPF_ALPHA    0.50f    /* 测力一阶平滑低通滤波系数 (0.0~1.0) */
#define ADM_MAX_VEL_DEG_S      90.0f    /* 导纳最大退让速度限幅 (deg/s) */
#define ADM_DT_MAX_S           0.030f   /* 积分时间步长安全上限 (s)，防止任务抢占导致大步长飞车 */

#define ADM_DEFAULT_DAMP_B     0.05f    /* 默认虚拟阻尼 (N·s/deg) */
#define ADM_DEFAULT_MASS_M     0.002f   /* 默认虚拟质量 (N·s^2/deg) */
#define ADM_DEFAULT_MAX_OFFSET 15.0f    /* 默认最大退让角度 (deg) */

/* 3 个弯曲手指的顺应退让方向: -1.0f 表示减小目标角度 (即向张开/卸力方向退让) */
extern const float ADM_OPEN_DIR[3];

/* 最大允许顺应退让角 (deg) */
extern float g_adm_max_offset_deg;

/* 关节实际下发的合成目标角度 (deg, 含导纳顺应偏移，供监测与跟踪误差判别) */
extern float g_bend_cmd_sent_deg[3];

/**
 * @brief 单关节导纳控制器运行时状态
 */
typedef struct {
    float x;           /* 当前顺应退让角位置偏移量 (deg, >= 0.0) */
    float v;           /* 当前顺应退让速度 (deg/s) */
    float a;           /* 当前加速度 (deg/s^2) */
    float f_filt;      /* 一阶平滑滤波后的实际受力 (N) */
    uint32_t last_tick;/* 上一次计算的时间戳 (ms) */
} Adm_State_t;

/**
 * @brief  初始化/复位指定关节的导纳状态 (使能/失能/急停/标零时调用)
 * @param  joint_idx: 关节索引 (0~2)
 * @param  now_ms: 当前系统 Tick (ms)
 */
void Adm_Reset(uint8_t joint_idx, uint32_t now_ms);

/**
 * @brief  传感器故障时冻结退让量 (速度清零，位置保持，严禁回弹)
 * @param  joint_idx: 关节索引 (0~2)
 * @param  now_ms: 当前系统 Tick (ms)
 */
void Adm_Freeze(uint8_t joint_idx, uint32_t now_ms);

/**
 * @brief  单步执行导纳微分方程求解 (半隐式辛欧拉法积分)
 * @param  joint_idx: 关节索引 (0~2)
 * @param  f_meas: 实测接触力 (N)
 * @param  f_ref: 期望接触力 (N)
 * @param  now_ms: 当前系统 Tick (ms)
 * @retval 最终输出的顺应退让角 (deg, >= 0.0)
 */
float Adm_Step(uint8_t joint_idx, float f_meas, float f_ref, uint32_t now_ms);

/**
 * @brief  导纳关闭时平滑斜坡衰减至零 (防止突变跳动)
 * @param  joint_idx: 关节索引 (0~2)
 * @param  now_ms: 当前系统 Tick (ms)
 * @retval 当前顺应退让角 (deg, >= 0.0)
 */
float Adm_DecayToZero(uint8_t joint_idx, uint32_t now_ms);

/**
 * @brief  获取指定关节当前的顺应退让角度
 * @param  joint_idx: 关节索引 (0~2)
 * @retval 顺应退让角度 (deg, >= 0.0)
 */
float Adm_GetOffset(uint8_t joint_idx);

#ifdef __cplusplus
}
#endif

#endif /* __ADMITTANCE_H__ */

