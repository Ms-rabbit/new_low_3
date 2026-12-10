/**
  ******************************************************************************
  * @file    admittance.c
  * @brief   三指五自由度灵巧手 - 弯曲指端导纳柔顺控制器实现（MCU 实时任务调用）
  * @details 求解二阶动力学导纳方程 M*a + B*v + K*x = F_meas - F_ref，
  *          内置一阶测力低通滤波、32 位时间戳无符号防回绕、防 NaN 冻结与单向退让限幅。
  ******************************************************************************
  */

#include "admittance.h"
#include "master_app_bridge.h"
#include "protocol.h"
#include <math.h>

/** @addtogroup Low3_Master_Admittance_Variables
  * @{
  */

/* 3 个弯曲手指默认向张开方向退让 (减小弯曲角) */
const float ADM_OPEN_DIR[3] = {-1.0f, -1.0f, -1.0f};

/* 最大允许顺应退让角 (deg)，默认 15.0° */
float g_adm_max_offset_deg = ADM_DEFAULT_MAX_OFFSET;

/* 关节实际下发的合成目标角度 (deg) */
float g_bend_cmd_sent_deg[3] = {0.0f, 0.0f, 0.0f};

static Adm_State_t s_adm[3];

/**
  * @}
  */

/** @addtogroup Low3_Master_Admittance_Exported_Functions
  * @{
  */

/**
  * @brief  初始化/复位指定弯曲关节的导纳运行状态
  * @note   在关节使能、失能、急停或重新标零时调用，避免残留退让量引起冲击。
  * @param  joint_idx: 弯曲关节索引 (0..2)
  * @param  now_ms:    当前系统 Tick 时间戳 (ms)
  * @retval None
  */
void Adm_Reset(uint8_t joint_idx, uint32_t now_ms)
{
    if (joint_idx >= 3U) {
        return;
    }
    s_adm[joint_idx].x = 0.0f;
    s_adm[joint_idx].v = 0.0f;
    s_adm[joint_idx].a = 0.0f;
    s_adm[joint_idx].f_filt = 0.0f;
    s_adm[joint_idx].last_tick = now_ms;
    MasterApp_Bridge_ResetAdmittance(joint_idx, now_ms);
}

/**
  * @brief  冻结指定弯曲关节的导纳速度与加速度，保持当前位置偏移量不回弹
  * @note   应变片故障、CAN 断线或测力异常时调用。
  * @param  joint_idx: 弯曲关节索引 (0..2)
  * @param  now_ms:    当前系统 Tick 时间戳 (ms)
  * @retval None
  */
void Adm_Freeze(uint8_t joint_idx, uint32_t now_ms)
{
    if (joint_idx >= 3U) {
        return;
    }
    s_adm[joint_idx].v = 0.0f;
    s_adm[joint_idx].a = 0.0f;
    s_adm[joint_idx].last_tick = now_ms;
    MasterApp_Bridge_FreezeAdmittance(joint_idx, now_ms);
}

/**
  * @brief  单步求解二阶导纳微分方程（半隐式欧拉法），输出当前顺应退让角
  * @note   在 MotionPlanTask 10ms 周期中调用；遇 NaN/Inf 时自动冻结并返回安全值。
  * @param  joint_idx: 弯曲关节索引 (0..2)
  * @param  f_meas:    实测接触力 (N)
  * @param  f_ref:     期望接触力阈值 (N)
  * @param  now_ms:    当前系统 Tick 时间戳 (ms)
  * @retval 当前顺应退让角 (deg，范围 [0, g_adm_max_offset_deg])
  */
float Adm_Step(uint8_t joint_idx, float f_meas, float f_ref, uint32_t now_ms)
{
    if (joint_idx >= 3U) {
        return 0.0f;
    }
    Adm_State_t *s = &s_adm[joint_idx];
    if (!isfinite(f_meas) || !isfinite(f_ref)) {
        Adm_Freeze(joint_idx, now_ms);
        return s->x;
    }
    const Joint_ForceConfig_t *cfg = &g_joint_force_cfg[joint_idx];

    const uint32_t dt_ms = (uint32_t)(now_ms - s->last_tick);
    float dt = (float)dt_ms * 0.001f;
    s->last_tick = now_ms;

    if (dt <= 0.0f) {
        return s->x;
    }
    if (dt > ADM_DT_MAX_S) {
        dt = ADM_DT_MAX_S;
    }

    /* 1. 测力一阶平滑低通滤波 */
    s->f_filt += ADM_FORCE_LPF_ALPHA * (f_meas - s->f_filt);

    /* 2. 计算力误差: 仅当外力超过期望力 f_ref 时产生正驱动力退让 */
    float f_err = s->f_filt - f_ref;
    if (f_err < 0.0f) {
        f_err = 0.0f;
    }

    /* 3. 获取虚拟物理参数 M, B, K */
    float K = cfg->stiffness_Kp;
    float B = cfg->adm_damp_B;
    float M = cfg->adm_mass_M;

    /* 边界保护，防止除以零 */
    if (K < 0.01f)   K = 0.01f;
    if (B < 0.001f)  B = 0.001f;

    /* 4. 求解导纳动力学方程: M * a + B * v + K * x = f_err */
    if (M > 1e-6f) {
        /* 二阶导纳模型: 计算加速度 a = (f_err - B*v - K*x) / M */
        s->a = (f_err - B * s->v - K * s->x) / M;
        /* 半隐式辛欧拉法 (Semi-implicit Euler): 先积分速度，再用更新后的速度积分位移 */
        s->v += s->a * dt;
    } else {
        /* 一阶导纳退化模型 (M -> 0): v = (f_err - K*x) / B */
        s->a = 0.0f;
        s->v = (f_err - K * s->x) / B;
    }

    /* 速度限幅 */
    if (s->v > ADM_MAX_VEL_DEG_S)  s->v = ADM_MAX_VEL_DEG_S;
    if (s->v < -ADM_MAX_VEL_DEG_S) s->v = -ADM_MAX_VEL_DEG_S;

    /* 积分位移（防 NaN 兜底） */
    if (!isfinite(s->a) || !isfinite(s->v)) {
        Adm_Freeze(joint_idx, now_ms);
        return s->x;
    }
    s->x += s->v * dt;
    if (!isfinite(s->x)) {
        s->x = 0.0f;
        s->v = 0.0f;
        s->a = 0.0f;
        return 0.0f;
    }

    /* 5. 抗积分饱和与单向退让约束 (x 严格约束在 [0, g_adm_max_offset_deg]) */
    if (s->x <= 0.0f) {
        s->x = 0.0f;
        if (s->v < 0.0f) s->v = 0.0f; /* 抵拢零位时清空向内速度，消除反向累积迟滞 */
    } else if (s->x >= g_adm_max_offset_deg) {
        s->x = g_adm_max_offset_deg;
        if (s->v > 0.0f) s->v = 0.0f; /* 撞退让上限时清空外推速度 */
    }

    (void)MasterApp_Bridge_StepAdmittance(joint_idx, f_meas, f_ref, now_ms);
    return s->x;
}

/**
  * @brief  退出导纳模式时以 20 deg/s 平滑斜坡衰减退让角至零，防止位置突变
  * @param  joint_idx: 弯曲关节索引 (0..2)
  * @param  now_ms:    当前系统 Tick 时间戳 (ms)
  * @retval 衰减后的当前退让角 (deg >= 0)
  */
float Adm_DecayToZero(uint8_t joint_idx, uint32_t now_ms)
{
    if (joint_idx >= 3U) {
        return 0.0f;
    }
    Adm_State_t *s = &s_adm[joint_idx];

    const uint32_t dt_ms = (uint32_t)(now_ms - s->last_tick);
    float dt = (float)dt_ms * 0.001f;
    s->last_tick = now_ms;

    if (dt <= 0.0f) {
        return s->x;
    }
    if (dt > ADM_DT_MAX_S) {
        dt = ADM_DT_MAX_S;
    }

    s->v = 0.0f;
    s->a = 0.0f;

    /* 以 20.0 deg/s 的平稳斜率衰减回零 */
    if (s->x > 0.0f) {
        s->x -= 20.0f * dt;
        if (s->x < 0.0f) {
            s->x = 0.0f;
        }
    }
    return s->x;
}

/**
  * @brief  查询指定弯曲关节当前的顺应退让角度
  * @param  joint_idx: 弯曲关节索引 (0..2)
  * @retval 当前退让角 (deg >= 0)；索引越界返回 0.0f
  */
float Adm_GetOffset(uint8_t joint_idx)
{
    if (joint_idx >= 3U) {
        return 0.0f;
    }
    return s_adm[joint_idx].x;
}

/**
  * @}
  */
