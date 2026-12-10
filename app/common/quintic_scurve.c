/**
  ******************************************************************************
  * @file    quintic_scurve.c
  * @brief   五次多项式 S 型轨迹规划器实现（纯 C11，零 HAL 依赖）
  ******************************************************************************
  */

#include "quintic_scurve.h"

#include <math.h>
#include <stddef.h>

/** @addtogroup Low3_Common_Scurve_Functions
  * @{
  */

/**
  * @brief  根据起点、终点及速度/加速度约束计算五次多项式规划总时长并初始化状态
  * @note   若位移小于 1e-4 deg 则直接锁定终点，不进入插补；最小时长保护为 10ms。
  * @param  sc:             规划器实例指针（非空）
  * @param  start_pos:      起始位置 (deg)
  * @param  target_pos:     目标位置 (deg)
  * @param  max_vel_deg_s:  最大峰值速度约束 (deg/s，> 0)
  * @param  max_acc_deg_s2: 最大峰值加速度约束 (deg/s^2，> 0)
  * @retval STATUS_OK:        规划成功
  * @retval STATUS_ERR_PARAM: 空指针或约束 <= 0
  * @retval STATUS_ERR_RANGE: 浮点参数为 NaN/Inf
  */
Status_t Low3_Scurve_Plan(Low3_QuinticScurve_t *sc,
                          float start_pos,
                          float target_pos,
                          float max_vel_deg_s,
                          float max_acc_deg_s2) {
    if (sc == NULL) {
        return STATUS_ERR_PARAM;
    }
    if (!isfinite(start_pos) || !isfinite(target_pos) || !isfinite(max_vel_deg_s) ||
        !isfinite(max_acc_deg_s2)) {
        return STATUS_ERR_RANGE;
    }
    if (max_vel_deg_s <= 0.0f || max_acc_deg_s2 <= 0.0f) {
        return STATUS_ERR_PARAM;
    }

    const float delta = target_pos - start_pos;
    const float abs_delta = fabsf(delta);
    sc->start_pos = start_pos;
    sc->target_pos = target_pos;
    sc->delta_pos = delta;
    sc->elapsed_time_s = 0.0f;
    sc->current_ref_pos = start_pos;
    sc->current_ref_vel = 0.0f;

    if (abs_delta < 1e-4f) {
        sc->total_time_s = 0.0f;
        sc->is_planning = false;
        sc->current_ref_pos = target_pos;
        return STATUS_OK;
    }

    /* 五次多项式峰值速度 v_peak = 1.875 * |D| / T，峰值加速度 a_peak = 5.7735 * |D| / T^2 */
    const float t_vel = (1.875f * abs_delta) / max_vel_deg_s;
    const float t_acc = sqrtf((5.7735f * abs_delta) / max_acc_deg_s2);
    float total_t = (t_vel > t_acc) ? t_vel : t_acc;
    if (total_t < 0.01f) {
        total_t = 0.01f;
    }

    sc->total_time_s = total_t;
    sc->is_planning = true;
    return STATUS_OK;
}

/**
  * @brief  执行单周期五次多项式插补，输出当前参考位置与速度前馈
  * @note   多项式形式：s(u) = 10u^3 - 15u^4 + 6u^5，u = t / T ∈ [0, 1]。
  * @param  sc:   规划器实例指针（非空）
  * @param  dt_s: 当前控制周期步长 (s，>= 0)
  * @retval STATUS_OK:        插补更新成功
  * @retval STATUS_ERR_PARAM: 空指针或 dt_s < 0
  * @retval STATUS_ERR_RANGE: dt_s 为 NaN/Inf
  */
Status_t Low3_Scurve_Step(Low3_QuinticScurve_t *sc, float dt_s) {
    if (sc == NULL) {
        return STATUS_ERR_PARAM;
    }
    if (!isfinite(dt_s)) {
        return STATUS_ERR_RANGE;
    }
    if (dt_s < 0.0f) {
        return STATUS_ERR_PARAM;
    }
    if (!sc->is_planning || sc->total_time_s <= 0.0f) {
        sc->current_ref_pos = sc->target_pos;
        sc->current_ref_vel = 0.0f;
        sc->is_planning = false;
        return STATUS_OK;
    }

    sc->elapsed_time_s += dt_s;
    if (sc->elapsed_time_s >= sc->total_time_s) {
        sc->elapsed_time_s = sc->total_time_s;
        sc->current_ref_pos = sc->target_pos;
        sc->current_ref_vel = 0.0f;
        sc->is_planning = false;
        return STATUS_OK;
    }

    const float u = sc->elapsed_time_s / sc->total_time_s;
    const float u2 = u * u;
    const float u3 = u2 * u;
    const float u4 = u3 * u;
    const float u5 = u4 * u;

    const float s = 10.0f * u3 - 15.0f * u4 + 6.0f * u5;
    const float ds_du = 30.0f * u2 - 60.0f * u3 + 30.0f * u4;

    sc->current_ref_pos = sc->start_pos + sc->delta_pos * s;
    sc->current_ref_vel = (sc->delta_pos * ds_du) / sc->total_time_s;
    return STATUS_OK;
}

/**
  * @}
  */
