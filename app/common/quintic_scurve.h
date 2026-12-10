/**
  ******************************************************************************
  * @file    quintic_scurve.h
  * @brief   五次多项式 S 型轨迹规划器头文件（纯 C11，零 HAL 依赖）
  * @details 保证起止位置、速度、加速度连续（C2 连续），避免关节启停冲击，
  *          支持 PC 宿主机单测与 STM32G4 弯曲指固件复用。
  ******************************************************************************
  */
#ifndef LOW3_APP_QUINTIC_SCURVE_H
#define LOW3_APP_QUINTIC_SCURVE_H

#include <stdbool.h>

#include "plat/base/status.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
  * @brief 五次多项式 S 曲线规划器运行时状态结构体
  */
typedef struct {
    float start_pos;       /*!< 轨迹起点位置 (deg) */
    float target_pos;      /*!< 轨迹目标位置 (deg) */
    float delta_pos;       /*!< 总位移量 target_pos - start_pos (deg) */
    float total_time_s;    /*!< 规划总时长 (s) */
    float elapsed_time_s;  /*!< 当前已执行时间 (s) */
    bool is_planning;      /*!< 是否正在规划执行中 */
    float current_ref_pos; /*!< 当前周期插补参考位置 (deg) */
    float current_ref_vel; /*!< 当前周期插补参考速度前馈 (deg/s) */
} Low3_QuinticScurve_t;

/**
  * @brief  生成一段新的五次多项式 S 型平滑轨迹
  * @note   当目标位置变化时调用一次；随后每周期调用 Low3_Scurve_Step() 推进插补。
  * @param  sc:             规划器实例指针（非空）
  * @param  start_pos:      当前起始位置 (deg)
  * @param  target_pos:     期望目标位置 (deg)
  * @param  max_vel_deg_s:  最大允许峰值速度 (deg/s，须 > 0)
  * @param  max_acc_deg_s2: 最大允许峰值加速度 (deg/s^2，须 > 0)
  * @retval STATUS_OK:        规划成功
  * @retval STATUS_ERR_PARAM: 空指针或速度/加速度约束 <= 0
  * @retval STATUS_ERR_RANGE: 任一浮点入参为 NaN/Inf
  */
Status_t Low3_Scurve_Plan(Low3_QuinticScurve_t *sc,
                          float start_pos,
                          float target_pos,
                          float max_vel_deg_s,
                          float max_acc_deg_s2);

/**
  * @brief  按控制周期步长推进 S 曲线插补，更新 current_ref_pos 与 current_ref_vel
  * @note   在 1kHz 控制循环中周期调用（dt_s = 0.001f）；到达终点后自动置 is_planning = false。
  * @param  sc:   规划器实例指针（非空）
  * @param  dt_s: 步进时间间隔 (s，须 >= 0)
  * @retval STATUS_OK:        步进成功
  * @retval STATUS_ERR_PARAM: 空指针或 dt_s < 0
  * @retval STATUS_ERR_RANGE: dt_s 为 NaN/Inf
  */
Status_t Low3_Scurve_Step(Low3_QuinticScurve_t *sc, float dt_s);

#ifdef __cplusplus
}
#endif

#endif /* LOW3_APP_QUINTIC_SCURVE_H */
