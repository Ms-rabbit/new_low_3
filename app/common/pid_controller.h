/**
  ******************************************************************************
  * @file    pid_controller.h
  * @brief   通用带微分低通与角度过零处理的 PID 控制器头文件（纯 C11，零 HAL 依赖）
  * @details 供 low_finger_wave / low_finger_bend 双目标复用，内置空指针校验与防 NaN 保护。
  ******************************************************************************
  */
#ifndef LOW3_APP_PID_CONTROLLER_H
#define LOW3_APP_PID_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>

#include "plat/base/status.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
  * @brief PID 控制器参数与内部状态结构体
  */
typedef struct {
    float kp;               /*!< 比例增益 */
    float ki;               /*!< 积分增益 */
    float kd;               /*!< 微分增益 */
    float tau;              /*!< 微分一阶低通滤波时间常数 (s) */
    float lim_min;          /*!< 输出下限 */
    float lim_max;          /*!< 输出上限 */
    float lim_min_int;      /*!< 积分项抗饱和下限 */
    float lim_max_int;      /*!< 积分项抗饱和上限 */
    float sample_time_s;    /*!< 固定控制采样周期 (s，例如 1kHz 为 0.001f) */

    float integrator;       /*!< 当前积分累积值 */
    float prev_error;       /*!< 上一周期误差值 */
    float differentiator;   /*!< 当前滤波后微分项 */
    float prev_measurement; /*!< 上一周期传感器实测值 */
    float out;              /*!< 当前限幅后的输出值 */

    bool is_angle;          /*!< 是否启用 360° 角度圆周过零最短路径处理 */
} Low3_PidController_t;

/**
  * @brief  初始化/复位 PID 控制器内部状态（清除积分、微分与历史采样）
  * @param  pid: PID 控制器实例指针（非空）
  * @retval STATUS_OK:        复位成功
  * @retval STATUS_ERR_PARAM: pid 为空指针
  */
Status_t Low3_Pid_Init(Low3_PidController_t *pid);

/**
  * @brief  执行单步 PID 闭环计算并输出限幅控制量
  * @param  pid:         PID 控制器实例指针（非空）
  * @param  setpoint:    目标设定值
  * @param  measurement: 当前实测反馈值
  * @param  out_cmd:     [输出] 限幅后的控制输出指针（非空）
  * @retval STATUS_OK:        计算成功
  * @retval STATUS_ERR_PARAM: 空指针或采样周期非法
  * @retval STATUS_ERR_RANGE: 输入或计算结果出现 NaN/Inf（已自动清零输出）
  */
Status_t Low3_Pid_Update(Low3_PidController_t *pid,
                         float setpoint,
                         float measurement,
                         float *out_cmd);

#ifdef __cplusplus
}
#endif

#endif /* LOW3_APP_PID_CONTROLLER_H */
