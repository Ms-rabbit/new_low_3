/**
  ******************************************************************************
  * @file    pid_controller.c
  * @brief   通用单精度 PID 控制器实现（纯 C11，零 HAL 依赖）
  * @details 采用测量值微分（Derivative-on-Measurement）与带通低通滤波，
  *          支持抗积分饱和、360° 角度过零最短路径解算与全链路防 NaN 保护。
  ******************************************************************************
  */

#include "pid_controller.h"

#include <math.h>
#include <stddef.h>

/** @addtogroup Low3_Common_PID_Functions
  * @{
  */

/**
  * @brief  初始化/复位 PID 控制器内部运行状态（积分、微分与历史采样清零）
  * @note   调用前需先由调用方配置好 kp/ki/kd/tau/lim_min/lim_max/sample_time_s 参数；
  *         电机重新使能、急停恢复或模式切换时建议调用本函数清除历史累积量。
  * @param  pid: PID 控制器实例指针（非空）
  * @retval STATUS_OK:        复位成功
  * @retval STATUS_ERR_PARAM: pid 指针为空
  */
Status_t Low3_Pid_Init(Low3_PidController_t *pid) {
    if (pid == NULL) {
        return STATUS_ERR_PARAM;
    }

    pid->integrator = 0.0f;
    pid->prev_error = 0.0f;
    pid->differentiator = 0.0f;
    pid->prev_measurement = 0.0f;
    pid->out = 0.0f;
    return STATUS_OK;
}

/**
  * @brief  执行单步 PID 闭环解算并输出安全限幅后的控制量
  * @note   在固定控制周期（如 1kHz，sample_time_s = 0.001f）内周期调用。
  *         当输入或中间计算出现 NaN/Inf 时，强制清零输出并返回 STATUS_ERR_RANGE。
  * @param  pid:         PID 控制器实例指针（非空）
  * @param  setpoint:    目标设定值（如目标角度 deg）
  * @param  measurement: 当前传感器实测值（如当前角度 deg）
  * @param  out_cmd:     [输出] 限幅后的控制量指针（非空）
  * @retval STATUS_OK:        计算成功，out_cmd 有效
  * @retval STATUS_ERR_PARAM: 空指针或采样周期 sample_time_s <= 0
  * @retval STATUS_ERR_RANGE: 输入或计算结果出现 NaN/Inf（已自动清零输出）
  */
Status_t Low3_Pid_Update(Low3_PidController_t *pid,
                         float setpoint,
                         float measurement,
                         float *out_cmd) {
    if (pid == NULL || out_cmd == NULL) {
        return STATUS_ERR_PARAM;
    }
    if (!isfinite(setpoint) || !isfinite(measurement)) {
        pid->out = 0.0f;
        *out_cmd = 0.0f;
        return STATUS_ERR_RANGE;
    }
    if (pid->sample_time_s <= 0.0f) {
        pid->out = 0.0f;
        *out_cmd = 0.0f;
        return STATUS_ERR_PARAM;
    }

    float error = setpoint - measurement;
    if (pid->is_angle) {
        if (error > 180.0f) {
            error -= 360.0f;
        } else if (error < -180.0f) {
            error += 360.0f;
        }
    }

    const float proportional = pid->kp * error;

    pid->integrator =
        pid->integrator + 0.5f * pid->ki * pid->sample_time_s * (error + pid->prev_error);
    if (pid->integrator > pid->lim_max_int) {
        pid->integrator = pid->lim_max_int;
    } else if (pid->integrator < pid->lim_min_int) {
        pid->integrator = pid->lim_min_int;
    }

    float diff_meas = measurement - pid->prev_measurement;
    if (pid->is_angle) {
        if (diff_meas > 180.0f) {
            diff_meas -= 360.0f;
        } else if (diff_meas < -180.0f) {
            diff_meas += 360.0f;
        }
    }

    const float denom = 2.0f * pid->tau + pid->sample_time_s;
    if (!isfinite(denom) || denom <= 0.0f) {
        pid->out = 0.0f;
        *out_cmd = 0.0f;
        return STATUS_ERR_PARAM;
    }

    pid->differentiator =
        -(2.0f * pid->kd * diff_meas + (2.0f * pid->tau - pid->sample_time_s) * pid->differentiator) /
        denom;

    float output = proportional + pid->integrator + pid->differentiator;
    if (!isfinite(output)) {
        pid->out = 0.0f;
        *out_cmd = 0.0f;
        return STATUS_ERR_RANGE;
    }

    if (output > pid->lim_max) {
        output = pid->lim_max;
    } else if (output < pid->lim_min) {
        output = pid->lim_min;
    }

    pid->out = output;
    pid->prev_error = error;
    pid->prev_measurement = measurement;
    *out_cmd = output;
    return STATUS_OK;
}

/**
  * @}
  */
