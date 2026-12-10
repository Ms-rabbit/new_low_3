/**
  ******************************************************************************
  * @file    PID.c
  * @brief   弯曲指板 (low_finger_bend) 存量 PID 接口桥接实现
  * @details 将原有 PIDController 接口统一委托给 Layer 3 公共算法库
  *          app/common/pid_controller.c，并默认开启 360° 圆周最短路径解算与防 NaN 保护。
  ******************************************************************************
  */

#include "PID.h"

#include <stddef.h>

#include "sdk/motion/pid_controller.h"

/** @addtogroup Low3_Bend_PID_Private_Functions
  * @{
  */

/**
  * @brief  将存量 PIDController 结构体字段同步至 Layer 3 Sdk_PidController_t
  * @param  src: 存量 PID 结构体只读指针
  * @param  dst: Layer 3 PID 结构体输出指针
  * @retval None
  */
static void syncToLow3(const PIDController *src, Sdk_PidController_t *dst) {
    dst->kp = src->Kp;
    dst->ki = src->Ki;
    dst->kd = src->Kd;
    dst->tau = src->tau;
    dst->lim_min = src->limMin;
    dst->lim_max = src->limMax;
    dst->lim_min_int = src->limMinInt;
    dst->lim_max_int = src->limMaxInt;
    dst->sample_time_s = src->T;
    dst->is_angle = true; /* bend PID 默认按 360 度圆周最短路径计算 */
    dst->integrator = src->integrator;
    dst->prev_error = src->prevError;
    dst->differentiator = src->differentiator;
    dst->prev_measurement = src->prevMeasurement;
    dst->out = src->out;
}

/**
  * @brief  将 Layer 3 Sdk_PidController_t 更新后的运行状态回写至存量结构体
  * @param  src: Layer 3 PID 结构体只读指针
  * @param  dst: 存量 PID 结构体输出指针
  * @retval None
  */
static void syncFromLow3(const Sdk_PidController_t *src, PIDController *dst) {
    dst->integrator = src->integrator;
    dst->prevError = src->prev_error;
    dst->differentiator = src->differentiator;
    dst->prevMeasurement = src->prev_measurement;
    dst->out = src->out;
}

/**
  * @}
  */

/** @addtogroup Low3_Bend_PID_Exported_Functions
  * @{
  */

/**
  * @brief  初始化/复位弯曲指 PID 控制器内部状态
  * @param  pid: PID 控制器实例指针
  * @retval None
  */
void PIDController_Init(PIDController *pid) {
    if (pid == NULL) {
        return;
    }
    Sdk_PidController_t core = {0};
    syncToLow3(pid, &core);
    (void)Sdk_Pid_Init(&core);
    syncFromLow3(&core, pid);
}

/**
  * @brief  执行单步弯曲指 PID 计算（360° 过零处理 + 内置 NaN/Inf 安全清零保护）
  * @param  pid:         PID 控制器实例指针
  * @param  setpoint:    目标角度 (deg)
  * @param  measurement: 当前实测角度 (deg)
  * @retval 限幅后的 PID 输出量（参数异常或 NaN 时安全返回 0.0f）
  */
float PIDController_Update(PIDController *pid, float setpoint, float measurement) {
    if (pid == NULL) {
        return 0.0f;
    }
    Sdk_PidController_t core = {0};
    syncToLow3(pid, &core);
    float out_cmd = 0.0f;
    if (Sdk_Pid_Update(&core, setpoint, measurement, &out_cmd) != STATUS_OK) {
        out_cmd = 0.0f;
    }
    syncFromLow3(&core, pid);
    return out_cmd;
}

/**
  * @}
  */
