/**
  ******************************************************************************
  * @file    wave_app.hpp
  * @brief   侧摆指（low_finger_wave）核心业务装配类声明（Layer 3）
  * @details 架构职责：
  *          - 作为侧摆指关节控制核心，零全局实例、零堆分配、noexcept；
  *          - 装配 Layer 2 组件：Kth7823 磁编码器、PwmMotorDriver PWM 电机驱动、
  *            NtcSensor 温度与热保护、Sdk_PidController_t 位置 PID；
  *          - 通过纯 C 契约 Wave_HwOps_t + void *ctx 注入底层硬件，MCU 与 PC 单测共用。
  * @note    用法说明：
  *          1. 上层（wave_app_bridge.cpp 或单测）构造 WaveFingerApp 并调用 Init()；
  *          2. CAN 收到目标角度或 PID 参数时调用 SetTargetAngleDeg() / SetPidGains()；
  *          3. 1kHz 控制节拍调用 Step()，内部执行编码器采样、PID 解算、热保护门控与 PWM 输出。
  ******************************************************************************
  */
#ifndef LOW3_APP_WAVE_APP_HPP
#define LOW3_APP_WAVE_APP_HPP

#include <cstdint>

#include "board_config.h"
#include "low3_can_protocol.h"
#include "plat/base/status.h"
#include "sdk/encoder/kth7823.hpp"
#include "sdk/motion/pid_controller.h"
#include "sdk/motor/pwm_motor_driver.hpp"
#include "sdk/temperature/ntc_sensor.hpp"
#include "wave_hw.h"

namespace low3::app {

/**
  * @brief 摆动指 1kHz 控制周期输出的遥测快照结构体
  */
struct WaveTelemetry {
    uint16_t raw_angle = 0U;        /*!< 磁编码器 16 位原始码值 */
    float angle_deg = 0.0f;         /*!< 归一化后的关节角度 (deg) */
    uint16_t raw_temp_adc = 0U;     /*!< NTC 温度传感器原始 ADC 值 */
    float temp_deg_c = 25.0f;       /*!< 卡尔曼滤波解算后的温度 (°C) */
    sdk::temperature::ThermalLevel thermal_level =
        sdk::temperature::ThermalLevel::Normal; /*!< 三级热保护状态 */
    uint8_t hall_fault_mask = LOW3_HALL_FAULT_NONE; /*!< 编码器故障掩码 */
    bool motor_enabled = false;     /*!< 当前电机使能状态 */
};

/**
  * @brief 摆动指业务装配类（单轴 PWM 直流电机 + KTH7823 + NTC）
  */
class WaveFingerApp {
public:
    /**
      * @brief  构造摆动指业务实例并初始化内部 SDK 器件驱动与 PID 参数
      * @param  cfg:    板级静态配置（节点 ID、CAN ID、软限位、电机方向极性）
      * @param  hw_ops: 板级硬件操作表（纯 C11 函数指针集合）
      * @param  hw_ctx: 透传给 hw_ops 的板级硬件上下文指针
      */
    WaveFingerApp(const Low3_JointBoardConfig_t &cfg,
                  const Wave_HwOps_t &hw_ops,
                  void *hw_ctx) noexcept;

    /**
      * @brief  设置摆动关节目标角度（带防 NaN 校验与板级软限位钳位）
      * @note   若传入 NaN/Inf，会立即失能电机并返回 STATUS_ERR_RANGE。
      * @param  target_deg: 目标角度 (deg)
      * @retval STATUS_OK:        设定成功
      * @retval STATUS_ERR_RANGE: target_deg 非有限数值（已自动失能保护）
      */
    Status_t setTargetAngleDeg(float target_deg) noexcept;

    /**
      * @brief  使能或失能摆动指电机驱动输出
      * @param  enable: true 使能闭环驱动，false 失能并停止输出
      * @retval STATUS_OK:           切换成功
      * @retval STATUS_ERR_PARAM:    hw_ops.motor_enable 回调为空
      * @retval STATUS_ERR_HARDWARE: 底层驱动使能失败
      */
    Status_t setMotorEnable(bool enable) noexcept;

    /**
      * @brief  1kHz 控制周期主步进：编码器/温度采样 -> 故障与过温门控 -> PID -> PWM 输出
      * @note   在主循环或 1ms 定时任务中周期调用；若发生过温切断将自动失能并返回 STATUS_ERR_FAULT。
      * @param  out_telemetry: [可选输出] 遥测快照指针（允许为 nullptr）
      * @retval STATUS_OK:           周期执行正常
      * @retval STATUS_ERR_PARAM:    必要硬件回调未注入
      * @retval STATUS_ERR_RANGE:    PID 输出非有限数值（已紧急停机）
      * @retval STATUS_ERR_FAULT:    触发高温 Cutoff 热保护切断
      * @retval STATUS_ERR_HARDWARE: 编码器断线/无反馈或驱动初始化/输出异常
      */
    Status_t step1kHz(WaveTelemetry *out_telemetry = nullptr) noexcept;

    /**
      * @brief  清除编码器与电机驱动中已锁存的故障标志
      * @note   需在确认硬件恢复正常后由上位机清错指令调用。
      * @retval None
      */
    void clearFaults() noexcept;

private:
    static bool encSpiXfer(void *ctx, uint16_t tx_cmd, uint16_t *p_rx_data) noexcept;
    static void pwmSetEnable(void *ctx, bool enable) noexcept;
    static void pwmSetDirection(void *ctx, bool forward) noexcept;
    static void pwmSetDuty(void *ctx, uint16_t duty_permille) noexcept;
    static bool tempReadRaw(void *ctx, uint16_t *p_raw_adc) noexcept;

    Low3_JointBoardConfig_t cfg_{};
    Wave_HwOps_t hw_{};
    void *hw_ctx_ = nullptr;

    Kth7823HwOps_t kth_hw_ops_{};
    PwmMotorHwOps_t pwm_hw_ops_{};
    TempHwOps_t temp_hw_ops_{};

    sdk::encoder::Kth7823 encoder_;
    sdk::motor::PwmMotorDriver motor_;
    sdk::temperature::NtcSensor temp_sensor_;
    Sdk_PidController_t pid_{};

    float target_angle_deg_ = 0.0f;
    uint16_t last_raw_temp_adc_ = 0U;
    uint8_t pending_dir_ = 0U;
    bool motor_enabled_ = false;
    bool initialized_ = false;
};

}  // namespace low3::app

#endif  // LOW3_APP_WAVE_APP_HPP
