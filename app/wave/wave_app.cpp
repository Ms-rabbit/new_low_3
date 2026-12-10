/**
  ******************************************************************************
  * @file    wave_app.cpp
  * @brief   侧摆指（low_finger_wave）核心业务装配类实现（Layer 3）
  * @details 架构职责：
  *          - 不依赖任何 STM32 寄存器或 HAL 头文件，纯 C++17 业务闭环实现；
  *          - 串联 KTH7823 磁编读取、NTC 热保护、增量/位置 PID 解算与防 NaN 校验，
  *            通过 PwmMotorDriver 输出带方向和限幅的 PWM 占空比。
  * @note    用法说明：由 wave_app_bridge.cpp 桥接给 C 入口，或由 tests/test_wave_app.cpp 独立单测。
  ******************************************************************************
  */

#include "wave_app.hpp"

#include <cmath>

namespace low3::app {

/** @addtogroup Low3_Wave_App_Private_Functions
  * @{
  */
namespace {

constexpr uint8_t kWaveFaultThreshold = 20U;
constexpr uint16_t kMaxPwmDuty = 1000U;
constexpr float kDefaultKp = 15.0f;
constexpr float kDefaultSampleTimeS = 0.001f;

/**
  * @brief  将单精度浮点数值安全钳位在 [lo, hi] 区间内
  * @param  val: 待限幅数值
  * @param  lo:  下限
  * @param  hi:  上限
  * @retval 限幅后的浮点值
  */
float clampFloat(float val, float lo, float hi) noexcept {
    if (val < lo) {
        return lo;
    }
    if (val > hi) {
        return hi;
    }
    return val;
}

/**
  * @brief  生成摆动指 KTH7823 磁编码器默认配置
  * @retval sdk::encoder::Kth7823Config 配置结构体
  */
sdk::encoder::Kth7823Config makeEncoderCfg() noexcept {
    sdk::encoder::Kth7823Config cfg{};
    cfg.zero_offset_lsb = 0U;
    cfg.direction_sign = 1;
    cfg.fault_threshold = kWaveFaultThreshold;
    cfg.max_step_jump_lsb = 32768U;
    return cfg;
}

/**
  * @brief  根据板级配置生成 PWM 直流电机驱动配置（含方向极性与占空比上限）
  * @param  board_cfg: 板级静态配置（读取 motor_dir 极性）
  * @retval sdk::motor::PwmMotorConfig 配置结构体
  */
sdk::motor::PwmMotorConfig makeMotorCfg(const Low3_JointBoardConfig_t &board_cfg) noexcept {
    sdk::motor::PwmMotorConfig cfg{};
    cfg.max_duty_permille = kMaxPwmDuty;
    cfg.full_scale_cmd = static_cast<int32_t>(kMaxPwmDuty);
    cfg.invert_direction = (board_cfg.motor_dir < 0);
    cfg.watchdog_timeout_ms = 0U;
    return cfg;
}

}  // namespace
/**
  * @}
  */

/** @addtogroup Low3_Wave_App_Hw_Adapters
  * @{
  */

/**
  * @brief  SDK Kth7823HwOps_t::transfer_u16 适配回调，转发至板级 read_hall_raw
  * @param  ctx:       WaveFingerApp 实例指针
  * @param  tx_cmd:    SPI 发送命令（摆动指读取时忽略）
  * @param  p_rx_data: [输出] 16 位原始编码器角度指针
  * @retval true: 采样成功；false: 参数无效或 SPI 通信失败
  */
bool WaveFingerApp::encSpiXfer(void *ctx, uint16_t tx_cmd, uint16_t *p_rx_data) noexcept {
    (void)tx_cmd;
    auto *self = static_cast<WaveFingerApp *>(ctx);
    if (self == nullptr || self->hw_.read_hall_raw == nullptr || p_rx_data == nullptr) {
        return false;
    }
    return self->hw_.read_hall_raw(self->hw_ctx_, p_rx_data) == STATUS_OK;
}

/**
  * @brief  SDK PwmMotorHwOps_t::set_enable 适配回调，转发至板级 motor_enable
  * @param  ctx:    WaveFingerApp 实例指针
  * @param  enable: true 使能，false 失能
  * @retval None
  */
void WaveFingerApp::pwmSetEnable(void *ctx, bool enable) noexcept {
    auto *self = static_cast<WaveFingerApp *>(ctx);
    if (self != nullptr && self->hw_.motor_enable != nullptr) {
        (void)self->hw_.motor_enable(self->hw_ctx_, enable);
    }
}

/**
  * @brief  SDK PwmMotorHwOps_t::set_direction 适配回调，暂存方向待写入占空比时一并下发
  * @param  ctx:     WaveFingerApp 实例指针
  * @param  forward: true 正向 (0)，false 反向 (1)
  * @retval None
  */
void WaveFingerApp::pwmSetDirection(void *ctx, bool forward) noexcept {
    auto *self = static_cast<WaveFingerApp *>(ctx);
    if (self != nullptr) {
        self->pending_dir_ = forward ? 0U : 1U;
    }
}

/**
  * @brief  SDK PwmMotorHwOps_t::set_duty_permille 适配回调，转发至板级 motor_set_output
  * @param  ctx:           WaveFingerApp 实例指针
  * @param  duty_permille: PWM 占空比千分比 (0..1000)
  * @retval None
  */
void WaveFingerApp::pwmSetDuty(void *ctx, uint16_t duty_permille) noexcept {
    auto *self = static_cast<WaveFingerApp *>(ctx);
    if (self != nullptr && self->hw_.motor_set_output != nullptr) {
        (void)self->hw_.motor_set_output(self->hw_ctx_, self->pending_dir_, duty_permille);
    }
}

/**
  * @brief  SDK TempHwOps_t::read_raw_adc 适配回调，读取并缓存板级温度 ADC 原始值
  * @param  ctx:       WaveFingerApp 实例指针
  * @param  p_raw_adc: [输出] 12 位 ADC 原始码值指针
  * @retval true: 读取成功；false: 参数无效或读取失败
  */
bool WaveFingerApp::tempReadRaw(void *ctx, uint16_t *p_raw_adc) noexcept {
    auto *self = static_cast<WaveFingerApp *>(ctx);
    if (self == nullptr || self->hw_.read_temp_adc == nullptr || p_raw_adc == nullptr) {
        return false;
    }
    uint16_t raw = 0U;
    if (self->hw_.read_temp_adc(self->hw_ctx_, &raw) != STATUS_OK) {
        return false;
    }
    self->last_raw_temp_adc_ = raw;
    *p_raw_adc = raw;
    return true;
}

/**
  * @}
  */

/** @addtogroup Low3_Wave_App_Public_Functions
  * @{
  */

/**
  * @brief  构造 WaveFingerApp 并初始化编码器、PWM 驱动、NTC 传感器及 PID 参数
  * @param  cfg:    板级静态配置
  * @param  hw_ops: 板级硬件操作表
  * @param  hw_ctx: 硬件上下文指针
  */
WaveFingerApp::WaveFingerApp(const Low3_JointBoardConfig_t &cfg,
                             const Wave_HwOps_t &hw_ops,
                             void *hw_ctx) noexcept
    : cfg_(cfg),
      hw_(hw_ops),
      hw_ctx_(hw_ctx),
      kth_hw_ops_{nullptr, &WaveFingerApp::encSpiXfer},
      pwm_hw_ops_{nullptr, &WaveFingerApp::pwmSetEnable, &WaveFingerApp::pwmSetDirection,
                  &WaveFingerApp::pwmSetDuty, nullptr},
      temp_hw_ops_{nullptr, &WaveFingerApp::tempReadRaw},
      encoder_(kth_hw_ops_, this, makeEncoderCfg()),
      motor_(pwm_hw_ops_, this, makeMotorCfg(cfg)),
      temp_sensor_(temp_hw_ops_, this, sdk::temperature::NtcSensorConfig{}) {
    pid_.kp = kDefaultKp;
    pid_.ki = 0.0f;
    pid_.kd = 0.0f;
    pid_.tau = 0.01f;
    pid_.lim_min = -static_cast<float>(kMaxPwmDuty);
    pid_.lim_max = static_cast<float>(kMaxPwmDuty);
    pid_.lim_min_int = -static_cast<float>(kMaxPwmDuty);
    pid_.lim_max_int = static_cast<float>(kMaxPwmDuty);
    pid_.sample_time_s = kDefaultSampleTimeS;
    pid_.wrap_period = 0.0f;
    (void)Sdk_Pid_Init(&pid_);

    const bool enc_ok = encoder_.init();
    const bool mot_ok = (motor_.init() == sdk::motor::InitResult::Success);
    (void)temp_sensor_.init();
    initialized_ = enc_ok && mot_ok;
}

/**
  * @brief  更新目标角度（带防 NaN 检查与软限位钳位）
  * @param  target_deg: 目标角度 (deg)
  * @retval STATUS_OK / STATUS_ERR_RANGE
  */
Status_t WaveFingerApp::setTargetAngleDeg(float target_deg) noexcept {
    if (!std::isfinite(target_deg)) {
        (void)setMotorEnable(false);
        return STATUS_ERR_RANGE;
    }
    target_angle_deg_ = clampFloat(target_deg, cfg_.pos_min_deg, cfg_.pos_max_deg);
    return STATUS_OK;
}

/**
  * @brief  控制电机驱动使能/失能状态
  * @param  enable: true 使能，false 失能
  * @retval STATUS_OK / STATUS_ERR_PARAM / STATUS_ERR_HARDWARE
  */
Status_t WaveFingerApp::setMotorEnable(bool enable) noexcept {
    if (hw_.motor_enable == nullptr) {
        return STATUS_ERR_PARAM;
    }
    if (enable) {
        if (motor_.enable() != sdk::motor::SendResult::Queued) {
            return STATUS_ERR_HARDWARE;
        }
        motor_enabled_ = true;
        return STATUS_OK;
    }
    (void)motor_.disable();
    motor_enabled_ = false;
    return STATUS_OK;
}

/**
  * @brief  清除编码器与电机驱动故障计数及锁存标志
  * @retval None
  */
void WaveFingerApp::clearFaults() noexcept {
    encoder_.clearFault();
    (void)motor_.clearFault();
}

/**
  * @brief  执行 1kHz 主控制步进：采样 -> 故障与热保护门控 -> PID -> PWM 安全输出
  * @param  out_telemetry: [可选输出] 当前周期遥测快照指针
  * @retval STATUS_OK / STATUS_ERR_PARAM / STATUS_ERR_RANGE / STATUS_ERR_FAULT / STATUS_ERR_HARDWARE
  */
Status_t WaveFingerApp::step1kHz(WaveTelemetry *out_telemetry) noexcept {
    if (hw_.read_hall_raw == nullptr || hw_.motor_set_output == nullptr) {
        return STATUS_ERR_PARAM;
    }
    if (!initialized_) {
        return STATUS_ERR_HARDWARE;
    }

    const uint32_t now_ms = (hw_.get_tick_ms != nullptr) ? hw_.get_tick_ms(hw_ctx_) : 0U;

    /* 1. Layer 2 编码器与 NTC 温度采样 */
    encoder_.poll(now_ms);
    motor_.poll(now_ms);
    if (hw_.read_temp_adc != nullptr) {
        (void)temp_sensor_.sample();
    }

    sdk::encoder::EncoderReading enc_rd{};
    const bool has_valid_sample = encoder_.read(enc_rd);
    const float current_deg = encoder_.angleDeg();
    const uint8_t enc_fault = encoder_.faultMask();
    const bool thermal_cutoff =
        (temp_sensor_.thermalLevel() == sdk::temperature::ThermalLevel::Cutoff);

    /* 2. 安全门控与 PID 闭环输出 */
    Status_t out_st = STATUS_OK;
    if (thermal_cutoff) {
        (void)motor_.stop();
        motor_enabled_ = false;
        out_st = STATUS_ERR_FAULT;
    } else if (enc_fault != LOW3_HALL_FAULT_NONE || !motor_enabled_ || !has_valid_sample) {
        pending_dir_ = 0U;
        out_st = hw_.motor_set_output(hw_ctx_, 0U, 0U);
    } else {
        float cmd_f = 0.0f;
        const Status_t pid_st = Sdk_Pid_Update(&pid_, target_angle_deg_, current_deg, &cmd_f);
        if (pid_st != STATUS_OK || !std::isfinite(cmd_f)) {
            (void)motor_.stop();
            motor_enabled_ = false;
            return STATUS_ERR_RANGE;
        }
        const float clamped =
            clampFloat(cmd_f, -static_cast<float>(kMaxPwmDuty), static_cast<float>(kMaxPwmDuty));
        sdk::motor::Command mcmd{};
        mcmd.mode = sdk::motor::ControlMode::Current;
        mcmd.current_ma = static_cast<int32_t>(clamped);
        if (motor_.submit(mcmd) != sdk::motor::SendResult::Queued) {
            out_st = STATUS_ERR_HARDWARE;
        }
    }

    if (out_telemetry != nullptr) {
        out_telemetry->raw_angle = encoder_.rawAngleLsb();
        out_telemetry->angle_deg = current_deg;
        out_telemetry->raw_temp_adc = last_raw_temp_adc_;
        out_telemetry->temp_deg_c = temp_sensor_.temperatureDegC();
        out_telemetry->thermal_level = temp_sensor_.thermalLevel();
        out_telemetry->hall_fault_mask = enc_fault;
        out_telemetry->motor_enabled = motor_enabled_;
    }

    if (thermal_cutoff) {
        return STATUS_ERR_FAULT;
    }
    return (enc_fault != LOW3_HALL_FAULT_NONE) ? STATUS_ERR_HARDWARE : out_st;
}

/**
  * @}
  */

}  // namespace low3::app
