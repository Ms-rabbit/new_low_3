/**
  ******************************************************************************
  * @file    bend_app.cpp
  * @brief   弯曲指（low_finger_bend）核心业务装配类实现（Layer 3）
  * @details 架构职责：
  *          - 不依赖任何 STM32 寄存器或 HAL 头文件，纯 C++17 业务闭环实现；
  *          - 串联 KTH7823 磁编读取、NTC 三级热保护、五次 S 曲线位置规划、
  *            位置环前馈/比例增益计算与安全门控，输出经限幅与 isfinite() 校验的转速指令。
  * @note    用法说明：由 bend_app_bridge.cpp 通过 C 接口对外暴露，或由 tests/test_bend_app.cpp
  *          直接实例化测试；请勿在此文件引入 stm32* 头文件。
  ******************************************************************************
  */

#include "bend_app.hpp"

#include <cmath>

namespace low3::app {

/** @addtogroup Low3_Bend_App_Private_Functions
  * @{
  */
/* 匿名命名空间等同于 C 语言的 static：以下常量与辅助函数仅在本 .cpp 文件内可见 */
namespace {

constexpr uint8_t kBendFaultThreshold = 5U;   /* KTH7823 连续 5 次 SPI 失败或断线才判故障（防偶发干扰误报） */
constexpr float kGearRatio = 40.0f;           /* 关节机械减速比（电机转 40 圈 = 关节转 1 圈） */
constexpr float kPosLoopKp = 8.0f;            /* 位置外环比例增益 (deg/s per deg) */
constexpr float kMaxMotorRpm = 3000.0f;       /* 电机安全最高限速 (RPM) */
constexpr float kDefaultMaxVelDegS = 180.0f;  /* S 曲线默认最大关节速度约束 (deg/s) */
constexpr float kDefaultMaxAccDegS2 = 720.0f; /* S 曲线默认最大关节加速度约束 (deg/s^2) */
constexpr float kStepDtS = 0.001f;            /* 1kHz 固定控制周期步长 (1ms = 0.001s) */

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
  * @brief  生成弯曲指 KTH7823 磁编码器默认配置
  * @retval sdk::encoder::Kth7823Config 配置结构体
  */
sdk::encoder::Kth7823Config makeEncoderCfg() noexcept {
    sdk::encoder::Kth7823Config cfg{};
    cfg.zero_offset_lsb = 0U;                    /* 零点偏置（后续可由标零流程覆盖） */
    cfg.direction_sign = 1;                      /* 角度正方向符号 */
    cfg.fault_threshold = kBendFaultThreshold;   /* 连续异常消抖阈值 */
    cfg.max_step_jump_lsb = 32768U;              /* 允许的最大单步跳变阈值 */
    return cfg;
}

}  // namespace
/**
  * @}
  */

/** @addtogroup Low3_Bend_App_Hw_Adapters
  * @{
  */
/* ============================================================================
 * 硬件适配回调（"转接头"）：
 *   SDK 组件只认识纯 C 函数指针表（Kth7823HwOps_t / TempHwOps_t），通过把
 *   当前对象指针 this 当作 ctx 传入，回调内还原为 BendFingerApp* 后再转发给
 *   板级注入的 Bend_HwOps_t（PC 单测接 Fake，MCU 运行接真实 STM32 驱动）。
 * ============================================================================ */

/**
  * @brief  SDK Kth7823HwOps_t::transfer_u16 适配回调，转发至板级 read_kth7823_raw
  * @param  ctx:       BendFingerApp 实例指针
  * @param  tx_cmd:    SPI 发送命令（读取时忽略）
  * @param  p_rx_data: [输出] 16 位原始编码器角度指针
  * @retval true: 采样成功；false: 参数无效或 SPI 通信失败
  */
bool BendFingerApp::encSpiXfer(void *ctx, uint16_t tx_cmd, uint16_t *p_rx_data) noexcept {
    (void)tx_cmd;
    auto *self = static_cast<BendFingerApp *>(ctx);
    if (self == nullptr || self->hw_.read_kth7823_raw == nullptr || p_rx_data == nullptr) {
        return false;
    }
    /* 将 Layer 3 的 Status_t 转换为 SDK 要求的 bool 返回值 */
    return self->hw_.read_kth7823_raw(self->hw_ctx_, p_rx_data) == STATUS_OK;
}

/**
  * @brief  SDK TempHwOps_t::read_raw_adc 适配回调，读取并缓存板级温度 ADC 原始值
  * @param  ctx:       BendFingerApp 实例指针
  * @param  p_raw_adc: [输出] 12 位 ADC 原始码值指针
  * @retval true: 读取成功；false: 参数无效或读取失败
  */
bool BendFingerApp::tempReadRaw(void *ctx, uint16_t *p_raw_adc) noexcept {
    auto *self = static_cast<BendFingerApp *>(ctx);
    if (self == nullptr || self->hw_.read_temp_adc == nullptr || p_raw_adc == nullptr) {
        return false;
    }
    uint16_t raw = 0U;
    if (self->hw_.read_temp_adc(self->hw_ctx_, &raw) != STATUS_OK) {
        return false;
    }
    /* 顺便缓存原始 ADC 码值，供 step1kHz 打包进遥测结构体上报 */
    self->last_raw_temp_adc_ = raw;
    *p_raw_adc = raw;
    return true;
}

/**
  * @}
  */

/** @addtogroup Low3_Bend_App_Public_Functions
  * @{
  */

/**
  * @brief  构造 BendFingerApp 并初始化 KTH7823 与 NTC 温度组件
  * @note   初始化列表先绑定硬件回调表，再把 this 作为上下文注入 encoder_ 和 temp_sensor_。
  * @param  cfg:    板级静态配置（含节点 ID、软限位、电机方向极性）
  * @param  hw_ops: 板级硬件操作表
  * @param  hw_ctx: 硬件上下文指针
  */
BendFingerApp::BendFingerApp(const Low3_JointBoardConfig_t &cfg,
                             const Bend_HwOps_t &hw_ops,
                             void *hw_ctx) noexcept
    : cfg_(cfg),
      hw_(hw_ops),
      hw_ctx_(hw_ctx),
      kth_hw_ops_{nullptr, &BendFingerApp::encSpiXfer},
      temp_hw_ops_{nullptr, &BendFingerApp::tempReadRaw},
      encoder_(kth_hw_ops_, this, makeEncoderCfg()),
      temp_sensor_(temp_hw_ops_, this, sdk::temperature::NtcSensorConfig{}) {
    /* 编码器是位置闭环核心，必须初始化成功；温度传感器作为辅助保护一并初始化 */
    const bool enc_ok = encoder_.init();
    (void)temp_sensor_.init();
    initialized_ = enc_ok;
}

/**
  * @brief  设置双阶段目标角度（带防 NaN 校验、软限位钳位与 S 曲线延迟重规划）
  * @note   收到新目标时不立即规划 S 曲线，而是置位 replan_pending_，
  *         等下一个 1ms 周期读到真实当前角度后再以实测角为起点规划，避免上电跳变。
  * @param  base_deg: 基节目标角度 (deg)
  * @param  mid_deg:  指中目标角度 (deg)
  * @retval STATUS_OK / STATUS_ERR_RANGE
  */
Status_t BendFingerApp::setDualStageTargetDeg(float base_deg, float mid_deg) noexcept {
    /* 防 NaN / Inf：一旦目标非法，立即失能停机并返回数值越界错误码 */
    if (!std::isfinite(base_deg) || !std::isfinite(mid_deg)) {
        (void)setMotorEnable(false);
        return STATUS_ERR_RANGE;
    }
    /* 按板级软限位钳位目标角度，防止机械撞限位 */
    target_base_deg_ = clampFloat(base_deg, cfg_.pos_min_deg, cfg_.pos_max_deg);
    target_mid_deg_ = clampFloat(mid_deg, 0.0f, 90.0f);
    /* 指中目标角 > 0.5° 时进入指中蜷缩阶段，否则处于基节弯曲阶段 */
    stage_ = (target_mid_deg_ > 0.5f) ? BendStage::kMid : BendStage::kBase;
    replan_pending_ = true;
    return STATUS_OK;
}

/**
  * @brief  控制弯曲指闭环使能/失能（失能时立即调用 tmc_stop 停机）
  * @param  enable: true 使能，false 失能
  * @retval STATUS_OK 或底层 tmc_stop 状态码
  */
Status_t BendFingerApp::setMotorEnable(bool enable) noexcept {
    motor_enabled_ = enable;
    if (!enable && hw_.tmc_stop != nullptr) {
        return hw_.tmc_stop(hw_ctx_);
    }
    return STATUS_OK;
}

/**
  * @brief  清除 KTH7823 编码器已锁存的故障状态
  * @retval None
  */
void BendFingerApp::clearFaults() noexcept {
    encoder_.clearFault();
}

/**
  * @brief  执行 1kHz 主控制步进：编码器/应变片/温度采样 -> 安全门控 -> S 曲线 -> 速度限幅输出
  * @note   每 1ms 调用一次；返回优先级为：过温切断 > 编码器故障 > 电机输出状态。
  * @param  out_telemetry: [可选输出] 当前周期遥测快照指针（允许传 nullptr）
  * @retval STATUS_OK / STATUS_ERR_PARAM / STATUS_ERR_RANGE / STATUS_ERR_FAULT / STATUS_ERR_HARDWARE
  */
Status_t BendFingerApp::step1kHz(BendTelemetry *out_telemetry) noexcept {
    /* 0. 前置校验：必备硬件回调非空且组件已完成初始化 */
    if (hw_.read_kth7823_raw == nullptr || hw_.tmc_set_velocity_rpm == nullptr ||
        hw_.tmc_stop == nullptr) {
        return STATUS_ERR_PARAM;
    }
    if (!initialized_) {
        return STATUS_ERR_HARDWARE;
    }

    const uint32_t now_ms = (hw_.get_tick_ms != nullptr) ? hw_.get_tick_ms(hw_ctx_) : 0U;

    /* 1. Layer 2 KTH7823 采样与断线/无反馈诊断 */
    encoder_.poll(now_ms);
    sdk::encoder::EncoderReading enc_rd{};
    const bool has_valid_sample = encoder_.read(enc_rd);
    const float base_deg = encoder_.angleDeg();
    const uint8_t enc_fault = encoder_.faultMask();

    /* 2. 双路应变片与 Layer 2 NTC 温度采样（含 1D 卡尔曼滤波与三级热保护） */
    uint16_t strain_raw[2] = {0U, 0U};
    if (hw_.read_strain_adc != nullptr) {
        (void)hw_.read_strain_adc(hw_ctx_, 0U, &strain_raw[0]);
        (void)hw_.read_strain_adc(hw_ctx_, 1U, &strain_raw[1]);
    }
    if (hw_.read_temp_adc != nullptr) {
        (void)temp_sensor_.sample();
    }
    const bool thermal_cutoff =
        (temp_sensor_.thermalLevel() == sdk::temperature::ThermalLevel::Cutoff);

    /* 3. 安全门控 + 轨迹规划 + 速度限幅输出 */
    Status_t out_st = STATUS_OK;
    if (thermal_cutoff) {
        /* 情况 A：触发高温 Cutoff 切断，强制停机并锁存失能 */
        (void)hw_.tmc_stop(hw_ctx_);
        motor_enabled_ = false;
        out_st = STATUS_ERR_FAULT;
    } else if (enc_fault != LOW3_HALL_FAULT_NONE || !motor_enabled_ || !has_valid_sample) {
        /* 情况 B：编码器故障、未使能或尚未拿到首帧有效角度，保持停机 */
        out_st = hw_.tmc_stop(hw_ctx_);
    } else {
        /* 情况 C：正常闭环 —— 若有新目标，先以当前实测角 base_deg 为起点规划 S 曲线 */
        if (replan_pending_) {
            (void)Sdk_Scurve_Plan(&base_scurve_, base_deg, target_base_deg_, kDefaultMaxVelDegS,
                                  kDefaultMaxAccDegS2);
            replan_pending_ = false;
        }
        /* 按 1ms 步长推进 S 曲线，取出本周期平滑参考位置 ref_deg */
        float ref_deg = target_base_deg_;
        if (base_scurve_.is_planning) {
            if (Sdk_Scurve_Step(&base_scurve_, kStepDtS) == STATUS_OK) {
                ref_deg = base_scurve_.current_ref_pos;
            }
        }
        /* 位置误差 -> 关节角速度 (deg/s) -> 电机转速 (RPM)：deg/s ÷ 6 = RPM，再乘减速比与方向 */
        const float err_deg = ref_deg - base_deg;
        const float dir_sign = (cfg_.motor_dir >= 0) ? 1.0f : -1.0f;
        const float cmd_rpm = err_deg * kPosLoopKp * (kGearRatio / 6.0f) * dir_sign;

        /* 输出前防 NaN 红线：异常立即停机失能并返回 STATUS_ERR_RANGE */
        if (!std::isfinite(cmd_rpm)) {
            (void)hw_.tmc_stop(hw_ctx_);
            motor_enabled_ = false;
            return STATUS_ERR_RANGE;
        }
        /* 安全限速钳位在 [-3000, +3000] RPM 后下发给 TMC6460 */
        const float clamped_rpm = clampFloat(cmd_rpm, -kMaxMotorRpm, kMaxMotorRpm);
        out_st = hw_.tmc_set_velocity_rpm(hw_ctx_, clamped_rpm);
    }

    /* 4. 打包本周期遥测快照（调用方传非空指针时填充） */
    if (out_telemetry != nullptr) {
        out_telemetry->raw_kth7823 = encoder_.rawAngleLsb();
        out_telemetry->base_angle_deg = base_deg;
        out_telemetry->strain_adc[0] = strain_raw[0];
        out_telemetry->strain_adc[1] = strain_raw[1];
        out_telemetry->raw_temp_adc = last_raw_temp_adc_;
        out_telemetry->temp_deg_c = temp_sensor_.temperatureDegC();
        out_telemetry->thermal_level = temp_sensor_.thermalLevel();
        out_telemetry->hall_fault_mask = enc_fault;
        out_telemetry->stage = stage_;
        out_telemetry->motor_enabled = motor_enabled_;
    }

    /* 按故障优先级返回最终状态码：过温切断 > 编码器故障 > 电机输出状态 */
    if (thermal_cutoff) {
        return STATUS_ERR_FAULT;
    }
    return (enc_fault != LOW3_HALL_FAULT_NONE) ? STATUS_ERR_HARDWARE : out_st;
}

/**
  * @}
  */

}  // namespace low3::app
