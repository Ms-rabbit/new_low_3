/**
  ******************************************************************************
  * @file    master_app.cpp
  * @brief   主控板（low_master）核心业务装配类实现（Layer 3）
  * @details 架构职责：
  *          - 纯 C++17 业务实现，处理 3 路弯曲指导纳柔顺退让角解算（带故障冻结、
  *            时间戳无符号差分防回绕、isfinite() 校验）、温控风扇占空比策略与 RGB 状态灯映射。
  * @note    用法说明：通过 master_app_bridge.cpp 桥接至 FreeRTOS 任务，或由 tests/test_master_app.cpp 单测。
  ******************************************************************************
  */

#include "master_app.hpp"

#include <cmath>

namespace low3::app {

/** @addtogroup Low3_Master_App_Private_Functions
  * @{
  */
namespace {

/**
  * @brief  生成主控板散热风扇默认温控调速曲线配置（35°C 起调，70°C 满速）
  * @retval sdk::periph::PwmFanConfig 配置结构体
  */
sdk::periph::PwmFanConfig makeFanCfg() noexcept {
    sdk::periph::PwmFanConfig cfg{};
    cfg.min_duty_permille = 0U;
    cfg.max_duty_permille = 1000U;
    cfg.temp_low_deg_c = 35.0f;
    cfg.temp_high_deg_c = 70.0f;
    return cfg;
}

}  // namespace
/**
  * @}
  */

/** @addtogroup Low3_Master_App_Hw_Adapters
  * @{
  */

/**
  * @brief  SDK PwmFanHwOps_t::set_duty_permille 适配回调，转发至板级 set_fan_duty
  * @param  ctx:           MasterHandApp 实例指针
  * @param  duty_permille: 风扇 PWM 占空比千分比 (0..1000)
  * @retval None
  */
void MasterHandApp::fanSetDuty(void *ctx, uint16_t duty_permille) noexcept {
    auto *self = static_cast<MasterHandApp *>(ctx);
    if (self != nullptr && self->hw_.set_fan_duty != nullptr) {
        (void)self->hw_.set_fan_duty(self->hw_ctx_, duty_permille);
    }
}

/**
  * @brief  SDK RgbLedHwOps_t::set_channels 适配回调，将布尔通道映射为 0/255 转发至板级 set_rgb
  * @param  ctx: MasterHandApp 实例指针
  * @param  r:   红色通道开关
  * @param  g:   绿色通道开关
  * @param  b:   蓝色通道开关
  * @retval None
  */
void MasterHandApp::rgbSetChannels(void *ctx, bool r, bool g, bool b) noexcept {
    auto *self = static_cast<MasterHandApp *>(ctx);
    if (self != nullptr && self->hw_.set_rgb != nullptr) {
        (void)self->hw_.set_rgb(self->hw_ctx_, r ? 255U : 0U, g ? 255U : 0U, b ? 255U : 0U);
    }
}

/**
  * @brief  将当前 3 路导纳退让角写入 SeqLock 无锁快照供其他任务一致读取
  * @param  now_ms: 当前系统毫秒时间戳 (ms)
  * @retval None
  */
void MasterHandApp::publishSnapshot(uint32_t now_ms) noexcept {
    MasterAdmittanceSnapshot snap{};
    for (uint8_t i = 0U; i < kBendJointCount; ++i) {
        snap.offset_deg[i] = adm_[i].x;
    }
    snap.last_update_ms = now_ms;
    snapshot_lock_.publish(snap);
}

/**
  * @}
  */

/** @addtogroup Low3_Master_App_Public_Functions
  * @{
  */

/**
  * @brief  构造 MasterHandApp 并初始化风扇组件与初始导纳快照
  * @param  hw_ops:     主控板硬件操作表
  * @param  hw_ctx:     硬件上下文指针
  * @param  adm_params: 导纳柔顺控制参数
  */
MasterHandApp::MasterHandApp(const Master_HwOps_t &hw_ops,
                             void *hw_ctx,
                             const AdmittanceParams &adm_params) noexcept
    : hw_(hw_ops),
      hw_ctx_(hw_ctx),
      adm_params_(adm_params),
      fan_hw_ops_{nullptr, &MasterHandApp::fanSetDuty},
      rgb_hw_ops_{&MasterHandApp::rgbSetChannels},
      fan_(fan_hw_ops_, this, makeFanCfg()),
      rgb_(rgb_hw_ops_, this) {
    if (hw_.set_fan_duty != nullptr) {
        (void)fan_.init();
    }
    publishSnapshot(0U);
}

/**
  * @brief  复位指定弯曲关节的导纳状态并更新无锁快照
  * @param  joint_idx: 弯曲关节索引 (0..2)
  * @param  now_ms:    当前时间戳 (ms)
  * @retval STATUS_OK / STATUS_ERR_PARAM
  */
Status_t MasterHandApp::resetAdmittance(uint8_t joint_idx, uint32_t now_ms) noexcept {
    if (joint_idx >= kBendJointCount) {
        return STATUS_ERR_PARAM;
    }
    const Status_t st = Sdk_Admittance_Reset(&adm_[joint_idx], now_ms);
    publishSnapshot(now_ms);
    return st;
}

/**
  * @brief  冻结指定弯曲关节的导纳速度与加速度，保持当前位置偏移量不回弹
  * @param  joint_idx: 弯曲关节索引 (0..2)
  * @param  now_ms:    当前时间戳 (ms)
  * @retval STATUS_OK / STATUS_ERR_PARAM
  */
Status_t MasterHandApp::freezeAdmittance(uint8_t joint_idx, uint32_t now_ms) noexcept {
    if (joint_idx >= kBendJointCount) {
        return STATUS_ERR_PARAM;
    }
    const Status_t st = Sdk_Admittance_Freeze(&adm_[joint_idx], now_ms);
    publishSnapshot(now_ms);
    return st;
}

/**
  * @brief  单步半隐式欧拉法求解二阶导纳方程并发布最新无锁快照（委托 sdk::motion）
  * @param  joint_idx:      弯曲关节索引 (0..2)
  * @param  f_meas_n:       实测接触力 (N)
  * @param  f_ref_n:        期望接触力 (N)
  * @param  now_ms:         当前时间戳 (ms)
  * @param  out_offset_deg: [输出] 退让角输出指针 (deg >= 0)
  * @retval STATUS_OK / STATUS_ERR_PARAM / STATUS_ERR_RANGE
  */
Status_t MasterHandApp::stepAdmittance(uint8_t joint_idx,
                                       float f_meas_n,
                                       float f_ref_n,
                                       uint32_t now_ms,
                                       float *out_offset_deg) noexcept {
    if (joint_idx >= kBendJointCount || out_offset_deg == nullptr) {
        return STATUS_ERR_PARAM;
    }
    if (adm_params_.mass_m <= 0.0f) {
        (void)freezeAdmittance(joint_idx, now_ms);
        *out_offset_deg = adm_[joint_idx].x;
        return STATUS_ERR_PARAM;
    }

    Sdk_AdmittanceParams_t sdk_params{};
    sdk_params.mass_m = adm_params_.mass_m;
    sdk_params.damp_b = adm_params_.damp_b;
    sdk_params.stiff_k = adm_params_.stiff_k;
    sdk_params.lpf_alpha = adm_params_.lpf_alpha;
    sdk_params.max_vel = adm_params_.max_vel_deg_s;
    sdk_params.min_offset = 0.0f;
    sdk_params.max_offset = adm_params_.max_offset_deg;
    sdk_params.unilateral_positive_only = true;
    sdk_params.dt_max_s = adm_params_.dt_max_s;

    const Status_t st = Sdk_Admittance_Step(
        &adm_[joint_idx], &sdk_params, f_meas_n, f_ref_n, now_ms, out_offset_deg);
    publishSnapshot(now_ms);
    return st;
}

/**
  * @brief  手动设置散热风扇 PWM 占空比
  * @param  duty: 占空比千分比 (0..1000)
  * @retval STATUS_OK / STATUS_ERR_PARAM
  */
Status_t MasterHandApp::setFanDuty(uint16_t duty) noexcept {
    if (hw_.set_fan_duty == nullptr) {
        return STATUS_ERR_PARAM;
    }
    fan_.setDutyPermille(duty);
    return STATUS_OK;
}

/**
  * @brief  按整手最高温度自动更新风扇占空比
  * @param  max_temp_deg_c: 最高温度 (°C)
  * @param  out_duty:       [可选输出] 生效占空比指针
  * @retval STATUS_OK / STATUS_ERR_PARAM
  */
Status_t MasterHandApp::updateFanByTemperature(float max_temp_deg_c, uint16_t *out_duty) noexcept {
    if (hw_.set_fan_duty == nullptr) {
        return STATUS_ERR_PARAM;
    }
    const uint16_t applied = fan_.updateByTemperature(max_temp_deg_c);
    if (out_duty != nullptr) {
        *out_duty = applied;
    }
    return STATUS_OK;
}

/**
  * @brief  设置板载 RGB 状态指示灯颜色
  * @param  color: 目标颜色枚举
  * @retval STATUS_OK / STATUS_ERR_PARAM / STATUS_ERR_HARDWARE
  */
Status_t MasterHandApp::setStatusColor(sdk::periph::RgbColor color) noexcept {
    if (hw_.set_rgb == nullptr) {
        return STATUS_ERR_PARAM;
    }
    return rgb_.setColor(color) ? STATUS_OK : STATUS_ERR_HARDWARE;
}

/**
  * @brief  获取指定弯曲关节当前顺应退让角度
  * @param  joint_idx: 弯曲关节索引 (0..2)
  * @retval 当前退让角 (deg)
  */
float MasterHandApp::admittanceOffset(uint8_t joint_idx) const noexcept {
    if (joint_idx >= kBendJointCount) {
        return 0.0f;
    }
    return adm_[joint_idx].x;
}

/**
  * @brief  无锁读取最新 3 路导纳退让角快照
  * @param  out_snap: [输出] 快照结构体指针
  * @retval true: 读取成功；false: 空指针
  */
bool MasterHandApp::readAdmittanceSnapshot(MasterAdmittanceSnapshot *out_snap) const noexcept {
    if (out_snap == nullptr) {
        return false;
    }
    snapshot_lock_.read(*out_snap);
    return true;
}

/**
  * @}
  */

}  // namespace low3::app
