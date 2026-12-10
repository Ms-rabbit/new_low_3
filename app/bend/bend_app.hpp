/**
  ******************************************************************************
  * @file    bend_app.hpp
  * @brief   弯曲指（low_finger_bend）核心业务装配类声明（Layer 3）
  * @details 架构职责：
  *          - 作为弯曲指关节控制核心，零全局实例、零堆分配、noexcept；
  *          - 装配 Layer 2 组件：Kth7823 磁编码器、NtcSensor 温度与热保护、
  *            Sdk_QuinticScurve_t 五次 S 曲线规划器；
  *          - 通过纯 C 契约 Bend_HwOps_t + void *ctx 注入底层硬件，MCU 与 PC 单测共用。
  * @note    用法说明：
  *          1. 上层（bend_app_bridge.cpp 或单测）构造 BendFingerApp 并调用 Init()；
  *          2. CAN 收到位置指令时调用 SetTargetAngleDeg()，自动规划五次 S 曲线；
  *          3. 1kHz 控制节拍调用 Step()，内部完成传感器采样、热保护门控、NaN 校验
  *             与 TMC6460 目标转速下发。
  ******************************************************************************
  */
#ifndef LOW3_APP_BEND_APP_HPP
#define LOW3_APP_BEND_APP_HPP

#include <cstdint>

#include "bend_hw.h"
#include "board_config.h"
#include "low3_can_protocol.h"
#include "plat/base/status.h"
#include "sdk/encoder/kth7823.hpp"
#include "sdk/motion/quintic_scurve.h"
#include "sdk/temperature/ntc_sensor.hpp"

namespace low3::app {

/**
  * @brief 弯曲指双阶段运动模式枚举
  */
enum class BendStage : uint8_t {
    kBase = 0U, /*!< 基节弯曲阶段（KTH7823 磁编码全闭环） */
    kMid = 1U   /*!< 指中蜷缩阶段（电机脉冲增量闭环） */
};

/**
  * @brief 弯曲指 1kHz 控制周期输出的遥测快照结构体
  */
struct BendTelemetry {
    uint16_t raw_kth7823 = 0U;          /*!< KTH7823 16 位原始码值 */
    float base_angle_deg = 0.0f;        /*!< 基节关节角度 (deg) */
    uint16_t strain_adc[2] = {0U, 0U};  /*!< 双路应变片原始 ADC 值 */
    uint16_t raw_temp_adc = 0U;         /*!< NTC 温度传感器原始 ADC 值 */
    float temp_deg_c = 25.0f;           /*!< 卡尔曼滤波解算后的温度 (°C) */
    sdk::temperature::ThermalLevel thermal_level =
        sdk::temperature::ThermalLevel::Normal; /*!< 三级热保护状态 */
    uint8_t hall_fault_mask = LOW3_HALL_FAULT_NONE; /*!< 编码器故障掩码 */
    BendStage stage = BendStage::kBase; /*!< 当前双阶段模式 */
    bool motor_enabled = false;         /*!< 当前闭环使能状态 */
};

/**
  * @brief 弯曲指业务装配类（TMC6460 FOC + KTH7823 + 双路应变片 + NTC + S 曲线）
  */
class BendFingerApp {
public:
    /**
      * @brief  构造弯曲指业务实例并初始化内部 SDK 编码器与 NTC 温度组件
      * @param  cfg:    板级静态配置（节点 ID、CAN ID、软限位、电机方向极性）
      * @param  hw_ops: 板级硬件操作表（纯 C11 函数指针集合）
      * @param  hw_ctx: 透传给 hw_ops 的板级硬件上下文指针
      */
    BendFingerApp(const Low3_JointBoardConfig_t &cfg,
                  const Bend_HwOps_t &hw_ops,
                  void *hw_ctx) noexcept;

    /**
      * @brief  设置双阶段目标角度（基节 + 指中），并触发 S 曲线重规划标志
      * @note   任一目标角为 NaN/Inf 时将立即停机失能并返回 STATUS_ERR_RANGE。
      * @param  base_deg: 基节目标角度 (deg，按板级软限位钳位)
      * @param  mid_deg:  指中目标蜷缩角度 (deg，钳位至 [0, 90])
      * @retval STATUS_OK:        设定成功
      * @retval STATUS_ERR_RANGE: 输入非有限数值（已自动停机）
      */
    Status_t setDualStageTargetDeg(float base_deg, float mid_deg) noexcept;

    /**
      * @brief  使能或失能弯曲指闭环控制（失能时立即下发 tmc_stop）
      * @param  enable: true 使能闭环控制，false 失能并停止电机
      * @retval STATUS_OK 或底层 tmc_stop 返回的状态码
      */
    Status_t setMotorEnable(bool enable) noexcept;

    /**
      * @brief  1kHz 控制周期主步进：编码器/应变片/温度采样 -> 热与故障门控 -> S 曲线 -> 速度输出
      * @param  out_telemetry: [可选输出] 遥测快照指针（允许为 nullptr）
      * @retval STATUS_OK:           周期执行正常
      * @retval STATUS_ERR_PARAM:    必要硬件回调未注入
      * @retval STATUS_ERR_RANGE:    速度指令非有限数值（已紧急停机）
      * @retval STATUS_ERR_FAULT:    触发高温 Cutoff 热保护切断
      * @retval STATUS_ERR_HARDWARE: KTH7823 断线/无反馈或驱动异常
      */
    Status_t step1kHz(BendTelemetry *out_telemetry = nullptr) noexcept;

    /**
      * @brief  清除已锁存的编码器传感器故障状态
      * @retval None
      */
    void clearFaults() noexcept;

private:
    static bool encSpiXfer(void *ctx, uint16_t tx_cmd, uint16_t *p_rx_data) noexcept;
    static bool tempReadRaw(void *ctx, uint16_t *p_raw_adc) noexcept;

    Low3_JointBoardConfig_t cfg_{};
    Bend_HwOps_t hw_{};
    void *hw_ctx_ = nullptr;

    Kth7823HwOps_t kth_hw_ops_{};
    TempHwOps_t temp_hw_ops_{};

    sdk::encoder::Kth7823 encoder_;
    sdk::temperature::NtcSensor temp_sensor_;
    Sdk_QuinticScurve_t base_scurve_{};

    BendStage stage_ = BendStage::kBase;
    float target_base_deg_ = 0.0f;
    float target_mid_deg_ = 0.0f;
    uint16_t last_raw_temp_adc_ = 0U;
    bool replan_pending_ = false;
    bool motor_enabled_ = false;
    bool initialized_ = false;
};

}  // namespace low3::app

#endif  // LOW3_APP_BEND_APP_HPP
