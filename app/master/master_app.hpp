/**
  ******************************************************************************
  * @file    master_app.hpp
  * @brief   主控板（low_master）核心业务装配类声明（Layer 3）
  * @details 架构职责：
  *          - 零全局实例、零堆分配、noexcept，不依赖 STM32 HAL 头文件；
  *          - 装配 Layer 1/2 组件：sdk::periph::PwmFan（温度闭环风扇）、
  *            sdk::periph::RgbLed（系统状态灯）、plat::sync::SeqLock（无锁遥测快照）
  *            与 3 路 sdk::motion 二阶导纳柔顺控制器；
  *          - 通过纯 C 契约 Master_HwOps_t + void *ctx 注入底层硬件，MCU 与 PC 单测共用。
  * @note    用法说明：
  *          1. 上层（master_app_bridge.cpp 或单测）构造 MasterApp 并调用 Init()；
  *          2. 控制节拍调用 StepAdmittance() / UpdateThermalFan() / UpdateStatusLed()；
  *          3. 遥测读写通过 PublishTelemetry() / ReadTelemetry() 走 SeqLock 无锁同步。
  ******************************************************************************
  */
#ifndef LOW3_APP_MASTER_APP_HPP
#define LOW3_APP_MASTER_APP_HPP

#include <cstdint>

#include "low3_can_protocol.h"
#include "master_hw.h"
#include "plat/base/status.h"
#include "plat/sync/seq_lock.hpp"
#include "sdk/motion/admittance_controller.h"
#include "sdk/periph/pwm_fan.hpp"
#include "sdk/periph/rgb_led.hpp"

namespace low3::app {

/**
  * @brief 二阶导纳柔顺控制器物理与安全限幅参数
  */
struct AdmittanceParams {
    float mass_m = 0.002f;        /*!< 虚拟质量 M (N·s^2/deg，须 > 0) */
    float damp_b = 0.05f;         /*!< 虚拟阻尼 B (N·s/deg) */
    float stiff_k = 0.0f;         /*!< 虚拟刚度 K (N/deg) */
    float lpf_alpha = 0.50f;      /*!< 实测接触力一阶低通滤波系数 (0..1) */
    float max_vel_deg_s = 90.0f;  /*!< 最大退让速度限幅 (deg/s) */
    float max_offset_deg = 15.0f; /*!< 最大顺应退让角度限幅 (deg) */
    float dt_max_s = 0.030f;      /*!< 单步积分时间步长安全上限 (s) */
};

/**
  * @brief 单关节导纳控制器运行时状态
  */
struct AdmittanceState {
    float x = 0.0f;            /*!< 当前顺应退让角度偏移量 (deg >= 0) */
    float v = 0.0f;            /*!< 当前退让速度 (deg/s) */
    float a = 0.0f;            /*!< 当前退让加速度 (deg/s^2) */
    float f_filt = 0.0f;       /*!< 一阶低通滤波后的测力 (N) */
    uint32_t last_tick_ms = 0U;/*!< 上一次步进的系统毫秒时间戳 */
    bool initialized = false;  /*!< 是否已完成首帧初始化 */
};

/**
  * @brief 供跨任务/遥测无锁读取的 3 路弯曲指导纳退让角快照
  */
struct MasterAdmittanceSnapshot {
    float offset_deg[3] = {0.0f, 0.0f, 0.0f}; /*!< 3 路弯曲关节当前退让角 (deg) */
    uint32_t last_update_ms = 0U;             /*!< 最近一次快照发布时间戳 (ms) */
};

/**
  * @brief 主控板业务装配类（3 路导纳控制 + 风扇温控 + RGB 状态灯 + 无锁快照）
  */
class MasterHandApp {
public:
    static constexpr uint8_t kBendJointCount = 3U;  /*!< 弯曲关节数量 */
    static constexpr uint8_t kTotalJointCount = 5U; /*!< 整手总自由度数量 */

    /**
      * @brief  构造主控板业务实例并初始化风扇、RGB 灯与无锁快照
      * @param  hw_ops:     主控板硬件操作表（纯 C11 函数指针集合）
      * @param  hw_ctx:     透传给 hw_ops 的板级硬件上下文指针
      * @param  adm_params: 导纳柔顺控制参数（可选，默认使用工程标定初值）
      */
    MasterHandApp(const Master_HwOps_t &hw_ops,
                  void *hw_ctx,
                  const AdmittanceParams &adm_params = AdmittanceParams{}) noexcept;

    /**
      * @brief  复位指定弯曲关节（0~2）的导纳状态并同步发布快照
      * @note   关节使能/失能、急停恢复或标零时调用，避免残留退让量跳变。
      * @param  joint_idx: 弯曲关节索引 (0..2)
      * @param  now_ms:    当前系统毫秒时间戳 (ms)
      * @retval STATUS_OK:        复位成功
      * @retval STATUS_ERR_PARAM: joint_idx 越界
      */
    Status_t resetAdmittance(uint8_t joint_idx, uint32_t now_ms) noexcept;

    /**
      * @brief  冻结指定弯曲关节的退让量（速度/加速度清零，保持当前位置不回弹）
      * @note   传感器断线、受力数据 NaN 或通讯异常时调用，防止突然卸力回弹。
      * @param  joint_idx: 弯曲关节索引 (0..2)
      * @param  now_ms:    当前系统毫秒时间戳 (ms)
      * @retval STATUS_OK:        冻结成功
      * @retval STATUS_ERR_PARAM: joint_idx 越界
      */
    Status_t freezeAdmittance(uint8_t joint_idx, uint32_t now_ms) noexcept;

    /**
      * @brief  单步求解二阶导纳方程 M*a + B*v + K*x = f_filt - f_ref
      * @note   使用无符号减法计算 dt 免疫 uint32_t 49.7 天回绕；遇 NaN 自动冻结并返回 STATUS_ERR_RANGE。
      * @param  joint_idx:      弯曲关节索引 (0..2)
      * @param  f_meas_n:       实测指端接触力 (N)
      * @param  f_ref_n:        期望接触力阈值 (N)
      * @param  now_ms:         当前系统毫秒时间戳 (ms)
      * @param  out_offset_deg: [输出] 当前顺应退让角度指针 (deg >= 0，非空)
      * @retval STATUS_OK:        解算成功
      * @retval STATUS_ERR_PARAM: 索引越界、空指针或 mass_m <= 0
      * @retval STATUS_ERR_RANGE: 受力输入或加速度为 NaN/Inf（已自动冻结）
      */
    Status_t stepAdmittance(uint8_t joint_idx,
                            float f_meas_n,
                            float f_ref_n,
                            uint32_t now_ms,
                            float *out_offset_deg) noexcept;

    /**
      * @brief  手动设置散热风扇/水泵 PWM 占空比（经 sdk::periph::PwmFan 钳位）
      * @param  duty: 目标占空比千分比 (0..1000)
      * @retval STATUS_OK:        设置成功
      * @retval STATUS_ERR_PARAM: set_fan_duty 硬件回调为空
      */
    Status_t setFanDuty(uint16_t duty) noexcept;

    /**
      * @brief  根据整手最高温度自动线性调节散热风扇占空比（遇 NaN 满速兜底）
      * @param  max_temp_deg_c: 当前整手最高温度 (°C)
      * @param  out_duty:       [可选输出] 实际生效占空比指针（允许为 nullptr）
      * @retval STATUS_OK:        更新成功
      * @retval STATUS_ERR_PARAM: set_fan_duty 硬件回调为空
      */
    Status_t updateFanByTemperature(float max_temp_deg_c, uint16_t *out_duty = nullptr) noexcept;

    /**
      * @brief  通过 sdk::periph::RgbLed 设置板载三色状态指示灯颜色
      * @param  color: 目标颜色枚举（Off/Red/Green/Blue/Yellow/Magenta/Cyan/White）
      * @retval STATUS_OK:           设置成功
      * @retval STATUS_ERR_PARAM:    set_rgb 硬件回调为空
      * @retval STATUS_ERR_HARDWARE: 底层灯驱动写入失败
      */
    Status_t setStatusColor(sdk::periph::RgbColor color) noexcept;

    /**
      * @brief  查询指定弯曲关节当前的顺应退让角度
      * @param  joint_idx: 弯曲关节索引 (0..2)
      * @retval 当前退让角度 (deg)；索引越界返回 0.0f
      */
    float admittanceOffset(uint8_t joint_idx) const noexcept;

    /**
      * @brief  通过 plat::sync::SeqLock 无锁读取最新 3 路导纳退让角快照
      * @note   适用于遥测上报任务或只读观测者，不阻塞控制环写入。
      * @param  out_snap: [输出] 快照结构体指针（非空）
      * @retval true: 读取成功；false: out_snap 为空指针
      */
    bool readAdmittanceSnapshot(MasterAdmittanceSnapshot *out_snap) const noexcept;

private:
    static void fanSetDuty(void *ctx, uint16_t duty_permille) noexcept;
    static void rgbSetChannels(void *ctx, bool r, bool g, bool b) noexcept;
    void publishSnapshot(uint32_t now_ms) noexcept;

    Master_HwOps_t hw_{};
    void *hw_ctx_ = nullptr;
    AdmittanceParams adm_params_{};
    Sdk_AdmittanceState_t adm_[kBendJointCount]{};

    PwmFanHwOps_t fan_hw_ops_{};
    RgbLedHwOps_t rgb_hw_ops_{};
    sdk::periph::PwmFan fan_;
    sdk::periph::RgbLed rgb_;
    plat::sync::SeqLock<MasterAdmittanceSnapshot> snapshot_lock_{};
};

}  // namespace low3::app

#endif  // LOW3_APP_MASTER_APP_HPP
