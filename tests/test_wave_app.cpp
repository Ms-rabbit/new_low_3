#include <gtest/gtest.h>

#include <limits>

#include "wave_app.hpp"

namespace {

using low3::app::WaveFingerApp;
using low3::app::WaveTelemetry;

struct FakeWaveHw {
    Status_t hall_status = STATUS_OK;
    uint16_t hall_raw = 0U;
    uint16_t temp_raw = 2048U;
    bool motor_enabled = false;
    uint8_t last_dir = 0U;
    uint16_t last_pwm = 0U;
    uint32_t tick_ms = 0U;
};

Wave_HwOps_t makeFakeWaveOps() {
    Wave_HwOps_t ops{};
    ops.read_hall_raw = [](void *ctx, uint16_t *out_raw) -> Status_t {
        auto *hw = static_cast<FakeWaveHw *>(ctx);
        *out_raw = hw->hall_raw;
        return hw->hall_status;
    };
    ops.read_temp_adc = [](void *ctx, uint16_t *out_adc) -> Status_t {
        auto *hw = static_cast<FakeWaveHw *>(ctx);
        *out_adc = hw->temp_raw;
        return STATUS_OK;
    };
    ops.motor_enable = [](void *ctx, bool en) -> Status_t {
        auto *hw = static_cast<FakeWaveHw *>(ctx);
        hw->motor_enabled = en;
        return STATUS_OK;
    };
    ops.motor_set_output = [](void *ctx, uint8_t dir, uint16_t pwm) -> Status_t {
        auto *hw = static_cast<FakeWaveHw *>(ctx);
        hw->last_dir = dir;
        hw->last_pwm = pwm;
        return STATUS_OK;
    };
    ops.get_tick_ms = [](void *ctx) -> uint32_t {
        return static_cast<FakeWaveHw *>(ctx)->tick_ms;
    };
    return ops;
}

TEST(Low3WaveAppTest, DrivesMotorWithinClampedPwmAndRejectsNaN) {
    FakeWaveHw hw{};
    hw.hall_raw = 1820U; /* ~10 deg */
    Low3_JointBoardConfig_t cfg{LOW3_NODE_WAVE_4, 0x484U, 0x104U, -30.0f, 30.0f, 1};
    WaveFingerApp app(cfg, makeFakeWaveOps(), &hw);

    ASSERT_EQ(app.setMotorEnable(true), STATUS_OK);
    ASSERT_EQ(app.setTargetAngleDeg(20.0f), STATUS_OK);

    WaveTelemetry tel{};
    ASSERT_EQ(app.step1kHz(&tel), STATUS_OK);
    EXPECT_GT(hw.last_pwm, 0U);
    EXPECT_LE(hw.last_pwm, 1000U);
    EXPECT_EQ(tel.hall_fault_mask, LOW3_HALL_FAULT_NONE);

    EXPECT_EQ(app.setTargetAngleDeg(std::numeric_limits<float>::quiet_NaN()), STATUS_ERR_RANGE);
    EXPECT_FALSE(hw.motor_enabled);
}

TEST(Low3WaveAppTest, CutsOutputOnThermalCutoffFault) {
    FakeWaveHw hw{};
    hw.hall_raw = 1820U;
    hw.temp_raw = 350U; /* 高温 > 85°C 触发 sdk::temperature::NtcSensor Cutoff */
    Low3_JointBoardConfig_t cfg{LOW3_NODE_WAVE_4, 0x484U, 0x104U, -30.0f, 30.0f, 1};
    WaveFingerApp app(cfg, makeFakeWaveOps(), &hw);

    ASSERT_EQ(app.setMotorEnable(true), STATUS_OK);
    ASSERT_EQ(app.setTargetAngleDeg(20.0f), STATUS_OK);

    WaveTelemetry tel{};
    Status_t st = STATUS_OK;
    for (int i = 0; i < 30; ++i) {
        st = app.step1kHz(&tel);
    }
    EXPECT_EQ(st, STATUS_ERR_FAULT);
    EXPECT_EQ(tel.thermal_level, sdk::temperature::ThermalLevel::Cutoff);
    EXPECT_FALSE(tel.motor_enabled);
    EXPECT_EQ(hw.last_pwm, 0U);
}

TEST(Low3WaveAppTest, CutsOutputOnHallDisconnectFault) {
    FakeWaveHw hw{};
    hw.hall_raw = 1820U; /* 先建立一次有效上电采样 */
    Low3_JointBoardConfig_t cfg{LOW3_NODE_WAVE_4, 0x484U, 0x104U, -30.0f, 30.0f, 1};
    WaveFingerApp app(cfg, makeFakeWaveOps(), &hw);

    ASSERT_EQ(app.setMotorEnable(true), STATUS_OK);
    ASSERT_EQ(app.setTargetAngleDeg(15.0f), STATUS_OK);

    WaveTelemetry tel{};
    ASSERT_EQ(app.step1kHz(&tel), STATUS_OK);

    /* 运行中途霍尔断线（持续读回 0xFFFF）触发 Disconnect 故障并切断输出 */
    hw.hall_raw = 0xFFFFU;
    Status_t st = STATUS_OK;
    for (int i = 0; i < 30; ++i) {
        st = app.step1kHz(&tel);
    }
    EXPECT_EQ(st, STATUS_ERR_HARDWARE);
    EXPECT_NE(tel.hall_fault_mask & LOW3_HALL_FAULT_DISCONNECT, 0U);
    EXPECT_EQ(hw.last_pwm, 0U);
}

}  // namespace
