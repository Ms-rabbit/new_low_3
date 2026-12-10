#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "bend_app.hpp"
#include "sdk/motion/quintic_scurve.h"

namespace {

using low3::app::BendFingerApp;
using low3::app::BendStage;
using low3::app::BendTelemetry;

struct FakeBendHw {
    Status_t kth_status = STATUS_OK;
    uint16_t kth_raw = 1820U;
    uint16_t strain_adc[2] = {2048U, 2048U};
    uint16_t temp_raw = 2048U;
    float last_rpm = 0.0f;
    uint32_t stop_calls = 0U;
    uint32_t tick_ms = 0U;
};

Bend_HwOps_t makeFakeBendOps() {
    Bend_HwOps_t ops{};
    ops.read_kth7823_raw = [](void *ctx, uint16_t *out_raw) -> Status_t {
        auto *hw = static_cast<FakeBendHw *>(ctx);
        *out_raw = hw->kth_raw;
        return hw->kth_status;
    };
    ops.read_strain_adc = [](void *ctx, uint8_t ch, uint16_t *out_adc) -> Status_t {
        auto *hw = static_cast<FakeBendHw *>(ctx);
        *out_adc = (ch < 2U) ? hw->strain_adc[ch] : 0U;
        return STATUS_OK;
    };
    ops.read_temp_adc = [](void *ctx, uint16_t *out_adc) -> Status_t {
        *out_adc = static_cast<FakeBendHw *>(ctx)->temp_raw;
        return STATUS_OK;
    };
    ops.tmc_set_velocity_rpm = [](void *ctx, float rpm) -> Status_t {
        static_cast<FakeBendHw *>(ctx)->last_rpm = rpm;
        return STATUS_OK;
    };
    ops.tmc_stop = [](void *ctx) -> Status_t {
        auto *hw = static_cast<FakeBendHw *>(ctx);
        hw->last_rpm = 0.0f;
        ++hw->stop_calls;
        return STATUS_OK;
    };
    ops.get_tick_ms = [](void *ctx) -> uint32_t {
        return static_cast<FakeBendHw *>(ctx)->tick_ms;
    };
    return ops;
}

TEST(Low3BendAppTest, DualStageControlAndVelocityClamping) {
    FakeBendHw hw{};
    Low3_JointBoardConfig_t cfg{LOW3_NODE_BEND_1, 0x481U, 0x101U, 0.0f, 90.0f, 1};
    BendFingerApp app(cfg, makeFakeBendOps(), &hw);

    ASSERT_EQ(app.setMotorEnable(true), STATUS_OK);
    ASSERT_EQ(app.setDualStageTargetDeg(80.0f, 20.0f), STATUS_OK);

    BendTelemetry tel{};
    ASSERT_EQ(app.step1kHz(&tel), STATUS_OK);
    EXPECT_EQ(tel.stage, BendStage::kMid);
    EXPECT_GT(hw.last_rpm, 0.0f);
    EXPECT_LE(std::fabs(hw.last_rpm), 3000.0f);

    EXPECT_EQ(app.setDualStageTargetDeg(std::numeric_limits<float>::quiet_NaN(), 0.0f),
              STATUS_ERR_RANGE);
    EXPECT_GT(hw.stop_calls, 0U);
}

TEST(Low3BendAppTest, StopsMotorOnKth7823SpiFault) {
    FakeBendHw hw{};
    hw.kth_status = STATUS_ERR_TIMEOUT;
    Low3_JointBoardConfig_t cfg{LOW3_NODE_BEND_1, 0x481U, 0x101U, 0.0f, 90.0f, 1};
    BendFingerApp app(cfg, makeFakeBendOps(), &hw);

    ASSERT_EQ(app.setMotorEnable(true), STATUS_OK);
    ASSERT_EQ(app.setDualStageTargetDeg(45.0f, 0.0f), STATUS_OK);

    BendTelemetry tel{};
    Status_t st = STATUS_OK;
    for (int i = 0; i < 5; ++i) {
        st = app.step1kHz(&tel);
    }
    EXPECT_EQ(st, STATUS_ERR_HARDWARE);
    EXPECT_NE(tel.hall_fault_mask & LOW3_HALL_FAULT_NO_FEEDBACK, 0U);
    EXPECT_FLOAT_EQ(hw.last_rpm, 0.0f);
}

TEST(Low3BendAppTest, QuinticScurveReachesTargetSmoothly) {
    Sdk_QuinticScurve_t sc{};
    ASSERT_EQ(Sdk_Scurve_Plan(&sc, 0.0f, 60.0f, 120.0f, 400.0f), STATUS_OK);
    EXPECT_TRUE(sc.is_planning);
    for (int i = 0; i < 2000 && sc.is_planning; ++i) {
        ASSERT_EQ(Sdk_Scurve_Step(&sc, 0.001f), STATUS_OK);
    }
    EXPECT_FALSE(sc.is_planning);
    EXPECT_NEAR(sc.current_ref_pos, 60.0f, 0.01f);
    EXPECT_FLOAT_EQ(sc.current_ref_vel, 0.0f);
}

}  // namespace
