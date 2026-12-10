#include <gtest/gtest.h>

#include <limits>

#include "master_app.hpp"

namespace {

using low3::app::MasterHandApp;

struct FakeMasterHw {
    uint16_t fan_duty = 0U;
    uint8_t rgb_r = 0U;
    uint8_t rgb_g = 0U;
    uint8_t rgb_b = 0U;
    uint32_t tick_ms = 0U;
};

Master_HwOps_t makeFakeMasterOps() {
    Master_HwOps_t ops{};
    ops.set_fan_duty = [](void *ctx, uint16_t duty) -> Status_t {
        static_cast<FakeMasterHw *>(ctx)->fan_duty = duty;
        return STATUS_OK;
    };
    ops.set_rgb = [](void *ctx, uint8_t r, uint8_t g, uint8_t b) -> Status_t {
        auto *hw = static_cast<FakeMasterHw *>(ctx);
        hw->rgb_r = r;
        hw->rgb_g = g;
        hw->rgb_b = b;
        return STATUS_OK;
    };
    ops.get_tick_ms = [](void *ctx) -> uint32_t {
        return static_cast<FakeMasterHw *>(ctx)->tick_ms;
    };
    return ops;
}

TEST(Low3MasterAppTest, AdmittanceYieldsUnderForceAndHandlesTickWraparound) {
    FakeMasterHw hw{};
    MasterHandApp app(makeFakeMasterOps(), &hw);

    ASSERT_EQ(app.resetAdmittance(0U, 0xFFFFFFF6U), STATUS_OK);

    float offset = 0.0f;
    /* 跨越 uint32_t 回绕点：0xFFFFFFF6 -> 0x00000000（间隔 10ms） */
    ASSERT_EQ(app.stepAdmittance(0U, 5.0f, 1.0f, 0x00000000U, &offset), STATUS_OK);
    EXPECT_GT(offset, 0.0f);
    EXPECT_LE(offset, 15.0f);

    /* 通过 plat::sync::SeqLock 无锁快照读取最新导纳退让角 */
    low3::app::MasterAdmittanceSnapshot snap{};
    ASSERT_TRUE(app.readAdmittanceSnapshot(&snap));
    EXPECT_FLOAT_EQ(snap.offset_deg[0], offset);

    /* NaN 受力输入应被拦截并返回 STATUS_ERR_RANGE，同时保持安全冻结 */
    const float prev = offset;
    EXPECT_EQ(app.stepAdmittance(0U, std::numeric_limits<float>::quiet_NaN(), 1.0f, 10U, &offset),
              STATUS_ERR_RANGE);
    EXPECT_FLOAT_EQ(offset, prev);
}

TEST(Low3MasterAppTest, ControlsFanAndRgbViaSdkPeriph) {
    FakeMasterHw hw{};
    MasterHandApp app(makeFakeMasterOps(), &hw);
    ASSERT_EQ(app.setFanDuty(500U), STATUS_OK);
    EXPECT_EQ(hw.fan_duty, 500U);

    uint16_t auto_duty = 0U;
    ASSERT_EQ(app.updateFanByTemperature(70.0f, &auto_duty), STATUS_OK);
    EXPECT_EQ(auto_duty, 1000U);
    EXPECT_EQ(hw.fan_duty, 1000U);

    ASSERT_EQ(app.setStatusColor(sdk::periph::RgbColor::Yellow), STATUS_OK);
    EXPECT_EQ(hw.rgb_r, 255U);
    EXPECT_EQ(hw.rgb_g, 255U);
    EXPECT_EQ(hw.rgb_b, 0U);
}

}  // namespace
