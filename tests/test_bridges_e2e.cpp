#include <cmath>
#include <cstdint>

#include <gtest/gtest.h>

#include "bend_app_bridge.h"
#include "low3_can_protocol.h"
#include "master_app_bridge.h"
#include "wave_app_bridge.h"

namespace {

struct FakeBendHw {
    uint16_t kth_raw = 8192U;
    bool kth_ok = true;

    uint16_t dac_bias[2] = {2048U, 2048U};
    int16_t strain_force_lsb[2] = {0, 0};

    uint16_t temp_adc = 2048U; /* ~25°C */
    uint32_t tick_ms = 100U;

    bool tmc_enabled = false;
    uint32_t tmc_spi_transfers = 0U;
    uint16_t last_tmc_addr = 0U;
};

bool fakeKthInit(void *ctx) {
    (void)ctx;
    return true;
}

bool fakeKthTransfer(void *ctx, uint16_t tx_val, uint16_t *p_rx_val) {
    (void)tx_val;
    auto *hw = static_cast<FakeBendHw *>(ctx);
    if (!hw->kth_ok || p_rx_val == nullptr) {
        return false;
    }
    *p_rx_val = hw->kth_raw;
    return true;
}

bool fakeStrainGetRaw(void *ctx, uint8_t ch, uint16_t *p_raw) {
    auto *hw = static_cast<FakeBendHw *>(ctx);
    if (ch >= 2U || p_raw == nullptr) {
        return false;
    }
    /* 模拟单调电桥特性：ADC ≈ dac_bias + strain_force_lsb，二分搜索应收敛至 2048 */
    int32_t v = static_cast<int32_t>(hw->dac_bias[ch]) + static_cast<int32_t>(hw->strain_force_lsb[ch]);
    if (v < 0) {
        v = 0;
    }
    if (v > 4095) {
        v = 4095;
    }
    *p_raw = static_cast<uint16_t>(v);
    return true;
}

bool fakeStrainSetDac(void *ctx, uint8_t ch, uint16_t bias) {
    auto *hw = static_cast<FakeBendHw *>(ctx);
    if (ch >= 2U) {
        return false;
    }
    hw->dac_bias[ch] = bias;
    return true;
}

void fakeDelayMs(void *ctx, uint32_t ms) {
    auto *hw = static_cast<FakeBendHw *>(ctx);
    hw->tick_ms += ms;
}

bool fakeTmcInit(void *ctx) {
    auto *hw = static_cast<FakeBendHw *>(ctx);
    hw->tmc_enabled = false;
    return true;
}

bool fakeTmcSpiXfer(void *ctx, uint8_t *buf, size_t len) {
    auto *hw = static_cast<FakeBendHw *>(ctx);
    if (buf == nullptr || len < 6U) {
        return false;
    }
    hw->tmc_spi_transfers++;
    hw->last_tmc_addr = static_cast<uint16_t>((static_cast<uint16_t>(buf[0] & 0x7FU) << 8U) | buf[1]);
    return true;
}

void fakeTmcSetEn(void *ctx, bool en) {
    static_cast<FakeBendHw *>(ctx)->tmc_enabled = en;
}

Status_t fakeReadTemp(void *ctx, uint16_t *out_raw) {
    *out_raw = static_cast<FakeBendHw *>(ctx)->temp_adc;
    return STATUS_OK;
}

uint32_t fakeGetTick(void *ctx) {
    return static_cast<FakeBendHw *>(ctx)->tick_ms;
}

struct FakeWaveHw {
    uint16_t hall_raw = 16384U; /* 90 deg */
    uint16_t temp_adc = 2048U;  /* ~25°C */
    bool motor_en = false;
    uint8_t last_dir = 0U;
    uint16_t last_pwm = 0U;
    uint32_t tick_ms = 0U;
};

Status_t fakeWaveHall(void *ctx, uint16_t *out_raw) {
    *out_raw = static_cast<FakeWaveHw *>(ctx)->hall_raw;
    return STATUS_OK;
}

Status_t fakeWaveTemp(void *ctx, uint16_t *out_raw) {
    *out_raw = static_cast<FakeWaveHw *>(ctx)->temp_adc;
    return STATUS_OK;
}

Status_t fakeWaveEn(void *ctx, bool en) {
    static_cast<FakeWaveHw *>(ctx)->motor_en = en;
    return STATUS_OK;
}

Status_t fakeWaveOut(void *ctx, uint8_t dir, uint16_t pwm) {
    auto *hw = static_cast<FakeWaveHw *>(ctx);
    hw->last_dir = dir;
    hw->last_pwm = pwm;
    return STATUS_OK;
}

uint32_t fakeWaveTick(void *ctx) {
    return static_cast<FakeWaveHw *>(ctx)->tick_ms;
}

}  // namespace

TEST(Low3BridgesE2ETest, BendBridgeCalibratesStrainsDrivesTmcAndDetectsEncoderFault) {
    FakeBendHw hw{};
    static const Kth7823HwOps_t kKthOps = {&fakeKthInit, &fakeKthTransfer};
    static const StrainHwOps_t kStrainOps = {nullptr, &fakeStrainGetRaw, &fakeStrainSetDac, &fakeDelayMs};
    static const Tmc6460HwOps_t kTmcOps = {&fakeTmcInit, &fakeTmcSpiXfer, &fakeTmcSetEn, &fakeDelayMs};

    BendBridge_HwBundle_t bundle{};
    bundle.kth_ops = &kKthOps;
    bundle.strain_ops = &kStrainOps;
    bundle.tmc_ops = &kTmcOps;
    bundle.read_temp_adc = &fakeReadTemp;
    bundle.get_tick_ms = &fakeGetTick;
    bundle.hw_ctx = &hw;

    ASSERT_EQ(BendApp_Bridge_Init(1U, &bundle, 1000U), STATUS_OK);
    EXPECT_EQ(BendApp_Bridge_GetZeroOffset(), 1000U);

    /* 1. 应变片 12 步硬件二分调零应收敛到中点 2048 附近 */
    EXPECT_TRUE(BendApp_Bridge_CalibrateStrains());
    EXPECT_NEAR(static_cast<double>(hw.dac_bias[0]), 2048.0, 4.0);

    /* 2. 下发双阶段位置目标，驱动 TMC6460 使能并产生 SPI 速度帧 */
    BendApp_Bridge_SetDualStageTarget(45.0f, 20.0f);
    EXPECT_TRUE(hw.tmc_enabled);
    const uint32_t spi_before = hw.tmc_spi_transfers;
    for (int i = 0; i < 10; ++i) {
        hw.tick_ms += 1U;
        ASSERT_EQ(BendApp_Bridge_Step1kHz(), STATUS_OK);
    }
    EXPECT_GT(hw.tmc_spi_transfers, spi_before);
    EXPECT_EQ(BendApp_Bridge_GetRawAngle(), 8192U);
    EXPECT_NEAR(BendApp_Bridge_GetTempDegC(), 25.0f, 3.0f);
    EXPECT_FLOAT_EQ(BendApp_Bridge_GetMidActualDeg(), 20.0f);

    /* 3. 停机指令必须拉低 DRV_EN */
    BendApp_Bridge_SetMotorCmd(BEND_CMD_MODE_STOP, 0.0f);
    EXPECT_FALSE(hw.tmc_enabled);

    /* 4. 连续 6 次 KTH7823 SPI 失败应触发编码器故障掩码，清错后恢复 */
    hw.kth_ok = false;
    for (int i = 0; i < 6; ++i) {
        hw.tick_ms += 1U;
        (void)BendApp_Bridge_Step1kHz();
    }
    EXPECT_NE(BendApp_Bridge_GetHallFaultMask(), LOW3_HALL_FAULT_NONE);

    hw.kth_ok = true;
    BendApp_Bridge_ClearEncoderFault();
    EXPECT_EQ(BendApp_Bridge_Step1kHz(), STATUS_OK);
    EXPECT_EQ(BendApp_Bridge_GetHallFaultMask(), LOW3_HALL_FAULT_NONE);
}

TEST(Low3BridgesE2ETest, WaveBridgeControlsPwmComputesRelativeAngleAndCutsOnOverheat) {
    FakeWaveHw hw{};
    Wave_HwOps_t ops{};
    ops.read_hall_raw = &fakeWaveHall;
    ops.read_temp_adc = &fakeWaveTemp;
    ops.motor_enable = &fakeWaveEn;
    ops.motor_set_output = &fakeWaveOut;
    ops.get_tick_ms = &fakeWaveTick;

    ASSERT_EQ(WaveApp_Bridge_Init(4U, &ops, &hw, 8192U), STATUS_OK);
    EXPECT_EQ(WaveApp_Bridge_GetZeroOffset(), 8192U);

    WaveApp_Bridge_SetMotorEnable(true);
    WaveApp_Bridge_SetTargetAngle(60.0f);
    ASSERT_EQ(WaveApp_Bridge_Step1kHz(), STATUS_OK);

    EXPECT_TRUE(hw.motor_en);
    EXPECT_GT(hw.last_pwm, 0U);
    /* raw=16384(90°), offset=8192(45°) -> rel_angle = +45° */
    EXPECT_NEAR(WaveApp_Bridge_GetRelAngleDeg(1.0f), 45.0f, 0.2f);
    EXPECT_NEAR(WaveApp_Bridge_GetTempDegC(), 25.0f, 3.0f);

    /* 模拟 NTC 高温（ADC=350 -> >85°C）待 1D 卡尔曼收敛后触发 Cutoff 热保护切断 */
    hw.temp_adc = 350U;
    Status_t st = STATUS_OK;
    for (int i = 0; i < 200; ++i) {
        st = WaveApp_Bridge_Step1kHz();
        if (st == STATUS_ERR_FAULT) {
            break;
        }
    }
    EXPECT_EQ(st, STATUS_ERR_FAULT);
    EXPECT_FALSE(hw.motor_en);
}

namespace {

struct FakeMasterHw {
    uint16_t fan_duty = 0U;
    uint8_t rgb[3] = {0U, 0U, 0U};
};

Status_t fakeMasterFan(void *ctx, uint16_t duty) {
    static_cast<FakeMasterHw *>(ctx)->fan_duty = duty;
    return STATUS_OK;
}

Status_t fakeMasterRgb(void *ctx, uint8_t r, uint8_t g, uint8_t b) {
    auto *hw = static_cast<FakeMasterHw *>(ctx);
    hw->rgb[0] = r;
    hw->rgb[1] = g;
    hw->rgb[2] = b;
    return STATUS_OK;
}

}  // namespace

TEST(Low3BridgesE2ETest, MasterBridgeControlsFanRgbAndAdmittance) {
    FakeMasterHw hw{};
    Master_HwOps_t ops{};
    ops.set_fan_duty = &fakeMasterFan;
    ops.set_rgb = &fakeMasterRgb;

    ASSERT_EQ(MasterApp_Bridge_Init(&ops, &hw), STATUS_OK);

    /* 1. 手动风扇占空比与温控曲线 */
    ASSERT_EQ(MasterApp_Bridge_SetFanDuty(350U), STATUS_OK);
    EXPECT_EQ(hw.fan_duty, 350U);
    EXPECT_EQ(MasterApp_Bridge_UpdateFanByTemp(75.0f), 1000U);
    EXPECT_EQ(hw.fan_duty, 1000U);

    /* 2. RGB 三色映射（Yellow = R+G, Off = 0） */
    ASSERT_EQ(MasterApp_Bridge_SetRgbColor(MASTER_RGB_YELLOW), STATUS_OK);
    EXPECT_EQ(hw.rgb[0], 255U);
    EXPECT_EQ(hw.rgb[1], 255U);
    EXPECT_EQ(hw.rgb[2], 0U);
    ASSERT_EQ(MasterApp_Bridge_SetRgbColor(MASTER_RGB_OFF), STATUS_OK);
    EXPECT_EQ(hw.rgb[0], 0U);
    EXPECT_EQ(hw.rgb[1], 0U);
    EXPECT_EQ(hw.rgb[2], 0U);

    /* 3. 二阶导纳经由 sdk::motion 产生退让角 */
    MasterApp_Bridge_ResetAdmittance(0U, 1000U);
    float off = 0.0f;
    for (uint32_t t = 1010U; t <= 1200U; t += 10U) {
        off = MasterApp_Bridge_StepAdmittance(0U, 6.0f, 1.0f, t);
    }
    EXPECT_GT(off, 0.5f);
    EXPECT_FLOAT_EQ(MasterApp_Bridge_GetAdmittanceOffset(0U), off);
}
