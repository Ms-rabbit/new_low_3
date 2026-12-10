/**
  ******************************************************************************
  * @file    bend_app_bridge.cpp
  * @brief   弯曲指（low_finger_bend）全 SDK 业务桥接层实现（Layer 3）
  * @details 架构职责：
  *          - 通过 placement-new 在静态对齐缓冲区中实例化所有 C++ SDK 组件（零堆分配）；
  *          - 将 Bend_HwOps_t 原语转接为 Kth7823 / Tmc6460 / StrainBridge 所需回调；
  *          - 维护最新遥测快照（角度、温度、双路应变力、TMC 状态），供 CAN 帧上报。
  * @note    用法说明：对外接口见 bend_app_bridge.h，端到端行为由 tests/test_bridges_e2e.cpp 验证。
  ******************************************************************************
  */

#include "bend_app_bridge.h"

#include <cmath>
#include <new>

#include "bend_app.hpp"
#include "board_config_store.h"
#include "sdk/motor/tmc6460_motor_driver.hpp"
#include "sdk/strain/strain_bridge.hpp"

namespace {

constexpr float kRpmToUradPerSec = 104719.755f; /* 2*pi/60 * 1e6 */

BendBridge_HwBundle_t g_hw{};
uint16_t g_zero_offset_lsb = 0U;
float g_mid_target_deg = 0.0f;

alignas(sdk::strain::StrainBridge<2>) uint8_t g_strain_storage[sizeof(sdk::strain::StrainBridge<2>)];
sdk::strain::StrainBridge<2> *g_strain = nullptr;

alignas(sdk::motor::Tmc6460MotorDriver) uint8_t g_tmc_storage[sizeof(sdk::motor::Tmc6460MotorDriver)];
sdk::motor::Tmc6460MotorDriver *g_tmc = nullptr;

alignas(low3::app::BendFingerApp) uint8_t g_bend_app_storage[sizeof(low3::app::BendFingerApp)];
low3::app::BendFingerApp *g_bend_app = nullptr;
low3::app::BendTelemetry g_last_telem{};

Status_t hwReadKth7823Raw(void *ctx, uint16_t *out_raw) {
    (void)ctx;
    if (out_raw == nullptr || g_hw.kth_ops == nullptr || g_hw.kth_ops->transfer_u16 == nullptr) {
        return STATUS_ERR_PARAM;
    }
    return g_hw.kth_ops->transfer_u16(g_hw.hw_ctx, 0x0000U, out_raw) ? STATUS_OK
                                                                     : STATUS_ERR_HARDWARE;
}

Status_t hwReadStrainAdc(void *ctx, uint8_t ch, uint16_t *out_raw) {
    (void)ctx;
    if (out_raw == nullptr || g_strain == nullptr || ch >= 2U) {
        return STATUS_ERR_PARAM;
    }
    *out_raw = g_strain->getRaw(ch);
    return STATUS_OK;
}

Status_t hwReadTempAdc(void *ctx, uint16_t *out_raw) {
    (void)ctx;
    if (out_raw == nullptr || g_hw.read_temp_adc == nullptr) {
        return STATUS_ERR_PARAM;
    }
    return g_hw.read_temp_adc(g_hw.hw_ctx, out_raw);
}

Status_t hwTmcSetVelRpm(void *ctx, float rpm) {
    (void)ctx;
    if (g_tmc == nullptr) {
        return STATUS_ERR_PARAM;
    }
    if (!std::isfinite(rpm)) {
        (void)g_tmc->stop();
        return STATUS_ERR_RANGE;
    }
    sdk::motor::Command cmd{};
    cmd.mode = sdk::motor::ControlMode::Velocity;
    cmd.velocity_urad_s = static_cast<int32_t>(rpm * kRpmToUradPerSec);
    const auto res = g_tmc->submit(cmd);
    return (res == sdk::motor::SendResult::Queued || res == sdk::motor::SendResult::Overwritten)
               ? STATUS_OK
               : STATUS_ERR_HARDWARE;
}

Status_t hwTmcStop(void *ctx) {
    (void)ctx;
    if (g_tmc == nullptr) {
        return STATUS_ERR_PARAM;
    }
    const auto res = g_tmc->stop();
    return (res == sdk::motor::SendResult::Queued || res == sdk::motor::SendResult::Overwritten)
               ? STATUS_OK
               : STATUS_ERR_HARDWARE;
}

uint32_t hwGetTickMs(void *ctx) {
    (void)ctx;
    return (g_hw.get_tick_ms != nullptr) ? g_hw.get_tick_ms(g_hw.hw_ctx) : 0U;
}

uint8_t mapStrainErrorToMask(sdk::strain::StrainError err) {
    switch (err) {
        case sdk::strain::StrainError::None:
            return 0x00U;
        case sdk::strain::StrainError::Overflow:
            return 0x02U; /* STRAIN_FAULT_SATURATE */
        case sdk::strain::StrainError::Underflow:
        case sdk::strain::StrainError::Hardware:
            return 0x01U; /* STRAIN_FAULT_OPEN_CIRCUIT */
        case sdk::strain::StrainError::Uncalibrated:
            return 0x04U; /* STRAIN_FAULT_CALIB_FAIL */
    }
    return 0x01U;
}

}  // namespace

extern "C" {

Status_t BendApp_Bridge_Init(uint8_t node_id,
                             const BendBridge_HwBundle_t *hw,
                             uint16_t zero_offset_lsb) {
    if (hw == nullptr || hw->kth_ops == nullptr || hw->strain_ops == nullptr ||
        hw->tmc_ops == nullptr || hw->read_temp_adc == nullptr) {
        return STATUS_ERR_PARAM;
    }

    g_hw = *hw;
    g_zero_offset_lsb = zero_offset_lsb;
    g_mid_target_deg = 0.0f;
    g_last_telem = low3::app::BendTelemetry{};

    if (g_hw.kth_ops->init != nullptr) {
        (void)g_hw.kth_ops->init(g_hw.hw_ctx);
    }

    /* 1. 实例化 Layer 2 双路应变片电桥组件（1D 标量卡尔曼） */
    g_strain = new (g_strain_storage) sdk::strain::StrainBridge<2>(*g_hw.strain_ops, g_hw.hw_ctx, 20U);
    (void)g_strain->init(false);

    /* 2. 实例化 Layer 2 TMC6460 BLDC FOC 驱动组件 */
    sdk::motor::Tmc6460Config tmc_cfg{};
    tmc_cfg.max_current_ma = 1200;
    tmc_cfg.max_velocity_urad_s = 5000000;
    tmc_cfg.max_comm_errors = 5U;
    g_tmc = new (g_tmc_storage) sdk::motor::Tmc6460MotorDriver(*g_hw.tmc_ops, g_hw.hw_ctx, tmc_cfg);
    (void)g_tmc->init();
    (void)g_tmc->stop();

    /* 3. 实例化 Layer 3 BendFingerApp（装配 KTH7823 + NTC + 五次 S 曲线） */
    Low3_JointBoardConfig_t cfg{};
    const Low3_NodeId_t nid =
        (node_id >= 1U && node_id <= 3U) ? static_cast<Low3_NodeId_t>(node_id) : LOW3_NODE_BEND_1;
    (void)Low3_BoardConfig_GetDefault(nid, &cfg);

    Bend_HwOps_t bend_hw{};
    bend_hw.read_kth7823_raw = &hwReadKth7823Raw;
    bend_hw.read_strain_adc = &hwReadStrainAdc;
    bend_hw.read_temp_adc = &hwReadTempAdc;
    bend_hw.tmc_set_velocity_rpm = &hwTmcSetVelRpm;
    bend_hw.tmc_stop = &hwTmcStop;
    bend_hw.get_tick_ms = &hwGetTickMs;

    g_bend_app = new (g_bend_app_storage) low3::app::BendFingerApp(cfg, bend_hw, nullptr);
    return STATUS_OK;
}

bool BendApp_Bridge_CalibrateStrains(void) {
    if (g_strain == nullptr) {
        return false;
    }
    const bool ok0 = g_strain->calibrateChannel(0U);
    (void)g_strain->calibrateChannel(1U);
    g_strain->tareAll();
    return ok0;
}

void BendApp_Bridge_TareStrains(void) {
    if (g_strain != nullptr) {
        g_strain->tareAll();
    }
}

void BendApp_Bridge_SetZeroOffset(uint16_t offset_lsb) {
    g_zero_offset_lsb = offset_lsb;
}

uint16_t BendApp_Bridge_GetZeroOffset(void) {
    return g_zero_offset_lsb;
}

void BendApp_Bridge_ClearEncoderFault(void) {
    if (g_bend_app != nullptr) {
        g_bend_app->clearFaults();
    }
}

void BendApp_Bridge_SetMotorCmd(BendBridge_MotorMode_t mode, float value) {
    if (g_bend_app == nullptr || g_tmc == nullptr) {
        return;
    }
    if (mode == BEND_CMD_MODE_STOP) {
        (void)g_bend_app->setMotorEnable(false);
        (void)g_tmc->disable();
    } else if (mode == BEND_CMD_MODE_TORQUE) {
        (void)g_bend_app->setMotorEnable(false);
        (void)g_tmc->enable();
        sdk::motor::Command cmd{};
        cmd.mode = sdk::motor::ControlMode::Current;
        cmd.current_ma = static_cast<int32_t>(value);
        (void)g_tmc->submit(cmd);
    } else if (mode == BEND_CMD_MODE_VELOCITY) {
        (void)g_bend_app->setMotorEnable(false);
        (void)g_tmc->enable();
        (void)hwTmcSetVelRpm(nullptr, value);
    } else if (mode == BEND_CMD_MODE_POSITION) {
        (void)g_tmc->enable();
        (void)g_bend_app->setDualStageTargetDeg(value, g_mid_target_deg);
        (void)g_bend_app->setMotorEnable(true);
    } else if (mode == BEND_CMD_MODE_ZEROING) {
        (void)g_bend_app->setMotorEnable(false);
        (void)g_tmc->stop();
    }
}

void BendApp_Bridge_SetDualStageTarget(float base_deg, float mid_deg) {
    if (g_bend_app == nullptr || g_tmc == nullptr) {
        return;
    }
    g_mid_target_deg = mid_deg;
    (void)g_tmc->enable();
    (void)g_bend_app->setDualStageTargetDeg(base_deg, mid_deg);
    (void)g_bend_app->setMotorEnable(true);
}

Status_t BendApp_Bridge_Step1kHz(void) {
    if (g_bend_app == nullptr) {
        return STATUS_ERR_PARAM;
    }
    if (g_strain != nullptr) {
        (void)g_strain->pollRawSamples();
        g_strain->update();
    }
    if (g_tmc != nullptr) {
        g_tmc->poll(hwGetTickMs(nullptr));
    }
    return g_bend_app->step1kHz(&g_last_telem);
}

uint16_t BendApp_Bridge_GetRawAngle(void) {
    return g_last_telem.raw_kth7823;
}

float BendApp_Bridge_GetAngleDeg(void) {
    return g_last_telem.base_angle_deg;
}

uint8_t BendApp_Bridge_GetHallFaultMask(void) {
    return g_last_telem.hall_fault_mask;
}

int16_t BendApp_Bridge_GetStrainFiltered(uint8_t ch) {
    if (g_strain == nullptr || ch >= 2U) {
        return 0;
    }
    return g_strain->getNet(ch);
}

uint16_t BendApp_Bridge_GetStrainZero(uint8_t ch) {
    if (g_strain == nullptr || ch >= 2U) {
        return 2048U;
    }
    sdk::strain::StrainReading rd{};
    return g_strain->readChannel(ch, rd) ? rd.tare_offset_lsb : 2048U;
}

uint8_t BendApp_Bridge_GetStrainFaultMask(void) {
    if (g_strain == nullptr) {
        return 0U;
    }
    const uint8_t f0 = mapStrainErrorToMask(g_strain->getError(0U));
    const uint8_t f1 = mapStrainErrorToMask(g_strain->getError(1U));
    return static_cast<uint8_t>((f0 & 0x0FU) | ((f1 & 0x0FU) << 4U));
}

float BendApp_Bridge_GetTempDegC(void) {
    return g_last_telem.temp_deg_c;
}

uint16_t BendApp_Bridge_GetTempAdc(void) {
    return g_last_telem.raw_temp_adc;
}

uint8_t BendApp_Bridge_GetFingerStage(void) {
    return static_cast<uint8_t>(g_last_telem.stage);
}

float BendApp_Bridge_GetMidActualDeg(void) {
    return g_mid_target_deg;
}

void BendApp_Bridge_GetMotorState(int32_t *out_pos, int32_t *out_vel, int32_t *out_tqe) {
    sdk::motor::MotorState st{};
    if (g_tmc != nullptr) {
        (void)g_tmc->readState(st);
    }
    if (out_pos != nullptr) {
        *out_pos = st.angle_urad;
    }
    if (out_vel != nullptr) {
        *out_vel = st.velocity_urad_s;
    }
    if (out_tqe != nullptr) {
        *out_tqe = st.current_ma;
    }
}

}  // extern "C"
