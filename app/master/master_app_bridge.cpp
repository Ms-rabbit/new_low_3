/**
  ******************************************************************************
  * @file    master_app_bridge.cpp
  * @brief   low_master MCU C 入口到 Layer 3 MasterHandApp (C++) 的零堆桥接实现
  ******************************************************************************
  */

#include "master_app_bridge.h"

#include <new>

#include "master_app.hpp"

namespace {

struct MasterBridgeCtx {
    uint16_t fan_duty = 0U;
    uint8_t rgb[3] = {0U, 0U, 0U};
};

MasterBridgeCtx g_master_ctx{};
alignas(low3::app::MasterHandApp) uint8_t g_master_app_storage[sizeof(low3::app::MasterHandApp)];
low3::app::MasterHandApp *g_master_app = nullptr;

Status_t hwSetFanDuty(void *ctx, uint16_t duty_permille) {
    if (ctx == nullptr) {
        return STATUS_ERR_PARAM;
    }
    static_cast<MasterBridgeCtx *>(ctx)->fan_duty = duty_permille;
    return STATUS_OK;
}

Status_t hwSetRgb(void *ctx, uint8_t r, uint8_t g, uint8_t b) {
    if (ctx == nullptr) {
        return STATUS_ERR_PARAM;
    }
    auto *c = static_cast<MasterBridgeCtx *>(ctx);
    c->rgb[0] = r;
    c->rgb[1] = g;
    c->rgb[2] = b;
    return STATUS_OK;
}

}  // namespace

extern "C" {

void MasterApp_Bridge_Init(void) {
    Master_HwOps_t hw{};
    hw.set_fan_duty = &hwSetFanDuty;
    hw.set_rgb = &hwSetRgb;
    g_master_app = new (g_master_app_storage) low3::app::MasterHandApp(hw, &g_master_ctx);
}

void MasterApp_Bridge_ResetAdmittance(uint8_t joint_idx, uint32_t now_ms) {
    if (g_master_app != nullptr) {
        (void)g_master_app->resetAdmittance(joint_idx, now_ms);
    }
}

void MasterApp_Bridge_FreezeAdmittance(uint8_t joint_idx, uint32_t now_ms) {
    if (g_master_app != nullptr) {
        (void)g_master_app->freezeAdmittance(joint_idx, now_ms);
    }
}

float MasterApp_Bridge_StepAdmittance(uint8_t joint_idx, float f_meas_n, float f_ref_n, uint32_t now_ms) {
    if (g_master_app == nullptr) {
        return 0.0f;
    }
    float out_offset = 0.0f;
    if (g_master_app->stepAdmittance(joint_idx, f_meas_n, f_ref_n, now_ms, &out_offset) != STATUS_OK) {
        return g_master_app->admittanceOffset(joint_idx);
    }
    return out_offset;
}

float MasterApp_Bridge_GetAdmittanceOffset(uint8_t joint_idx) {
    return (g_master_app != nullptr) ? g_master_app->admittanceOffset(joint_idx) : 0.0f;
}

uint16_t MasterApp_Bridge_UpdateFanByTemp(float max_temp_deg_c) {
    if (g_master_app == nullptr) {
        return 0U;
    }
    uint16_t duty = 0U;
    (void)g_master_app->updateFanByTemperature(max_temp_deg_c, &duty);
    return duty;
}

}  // extern "C"
