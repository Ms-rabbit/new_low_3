/**
  ******************************************************************************
  * @file    bend_app_bridge.cpp
  * @brief   low_finger_bend MCU C 入口到 Layer 3 BendFingerApp (C++) 的零堆桥接实现
  ******************************************************************************
  */

#include "bend_app_bridge.h"

#include <new>

#include "bend_app.hpp"
#include "board_config_store.h"

namespace {

struct BendBridgeCtx {
    uint16_t raw_kth7823 = 0U;
    uint16_t raw_temp_adc = 0U;
    uint16_t strain_adc[2] = {0U, 0U};
    float last_cmd_rpm = 0.0f;
    bool stopped = true;
};

BendBridgeCtx g_bend_ctx{};
alignas(low3::app::BendFingerApp) uint8_t g_bend_app_storage[sizeof(low3::app::BendFingerApp)];
low3::app::BendFingerApp *g_bend_app = nullptr;
low3::app::BendTelemetry g_bend_last_telem{};

Status_t hwReadKth7823Raw(void *ctx, uint16_t *out_raw) {
    if (ctx == nullptr || out_raw == nullptr) {
        return STATUS_ERR_PARAM;
    }
    *out_raw = static_cast<BendBridgeCtx *>(ctx)->raw_kth7823;
    return STATUS_OK;
}

Status_t hwReadStrainAdc(void *ctx, uint8_t ch, uint16_t *out_raw) {
    if (ctx == nullptr || out_raw == nullptr || ch >= 2U) {
        return STATUS_ERR_PARAM;
    }
    *out_raw = static_cast<BendBridgeCtx *>(ctx)->strain_adc[ch];
    return STATUS_OK;
}

Status_t hwReadTempAdc(void *ctx, uint16_t *out_raw) {
    if (ctx == nullptr || out_raw == nullptr) {
        return STATUS_ERR_PARAM;
    }
    *out_raw = static_cast<BendBridgeCtx *>(ctx)->raw_temp_adc;
    return STATUS_OK;
}

Status_t hwTmcSetVelRpm(void *ctx, float rpm) {
    if (ctx == nullptr) {
        return STATUS_ERR_PARAM;
    }
    auto *c = static_cast<BendBridgeCtx *>(ctx);
    c->last_cmd_rpm = rpm;
    c->stopped = false;
    return STATUS_OK;
}

Status_t hwTmcStop(void *ctx) {
    if (ctx == nullptr) {
        return STATUS_ERR_PARAM;
    }
    auto *c = static_cast<BendBridgeCtx *>(ctx);
    c->last_cmd_rpm = 0.0f;
    c->stopped = true;
    return STATUS_OK;
}

}  // namespace

extern "C" {

void BendApp_Bridge_Init(uint8_t node_id) {
    Low3_JointBoardConfig_t cfg{};
    const Low3_NodeId_t nid =
        (node_id >= 1U && node_id <= 3U) ? static_cast<Low3_NodeId_t>(node_id) : LOW3_NODE_BEND_1;
    (void)Low3_BoardConfig_GetDefault(nid, &cfg);

    Bend_HwOps_t hw{};
    hw.read_kth7823_raw = &hwReadKth7823Raw;
    hw.read_strain_adc = &hwReadStrainAdc;
    hw.read_temp_adc = &hwReadTempAdc;
    hw.tmc_set_velocity_rpm = &hwTmcSetVelRpm;
    hw.tmc_stop = &hwTmcStop;

    g_bend_app = new (g_bend_app_storage) low3::app::BendFingerApp(cfg, hw, &g_bend_ctx);
}

Status_t BendApp_Bridge_Step1kHz(uint16_t raw_kth7823,
                                 uint16_t raw_temp_adc,
                                 uint16_t strain0_adc,
                                 uint16_t strain1_adc) {
    if (g_bend_app == nullptr) {
        return STATUS_ERR_PARAM;
    }
    g_bend_ctx.raw_kth7823 = raw_kth7823;
    g_bend_ctx.raw_temp_adc = raw_temp_adc;
    g_bend_ctx.strain_adc[0] = strain0_adc;
    g_bend_ctx.strain_adc[1] = strain1_adc;
    return g_bend_app->step1kHz(&g_bend_last_telem);
}

float BendApp_Bridge_LastTempDegC(void) {
    return g_bend_last_telem.temp_deg_c;
}

uint8_t BendApp_Bridge_LastFaultMask(void) {
    return g_bend_last_telem.hall_fault_mask;
}

}  // extern "C"
