/**
  ******************************************************************************
  * @file    wave_app_bridge.cpp
  * @brief   low_finger_wave MCU C 入口到 Layer 3 WaveFingerApp (C++) 的零堆桥接实现
  ******************************************************************************
  */

#include "wave_app_bridge.h"

#include <new>

#include "board_config_store.h"
#include "wave_app.hpp"

namespace {

struct WaveBridgeCtx {
    uint16_t raw_hall = 0U;
    uint16_t raw_temp_adc = 0U;
    uint8_t last_dir = 0U;
    uint16_t last_duty = 0U;
    bool enabled = false;
};

WaveBridgeCtx g_wave_ctx{};
alignas(low3::app::WaveFingerApp) uint8_t g_wave_app_storage[sizeof(low3::app::WaveFingerApp)];
low3::app::WaveFingerApp *g_wave_app = nullptr;
low3::app::WaveTelemetry g_wave_last_telem{};

Status_t hwReadHallRaw(void *ctx, uint16_t *out_raw) {
    if (ctx == nullptr || out_raw == nullptr) {
        return STATUS_ERR_PARAM;
    }
    *out_raw = static_cast<WaveBridgeCtx *>(ctx)->raw_hall;
    return STATUS_OK;
}

Status_t hwReadTempAdc(void *ctx, uint16_t *out_raw) {
    if (ctx == nullptr || out_raw == nullptr) {
        return STATUS_ERR_PARAM;
    }
    *out_raw = static_cast<WaveBridgeCtx *>(ctx)->raw_temp_adc;
    return STATUS_OK;
}

Status_t hwMotorSetPwm(void *ctx, uint8_t dir, uint16_t duty_permille) {
    if (ctx == nullptr) {
        return STATUS_ERR_PARAM;
    }
    auto *c = static_cast<WaveBridgeCtx *>(ctx);
    c->last_dir = dir;
    c->last_duty = duty_permille;
    return STATUS_OK;
}

Status_t hwMotorEnable(void *ctx, bool enable) {
    if (ctx == nullptr) {
        return STATUS_ERR_PARAM;
    }
    static_cast<WaveBridgeCtx *>(ctx)->enabled = enable;
    return STATUS_OK;
}

}  // namespace

extern "C" {

void WaveApp_Bridge_Init(uint8_t node_id) {
    Low3_JointBoardConfig_t cfg{};
    const Low3_NodeId_t nid =
        (node_id == 4U || node_id == 5U) ? static_cast<Low3_NodeId_t>(node_id) : LOW3_NODE_WAVE_4;
    (void)Low3_BoardConfig_GetDefault(nid, &cfg);

    Wave_HwOps_t hw{};
    hw.read_hall_raw = &hwReadHallRaw;
    hw.read_temp_adc = &hwReadTempAdc;
    hw.motor_set_output = &hwMotorSetPwm;
    hw.motor_enable = &hwMotorEnable;

    g_wave_app = new (g_wave_app_storage) low3::app::WaveFingerApp(cfg, hw, &g_wave_ctx);
}

Status_t WaveApp_Bridge_Step1kHz(uint16_t raw_hall, uint16_t raw_temp_adc) {
    if (g_wave_app == nullptr) {
        return STATUS_ERR_PARAM;
    }
    g_wave_ctx.raw_hall = raw_hall;
    g_wave_ctx.raw_temp_adc = raw_temp_adc;
    return g_wave_app->step1kHz(&g_wave_last_telem);
}

float WaveApp_Bridge_LastTempDegC(void) {
    return g_wave_last_telem.temp_deg_c;
}

uint8_t WaveApp_Bridge_LastFaultMask(void) {
    return g_wave_last_telem.hall_fault_mask;
}

}  // extern "C"
