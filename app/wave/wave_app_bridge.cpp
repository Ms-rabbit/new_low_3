/**
  ******************************************************************************
  * @file    wave_app_bridge.cpp
  * @brief   侧摆指（low_finger_wave）全 SDK 业务桥接层实现（Layer 3）
  * @details 架构职责：
  *          - 通过 placement-new 在静态对齐缓冲区中构建侧摆指所有 Layer 2/3 对象；
  *          - 统一处理节点限位配置、磁编零点标定触发与遥测快照更新。
  * @note    用法说明：对外接口见 wave_app_bridge.h，端到端测试见 tests/test_bridges_e2e.cpp。
  ******************************************************************************
  */

#include "wave_app_bridge.h"

#include <new>

#include "board_config_store.h"
#include "wave_app.hpp"

namespace {

alignas(low3::app::WaveFingerApp) uint8_t g_wave_app_storage[sizeof(low3::app::WaveFingerApp)];
low3::app::WaveFingerApp *g_wave_app = nullptr;
low3::app::WaveTelemetry g_last_telem{};
uint16_t g_zero_offset_lsb = 0U;

}  // namespace

extern "C" {

Status_t WaveApp_Bridge_Init(uint8_t node_id,
                             const Wave_HwOps_t *hw,
                             void *hw_ctx,
                             uint16_t zero_offset_lsb) {
    if (hw == nullptr) {
        return STATUS_ERR_PARAM;
    }
    g_zero_offset_lsb = zero_offset_lsb;
    g_last_telem = low3::app::WaveTelemetry{};

    Low3_JointBoardConfig_t cfg{};
    const Low3_NodeId_t nid =
        (node_id == 4U || node_id == 5U) ? static_cast<Low3_NodeId_t>(node_id) : LOW3_NODE_WAVE_4;
    (void)Low3_BoardConfig_GetDefault(nid, &cfg);

    g_wave_app = new (g_wave_app_storage) low3::app::WaveFingerApp(cfg, *hw, hw_ctx);
    return STATUS_OK;
}

void WaveApp_Bridge_SetTargetAngle(float target_deg) {
    if (g_wave_app != nullptr) {
        (void)g_wave_app->setTargetAngleDeg(target_deg);
    }
}

void WaveApp_Bridge_SetMotorEnable(bool enable) {
    if (g_wave_app != nullptr) {
        (void)g_wave_app->setMotorEnable(enable);
    }
}

void WaveApp_Bridge_ClearFaults(void) {
    if (g_wave_app != nullptr) {
        g_wave_app->clearFaults();
    }
}

void WaveApp_Bridge_SetZeroOffset(uint16_t offset_lsb) {
    g_zero_offset_lsb = offset_lsb;
}

uint16_t WaveApp_Bridge_GetZeroOffset(void) {
    return g_zero_offset_lsb;
}

Status_t WaveApp_Bridge_Step1kHz(void) {
    if (g_wave_app == nullptr) {
        return STATUS_ERR_PARAM;
    }
    return g_wave_app->step1kHz(&g_last_telem);
}

uint16_t WaveApp_Bridge_GetRawAngle(void) {
    return g_last_telem.raw_angle;
}

float WaveApp_Bridge_GetRelAngleDeg(float angle_sign) {
    const float m_deg = (static_cast<float>(g_last_telem.raw_angle) / 65536.0f) * 360.0f;
    const float o_deg = (static_cast<float>(g_zero_offset_lsb) / 65536.0f) * 360.0f;
    float rel = (m_deg - o_deg) * angle_sign;
    if (rel > 180.0f) {
        rel -= 360.0f;
    } else if (rel < -180.0f) {
        rel += 360.0f;
    }
    return rel;
}

float WaveApp_Bridge_GetTempDegC(void) {
    return g_last_telem.temp_deg_c;
}

uint16_t WaveApp_Bridge_GetTempAdc(void) {
    return g_last_telem.raw_temp_adc;
}

uint8_t WaveApp_Bridge_GetHallFaultMask(void) {
    return g_last_telem.hall_fault_mask;
}

}  // extern "C"
