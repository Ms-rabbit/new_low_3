/**
  ******************************************************************************
  * @file    master_app_bridge.cpp
  * @brief   主控板（low_master）全 SDK 业务桥接层实现（Layer 3）
  * @details 架构职责：
  *          - 通过 placement-new 在静态对齐缓冲区中实例化 MasterApp（零堆分配）；
  *          - 将 C 接口调用转发给 MasterApp，供 FreeRTOS 任务与 PC 端到端测试共用。
  * @note    用法说明：对外契约见 master_app_bridge.h，测试见 tests/test_bridges_e2e.cpp。
  ******************************************************************************
  */

#include "master_app_bridge.h"

#include <new>

#include "master_app.hpp"

namespace {

alignas(low3::app::MasterHandApp) uint8_t g_master_app_storage[sizeof(low3::app::MasterHandApp)];
low3::app::MasterHandApp *g_master_app = nullptr;

sdk::periph::RgbColor mapColor(MasterBridge_RgbColor_t c) noexcept {
    switch (c) {
        case MASTER_RGB_RED:
            return sdk::periph::RgbColor::Red;
        case MASTER_RGB_GREEN:
            return sdk::periph::RgbColor::Green;
        case MASTER_RGB_BLUE:
            return sdk::periph::RgbColor::Blue;
        case MASTER_RGB_YELLOW:
            return sdk::periph::RgbColor::Yellow;
        case MASTER_RGB_MAGENTA:
            return sdk::periph::RgbColor::Magenta;
        case MASTER_RGB_CYAN:
            return sdk::periph::RgbColor::Cyan;
        case MASTER_RGB_WHITE:
            return sdk::periph::RgbColor::White;
        case MASTER_RGB_OFF:
        default:
            return sdk::periph::RgbColor::Off;
    }
}

}  // namespace

extern "C" {

Status_t MasterApp_Bridge_Init(const Master_HwOps_t *hw, void *hw_ctx) {
    if (hw == nullptr) {
        return STATUS_ERR_PARAM;
    }
    g_master_app = new (g_master_app_storage) low3::app::MasterHandApp(*hw, hw_ctx);
    return STATUS_OK;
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

Status_t MasterApp_Bridge_SetFanDuty(uint16_t duty_permille) {
    if (g_master_app == nullptr) {
        return STATUS_ERR_PARAM;
    }
    return g_master_app->setFanDuty(duty_permille);
}

uint16_t MasterApp_Bridge_UpdateFanByTemp(float max_temp_deg_c) {
    if (g_master_app == nullptr) {
        return 0U;
    }
    uint16_t duty = 0U;
    (void)g_master_app->updateFanByTemperature(max_temp_deg_c, &duty);
    return duty;
}

Status_t MasterApp_Bridge_SetRgbColor(MasterBridge_RgbColor_t color) {
    if (g_master_app == nullptr) {
        return STATUS_ERR_PARAM;
    }
    return g_master_app->setStatusColor(mapColor(color));
}

}  // extern "C"
