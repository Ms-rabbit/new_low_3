/**
  ******************************************************************************
  * @file    admittance.c
  * @brief   主控板弯曲指端二阶导纳柔顺控制薄适配实现（Layer 3）
  * @details 架构职责：
  *          - 底层求解器复用 Layer 2 sdk/motion/admittance_controller.h，消除板卡仓重复算法；
  *          - 维护 3 路弯曲指的退让方向（ADM_OPEN_DIR）与上位机可调导纳参数数组。
  * @note    用法说明：由 app/master/app_freertos.c 的运动规划任务周期调用，参数持久化
  *          由 bsp/master/Src/flash_storage.c 读写。
  ******************************************************************************
  */

#include "admittance.h"
#include "master_app_bridge.h"
#include "protocol.h"
#include "sdk/motion/admittance_controller.h"

/* 3 个弯曲手指默认向张开方向退让 (减小弯曲角) */
const float ADM_OPEN_DIR[3] = {-1.0f, -1.0f, -1.0f};

/* 最大允许顺应退让角 (deg)，默认 15.0° */
float g_adm_max_offset_deg = ADM_DEFAULT_MAX_OFFSET;

/* 关节实际下发的合成目标角度 (deg) */
float g_bend_cmd_sent_deg[3] = {0.0f, 0.0f, 0.0f};

static Sdk_AdmittanceState_t s_adm[3];

void Adm_Reset(uint8_t joint_idx, uint32_t now_ms)
{
    if (joint_idx >= 3U) {
        return;
    }
    (void)Sdk_Admittance_Reset(&s_adm[joint_idx], now_ms);
    MasterApp_Bridge_ResetAdmittance(joint_idx, now_ms);
}

void Adm_Freeze(uint8_t joint_idx, uint32_t now_ms)
{
    if (joint_idx >= 3U) {
        return;
    }
    (void)Sdk_Admittance_Freeze(&s_adm[joint_idx], now_ms);
    MasterApp_Bridge_FreezeAdmittance(joint_idx, now_ms);
}

float Adm_Step(uint8_t joint_idx, float f_meas, float f_ref, uint32_t now_ms)
{
    if (joint_idx >= 3U) {
        return 0.0f;
    }
    const Joint_ForceConfig_t *cfg = &g_joint_force_cfg[joint_idx];

    float K = cfg->stiffness_Kp;
    float B = cfg->adm_damp_B;
    float M = cfg->adm_mass_M;
    if (K < 0.01f)  { K = 0.01f; }
    if (B < 0.001f) { B = 0.001f; }
    if (M < 0.0f)   { M = 0.0f; }

    Sdk_AdmittanceParams_t params = {0};
    params.mass_m = M;
    params.damp_b = B;
    params.stiff_k = K;
    params.lpf_alpha = ADM_FORCE_LPF_ALPHA;
    params.max_vel = ADM_MAX_VEL_DEG_S;
    params.min_offset = 0.0f;
    params.max_offset = (g_adm_max_offset_deg > 0.0f) ? g_adm_max_offset_deg : 0.0f;
    params.unilateral_positive_only = true;
    params.dt_max_s = ADM_DT_MAX_S;

    float offset_deg = s_adm[joint_idx].x;
    (void)Sdk_Admittance_Step(&s_adm[joint_idx], &params, f_meas, f_ref, now_ms, &offset_deg);
    (void)MasterApp_Bridge_StepAdmittance(joint_idx, f_meas, f_ref, now_ms);
    return offset_deg;
}

float Adm_DecayToZero(uint8_t joint_idx, uint32_t now_ms)
{
    if (joint_idx >= 3U) {
        return 0.0f;
    }
    float offset_deg = s_adm[joint_idx].x;
    (void)Sdk_Admittance_DecayToZero(&s_adm[joint_idx], 20.0f, ADM_DT_MAX_S, now_ms, &offset_deg);
    return offset_deg;
}

float Adm_GetOffset(uint8_t joint_idx)
{
    if (joint_idx >= 3U) {
        return 0.0f;
    }
    return s_adm[joint_idx].x;
}
