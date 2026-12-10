#include "temperature.h"
#include "adc.h"

/* tinyekf requires EKF_N and EKF_M to be defined before include */
#define EKF_N 1
#define EKF_M 1
#include "tinyekf.h"

/* 暴露给上位机与 CAN-FD 动态调参的卡尔曼滤波超参数 */
volatile float tune_q = 0.05f;  /* 过程噪声协方差 (Q) */
volatile float tune_r = 29.77f; /* 测量噪声协方差 (R) */

static ekf_t ekf;
static float filtered_val = 0.0f;

void Temperature_Init(void)
{
    /* 初始化 EKF 状态与初始协方差 */
    float pdiag[EKF_N] = {1.0f};
    ekf_initialize(&ekf, pdiag);
    
    ekf.x[0] = 0.0f;
    filtered_val = 0.0f;
}

float Temperature_Update(uint16_t raw_adc)
{
    /* 过滤无效或未就绪的零采样 */
    if (raw_adc == 0)
    {
        return filtered_val;
    }
    
    /* 初次采样有效值快速初始化滤波器状态，消除初始上升延迟 */
    if (filtered_val < 1.0f)
    {
        ekf.x[0] = (float)raw_adc;
        filtered_val = (float)raw_adc;
    }

    /* --- EKF PREDICT --- */
    /* 状态转移模型: 常值/缓变假设 x_k = x_{k-1} */
    float fx[EKF_N] = { ekf.x[0] };
    float F[EKF_N*EKF_N] = { 1.0f };   /* 雅可比矩阵 F = 1 */
    float Q[EKF_N*EKF_N] = { tune_q }; /* 过程噪声协方差 Q (可在线调节) */
    
    ekf_predict(&ekf, fx, F, Q);
    
    /* --- EKF UPDATE --- */
    /* 观测模型: 直接观测温度 ADC 原始量 z_k = x_k */
    float z[EKF_M] = { (float)raw_adc };
    float hx[EKF_M] = { ekf.x[0] };     /* 测量期望值 */
    float H[EKF_M*EKF_N] = { 1.0f };    /* 雅可比矩阵 H = 1 */
    float R[EKF_M*EKF_M] = { tune_r };  /* 测量噪声协方差 R (可在线调节) */
    
    ekf_update(&ekf, z, hx, H, R);
    
    filtered_val = ekf.x[0];
    return filtered_val;
}

float Temperature_GetFiltered(void)
{
    return filtered_val;
}
