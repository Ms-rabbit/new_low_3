#include "temperature.h"
#include "adc.h"

/* tinyekf requires EKF_N and EKF_M to be defined before include */
#define EKF_N 1
#define EKF_M 1
#include "tinyekf.h"

extern volatile float tune_q;
extern volatile float tune_r;

static ekf_t ekf;
static float filtered_val = 0.0f;

void Temperature_Init(void)
{
    /* Initialize EKF with initial covariance */
    float pdiag[EKF_N] = {1.0f};
    ekf_initialize(&ekf, pdiag);
    
    /* Initial state */
    ekf.x[0] = 0.0f; 
    filtered_val = 0.0f;
}

float Temperature_Update(uint16_t raw_adc)
{
    if (raw_adc == 0)
    {
        return filtered_val;
    }

    if (filtered_val < 1.0f)
    {
        ekf.x[0] = (float)raw_adc;
        filtered_val = (float)raw_adc;
    }

    /* --- EKF PREDICT --- */
    /* State transition model: Constant value, so x_k = x_{k-1} */
    float fx[EKF_N] = { ekf.x[0] };
    float F[EKF_N*EKF_N] = { 1.0f };   /* Jacobian of f(x) */
    float Q[EKF_N*EKF_N] = { tune_q }; /* Process noise covariance (dynamically tunable) */
    
    ekf_predict(&ekf, fx, F, Q);
    
    /* --- EKF UPDATE --- */
    /* Measurement model: We measure the state directly, so z_k = x_k */
    float z[EKF_M] = { (float)raw_adc };
    float hx[EKF_M] = { ekf.x[0] };     /* Expected measurement */
    float H[EKF_M*EKF_N] = { 1.0f };    /* Jacobian of h(x) */
    float R[EKF_M*EKF_M] = { tune_r };  /* Measurement noise covariance (dynamically tunable) */
    
    ekf_update(&ekf, z, hx, H, R);
    
    filtered_val = ekf.x[0];
    
    return filtered_val;
}

float Temperature_GetFiltered(void)
{
    return filtered_val;
}
