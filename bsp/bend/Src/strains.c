#include "strains.h"
#include "bend_node_config.h"
#include <stddef.h>

/* =======================================================================
 * 引入开源的 tinyekf 库
 * ======================================================================= */
// 对于一维的应变片滤波，我们只需要 1 个状态量 (应力本身) 和 1 个观测量 (ADC换算后的应力)
#define EKF_N 1
#define EKF_M 1
#include "tinyekf.h" 

#define MAX_STRAIN_CHANNELS 2
static ekf_t g_strains_ekf[MAX_STRAIN_CHANNELS];

Strains_HandleTypeDef hstrains1;
Strains_HandleTypeDef hstrains2;

/* 暴露给 STM32CubeMonitor 的调参变量 */
volatile float tune_q = 0.05f;  // 过程噪声协方差 (Q) - 灵巧手力控推荐 0.05f (平衡平滑度与11ms级响应延迟)
volatile float tune_r = 29.77f;   // 测量噪声协方差 (R) - 兼容旧接口/温度滤波
volatile float tune_r1 = 29.77f;  // 通道1 (F1_S1) 推荐测量噪声方差 R (去漂移高频噪声，σ = 5.46 cts)
volatile float tune_r2 = 43.09f;  // 通道2 (F1_S2) 推荐测量噪声方差 R (去漂移高频噪声，σ = 6.56 cts)

static void ekf_init(ekf_t *ekf) {
    _float_t pdiag[EKF_N] = {1.0f}; // 初始协方差矩阵对角线
    ekf_initialize(ekf, pdiag);
}

static float ekf_step(ekf_t *ekf, float measurement, float r_val) {
    // 1. 预测步 (Prediction)
    // 对于一维常数或极慢变化模型: x_k = x_{k-1} => f(x) = x, Jacobian F = 1
    _float_t fx[EKF_N] = { ekf->x[0] };
    _float_t F[EKF_N * EKF_N] = { 1.0f };
    _float_t Q[EKF_N * EKF_N] = { tune_q }; // 实时读取调参变量
    ekf_predict(ekf, fx, F, Q);

    // 2. 更新步 (Update)
    // 观测模型: z_k = x_k => h(x) = x, Jacobian H = 1
    _float_t z[EKF_M] = { measurement };
    _float_t hx[EKF_M] = { ekf->x[0] };
    _float_t H[EKF_M * EKF_N] = { 1.0f };
    _float_t R[EKF_M * EKF_M] = { r_val }; // 实时读取对应通道调参变量
    ekf_update(ekf, z, hx, H, R);

    return ekf->x[0];
}
/* ----------------------------------------------------------- */


/**
  * @brief  初始化应变片处理模块与 EKF 滤波器
  */
Strains_StatusTypeDef Strains_Init(Strains_HandleTypeDef *hs) {
    if (hs == NULL) return STRAINS_ERROR;

    // 自动分配通道 ID，防止未赋值导致两个应变片共享同一个滤波器实例 (ch_id 默认为 0)
    if (hs == &hstrains1) hs->ch_id = 0;
    else if (hs == &hstrains2) hs->ch_id = 1;

    // 1. 默认参数配置 (需要根据你的实际硬件标定结果来调整)
    hs->vref = 3.3f;
    // 如果是 16 倍过采样并且右移了 2 位，那么最大值是 16383 (14位)
    hs->adc_resolution = 4095; 
    
    // 你前面提到上电默认是 2900 左右，最好在系统启动静止时调用 Tare() 去皮
    hs->zero_offset = 2048.0f;    
    
    // 缩放系数，需要你用实际的已知重量法码标定后算出
    hs->scale_factor = 1.0f;      

    hs->raw_adc_value = 0;
    hs->raw_voltage = 0.0f;
    hs->raw_strain = 0.0f;
    hs->filtered_strain = 0.0f;

    // 自动去皮相关状态重置
    hs->is_taring = 0;
    hs->tare_target_cnt = 0;
    hs->tare_current_cnt = 0;
    hs->tare_sum = 0.0f;

    // 故障状态与防抖计数器重置
    hs->fault_status = STRAIN_FAULT_NONE;
    hs->stuck_extreme_cnt = 0;
    hs->saturate_cnt = 0;

    /* 
     * 2. 从节点配置结构体装载各指专属 EKF 测量噪声方差 R (仍保留 volatile 变量供 CubeMonitor 实时调参)
     */
    tune_r  = g_bend_cfg->strain_ekf_r_def;
    tune_r1 = g_bend_cfg->strain_ekf_r1;
    tune_r2 = g_bend_cfg->strain_ekf_r2;

    if (hs->ch_id < MAX_STRAIN_CHANNELS) {
        ekf_init(&g_strains_ekf[hs->ch_id]); 
    }

    return STRAINS_OK;
}

/**
  * @brief  喂入 ADC 数据，执行换算与 EKF 滤波
  * @note   如果启用了乒乓缓存(DMA长度20)，请用for循环把10个数据依次传入此函数
  * @param  hs: 应变片句柄
  * @param  adc_val: 最新的单次 ADC 采样数据
  * @retval 滤波后的最终应力值
  */
float Strains_Update(Strains_HandleTypeDef *hs, uint16_t adc_val) {
    if (hs == NULL) return 0.0f;

    // 保存最原始的 ADC 值 (便于 Debug)
    hs->raw_adc_value = adc_val;

    // --- 自动去皮 (Tare) 逻辑 ---
    if (hs->is_taring) {
        hs->tare_sum += (float)adc_val;
        hs->tare_current_cnt++;
        
        if (hs->tare_current_cnt >= hs->tare_target_cnt) {
            // 收集完毕，计算平均值作为极其精准的零点
            hs->zero_offset = hs->tare_sum / (float)hs->tare_target_cnt;
            hs->is_taring = 0; // 结束去皮状态
            
            // 重置 EKF 历史状态，避免被去皮过程中的数据污染
            if (hs->ch_id < MAX_STRAIN_CHANNELS) {
                g_strains_ekf[hs->ch_id].x[0] = 0.0f; 
            }
        }
        
        // 在去皮期间，强制输出 0，防止输出异常波动
        hs->raw_voltage = 0.0f;
        hs->raw_strain = 0.0f;
        hs->filtered_strain = 0.0f;
        return 0.0f;
    }

    // 步骤1: [可选] ADC 转换为电压值 (如果后续你的物理转换直接基于 ADC 值，这一步可以省略)
    // 注意：强制转换为 float 是为了避免整数除法丢失小数精度！
    hs->raw_voltage = ((float)hs->raw_adc_value / (float)hs->adc_resolution) * hs->vref;

    // 步骤2: 转换为物理应力值 (去皮零点 -> 乘以比例系数)
    // 根据你的具体电路，可能还要考虑全桥/半桥的惠斯通电桥公式，这里用简单的线性映射替代
    hs->raw_strain = ((float)hs->raw_adc_value - hs->zero_offset) * hs->scale_factor;

    // 步骤3: 喂给 EKF 滤波器进行平滑与最优估计
    if (hs->ch_id < MAX_STRAIN_CHANNELS) {
        float r_val = (hs->ch_id == 0) ? tune_r1 : tune_r2;
        hs->filtered_strain = ekf_step(&g_strains_ekf[hs->ch_id], hs->raw_strain, r_val);
    }

    return hs->filtered_strain;
}

/**
  * @brief  获取最新滤波结果
  * @note   比如 FOC 需要高频获取力反馈，直接调这个函数拿最新值即可，无需重复算
  */
float Strains_GetFilteredValue(Strains_HandleTypeDef *hs) {
    if (hs == NULL) return 0.0f;
    return hs->filtered_strain;
}

/**
  * @brief  启动自动去皮/归零 (异步非阻塞)
  */
void Strains_StartTare(Strains_HandleTypeDef *hs, uint16_t sample_count) {
    if (hs != NULL && sample_count > 0) {
        /* 若该通道已判定为断路/开路或校准严重失败，严禁去皮！防止将断线悬空电平吞为正常零点 */
        if (hs->fault_status & (STRAIN_FAULT_OPEN_CIRCUIT | STRAIN_FAULT_CALIB_FAIL)) {
            return;
        }
        hs->tare_target_cnt = sample_count;
        hs->tare_current_cnt = 0;
        hs->tare_sum = 0.0f;
        hs->is_taring = 1; // 启动标志位，后续数据收集由 Update 函数接管
    }
}

/* =======================================================================
 * 硬件强相关的中断回调与校准逻辑 (原在 main.c 中)
 * ======================================================================= */
#include "adc.h"
#include "dac.h"

volatile uint16_t strain1_val = 0;
volatile uint16_t strain2_val = 0;

/* 全局应变片故障状态与触发脉冲 (低4位S1, 高4位S2) */
volatile uint8_t g_strain_fault_status = STRAIN_FAULT_NONE;
volatile uint8_t g_strain_fault_just_triggered = 0U;

/* 调试计数变量: 供 STM32CubeMonitor 观察中断是否正常触发 */
volatile uint32_t adc1_debug_cnt = 0;
volatile uint32_t adc2_debug_cnt = 0;

uint8_t  calibration_done = 0; /* 0=未校准, 1=已校准,开始动态切换 DAC */
uint32_t dac1_value = 2048;    /* 保存 ADC1 对应的 DAC 补偿基准值 */
uint32_t dac2_value = 2048;    /* 保存 ADC2 对应的 DAC 补偿基准值 */
uint8_t  hstrains2_connected = 1; /* 1: 通道2已连接应变片, 0: 未连接/悬空 */

/* 硬件电气边界阈值定义 (12位 ADC: 0 ~ 4095, 3.3V)
 * STM32G4 运放单电源 Rail-to-Rail 饱和压降典型为 50~100mV (对应 60~125 counts)
 * 故断路开路检测不能设为极端 25/4070，应合理覆盖单轨饱和失衡区 */
/* 硬件电气边界阈值定义 (12位 ADC: 0 ~ 4095, 3.3V)
 * STM32G4 运放单电源 Rail-to-Rail 饱和压降典型为 30~60mV (对应 37~75 counts)
 * 故断路开路检测设为极端 40/4060，避免与 DAC 拉低后的低电平基准发生冲突 */
#define STRAIN_ADC_OPEN_LOW_TH      40U     /* <= 40 (约 0.032V) 判定真实电桥断路/接地短路 */
#define STRAIN_ADC_OPEN_HIGH_TH     4060U   /* >= 4060 (约 3.27V) 判定开路悬空/电源短路 */
#define STRAIN_ADC_SAT_LOW_TH       60U     /* 负向满量程受力饱和阈值 */
#define STRAIN_ADC_SAT_HIGH_TH      4040U   /* 正向满量程受力饱和阈值 */
#define STRAIN_FAULT_DEBOUNCE_CNT   20U     /* 连续 20 次 (20ms) 异常判定故障，消除瞬态尖峰 */

uint8_t Strains_CheckFaults(Strains_HandleTypeDef *hs, uint16_t adc_val)
{
    if (hs == NULL) return STRAIN_FAULT_NONE;
    uint8_t current_fault = STRAIN_FAULT_NONE;

    /* 1. 断路 / 开路 / 短路检测 (运放饱和轨边界检测，带防抖与自愈恢复) */
    if (adc_val <= STRAIN_ADC_OPEN_LOW_TH || adc_val >= STRAIN_ADC_OPEN_HIGH_TH) {
        if (hs->stuck_extreme_cnt < 255U) hs->stuck_extreme_cnt++;
        if (hs->stuck_extreme_cnt >= STRAIN_FAULT_DEBOUNCE_CNT) {
            current_fault |= STRAIN_FAULT_OPEN_CIRCUIT;
        }
    } else {
        if (hs->stuck_extreme_cnt > 0) hs->stuck_extreme_cnt--;
    }

    /* 2. 信号受力满量程溢出饱和检测 (带防抖与自愈恢复) */
    if ((adc_val > STRAIN_ADC_OPEN_LOW_TH && adc_val <= STRAIN_ADC_SAT_LOW_TH) ||
        (adc_val >= STRAIN_ADC_SAT_HIGH_TH && adc_val < STRAIN_ADC_OPEN_HIGH_TH)) {
        if (hs->saturate_cnt < 255U) hs->saturate_cnt++;
        if (hs->saturate_cnt >= STRAIN_FAULT_DEBOUNCE_CNT) {
            current_fault |= STRAIN_FAULT_SATURATE;
        }
    } else {
        if (hs->saturate_cnt > 0) hs->saturate_cnt--;
    }

    /* 3. 硬件 DAC 补偿轨饱和或零点失衡检测 (DAC >= 4090 或 DAC <= 10 判定电桥失衡/断路/校准失败) */
    uint16_t dac_val = (hs->ch_id == 0) ? (uint16_t)dac1_value : (uint16_t)dac2_value;
    if (dac_val >= 4090U || (dac_val <= 10U && dac_val != 0U)) {
        current_fault |= (STRAIN_FAULT_OPEN_CIRCUIT | STRAIN_FAULT_CALIB_FAIL);
    }

    /* 状态跳变判断与首次触发标记 */
    if (current_fault != hs->fault_status) {
        hs->fault_status = current_fault;
        if (current_fault != STRAIN_FAULT_NONE) {
            g_strain_fault_just_triggered = 1U;
        }
    }
    return current_fault;
}

void Strains_Process(void) {
    uint8_t f1 = Strains_CheckFaults(&hstrains1, strain1_val);
    uint8_t f2 = 0U;
    if (hstrains2_connected) {
        f2 = Strains_CheckFaults(&hstrains2, strain2_val);
    }
    
    g_strain_fault_status = (f1 & 0x0F) | ((f2 & 0x0F) << 4);

    /* 发生严重断路/短路或校准失败时阻断无效采样数据污染 EKF，保证闭环稳定性 */
    if (!(f1 & (STRAIN_FAULT_OPEN_CIRCUIT | STRAIN_FAULT_CALIB_FAIL))) {
        Strains_Update(&hstrains1, strain1_val);
    }
    if (hstrains2_connected && !(f2 & (STRAIN_FAULT_OPEN_CIRCUIT | STRAIN_FAULT_CALIB_FAIL))) {
        Strains_Update(&hstrains2, strain2_val);
    }
}

void Strains_Hardware_Calibrate(void)
{
    uint32_t dac_lo, dac_hi, dac_mid;
    const uint32_t TARGET = 2048;

    /* 必须先确保清零，防止校准循环期间后台 ADC 中断篡改 DAC 输出 */
    calibration_done = 0;

    /* ------------------------------------------------------------------ */
    /* 校准: ADC1 (应变片 1)                                            */
    /* ------------------------------------------------------------------ */
    /* 1. 自适应测试极性: 分别设置 DAC=1000 与 DAC=3000 并观察 ADC 响应 */
    HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_12B_R, 1000);
    HAL_Delay(30);
    uint16_t adc1_v1 = strain1_val;

    HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_12B_R, 3000);
    HAL_Delay(30);
    uint16_t adc1_v2 = strain1_val;

    /* 若 DAC 增大导致 ADC 增大，则为同相特性 (polarity = 1)；反之则为反相特性 (polarity = -1) */
    int8_t polarity1 = (adc1_v2 > adc1_v1) ? 1 : -1;

    /* 2. 依据自适应极性执行 12 次二分法搜索，避免极性相反时坍塌至 0 */
    dac_lo  = 0;
    dac_hi  = 4095;
    dac_mid = 2048;

    for (int i = 0; i < 12; i++)
    {
        HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_12B_R, dac_mid);
        HAL_Delay(30); 

        if (polarity1 == 1)
        {
            /* 同相特性: DAC 增大 -> ADC 增大。ADC 偏高时应调小 DAC */
            if (strain1_val > TARGET) dac_hi = dac_mid;
            else dac_lo = dac_mid;
        }
        else
        {
            /* 反相特性: DAC 增大 -> ADC 减小。ADC 偏高时应调大 DAC */
            if (strain1_val > TARGET) dac_lo = dac_mid;
            else dac_hi = dac_mid;
        }
        
        dac_mid = (dac_lo + dac_hi) / 2;
    }
    dac1_value = dac_mid;
    HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_12B_R, dac1_value);
    HAL_Delay(30);
    hstrains1.zero_offset = (float)strain1_val;
    hstrains2.zero_offset = (float)strain2_val;

    /* ------------------------------------------------------------------ */
    /* 校准: ADC2 (应变片 2)                                            */
    /* ------------------------------------------------------------------ */
    /* 1. 自适应测试极性: 分别设置 DAC=1000 与 DAC=3000 并观察 ADC 响应 */
    HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_12B_R, 1000);
    HAL_Delay(30);
    uint16_t adc2_v1 = strain2_val;

    HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_12B_R, 3000);
    HAL_Delay(30);
    uint16_t adc2_v2 = strain2_val;

    /* 检测通道2是否有有效传感器物理接入：若两端极值接近轨且对DAC调节完全无响应，说明未焊接/未连接S2 */
    int16_t adc2_diff = (int16_t)adc2_v2 - (int16_t)adc2_v1;
    if (adc2_diff < 0) adc2_diff = -adc2_diff;

    if (adc2_diff < 15 && (adc2_v1 <= STRAIN_ADC_OPEN_LOW_TH || adc2_v1 >= STRAIN_ADC_OPEN_HIGH_TH))
    {
        /* S2 未接入物理应变片，标记禁用，不执行二分搜索，不报断路故障 */
        hstrains2_connected = 0;
        hstrains2.fault_status = STRAIN_FAULT_NONE;
        dac2_value = dac1_value;
        hstrains2.zero_offset = 0.0f;
    }
    else
    {
        hstrains2_connected = 1;
        int8_t polarity2 = (adc2_v2 > adc2_v1) ? 1 : -1;

        /* 2. 依据自适应极性执行 12 次二分法搜索 */
        dac_lo  = 0;
        dac_hi  = 4095;
        dac_mid = 2048;

        for (int i = 0; i < 12; i++)
        {
            HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_12B_R, dac_mid);
            HAL_Delay(30);

            if (polarity2 == 1)
            {
                /* 同相特性: DAC 增大 -> ADC 增大。ADC 偏高时应调小 DAC */
                if (strain2_val > TARGET) dac_hi = dac_mid;
                else dac_lo = dac_mid;
            }
            else
            {
                /* 反相特性: DAC 增大 -> ADC 减小。ADC 偏高时应调大 DAC */
                if (strain2_val > TARGET) dac_lo = dac_mid;
                else dac_hi = dac_mid;
            }
            
            dac_mid = (dac_lo + dac_hi) / 2;
        }
        dac2_value = dac_mid;
        HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_12B_R, dac2_value);
        HAL_Delay(30);
        hstrains2.zero_offset = (float)strain2_val;
    }

    /* ------------------------------------------------------------------ */
    /* 校准完成，预设为 ADC1 基准并开启中断动态乒乓切换                   */
    /* ------------------------------------------------------------------ */
    HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_12B_R, dac1_value);
    HAL_Delay(30);

    /* 校验 ADC 极端轨饱和以及 DAC 补偿轨饱和 (DAC>=4090 或 DAC<=10 判定电桥严重失衡/断路/校准失败) */
    if ((strain1_val <= STRAIN_ADC_OPEN_LOW_TH || strain1_val >= STRAIN_ADC_OPEN_HIGH_TH) ||
        (dac1_value >= 4090U || dac1_value <= 10U)) {
        hstrains1.fault_status |= (STRAIN_FAULT_OPEN_CIRCUIT | STRAIN_FAULT_CALIB_FAIL);
        g_strain_fault_status |= (STRAIN_FAULT_OPEN_CIRCUIT | STRAIN_FAULT_CALIB_FAIL);
        g_strain_fault_just_triggered = 1U;
    }

    if (hstrains2_connected &&
        ((strain2_val <= STRAIN_ADC_OPEN_LOW_TH || strain2_val >= STRAIN_ADC_OPEN_HIGH_TH) ||
         (dac2_value >= 4090U || dac2_value <= 10U))) {
        hstrains2.fault_status |= (STRAIN_FAULT_OPEN_CIRCUIT | STRAIN_FAULT_CALIB_FAIL);
        g_strain_fault_status |= ((STRAIN_FAULT_OPEN_CIRCUIT | STRAIN_FAULT_CALIB_FAIL) << 4);
        g_strain_fault_just_triggered = 1U;
    }

    calibration_done = 1;
}

/**
  * @brief  注入通道转换完成回调 (应变片专用)
  *         硬件触发后自动读取数据并切换 DAC 基准，进行零点偏置
  */
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
    {
        adc1_debug_cnt++;
        /* ADC1 注入: Rank1 = adc1_in12 (应变片 1) */
        strain1_val = HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1);

        if (calibration_done)
        {
            /* 切换到针对 ADC2 的 DAC 补偿值，为下一次触发 (ADC2) 做准备 */
            HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_12B_R, dac2_value);
        }
    }
    else if (hadc->Instance == ADC2)
    {
        adc2_debug_cnt++;
        /* ADC2 注入: Rank1 = adc2_in3 (应变片 2) */
        strain2_val = HAL_ADCEx_InjectedGetValue(&hadc2, ADC_INJECTED_RANK_1);

        if (calibration_done)
        {
            /* 切换到针对 ADC1 的 DAC 补偿值，为下一次触发 (ADC1) 做准备 */
            HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_12B_R, dac1_value);
        }
    }
}
