#ifndef STRAINS_H
#define STRAINS_H

#include <stdint.h>

/* 应变片模块状态枚举 */
typedef enum {
    STRAINS_OK = 0,
    STRAINS_ERROR
} Strains_StatusTypeDef;

/* 应变片故障原因位掩码定义 (对应 BR-GL-065 / 3.12 规范) */
#define STRAIN_FAULT_NONE           0x00U /* 正常无故障 */
#define STRAIN_FAULT_OPEN_CIRCUIT   0x01U /* Bit0: 断路/开路/断线 (ADC 持续接近 0 或 4095) */
#define STRAIN_FAULT_SATURATE       0x02U /* Bit1: 信号满量程溢出饱和 (超出力学测量上限) */
#define STRAIN_FAULT_CALIB_FAIL     0x04U /* Bit2: 硬件零点平衡校准失败 (DAC 输出极限仍失衡) */
#define STRAIN_FAULT_ZERO_DRIFT     0x08U /* Bit3: 零点长期漂移超标 */

/* 应变片实例结构体 (对外隐藏EKF细节，保持接口清爽) */
typedef struct {
    uint16_t raw_adc_value;  // 原始 ADC 值
    float raw_voltage;       // 原始电压值
    float raw_strain;        // 原始应变/受力值
    float filtered_strain;   // EKF滤波后的最终平滑值
    
    // --- 标定参数 ---
    // 根据你的全桥/半桥电路和内部运放增益计算
    float vref;              // ADC参考电压，如 3.3f
    uint16_t adc_resolution; // ADC分辨率，12位为 4095 (如果是16倍过采样+右移2位，就是 16383)
    float zero_offset;       // 零点偏置 (通常设为float以支持小数级的精确去皮)
    float scale_factor;      // 比例系数 (ADC变化量 -> 实际物理应力的转换系数)
    
    // --- 自动去皮状态 ---
    uint8_t  is_taring;       // 去皮进行中标志
    uint16_t tare_target_cnt; // 去皮需要采集的总点数
    uint16_t tare_current_cnt;// 去皮当前已采集点数
    float    tare_sum;        // 去皮数据累加和
    
    // --- 故障自检与防抖状态 ---
    uint8_t  fault_status;        // 当前通道故障状态 (STRAIN_FAULT_xxx 位掩码)
    uint16_t stuck_extreme_cnt;   // 极值卡死计数器 (用于断路/断线防抖)
    uint16_t saturate_cnt;        // 信号饱和计数器 (用于饱和防抖)

    // --- 滤波器通道号 ---
    uint8_t  ch_id;           // 绑定的传感器通道号 (0~3)
} Strains_HandleTypeDef;

/* 全局句柄声明，供其他文件调用 */
extern Strains_HandleTypeDef hstrains1;
extern Strains_HandleTypeDef hstrains2;
extern uint8_t hstrains2_connected;

/* 全局应变片故障状态与触发脉冲 (低4位S1, 高4位S2) */
extern volatile uint8_t g_strain_fault_status;
extern volatile uint8_t g_strain_fault_just_triggered;

/* ================= 供 STM32CubeMonitor 调参与调试变量 ================= */
/* 把它们拖进 CubeMonitor 即可实时观察与调试 */
extern volatile float tune_q;
extern volatile float tune_r;
extern volatile float tune_r1;
extern volatile float tune_r2;
extern volatile uint32_t adc1_debug_cnt;
extern volatile uint32_t adc2_debug_cnt;
extern uint32_t dac1_value;
extern uint32_t dac2_value;

/* ================= 常用调用接口 ================= */

/**
 * @brief 周期自检并返回当前通道故障位掩码 (断路、短路、饱和)
 */
uint8_t Strains_CheckFaults(Strains_HandleTypeDef *hs, uint16_t adc_val);

/**
 * @brief 初始化应变片与滤波器参数
 */
Strains_StatusTypeDef Strains_Init(Strains_HandleTypeDef *hs);

/**
 * @brief 核心处理函数 (建议在 RTOS 任务或 DMA 中断中按 1kHz/100Hz 频率调用)
 * @param hs: 句柄指针
 * @param adc_val: 最新的 ADC 采样数据
 * @return float: 返回经过 EKF 滤波后的最终物理值
 */
float Strains_Update(Strains_HandleTypeDef *hs, uint16_t adc_val);

/**
 * @brief 获取上一次计算好的最新滤波结果 (适用频次不对等的多任务读取)
 */
float Strains_GetFilteredValue(Strains_HandleTypeDef *hs);

/**
 * @brief 启动自动去皮/归零 (Tare)
 * @param sample_count: 连续采集求平均的点数 (建议填 100)
 * @note 调用后，模块会在 Update 函数中自动收集指定个数的点，算平均后作为零点
 */
void Strains_StartTare(Strains_HandleTypeDef *hs, uint16_t sample_count);

/**
 * @brief 硬件 DAC 动态乒乓补偿校准
 * @note  调用此函数寻找零点对应的 DAC 电压偏移值，必须在 ADC/DAC 启动后调用
 */
void Strains_Hardware_Calibrate(void);

/**
 * @brief 集中处理所有应变片 (传入中断中采集的变量)
 * @note  放入 1ms 任务等周期调用即可
 */
void Strains_Process(void);

#endif /* STRAINS_H */
