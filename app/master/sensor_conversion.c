/**
  ******************************************************************************
  * @file    sensor_conversion.c
  * @brief   主控板产品级传感器标定换算与滤波实现（Layer 3）
  * @details 架构职责：
  *          - 实现本型号灵巧手各关节霍尔角、TMC 位置、应变片力与温度的标定公式及一阶/滑动滤波；
  *          - 支持上位机在线修改滤波参数并持久化到主控 Flash Page 255。
  * @note    用法说明：对外接口见 sensor_conversion.h，由 protocol/master/can_app.c 与
  *          protocol/master/protocol.c 调用。
  ******************************************************************************
  */
#include "sensor_conversion.h"
#include "flash_storage.h"
#include <string.h>
#include <stdlib.h>
#include <math.h>

/* ============================================================
 * 内部动态滤波参数 (支持通讯动态调参与 Flash 掉电保存)
 * ============================================================ */
float g_wave_hall_filter_alpha = WAVE_HALL_FILTER_ALPHA;
float g_kth7823_filter_alpha   = KTH7823_FILTER_ALPHA;
float g_temp_filter_alpha      = TEMP_FILTER_ALPHA;
float g_strain_scale_n_per_ct  = STRAIN_SCALE_N_PER_COUNT;

/**
 * @brief  根据全局配置更新内部转换与滤波参数
 */
void SensorConv_UpdateConfig(void)
{
    g_wave_hall_filter_alpha = (float)g_filter_alpha_wave / 100.0f;
    g_kth7823_filter_alpha   = (float)g_filter_alpha_kth / 100.0f;
    g_temp_filter_alpha      = (float)g_filter_alpha_temp / 100.0f;
    g_strain_scale_n_per_ct  = (float)g_strain_scale_factor / 10000.0f;
}

/* ============================================================
 * 内部静态滤波历史状态
 * ============================================================ */
static float s_wave_filtered_deg001[2];
static uint8_t s_wave_inited[2] = {0, 0};

static float s_kth7823_filtered_deg[3];
static uint8_t s_kth7823_inited[3] = {0, 0, 0};

static float s_temp_filtered_01deg[5];
static uint8_t s_temp_inited[5] = {0, 0, 0, 0, 0};

/* ============================================================
 * 应变片三层精密滤波数据结构定义
 * 1. 5点移动窗口中值滤波 (Moving Median Filter)
 * 2. 静止自适应零点自愈跟踪 (Auto-Zero Drift Tracking)
 * 3. 连续平滑软死区模型 (Soft-Knee Deadband)
 * ============================================================ */
typedef struct {
    int16_t  median_buf[STRAIN_MEDIAN_WINDOW_SIZE];
    uint8_t  buf_idx;
    uint8_t  buf_cnt;
    int16_t  last_median_val;
    float    drift_zero_offset;   /* 慢速跟踪吸收的温漂基准零偏 (counts) */
    uint16_t quiet_ticks;         /* 静止态计时器 */
} StrainFilterState_t;

/* 3 个弯曲手指 (J1, J2, J3)，分别对应指尖 (S1) 与指中 (S2) 两路独立滤波器 */
static StrainFilterState_t s_strain_tip_filters[3];
static StrainFilterState_t s_strain_mid_filters[3];

static int16_t Strain_CalcMedian(int16_t *buf, uint8_t cnt)
{
    if (cnt == 0) return 0;
    if (cnt == 1) return buf[0];

    int16_t tmp[STRAIN_MEDIAN_WINDOW_SIZE];
    for (uint8_t i = 0; i < cnt; i++) tmp[i] = buf[i];

    /* 5元素微型插入排序 (仅需数条指令，零开销) */
    for (uint8_t i = 1; i < cnt; i++) {
        int16_t key = tmp[i];
        int8_t j = (int8_t)i - 1;
        while (j >= 0 && tmp[j] > key) {
            tmp[j + 1] = tmp[j];
            j--;
        }
        tmp[j + 1] = key;
    }
    return tmp[cnt / 2];
}

/**
 * @brief  初始化数据转换与滤波上下文
 */
void SensorConv_Init(void)
{
    SensorConv_UpdateConfig();
    for (int i = 0; i < 2; i++) {
        s_wave_filtered_deg001[i] = 0.0f;
        s_wave_inited[i] = 0;
    }
    for (int i = 0; i < 3; i++) {
        s_kth7823_filtered_deg[i] = 0.0f;
        s_kth7823_inited[i] = 0;
    }
    for (int i = 0; i < 5; i++) {
        s_temp_filtered_01deg[i] = 250.0f; /* 默认 25.0°C */
        s_temp_inited[i] = 0;
    }
    for (int i = 0; i < 3; i++) {
        memset(&s_strain_tip_filters[i], 0, sizeof(StrainFilterState_t));
        memset(&s_strain_mid_filters[i], 0, sizeof(StrainFilterState_t));
    }
}

/**
 * @brief  TMC6460 电机 32 位原始脉冲转物理实际关节角度 (用于正常电机闭环位置控制)
 * @param  motor_pos: TMC6460 real_pos (32位有符号整数)
 * @retval 物理关节角度 (单位: 度 °)
 */
float SensorConv_BendMotorPosToDeg(int32_t motor_pos)
{
    /* 电机每转 1858149 脉冲，机构减速比 40:1 (电机360° = 手指关节9°) */
    return (((float)motor_pos / MOTOR_PULSES_PER_REV) * 360.0f) / BEND_GEAR_RATIO;
}

/**
 * @brief  KTH7823 芯片磁编码 16 位原始码转关节物理角度 (供观测手指实际姿态用，带跳变拦截与滤波)
 * @param  raw_counts: 16位 SPI 采样值 (0~65535)
 * @param  bend_idx: 弯曲指索引 (0~2 对应 J1~J3)
 * @retval 芯片实际测量角度 (单位: 度 °, -180.0° ~ +180.0°)
 */
float SensorConv_BendKth7823ToDeg(uint16_t raw_counts, uint8_t bend_idx)
{
    if (bend_idx >= 3) {
        return 0.0f;
    }

    /* 16位全量程 (0~65535) 换算为 0.0° ~ 360.0° */
    float deg = ((float)raw_counts / KTH7823_COUNTS_PER_REV) * 360.0f;
    if (deg > 180.0f) {
        deg -= 360.0f;
    }

    /* 初次采样直接初始化 */
    if (!s_kth7823_inited[bend_idx]) {
        s_kth7823_filtered_deg[bend_idx] = deg;
        s_kth7823_inited[bend_idx] = 1;
        return deg;
    }

    /* 处理跨越 ±180° 边界的差值平滑 */
    float diff = deg - s_kth7823_filtered_deg[bend_idx];
    while (diff > 180.0f) diff -= 360.0f;
    while (diff < -180.0f) diff += 360.0f;

    s_kth7823_filtered_deg[bend_idx] += g_kth7823_filter_alpha * diff;

    while (s_kth7823_filtered_deg[bend_idx] > 180.0f) s_kth7823_filtered_deg[bend_idx] -= 360.0f;
    while (s_kth7823_filtered_deg[bend_idx] < -180.0f) s_kth7823_filtered_deg[bend_idx] += 360.0f;

    return s_kth7823_filtered_deg[bend_idx];
}

/**
 * @brief  Wave 侧摆芯片霍尔角度滤波平滑处理 (补齐侧摆手指滤波功能)
 * @param  raw_angle_0_01deg: 小 MCU 上报的相对角度 (单位: 0.01°)
 * @param  wave_idx: 侧摆指索引 (0~1 对应 J4~J5)
 * @retval 滤波平滑后的侧摆角度 (单位: 0.01°)
 */
int16_t SensorConv_WaveHallToDeg001(int16_t raw_angle_0_01deg, uint8_t wave_idx)
{
    if (wave_idx >= 2) {
        return raw_angle_0_01deg;
    }

    float current_val = (float)raw_angle_0_01deg;

    if (!s_wave_inited[wave_idx]) {
        s_wave_filtered_deg001[wave_idx] = current_val;
        s_wave_inited[wave_idx] = 1;
        return raw_angle_0_01deg;
    }

    /* 异常突变滤波：单周期跳变超过 40.00° (4000 cts) 进行速率约束 */
    float diff = current_val - s_wave_filtered_deg001[wave_idx];
    if (diff > 4000.0f) {
        current_val = s_wave_filtered_deg001[wave_idx] + 4000.0f;
    } else if (diff < -4000.0f) {
        current_val = s_wave_filtered_deg001[wave_idx] - 4000.0f;
    }

    /* 一阶低通平滑滤波 (EMA) */
    s_wave_filtered_deg001[wave_idx] += g_wave_hall_filter_alpha * (current_val - s_wave_filtered_deg001[wave_idx]);

    return (int16_t)roundf(s_wave_filtered_deg001[wave_idx]);
}

/**
 * @brief  NTC 热敏电阻 ADC 采样值转物理摄氏度 (支持 Wave 裸 12位 ADC 与温度统一转换)
 * @param  adc_raw: 12位 ADC 采样原始值 (0~4095) 或已转化的十倍摄氏度
 * @param  node_idx: 节点索引 (0~4 对应 5 个手指)
 * @retval 物理温度 (单位: 0.1°C，例如 250 代表 25.0°C)
 */
int16_t SensorConv_NtcAdcToDegC01(uint16_t adc_raw, uint8_t node_idx)
{
    if (node_idx >= 5) {
        return 250;
    }

    float target_temp_01 = 250.0f;

    /* 若已处于正常摄氏度范围 (5.0°C ~ 80.0°C，即 50 ~ 800)，直接作为温度 */
    if (adc_raw >= 50 && adc_raw <= 800) {
        target_temp_01 = (float)adc_raw;
    } else if (adc_raw > 800) {
        /* Wave 小 MCU 上发的是 12 位裸 ADC (0~4095):
         * 标准 10K NTC (B=3950, 25°C=10K)，上拉电阻 10K 到 3.3V:
         * R_ntc = 10000.0 * adc / (4095.0 - adc)
         */
        float adc = (float)adc_raw;
        if (adc > 4050.0f) adc = 4050.0f;
        if (adc < 50.0f)   adc = 50.0f;

        float r_ntc = 10000.0f * (adc / (4095.0f - adc));
        /* Steinhart-Hart / B-parameter 公式:
         * 1/T = 1/T0 + (1/B) * ln(R/R0), T0 = 298.15K (25°C)
         */
        float ln_r = logf(r_ntc / 10000.0f);
        float inv_t = (1.0f / 298.15f) + (1.0f / 3950.0f) * ln_r;
        float temp_c = (1.0f / inv_t) - 273.15f;

        /* 限幅在 -10.0°C ~ 110.0°C */
        if (temp_c < -10.0f) temp_c = -10.0f;
        if (temp_c > 110.0f) temp_c = 110.0f;

        target_temp_01 = temp_c * 10.0f;
    }

    if (!s_temp_inited[node_idx]) {
        s_temp_filtered_01deg[node_idx] = target_temp_01;
        s_temp_inited[node_idx] = 1;
        return (int16_t)roundf(target_temp_01);
    }

    /* 低通滤波 */
    s_temp_filtered_01deg[node_idx] += g_temp_filter_alpha * (target_temp_01 - s_temp_filtered_01deg[node_idx]);

    return (int16_t)roundf(s_temp_filtered_01deg[node_idx]);
}

/**
 * @brief  Strain 1 (放大器3 - ADC1 - 指中) 三层高精密降噪换算
 *         物理特性: 受压时 ADC 变小，去皮偏差 med_s1 < 0, 增益系数 k = -0.073214
 * @param  strain1: S1 通道读数 (去皮后 ADC 偏差值，受压为负)
 * @param  joint_idx: 关节索引 (0~2 对应 J1~J3)
 * @retval 物理力 (单位: 牛顿 N)
 */
float SensorConv_ProcessStrain1Mid(int16_t strain1, uint8_t joint_idx)
{
    if (joint_idx >= 3) return 0.0f;
    StrainFilterState_t *flt = &s_strain_mid_filters[joint_idx];

    /* --- 第 1 层: 5 点移动窗口中值滤波 --- */
    flt->median_buf[flt->buf_idx] = strain1;
    flt->buf_idx = (flt->buf_idx + 1) % STRAIN_MEDIAN_WINDOW_SIZE;
    if (flt->buf_cnt < STRAIN_MEDIAN_WINDOW_SIZE) flt->buf_cnt++;

    int16_t med_s1 = Strain_CalcMedian(flt->median_buf, flt->buf_cnt);

    /* --- 第 2 层: 静止自适应零点自愈跟踪 --- */
    float s1_rel = (float)med_s1 - flt->drift_zero_offset;
    float f_raw = fabsf(STRAIN1_MID_K_GAIN * s1_rel); /* 双向幅值判定，防止反向形变拉偏零点 */
    int16_t delta_s = abs(med_s1 - flt->last_median_val);
    flt->last_median_val = med_s1;

    /* 静止状态判据: 作用力极小 (<0.60N) 且单采样周期变化量 <= 2 counts */
    if (f_raw < STRAIN_DRIFT_ABS_FORCE_TH && delta_s <= STRAIN_DRIFT_DELTA_ADC_TH) {
        if (flt->quiet_ticks < STRAIN_DRIFT_QUIET_TICKS) {
            flt->quiet_ticks++;
        } else {
            /* 满足持续静止，慢速吸收温漂残余 */
            flt->drift_zero_offset += STRAIN_DRIFT_LEARN_RATE * ((float)med_s1 - flt->drift_zero_offset);
        }
    } else {
        /* 检测到快速按压或真实受力: 瞬间冻结零点跟踪 */
        flt->quiet_ticks = 0;
    }

    /* 重新以最新自愈零点解算有效受压偏差 (受压为负) */
    float s1_eff = (float)med_s1 - flt->drift_zero_offset;
    if (s1_eff >= 0.0f) {
        return 0.0f;
    }
    float f_linear = STRAIN1_MID_K_GAIN * s1_eff;

    /* --- 第 3 层: 连续平滑软死区模型 (Soft-Knee) --- */
    if (f_linear <= STRAIN_SOFT_DEADBAND_N) {
        return 0.0f;
    }
    return f_linear - STRAIN_SOFT_DEADBAND_N;
}

/**
 * @brief  Strain 2 (放大器2 - ADC2 - 指尖) 三层高精密降噪换算
 *         物理特性: 受压时 ADC 变大，去皮偏差 med_s2 > 0, 增益系数 k = +0.067127
 * @param  strain2: S2 通道读数 (去皮后 ADC 偏差值，受压为正)
 * @param  joint_idx: 关节索引 (0~2 对应 J1~J3)
 * @retval 物理力 (单位: 牛顿 N)
 */
float SensorConv_ProcessStrain2Tip(int16_t strain2, uint8_t joint_idx)
{
    if (joint_idx >= 3) return 0.0f;
    StrainFilterState_t *flt = &s_strain_tip_filters[joint_idx];

    /* --- 第 1 层: 5 点移动窗口中值滤波 --- */
    flt->median_buf[flt->buf_idx] = strain2;
    flt->buf_idx = (flt->buf_idx + 1) % STRAIN_MEDIAN_WINDOW_SIZE;
    if (flt->buf_cnt < STRAIN_MEDIAN_WINDOW_SIZE) flt->buf_cnt++;

    int16_t med_s2 = Strain_CalcMedian(flt->median_buf, flt->buf_cnt);

    /* --- 第 2 层: 静止自适应零点自愈跟踪 --- */
    float s2_rel = (float)med_s2 - flt->drift_zero_offset;
    float f_raw = fabsf(STRAIN2_TIP_K_GAIN * s2_rel); /* 双向幅值判定，防止反向形变拉偏零点 */
    int16_t delta_s = abs(med_s2 - flt->last_median_val);
    flt->last_median_val = med_s2;

    /* 静止状态判据: 作用力极小 (<0.60N) 且单采样周期变化量 <= 2 counts */
    if (f_raw < STRAIN_DRIFT_ABS_FORCE_TH && delta_s <= STRAIN_DRIFT_DELTA_ADC_TH) {
        if (flt->quiet_ticks < STRAIN_DRIFT_QUIET_TICKS) {
            flt->quiet_ticks++;
        } else {
            flt->drift_zero_offset += STRAIN_DRIFT_LEARN_RATE * ((float)med_s2 - flt->drift_zero_offset);
        }
    } else {
        flt->quiet_ticks = 0;
    }

    /* 重新以最新自愈零点解算有效受压偏差 (受压为正) */
    float s2_eff = (float)med_s2 - flt->drift_zero_offset;
    if (s2_eff <= 0.0f) {
        return 0.0f;
    }
    float f_linear = STRAIN2_TIP_K_GAIN * s2_eff;

    /* --- 第 3 层: 连续平滑软死区模型 (Soft-Knee) --- */
    if (f_linear <= STRAIN_SOFT_DEADBAND_N) {
        return 0.0f;
    }
    return f_linear - STRAIN_SOFT_DEADBAND_N;
}

float SensorConv_ProcessStrain1Tip(int16_t strain1, uint8_t joint_idx)
{
    return SensorConv_ProcessStrain1Mid(strain1, joint_idx);
}

float SensorConv_ProcessStrain2Mid(int16_t strain2, uint8_t joint_idx)
{
    return SensorConv_ProcessStrain2Tip(strain2, joint_idx);
}

/**
 * @brief  单通道兼容接口 (默认指尖 J1)
 */
float SensorConv_Strain1TipToForceN(int16_t strain1)
{
    return SensorConv_ProcessStrain1Tip(strain1, 0);
}

/**
 * @brief  单通道兼容接口 (默认指中 J1)
 */
float SensorConv_Strain2MidToForceN(int16_t strain2)
{
    return SensorConv_ProcessStrain2Mid(strain2, 0);
}

/* 兼容保留旧函数名称映射 */
float SensorConv_Strain1MidToForceN(int16_t strain1)
{
    return SensorConv_ProcessStrain1Tip(strain1, 0);
}

float SensorConv_Strain2TipToForceN(int16_t strain2)
{
    return SensorConv_ProcessStrain2Mid(strain2, 0);
}

/**
 * @brief  应变片双通道采样值融合与物理力 (N) 换算 (含通道健康度隔离与指尖/指中独立标定换算)
 * @param  strain1: S1 通道读数 (指尖 - 放大器3)
 * @param  strain2: S2 通道读数 (指中 - 放大器2)
 * @param  joint_idx: 关节索引 (0~2 对应 J1~J3)
 * @retval 实际接触力 (单位: 牛顿 N)
 */
float SensorConv_StrainToForceN(int16_t strain1, int16_t strain2, uint8_t joint_idx)
{
    if (joint_idx >= 3) {
        return 0.0f;
    }

    float diff1 = fabsf((float)strain1);
    float diff2 = fabsf((float)strain2);

    /* 单通道损坏(|s| >= 3800)自动隔离 */
    bool s1_valid = (diff1 < 3800.0f);
    bool s2_valid = (diff2 < 3800.0f);

    float f1 = s1_valid ? SensorConv_ProcessStrain1Mid(strain1, joint_idx) : 0.0f;
    float f2 = s2_valid ? SensorConv_ProcessStrain2Tip(strain2, joint_idx) : 0.0f;

    if (s1_valid && s2_valid) {
        return (f1 > f2) ? f1 : f2;
    } else if (s1_valid) {
        return f1;
    } else if (s2_valid) {
        return f2;
    }
    return 0.0f;
}

/**
 * @brief  弯曲手指力矩电流转换为实际物理电流 mA RMS
 * @param  motor_tqe: 32位原始力矩寄存器值
 * @retval 实际物理电流 (mA)
 */
int16_t SensorConv_BendTorqueToCurrentMa(int32_t motor_tqe)
{
    int16_t torque_raw = (int16_t)(motor_tqe >> 16);
    return (int16_t)((float)torque_raw / BEND_TORQUE_TO_MA_RATIO);
}

/**
 * @brief  Wave 侧摆电机等效负载电流估算 (根据位置偏差与转速动态计算)
 * @param  target_deg: 目标角度 (°)
 * @param  actual_deg: 实际角度 (°)
 * @param  rpm: 实测转速 (RPM)
 * @param  is_enabled: 是否使能
 * @retval 估算负载电流 (单位: mA)
 */
int16_t SensorConv_WaveEstimateCurrentMa(float target_deg, float actual_deg, float rpm, uint8_t is_enabled)
{
    if (!is_enabled) {
        return 0;
    }

    float err_deg = fabsf(target_deg - actual_deg);
    float rpm_abs = fabsf(rpm);

    if (err_deg > 0.3f) {
        float est_ma = err_deg * 80.0f + 120.0f;
        if (rpm_abs < 100.0f && err_deg > 1.0f) {
            est_ma += 300.0f; /* 堵转电流上升 */
        }
        if (est_ma > 750.0f) {
            est_ma = 750.0f;
        }
        return (int16_t)est_ma;
    } else {
        return 40; /* 空载静止维持小电流 */
    }
}
