#include "TMC6460.h"
#include "main.h"  
#include "tmc_contrl.h"
#include <stdlib.h>
#include "PID.h"
#include <math.h>
#include "kth7823.h"
#include "bend_node_config.h"

extern SPI_HandleTypeDef hspi1; 
PIDController pos_pid;
// 用于在 Debug 模式下（Live Expressions / Watch 窗口）观察变量值
volatile uint32_t test_tmc6460_chip_id = 0;
volatile int32_t  test_tmc6460_status = 0;
volatile float    debug_tmc_current_angle = 0.0f; // 实时显示当前角度 (度)
volatile int32_t  debug_FEEDBACK_OUTPUT_CONF = 0;

// +++ 新增的调试变量 +++
volatile uint32_t debug_foc_pid_position_coeff = 0;
volatile int32_t  debug_foc_pid_position_actual = 0;
volatile float debug_tmc_current_rpm = 0.0f;
volatile float debug_tmc_current_ma = 0.0f;  // 实时显示当前力矩电流 (mA RMS)
// +++ 结束 +++
// ============================================================================
// 1. 总线类型选择
// ============================================================================
enum TMC6460BusType tmc6460_getBusType(uint16_t icID) {
    // 强制 TMC-API 使用 SPI 总线
    return TMC6460_BUS_SPI; 
}

/*** 从 c-close.c 搬过来的 Parameters **************************************/
#define MOTOR_TYPE   3  // BLDC
#define N_POLE_PAIRS 1
#define MAX_COUNT    1200

// ADC and CSA settings
#define USE_INTERNAL_R_REF 1
#define LS_RES_ON          0  // RES_200_MOHM
#define CSA_GAIN           0  // X1

// Limits
// PID_UQ_UD_LIMITS 是输出电压(占空比)限幅，放开到 32767 (100%电源电压)
// 避免重载与加速时反电势导致电压饱和失步打滑(咔哒响与堵转反弹)
#define PID_UQ_UD_LIMITS   32767

// PID_TORQUE_LIMIT 是电机的相电流限幅 (mA RMS)。
// 之前是 500.1f (约 0.5A)。你可以根据你的电机额定电流把它改大，比如 1000~2000。
#define PID_FLUX_LIMIT     1187.45f // mA RMS (先放到 1A 试试)
#define PID_TORQUE_LIMIT   1187.45f // mA RMS (先放到 1A 试试)

// Current PI settings
#define CURRENT_NORM_P 1  // CUR_P_SHIFT_BY_8
#define CURRENT_NORM_I 1  // CUR_I_SHIFT_BY_8
/* 电流环 PI 与电角度零偏已抽离至 Config/bend_node_config.c，运行时通过 g_bend_cfg 读取 */
// Primary feedback: SPI
#define SPIENC_INVERT_DIRECTION 1
#define SPIENC_CPR              63353
#define SPIENC_DATA_MASK        0x001FFFFF
#define SPIENC_SEND_DATA        0x30030000
#define SPIENC_FREQUENCY_CONFIG 29  // 1 MHz
#define SPIENC_BITS             32
#define SPIENC_SWAP_CSN_MOSI    0
#define SPIENC_IDLE_TIME        255
#define SPIENC_BUS_MODE         3  // CPOL=1, CPHA=1

// Motion settings
#define PID_TORQUE_TARGET 100.41277609747657  // mA RMS
#define VELOCITY_SRC 0  // LOOKUP_A
#define POSITION_SRC 0  // LOOKUP_A

// 速度环 PI 参数 (平稳阻尼刚度，紧贴速度轨迹)
#define VELOCITY_P       220    // 速度环比例增益 (充足阻尼，抑制超调振荡)
#define VELOCITY_I       8      // 速度环积分增益 (温和消除稳态速度误差，防止积分饱和)
// 设定一个目标速度 (仅做默认参考，实际下发指令指定)
#define PID_VELOCITY_TARGET 200

// 位置环 PI 参数 (提升刚度，消除机械与肌腱阻力下的稳态静差)
#define POSITION_P       70   // 位置环比例增益 (从15提升至70，确保小误差下有充足力矩逼近目标)
#define POSITION_I       0    // 纯P控制，彻底杜绝积分极限环抖动

// 轨迹规划器 (Ramper) 速度与加速度上限 (与上位机多轴高频协同插补匹配，提供充沛跟随带宽并作为硬件安全兜底)
#define RAMP_A_MAX_VAL   25000   // 加速度上限 (提升至 25000，消除上位机连续插补点位跟踪滞后与相位延迟)
#define RAMP_D_MAX_VAL   25000   // 减速度上限 (对称设定为 25000，消除加减速不对称导致的变轨抖动)
#define RAMP_V_MAX_VAL   1000000 // 最大运行速度 (约 100 RPM，提供充裕的速度跟随裕度)

// +++ 三维力矩前馈配置宏 (克服灵巧手静摩擦，消除低速卡顿死区) +++
// 1. 库仑静摩擦前馈补偿电流 (单位: mA RMS)，各指统一为 35mA，平稳克服拉线与齿轮静阻
#define COULOMB_FF_CURRENT_MA    35.0f  
// 2. 加速度惯量前馈：设为 0 关闭！彻底消灭瞬间 3A 电流暴冲导致的“咔哒打齿与堵转反弹”
#define RAMP_ACC_GAIN_VAL        0      // 加速度前馈增益设为0 (减速箱反求惯量极小，不需要猛冲力矩)
#define RAMP_ACC_SHIFT_VAL       2      // 加速度前馈右移因子
// 3. 粘性摩擦前馈 (补偿转速阻尼)
#define RAMP_VEL_GAIN_VAL        0      // 粘性摩擦前馈增益
#define RAMP_VEL_SHIFT_VAL       3      // 粘性摩擦前馈右移因子

// +++ 新增：速度 Biquad 滤波器系数 (200Hz 2阶低通 @ 25kHz采样率, Q4.20格式) +++
#define BIQUAD_VEL_A1_200HZ      0x001EDCF3
#define BIQUAD_VEL_A2_200HZ      0x00F11910
#define BIQUAD_VEL_B0_200HZ      0x0000027F
#define BIQUAD_VEL_B1_200HZ      0x000004FF
#define BIQUAD_VEL_B2_200HZ      0x0000027F

static int32_t current_RMS_mA_to_internal(double rms_mA) {
    static const double mA_SCALING_FACTOR = 27.5944109731;
    return (int32_t)(rms_mA * mA_SCALING_FACTOR);
}

static int32_t velocity_RPM_to_internal(double rpm) {
    static const double RPM_SCALING_FACTOR = 10078.8517819733;
    return (int32_t)(rpm * RPM_SCALING_FACTOR);
}

static int32_t position_float_to_internal(double pos) {
    // 根据 TMC6460 设定，电机转 1 圈 (360度 = 1858149 内部位置计数值) 对应手指转 9 度 (传动比 40:1)
    return (int32_t)(pos * 40.0 * 1858149.0 / 360.0);
}

// ============================================================================
// 2. SPI 收发底层实现 (核心: SPI1 时分复用极速切换)
// ============================================================================
// 增加一个全局变量，方便你在 Debug 窗口观察真实的 SPI 底层状态
volatile HAL_StatusTypeDef spi_real_status = HAL_OK;

/* 切换 SPI1 极性为 TMC 模式 (CPOL=LOW, CPHA=2EDGE) */
static inline void SPI1_SwitchTo_TMC(void) {
    HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_SET); // 锁死 KTH7823 片选
    while (hspi1.Instance->SR & SPI_SR_BSY);                          // 等待总线空闲
    CLEAR_BIT(hspi1.Instance->CR1, SPI_CR1_SPE);                     // 禁用 SPI
    MODIFY_REG(hspi1.Instance->CR1, SPI_CR1_CPOL | SPI_CR1_CPHA, SPI_CR1_CPHA); // CPOL=0, CPHA=1
    SET_BIT(hspi1.Instance->CR1, SPI_CR1_SPE);                       // 使能 SPI
    hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;                        // 同步句柄变量
}

/* 恢复 SPI1 极性为 KTH7823 模式 (CPOL=HIGH, CPHA=2EDGE) */
static inline void SPI1_SwitchTo_KTH(void) {
    HAL_GPIO_WritePin(TMC_CS_GPIO_Port, TMC_CS_Pin, GPIO_PIN_SET);   // 锁死 TMC6460 片选
    while (hspi1.Instance->SR & SPI_SR_BSY);                          // 等待总线空闲
    CLEAR_BIT(hspi1.Instance->CR1, SPI_CR1_SPE);                     // 禁用 SPI
    SET_BIT(hspi1.Instance->CR1, SPI_CR1_CPOL | SPI_CR1_CPHA);        // CPOL=1, CPHA=1
    SET_BIT(hspi1.Instance->CR1, SPI_CR1_SPE);                       // 使能 SPI
    hspi1.Init.CLKPolarity = SPI_POLARITY_HIGH;                       // 同步句柄变量
}

void tmc6460_readWriteSPI(uint16_t icID, uint8_t *data, size_t dataLength) {
    // a. 切换 SPI1 至 TMC 模式 (CPOL=LOW)，并确保 KTH7823 片选拉高
    SPI1_SwitchTo_TMC();
    
    // b. 拉低 CS 片选信号，选中 TMC6460 芯片
    HAL_GPIO_WritePin(TMC_CS_GPIO_Port, TMC_CS_Pin, GPIO_PIN_RESET); 
    
    // c. 使用 SPI1 句柄进行数据的同时收发
    HAL_SPI_TransmitReceive(&hspi1, data, data, dataLength, 100);
    
    // d. 拉高 CS 片选信号，结束本次通讯
    HAL_GPIO_WritePin(TMC_CS_GPIO_Port, TMC_CS_Pin, GPIO_PIN_SET); 
    
    // e. 通信结束立即恢复 SPI1 为 KTH7823 模式 (CPOL=HIGH)
    SPI1_SwitchTo_KTH();
}
// ============================================================================
// 3. UART 底层实现 (弃用)
// ============================================================================
bool tmc6460_readWriteUART(uint16_t icID, uint8_t *data, size_t writeLength, size_t readLength) {
    // 因为我们只用 SPI，所以这里直接返回 false，把 UART 接口“堵死”
    return false; 
	
}
void TMC_Control_Init(void) {
    // 初始化位置环 PID
    PIDController_Init(&pos_pid);
    pos_pid.Kp = 2.0f;     // 可根据实际情况调整
    pos_pid.Ki = 0.0f;
    pos_pid.Kd = 0.0f;
    pos_pid.limMax = 200.0f; // 限制最大输出速度为 200 RPM
    pos_pid.limMin = -200.0f;
    pos_pid.T = 0.001f;    // 1ms 周期
    
    // 1. 确保 SPI 片选初始状态为高电平（不选中）
    HAL_GPIO_WritePin(TMC_CS_GPIO_Port, TMC_CS_Pin, GPIO_PIN_SET);

    // 2. 初始状态关闭驱动输出，确保上电时的安全
    HAL_GPIO_WritePin(DRV_EN_GPIO_Port, DRV_EN_Pin, GPIO_PIN_RESET); 
    
    // 3. 延时一小会儿，等待 TMC6460 芯片自身上电初始化稳定
    HAL_Delay(20); 

    // +++ 从 c-close.c 迁移过来的初始化配置 +++
    uint16_t icID = MOTOR_IC_ID;
    uint32_t value = 0;

    // Ensure system is off before applying settings
    tmc6460_writeField(icID, TMC6460_MCC_CONFIG_MOTOR_MOTION_MOTION_MODE_FIELD, 0); // 上电初始化阶段保持 PWM_OFF 泄力三态

    // Motor setup
    tmc6460_readRegister(icID, TMC6460_MCC_CONFIG_MOTOR_MOTION, &value);
    value = tmc6460_updateField(value, TMC6460_MCC_CONFIG_MOTOR_MOTION_MOTOR_TYPE_FIELD, MOTOR_TYPE); // BLDC
    value = tmc6460_updateField(value, TMC6460_MCC_CONFIG_MOTOR_MOTION_N_POLE_PAIRS_FIELD, N_POLE_PAIRS);
    tmc6460_writeRegister(icID, TMC6460_MCC_CONFIG_MOTOR_MOTION, value);

    // PWM setup
    tmc6460_writeField(icID, TMC6460_MCC_CONFIG_PWM_PERIOD_MAX_COUNT_FIELD, MAX_COUNT);
    tmc6460_writeField(icID, TMC6460_MCC_CONFIG_PWM_SV_MODE_FIELD, 1); // HARMONIC

    // ADC and CSA setup
    tmc6460_readRegister(icID, TMC6460_MCC_CONFIG_GDRV, &value);
    value = tmc6460_updateField(value, TMC6460_MCC_CONFIG_GDRV_USE_INTERNAL_R_REF_FIELD, USE_INTERNAL_R_REF);
    value = tmc6460_updateField(value, TMC6460_MCC_CONFIG_GDRV_LS_RES_ON_FIELD, LS_RES_ON); // RES_200_MOHM
    value = tmc6460_updateField(value, TMC6460_MCC_CONFIG_GDRV_SLEW_RATE_FIELD, 1); // SR_200_V_PER_US
    tmc6460_writeRegister(icID, TMC6460_MCC_CONFIG_GDRV, value);
    tmc6460_writeField(icID, TMC6460_MCC_ADC_CSA_GAIN_CSA_GAIN_FIELD, CSA_GAIN);
    tmc6460_writeField(icID, TMC6460_MCC_CONFIG_PWM_PERIOD_AUTO_KIRCHOFF_LIM_FIELD, 53084);
    // 依据 tmc6460.pdf 第54页：更改 USE_INTERNAL_R_REF 与 LS_RES_ON 后复位 IO Controller 触发 ADC 重新自动校准
    tmc6460_writeField(icID, TMC6460_IO_CONTROLLER_CONTROL_RESET_FIELD, 1);
    HAL_Delay(10);

    // Limits
    tmc6460_writeField(icID, TMC6460_FOC_PID_UQ_UD_LIMITS_FIELD, PID_UQ_UD_LIMITS);
    
    // 修改速度限幅 (来自 Settings.ini 的 0x07FFFFFF)
    tmc6460_writeRegister(icID, 0x14B /* TMC6460_FOC_PID_VELOCITY_LIMIT */, 0x07FFFFFF);
    // 新增位置限幅 (来自 Settings.ini)
    tmc6460_writeRegister(icID, 0x14C /* TMC6460_FOC_PID_POSITION_LIMIT_LOW */, 0x80000001);
    tmc6460_writeRegister(icID, 0x14D /* TMC6460_FOC_PID_POSITION_LIMIT_HIGH */, 0x7FFFFFFF);
    // 新增误差最大值限制 (来自 Settings.ini)
    tmc6460_writeRegister(icID, 0x15A /* TMC6460_FOC_PID_VELOCITY_ERROR_MAX */, 0x7FFFFFFF);
    tmc6460_writeRegister(icID, 0x15C /* TMC6460_FOC_PID_POSITION_ERROR_MAX */, 0x7FFFFFFF);
    
    value = tmc6460_updateField(0, TMC6460_FOC_PID_TORQUE_FLUX_LIMITS_FLUX_FIELD, current_RMS_mA_to_internal(PID_FLUX_LIMIT));
    value = tmc6460_updateField(value, TMC6460_FOC_PID_TORQUE_FLUX_LIMITS_TORQUE_FIELD, current_RMS_mA_to_internal(PID_TORQUE_LIMIT));
    tmc6460_writeRegister(icID, TMC6460_FOC_PID_TORQUE_FLUX_LIMITS, value);

    // Torque and flux PI
    tmc6460_readRegister(icID, TMC6460_FOC_PID_CONFIG, &value);
    value = tmc6460_updateField(value, TMC6460_FOC_PID_CONFIG_CURRENT_NORM_P_FIELD, CURRENT_NORM_P); // CUR_P_SHIFT_BY_8
    value = tmc6460_updateField(value, TMC6460_FOC_PID_CONFIG_CURRENT_NORM_I_FIELD, CURRENT_NORM_I); // CUR_I_SHIFT_BY_8
    tmc6460_writeRegister(icID, TMC6460_FOC_PID_CONFIG, value);

    value = tmc6460_updateField(0, TMC6460_FOC_PID_FLUX_COEFF_FLUX_P_FIELD, g_bend_cfg->flux_p);
    value = tmc6460_updateField(value, TMC6460_FOC_PID_FLUX_COEFF_FLUX_I_FIELD, g_bend_cfg->flux_i);
    tmc6460_writeRegister(icID, TMC6460_FOC_PID_FLUX_COEFF, value);

    value = tmc6460_updateField(0, TMC6460_FOC_PID_TORQUE_COEFF_TORQUE_P_FIELD, g_bend_cfg->torque_p);
    value = tmc6460_updateField(value, TMC6460_FOC_PID_TORQUE_COEFF_TORQUE_I_FIELD, g_bend_cfg->torque_i);
    tmc6460_writeRegister(icID, TMC6460_FOC_PID_TORQUE_COEFF, value);

    // 写入速度环 PI 系数
    value = tmc6460_updateField(0, TMC6460_FOC_PID_VELOCITY_COEFF_VELOCITY_P_FIELD, VELOCITY_P);
    value = tmc6460_updateField(value, TMC6460_FOC_PID_VELOCITY_COEFF_VELOCITY_I_FIELD, VELOCITY_I);
    tmc6460_writeRegister(icID, TMC6460_FOC_PID_VELOCITY_COEFF, value);

    // 写入位置环 PI 系数
    value = tmc6460_updateField(0, TMC6460_FOC_PID_POSITION_COEFF_POSITION_P_FIELD, POSITION_P);
    value = tmc6460_updateField(value, TMC6460_FOC_PID_POSITION_COEFF_POSITION_I_FIELD, POSITION_I);
    tmc6460_writeRegister(icID, TMC6460_FOC_PID_POSITION_COEFF, value);

    // +++ 轨迹规划器 (Ramper) 硬件运动配置 +++
    tmc6460_writeRegister(icID, 0x1C0 /* TMC6460_RAMPER_TIME_CONFIG */, 0x00000000); // 清除 T_VMAX 强制延时，方向反转及变速瞬间无等待
    tmc6460_writeRegister(icID, 0x1C1 /* TMC6460_RAMPER_SWITCH_MODE */, 0x00000000);
    tmc6460_writeRegister(icID, 0x1C6 /* TMC6460_RAMPER_A_MAX */, RAMP_A_MAX_VAL);   // 加速度上限 (8000)
    tmc6460_writeRegister(icID, 0x1C9 /* TMC6460_RAMPER_D_MAX */, RAMP_D_MAX_VAL);   // 减速度上限 (8000)
    tmc6460_writeRegister(icID, 0x1CE /* TMC6460_RAMPER_V_MAX */, RAMP_V_MAX_VAL);   // 最大速度上限 (120000, 约12 RPM)
    // +++ 配置结束 +++

    // IO controller configuration
    // Feedback engine - SPI angle feedback via channel A
    tmc6460_writeField(icID, TMC6460_FEEDBACK_CONF_CH_A_SRC_SEL_A_FIELD, 7); // PHI_EXT_A
    uint32_t cpr_inv = ((1 << 24) / SPIENC_CPR);
    if (SPIENC_INVERT_DIRECTION)
        cpr_inv = (1 << 24) - cpr_inv;
    tmc6460_writeField(icID, TMC6460_FEEDBACK_CONF_CH_A_CPR_INV_A_FIELD, cpr_inv);
    tmc6460_writeField(icID, TMC6460_FEEDBACK_PHI_E_OFFSET_FIELD, g_bend_cfg->phi_e_offset);
    tmc6460_writeField(icID, TMC6460_FEEDBACK_LUT_LOOKUP_A_EN_FIELD, 0);
    tmc6460_readRegister(icID, TMC6460_FEEDBACK_OUTPUT_CONF, &value);
    value = tmc6460_updateField(value, TMC6460_FEEDBACK_OUTPUT_CONF_PHI_E_SRC_FIELD, 0); // LOOKUP_A
    value = tmc6460_updateField(value, TMC6460_FEEDBACK_OUTPUT_CONF_PHI_E_MUL_FACTOR_FIELD, N_POLE_PAIRS);
    tmc6460_writeRegister(icID, TMC6460_FEEDBACK_OUTPUT_CONF, value);

    // Ensure the ramper does not override the feedback engine's PHI_E
    tmc6460_writeField(icID, TMC6460_MCC_CONFIG_MOTOR_MOTION_RAMP_USE_PHI_E_FIELD, 0);

    // Feedback engine - SPI velocity feedback via channel B
    value = tmc6460_updateField(0, TMC6460_FEEDBACK_CONF_CH_B_SRC_SEL_B_FIELD, 7); // PHI_EXT_A
    value = tmc6460_updateField(value, TMC6460_FEEDBACK_CONF_CH_B_CPR_INV_B_FIELD, 256);
    tmc6460_writeRegister(icID, TMC6460_FEEDBACK_CONF_CH_B, value);
    tmc6460_writeField(icID, TMC6460_FEEDBACK_LUT_LOOKUP_B_EN_FIELD, 0);

    // Ensure the IO controller is off before using it
    tmc6460_writeField(icID, TMC6460_IO_CONTROLLER_COMMAND_FIELD, 0);
    tmc6460_writeField(icID, TMC6460_IO_CONTROLLER_RESPONSE_0_FIELD, 0);
    HAL_Delay(100);

    // IOMatrix setup
    tmc6460_readRegister(icID, TMC6460_CHIP_IO_MATRIX, &value);
    value = tmc6460_updateField(value, TMC6460_CHIP_IO_MATRIX_PIN_ENC_B_FIELD, 3); // DIRECT_IN0
    value = tmc6460_updateField(value, TMC6460_CHIP_IO_MATRIX_PIN_ENC_N_FIELD, 3); // DIRECT_IN1_OUT1
    value = tmc6460_updateField(value, TMC6460_CHIP_IO_MATRIX_PIN_ENC_A_FIELD, 3); // DIRECT_OUT0
    value = tmc6460_updateField(value, TMC6460_CHIP_IO_MATRIX_PIN_HALL_W_FIELD, 3); // DIRECT_OUT2
    tmc6460_writeRegister(icID, TMC6460_CHIP_IO_MATRIX, value);

    // IO controller SPI encoder mode
    tmc6460_writeField(icID, TMC6460_IO_CONTROLLER_RESPONSE_2_FIELD, SPIENC_DATA_MASK);
    tmc6460_writeField(icID, TMC6460_IO_CONTROLLER_RESPONSE_1_FIELD, SPIENC_SEND_DATA);

    // IO controller setup for SPI operation
    int32_t operation = 2; // Poll repeatedly and store in FEEDBACK.PHI_EXT_A
    int32_t command  = 0xF0000000;                                // IO controller command: SPI encoder
    command |= (SPIENC_FREQUENCY_CONFIG)           & 0x000000FF; // SPI frequency
    command |= ((SPIENC_BITS-1) << 8)              & 0x00001F00; // SPI bits to send
    command |= ((int)(SPIENC_SWAP_CSN_MOSI) << 15) & 0x00008000; // Whether to swap CSN and MOSI pinout
    command |= ((SPIENC_IDLE_TIME) << 16)          & 0x00FF0000; // Idle time between datagram pairs
    command |= ((operation) << 24)                 & 0x03000000; // Configue SPI operation
    command |= ((SPIENC_BUS_MODE) << 26)           & 0x0C000000; // SPI bus mode to use
    
    // Starting IOController
    tmc6460_writeField(icID, TMC6460_IO_CONTROLLER_COMMAND_FIELD, command);

    // Configure fast velocity meter
    value = tmc6460_updateField(0, TMC6460_FEEDBACK_VELOCITY_FRQ_CONF_VELOCITY_SYNC_SRC_FIELD, 0); // PWM_Z
    value = tmc6460_updateField(value, TMC6460_FEEDBACK_VELOCITY_FRQ_CONF_VELOCITY_SAMPLING_FIELD, 0);
    value = tmc6460_updateField(value, TMC6460_FEEDBACK_VELOCITY_FRQ_CONF_VELOCITY_SCALING_FIELD, 6991);
    tmc6460_writeRegister(icID, TMC6460_FEEDBACK_VELOCITY_FRQ_CONF, value);

    // Configure slow velocity meter
    value = tmc6460_updateField(0, TMC6460_FEEDBACK_VELOCITY_PER_CONF_POS_DEV_MIN_FIELD, 1);
    value = tmc6460_updateField(value, TMC6460_FEEDBACK_VELOCITY_PER_CONF_POS_DEV_TIMER_FIELD, 65520);
    tmc6460_writeRegister(icID, TMC6460_FEEDBACK_VELOCITY_PER_CONF, value);
    tmc6460_writeField(icID, TMC6460_FEEDBACK_VELOCITY_PER_FILTER_FILTER_WIDTH_FIELD, 3);

	
    // Select velocity & position source
    tmc6460_readRegister(icID, TMC6460_FEEDBACK_OUTPUT_CONF, &value);
    value = tmc6460_updateField(value, TMC6460_FEEDBACK_OUTPUT_CONF_VELOCITY_SRC_FIELD, VELOCITY_SRC); // LOOKUP_A
    value = tmc6460_updateField(value, TMC6460_FEEDBACK_OUTPUT_CONF_POSITION_SRC_FIELD, POSITION_SRC); // LOOKUP_A
    value = tmc6460_updateField(value, TMC6460_FEEDBACK_OUTPUT_CONF_VELOCITY_SELECTION_FIELD, 1); // VELOCITY_PER
    tmc6460_writeRegister(icID, TMC6460_FEEDBACK_OUTPUT_CONF, value);

    // +++ 配置位置容差与防抖死区 (容差设为 35，约 0.18度，消除粗大死区阶梯感，兼顾定位敏捷与静止防抖) +++
    tmc6460_writeField(icID, TMC6460_FOC_PID_POSITION_TOLERANCE_FIELD, 90); 
    // +++ 新增：配置并启用速度 Biquad 2阶低通滤波器 (200Hz, 滤除微分量化阶梯噪声) +++
    tmc6460_writeRegister(icID, TMC6460_BIQUAD_VELOCITY_A1, BIQUAD_VEL_A1_200HZ);
    tmc6460_writeRegister(icID, TMC6460_BIQUAD_VELOCITY_A2, BIQUAD_VEL_A2_200HZ);
    tmc6460_writeRegister(icID, TMC6460_BIQUAD_VELOCITY_B0, BIQUAD_VEL_B0_200HZ);
    tmc6460_writeRegister(icID, TMC6460_BIQUAD_VELOCITY_B1, BIQUAD_VEL_B1_200HZ);
    tmc6460_writeRegister(icID, TMC6460_BIQUAD_VELOCITY_B2, BIQUAD_VEL_B2_200HZ);
    tmc6460_writeField(icID, TMC6460_BIQUAD_BIQUAD_EN_VELOCITY_EN_FIELD, 1);

    // +++ 新增：配置三维力矩前馈寄存器参数 (克服灵巧手摩擦力与加减速滞后) +++
    // 1. 写入库仑静摩擦前馈补偿值 (0x108: MCC_CONFIG.TORQUE_FF_COULOMB_FRIC)
    int32_t coulomb_ff_internal = current_RMS_mA_to_internal(COULOMB_FF_CURRENT_MA);
    tmc6460_writeField(icID, TMC6460_MCC_CONFIG_TORQUE_FF_COULOMB_FRIC_FIELD, (int16_t)coulomb_ff_internal);
    // 2. 写入加速度惯量前馈配置 (0x106: MCC_CONFIG.TORQUE_FF_ACC_CONFIG)
    tmc6460_writeField(icID, TMC6460_MCC_CONFIG_TORQUE_FF_ACC_CONFIG_RAMP_ACC_SHIFT_FIELD, RAMP_ACC_SHIFT_VAL);
    tmc6460_writeField(icID, TMC6460_MCC_CONFIG_TORQUE_FF_ACC_CONFIG_RAMP_ACC_GAIN_FIELD, RAMP_ACC_GAIN_VAL);
    // 3. 写入粘性摩擦前馈配置 (0x107: MCC_CONFIG.TORQUE_FF_VISC_FRIC_CONFIG)
    tmc6460_writeField(icID, TMC6460_MCC_CONFIG_TORQUE_FF_VISC_FRIC_CONFIG_RAMP_VEL_SHIFT_FIELD, RAMP_VEL_SHIFT_VAL);
    tmc6460_writeField(icID, TMC6460_MCC_CONFIG_TORQUE_FF_VISC_FRIC_CONFIG_RAMP_VEL_GAIN_FIELD, RAMP_VEL_GAIN_VAL);

    // 初始化关节末端全闭环外环控制器 (五次多项式 S 型规划 + 位置 PI + 速度前馈)
    TMC_OuterLoop_Init();

    // +++ 初始化配置完毕，准备接收控制指令 +++
}

/* ==================================================================== */
/* TMC6460 电机控制逻辑执行                                             */
/* ==================================================================== */

// ====================================================================
// 使用无锁环形队列 (Lock-Free Ring Buffer) 来传递指令，避免关闭中断
// ====================================================================
#define CMD_QUEUE_SIZE 4

typedef struct {
    MotorControlMode_t mode;
    float target_val;
    float target_mid_val;
} MotorCmd_t;

// ============================================================================
// 双阶段控制全局状态与动态斜率解算变量
// ============================================================================
volatile FingerControlStage_t g_finger_stage = FINGER_STAGE_BASE;
volatile float g_mid_target_deg = 0.0f;       // 用户指中蜷缩目标角度 (°)
volatile float g_mid_actual_deg = 0.0f;       // 当前解算出的指中实际蜷缩角度 (°)
volatile int32_t g_motor_stage2_zero = 0;     // 进入第2阶段瞬间记录的电机绝对脉冲基准零点
volatile float g_base_lock_deg = 0.0f;        // 锁死的基节角度 (°)
static float s_mid_target_deg = 0.0f;         // 内部接收的最新指中目标
static uint8_t s_slope_stall_cnt = 0;         // 动态斜率停滞确认计数
static int8_t  s_curl_direction = 1;          // 动态识别出的蜷缩方向 (+1 或 -1)

#define PULSES_PER_JOINT_DEG 206461.0f
#define MID_FINGER_MAX_DEG   55.0f

volatile MotorCmd_t cmd_queue[CMD_QUEUE_SIZE];
volatile uint8_t cmd_head = 0; // ISR 写入位置
volatile uint8_t cmd_tail = 0; // Main 读取位置

// 跟踪当前实际执行的运动模式与目标位置，用于过滤重复指令并保护硬件轨迹规划器 (Ramper)
static MotorControlMode_t s_current_mode = MOTOR_MODE_STOP;
static int32_t s_current_target_pos = 0x7FFFFFFF;

// ============================================================================
// 关节末端全闭环外环控制器实现 (基于 KTH7823 霍尔磁编码绝对角度)
// 包含五次多项式 S 型插补轨迹发生器 + 位置 PI 控制器 + 速度前馈
// ============================================================================
// ============================================================================
// 关节末端全闭环外环控制器实现 (基于 KTH7823 霍尔磁编码绝对角度)
// 包含五次多项式 S 型插补轨迹发生器 + 流式前馈跟踪 + 位置 PI + 微分阻尼 + 迟滞防抖
// ============================================================================
OuterLoopController_t g_outer_ctrl;
static float s_user_target_deg = 0.0f;       // 用户/上位机下发的原始目标角度
static float s_applied_target_deg = 0.0f;    // 实际写入 TMC6460 的目标角度 (备用微调模式)
static uint32_t s_target_update_tick = 0U;   // 最近一次目标变动的滴答时间
static uint32_t s_last_process_tick = 0U;    // 上一次外环计算的滴答时间
static float s_prev_actual_deg = 0.0f;       // 上一拍实际角度 (用于差分计算关节速度)
static float s_filtered_joint_vel = 0.0f;    // 滤波后的关节实际速度 (°/s)
static bool  s_in_deadband = false;          // 静止死区状态锁存 (迟滞状态机)

void TMC_OuterLoop_Init(void) {
    g_outer_ctrl.mode             = OUTER_LOOP_MODE_S_CURVE_VELOCITY; // 默认采用方案 A
    g_outer_ctrl.Kp               = 2.20f;    // 比例增益 (位置误差度 -> 关节角速度 °/s)
    g_outer_ctrl.Ki               = 0.20f;    // 积分增益 (平稳消除稳态静差，温和无冲)
    g_outer_ctrl.Kd               = 0.15f;    // 微分阻尼增益 (抑制端点反冲与超调抖动)
    g_outer_ctrl.deadband_enter   = 1.5f;     // 进入死区门限：机械结构误差在 ±1.5° 内判定到位，主动抱死
    g_outer_ctrl.deadband_exit    = 3.5f;     // 退出死区门限 (策略B)：平时在死区内彻底静止不找角度，仅当被外力掰偏超过 ±3.5° 时重新激活拉回
    g_outer_ctrl.deadband_deg     = 1.5f;     // 兼容保留字段
    g_outer_ctrl.max_vel_deg_s    = 120.0f;   // 最大允许关节角速度 120°/s (对齐上位机快速/敏捷模式，对应电机约 800 RPM)
    g_outer_ctrl.max_acc_deg_s2   = 350.0f;   // 最大允许加速度 350°/s² (对齐上位机快速/敏捷模式 300°/s²)
    g_outer_ctrl.integral_clamp   = 8.0f;     // 积分限幅 (±8.0°/s，防止积分过饱和)
    g_outer_ctrl.integral_err     = 0.0f;
    g_outer_ctrl.current_cmd_vel  = 0.0f;
    g_outer_ctrl.enable           = false;    // 上电默认失能闭环外环，保持断电原有物理姿态静止卸力，绝不开机置零或自启

    // 上电读取霍尔传感器初次实测角度，对齐开机姿态
    extern volatile float g_hall_angle_deg;
    float init_pos = g_hall_angle_deg;

    // 初始化五次多项式 S 型规划器
    g_outer_ctrl.scurve.start_pos       = init_pos;
    g_outer_ctrl.scurve.target_pos      = init_pos;
    g_outer_ctrl.scurve.delta_pos       = 0.0f;
    g_outer_ctrl.scurve.total_time_s    = 0.1f;
    g_outer_ctrl.scurve.elapsed_time_s  = 0.0f;
    g_outer_ctrl.scurve.is_planning     = false;
    g_outer_ctrl.scurve.current_ref_pos = init_pos;
    g_outer_ctrl.scurve.current_ref_vel = 0.0f;

    s_user_target_deg    = init_pos;
    s_applied_target_deg = init_pos;
    g_finger_stage       = FINGER_STAGE_BASE;
    g_mid_target_deg     = 0.0f;
    g_mid_actual_deg     = 0.0f;
    g_motor_stage2_zero  = 0;
    g_base_lock_deg      = init_pos;
    s_mid_target_deg     = 0.0f;
    s_slope_stall_cnt    = 0;
    s_curl_direction     = 1;
    s_target_update_tick = 0U;
    s_last_process_tick  = 0U;
    s_prev_actual_deg    = init_pos;
    s_filtered_joint_vel = 0.0f;
    s_in_deadband        = false;
}

void TMC_OuterLoop_SetEnable(bool enable) {
    g_outer_ctrl.enable = enable;
    if (!enable) {
        g_outer_ctrl.integral_err = 0.0f;
        g_outer_ctrl.current_cmd_vel = 0.0f;
        g_outer_ctrl.scurve.is_planning = false;
        s_in_deadband = false;
    }
}

void TMC_OuterLoop_SetMode(OuterLoopMode_t mode) {
    g_outer_ctrl.mode = mode;
    g_outer_ctrl.integral_err = 0.0f;
    g_outer_ctrl.current_cmd_vel = 0.0f;
    s_in_deadband = false;
}

void TMC_OuterLoop_Plan(float current_joint_deg, float target_joint_deg) {
    QuinticScurve_t *sc = &g_outer_ctrl.scurve;
    sc->start_pos  = current_joint_deg;
    float eff_target = (target_joint_deg < -40.0f) ? -40.0f : target_joint_deg;
    sc->target_pos = eff_target;
    sc->delta_pos  = eff_target - current_joint_deg;

    float abs_delta = sc->delta_pos >= 0.0f ? sc->delta_pos : -sc->delta_pos;
    if (abs_delta <= g_outer_ctrl.deadband_enter) {
        sc->current_ref_pos = target_joint_deg;
        sc->current_ref_vel = 0.0f;
        sc->is_planning     = false;
        s_in_deadband       = true;
        return;
    }

    // 五次多项式 S 型时间需求计算:
    // 峰值速度系数 1.875, 峰值加速度系数 5.7735
    float t_vel = (1.875f * abs_delta) / g_outer_ctrl.max_vel_deg_s;
    float t_acc = sqrtf((5.7735f * abs_delta) / g_outer_ctrl.max_acc_deg_s2);
    sc->total_time_s = (t_vel > t_acc) ? t_vel : t_acc;
    if (sc->total_time_s < 0.08f) {
        sc->total_time_s = 0.08f; // 最短不低于 80ms，避免除以零且保证加减速平滑
    }

    sc->elapsed_time_s  = 0.0f;
    sc->is_planning     = true;
    sc->current_ref_pos = current_joint_deg;
    sc->current_ref_vel = 0.0f;
    g_outer_ctrl.integral_err = 0.0f; // 仅离散大步跃迁启动时清空历史积分
    s_in_deadband       = false;      // 退出死区
}

void TMC_OuterLoop_Process(float actual_joint_deg, uint32_t current_tick) {
    if (!g_outer_ctrl.enable) {
        return;
    }

    // 传感器故障时安全拦截 (遵循 BRGL026: 传感器异常时禁止闭环运算，立即置零停机)
    extern volatile uint8_t g_hall_fault_status;
    extern volatile uint8_t g_hall_data_valid;
    if (!g_hall_data_valid || g_hall_fault_status != 0U) {
        if (s_current_mode == MOTOR_MODE_POSITION || s_current_mode == MOTOR_MODE_VELOCITY) {
            tmc6460_writeField(MOTOR_IC_ID, TMC6460_FOC_PID_VELOCITY_TARGET_FIELD, 0);
        }
        return;
    }

    // 计算离散步长 dt
    if (s_last_process_tick == 0U) {
        s_last_process_tick = current_tick;
        s_prev_actual_deg   = actual_joint_deg;
        return;
    }
    uint32_t dt_ms = current_tick - s_last_process_tick;
    if (dt_ms == 0U) {
        return; // 防止同一滴答内重复执行
    }
    s_last_process_tick = current_tick;
    float dt = (float)dt_ms * 0.001f;
    if (dt > 0.05f) dt = 0.002f; // 防止上电或大延时跳变导致积分发散

    // 1. 关节实际角速度计算与滤波 (提供阻尼，消除末端冲过头与反弹)
    float raw_joint_vel = (actual_joint_deg - s_prev_actual_deg) / dt;
    s_prev_actual_deg = actual_joint_deg;
    s_filtered_joint_vel = (0.75f * s_filtered_joint_vel) + (0.25f * raw_joint_vel);

    // ====================================================================
    // 方案 A: 五次多项式 S 型插补 + 位置 PI + 速度前馈全闭环 (默认推荐)
    // ====================================================================
    if (g_outer_ctrl.mode == OUTER_LOOP_MODE_S_CURVE_VELOCITY) {
        if (s_current_mode != MOTOR_MODE_POSITION && s_current_mode != MOTOR_MODE_VELOCITY) {
            return;
        }

        // -------------------------------------------------------------
        // 读取 TMC6460 内部绝对电机脉冲 (用于动态斜率检测与第二阶段解算)
        // -------------------------------------------------------------
        int32_t current_motor_pos = 0;
        tmc6460_readField(MOTOR_IC_ID, TMC6460_FOC_PID_POSITION_ACTUAL_FIELD, (uint32_t *)&current_motor_pos);

        // =============================================================
        // 1. 动态斜率检测与阶段切换逻辑 (第一阶段 -> 第二阶段)
        // =============================================================
        if (g_finger_stage == FINGER_STAGE_BASE) {
            /* 严格防误切：必须实际角度已到达底座平台附近 (<= -37.5°) 且速度减缓贴平，才切入第二阶段 */
            if (s_user_target_deg < -40.0f && actual_joint_deg <= -37.5f && fabsf(s_filtered_joint_vel) < 6.0f) {
                if (++s_slope_stall_cnt >= 4) {
                    g_finger_stage = FINGER_STAGE_MID;
                    g_motor_stage2_zero = current_motor_pos;
                    g_base_lock_deg = actual_joint_deg;
                    s_curl_direction = -1;
                    s_slope_stall_cnt = 0;
                    g_outer_ctrl.integral_err = 0.0f;
                }
            } else {
                s_slope_stall_cnt = 0;
            }
        }

        // =============================================================
        // 2. 第二阶段：指中蜷缩执行 (电机脉冲增量闭环)
        // =============================================================
        if (g_finger_stage == FINGER_STAGE_MID) {
            int32_t pulse_offset = (current_motor_pos - g_motor_stage2_zero) * (int32_t)s_curl_direction;
            if (pulse_offset < 0) {
                g_mid_actual_deg = 0.0f;
            } else {
                g_mid_actual_deg = (float)pulse_offset / PULSES_PER_JOINT_DEG;
            }

            bool want_retract = (s_user_target_deg >= -40.0f);
            if (want_retract && (pulse_offset <= 400)) {
                g_finger_stage = FINGER_STAGE_BASE;
                g_mid_actual_deg = 0.0f;
                TMC_OuterLoop_Plan(actual_joint_deg, s_user_target_deg);
                return;
            }

            float curl_deg = -40.0f - s_user_target_deg;
            if (curl_deg < 0.0f)  curl_deg = 0.0f;
            if (curl_deg > 70.0f) curl_deg = 70.0f;

            int32_t target_delta_pulse = (int32_t)(curl_deg * PULSES_PER_JOINT_DEG) * (int32_t)s_curl_direction;
            int32_t target_motor_pos = g_motor_stage2_zero + target_delta_pulse;
            int32_t pulse_err = target_motor_pos - current_motor_pos;

            // 第二阶段电机内部速度 P 控制 (稳健平滑推进，限速 400 RPM)
            float motor_rpm_cmd = (float)pulse_err * 0.002f;
            if (motor_rpm_cmd > 400.0f)  motor_rpm_cmd = 400.0f;
            if (motor_rpm_cmd < -400.0f) motor_rpm_cmd = -400.0f;

            // 保持在死区内停止微颤
            if ((pulse_err < 0 ? -pulse_err : pulse_err) < 300) {
                motor_rpm_cmd = 0.0f;
            }

            g_outer_ctrl.current_cmd_vel = motor_rpm_cmd;
            int32_t velocity_internal = velocity_RPM_to_internal(motor_rpm_cmd);
            tmc6460_writeField(MOTOR_IC_ID, TMC6460_FOC_PID_VELOCITY_TARGET_FIELD, velocity_internal);
            return;
        }

        // -------------------------------------------------------------
        // 第一阶段：基节 S 曲线 + 磁编码器全闭环 (继续执行原逻辑)
        // -------------------------------------------------------------
        g_mid_actual_deg = 0.0f;

        QuinticScurve_t *sc = &g_outer_ctrl.scurve;

        // 2. 五次多项式 S 型轨迹发生器步进 (仅在离散 S 型规划激活时递增)
        if (sc->is_planning) {
            sc->elapsed_time_s += dt;
            float tau = sc->elapsed_time_s / sc->total_time_s;
            if (tau >= 1.0f) {
                tau = 1.0f;
                sc->is_planning     = false;
                sc->current_ref_pos = sc->target_pos;
                sc->current_ref_vel = 0.0f;
            } else {
                float tau2 = tau * tau;
                float tau3 = tau2 * tau;
                float tau4 = tau3 * tau;
                float tau5 = tau4 * tau;

                // s(tau) = 10*tau^3 - 15*tau^4 + 6*tau^5
                float s = (10.0f * tau3) - (15.0f * tau4) + (6.0f * tau5);
                // ds/dt = (30*tau^2 - 60*tau^3 + 30*tau^4) / T_sync
                float ds = ((30.0f * tau2) - (60.0f * tau3) + (30.0f * tau4)) / sc->total_time_s;

                sc->current_ref_pos = sc->start_pos + (sc->delta_pos * s);
                sc->current_ref_vel = sc->delta_pos * ds; // 速度前馈量 v_ref (°/s)
            }
        }

        // 流式跟踪超时保护：若超过 25ms 未收到新的目标变化，自动清零流式速度前馈，防止前馈残留导致超调与死区失效
        if (!sc->is_planning && (current_tick - s_target_update_tick > 45U)) {
            sc->current_ref_vel = 0.0f;
        }

        // 3. 误差计算与死区迟滞判定 (策略 B：单指到 3.0° 死区即停，平时不找角度，被外力掰偏超过 5.0° 才拉回)
        float err = sc->current_ref_pos - actual_joint_deg;
        float abs_err = (err >= 0.0f) ? err : -err;
        float final_err = s_user_target_deg - actual_joint_deg;
        float abs_final_err = (final_err >= 0.0f) ? final_err : -final_err;

        // 防超调核心保护：一旦实际角度已到达或跨过参考目标位置 (err 与前馈速度反向)，立即截断速度前馈，严禁把手指推过头
        if ((err * sc->current_ref_vel) <= 0.0f) {
            sc->current_ref_vel = 0.0f;
        }
        float abs_ref_vel = (sc->current_ref_vel >= 0.0f) ? sc->current_ref_vel : -sc->current_ref_vel;

        // 若正处于离散 S 曲线规划中，一旦实际角度已进入最终目标死区 (<= 3.0°)，单指立即提前终止规划并锁存死区
        if (sc->is_planning && abs_final_err <= g_outer_ctrl.deadband_enter) {
            sc->is_planning     = false;
            sc->current_ref_pos = s_user_target_deg;
            sc->current_ref_vel = 0.0f;
            err                 = final_err;
            abs_err             = abs_final_err;
            abs_ref_vel         = 0.0f;
            s_in_deadband       = true;
        }

        // 判定死区进入与退出:
        // 仅当上位机未在流式发点 (超过 45ms 未收到新点) 且电机未在规划运动中，且当前误差已小于 deadband_enter，才锁存死区防抖。
        // 若上位机正在流式发点，或者误差超出 deadband_exit，或者正在内部规划中，则坚决解除死区，保障运动平滑！
        if (!sc->is_planning && abs_err <= g_outer_ctrl.deadband_enter && abs_ref_vel < 0.5f) {
            sc->current_ref_vel = 0.0f;
            abs_ref_vel         = 0.0f;
            s_in_deadband       = true;
        } else if (abs_err > g_outer_ctrl.deadband_exit || sc->is_planning || abs_ref_vel >= 0.5f) {
            s_in_deadband       = false;
        }

        float v_cmd_joint = 0.0f;

        if (s_in_deadband) {
            // 已精准到位落在 3.0° 死区内部：速度清零抱死，清空积分，杜绝电机微颤与极限环拉锯自启动
            g_outer_ctrl.integral_err = 0.0f;
            v_cmd_joint = 0.0f;
        } else {
            // 死区外闭环调节
            // 过零立即清零历史积分，彻底消除积分饱和引起的过冲
            if ((err * g_outer_ctrl.integral_err) < 0.0f) {
                g_outer_ctrl.integral_err = 0.0f;
            }

            // 动态变增益积分分离 (消除静差并抑制过饱和超调)
            // 仅在死区之外 (3.0° ~ 6.0°) 温和积分；进入死区立即复位积分
            if (abs_err <= 4.50f && abs_err > g_outer_ctrl.deadband_enter) {
                float ki_scale = 1.0f;
                if (abs_err > 3.00f) {
                    // 4.0° 时为 1.0，6.0° 时衰减为 0.35
                    ki_scale = 1.0f - 0.65f * ((abs_err - 3.00f) / 1.50f);
                }
                g_outer_ctrl.integral_err += err * (g_outer_ctrl.Ki * ki_scale * dt);
                if (g_outer_ctrl.integral_err > g_outer_ctrl.integral_clamp) {
                    g_outer_ctrl.integral_err = g_outer_ctrl.integral_clamp;
                } else if (g_outer_ctrl.integral_err < -g_outer_ctrl.integral_clamp) {
                    g_outer_ctrl.integral_err = -g_outer_ctrl.integral_clamp;
                }
            } else if (abs_err <= g_outer_ctrl.deadband_enter) {
                g_outer_ctrl.integral_err = 0.0f;
            }

            // 平滑进入死区因子 (在 3.00° ~ 4.00° 之间线性平滑缩放 P 项，防止硬卡断反弹)
            float p_scale = 1.0f;
            float p_transition = g_outer_ctrl.deadband_enter + 1.0f;
            if (abs_err < p_transition && !sc->is_planning && abs_ref_vel < 0.50f) {
                p_scale = (abs_err - g_outer_ctrl.deadband_enter) / 1.0f;
                if (p_scale < 0.15f) p_scale = 0.15f;
            }

            // 流式接近目标时线性衰减前馈速度，防止贴近死区时速度过高冲过目标
            float v_ff = sc->current_ref_vel;
            if (!sc->is_planning && abs_err < g_outer_ctrl.deadband_enter) {
                v_ff *= (abs_err / g_outer_ctrl.deadband_enter);
            }

            // 反馈项 = 比例项 + 积分项 - 速度微分阻尼项
            float v_fb = (err * g_outer_ctrl.Kp * p_scale) + g_outer_ctrl.integral_err - (g_outer_ctrl.Kd * s_filtered_joint_vel);

            // 综合指令 = 速度前馈 + 反馈调节
            v_cmd_joint = v_ff + v_fb;
        }

        // 关节速度限幅
        if (v_cmd_joint > g_outer_ctrl.max_vel_deg_s)  v_cmd_joint = g_outer_ctrl.max_vel_deg_s;
        if (v_cmd_joint < -g_outer_ctrl.max_vel_deg_s) v_cmd_joint = -g_outer_ctrl.max_vel_deg_s;

        // 传动比换算：关节端速度 (°/s) -> 电机转速 (RPM)
        float motor_rpm = v_cmd_joint * (GEAR_RATIO_MOTOR_TO_JOINT / 6.0f);
        if (motor_rpm > 1200.0f)  motor_rpm = 1200.0f;
        if (motor_rpm < -1200.0f) motor_rpm = -1200.0f;
        g_outer_ctrl.current_cmd_vel = motor_rpm;

        // 下发到 TMC6460 速度环
        int32_t velocity_internal = velocity_RPM_to_internal(motor_rpm);
        tmc6460_writeField(MOTOR_IC_ID, TMC6460_FOC_PID_VELOCITY_TARGET_FIELD, velocity_internal);
    }
    // ====================================================================
    // 方案 B 变体: 原 20ms 位置偏置微调补偿模式 (备用)
    // ====================================================================
    else if (g_outer_ctrl.mode == OUTER_LOOP_MODE_TRIM_POSITION) {
        if (s_current_mode != MOTOR_MODE_POSITION) return;
        if (current_tick - s_target_update_tick < 300U) return;

        float err = s_user_target_deg - actual_joint_deg;
        float abs_err = (err >= 0.0f) ? err : -err;
        if (abs_err <= g_outer_ctrl.deadband_enter) return;

        if (abs_err < 8.0f) {
            g_outer_ctrl.integral_err += err * (g_outer_ctrl.Ki * dt);
            if (g_outer_ctrl.integral_err > 5.0f)  g_outer_ctrl.integral_err = 5.0f;
            if (g_outer_ctrl.integral_err < -5.0f) g_outer_ctrl.integral_err = -5.0f;
        }
        float trim = (err * 0.40f) + g_outer_ctrl.integral_err;
        if (trim > 8.0f)  trim = 8.0f;
        if (trim < -8.0f) trim = -8.0f;

        float new_motor_target = s_user_target_deg + trim;
        if (new_motor_target < -50.0f) new_motor_target = -50.0f;
        if (new_motor_target >  50.0f) new_motor_target =  50.0f;

        float delta = new_motor_target - s_applied_target_deg;
        if (delta < 0.0f) delta = -delta;
        if (delta >= 0.10f) {
            s_applied_target_deg = new_motor_target;
            int32_t pos_int = position_float_to_internal(new_motor_target);
            s_current_target_pos = pos_int;
            tmc6460_writeRegister(MOTOR_IC_ID, TMC6460_FOC_PID_POSITION_TARGET, pos_int);
        }
    }
}

void TMC_Set_Motor_Cmd(MotorControlMode_t mode, float target_val) {
    uint8_t next_head = (cmd_head + 1) % CMD_QUEUE_SIZE;
    if (next_head == cmd_tail) {
        cmd_tail = (cmd_tail + 1) % CMD_QUEUE_SIZE;
    }
    
    cmd_queue[cmd_head].mode = mode;
    cmd_queue[cmd_head].target_val = target_val;
    cmd_queue[cmd_head].target_mid_val = 0.0f;
    cmd_head = next_head;
}

void TMC_Set_DualStage_Target(float base_deg, float mid_deg) {
    uint8_t next_head = (cmd_head + 1) % CMD_QUEUE_SIZE;
    if (next_head == cmd_tail) {
        cmd_tail = (cmd_tail + 1) % CMD_QUEUE_SIZE;
    }
    
    cmd_queue[cmd_head].mode = MOTOR_MODE_POSITION;
    cmd_queue[cmd_head].target_val = base_deg;
    cmd_queue[cmd_head].target_mid_val = mid_deg;
    cmd_head = next_head;
}

void TMC_Motor_Execute_1ms(void) {
    // 如果头尾相等，说明没有新指令
    if (cmd_head == cmd_tail) {
        return; 
    }

    MotorControlMode_t mode_copy;
    float target_copy;
    
    // 队列可能在 1ms 内积压了多个指令，我们把它们全读出来，只执行最新的那个
    while (cmd_head != cmd_tail) {
        mode_copy = cmd_queue[cmd_tail].mode;
        target_copy = cmd_queue[cmd_tail].target_val;
        s_mid_target_deg = cmd_queue[cmd_tail].target_mid_val;
        g_mid_target_deg = s_mid_target_deg;
        
        // 更新 tail 指针 (单字节写入是原子的)
        cmd_tail = (cmd_tail + 1) % CMD_QUEUE_SIZE;
    }
    
    // 后续逻辑全部使用局部的 mode_copy 和 target_copy
    switch(mode_copy) {
        case MOTOR_MODE_STOP:
            s_current_mode = MOTOR_MODE_STOP;
            g_outer_ctrl.enable = false;
            s_current_target_pos = 0x7FFFFFFF;
            g_outer_ctrl.scurve.is_planning = false;
            g_outer_ctrl.integral_err = 0.0f;
            g_outer_ctrl.current_cmd_vel = 0.0f;
            // 1. 目标力矩直接清零
            tmc6460_writeRegister(MOTOR_IC_ID, TMC6460_FOC_PID_TORQUE_FLUX_TARGET, 0);
            // 2. 运动模式切换为 0: PWM_OFF (彻底关闭 PWM 引擎与控制级联，输出进入三态 Tristate 高阻抗完全卸力)
            tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_MOTOR_MOTION_MOTION_MODE_FIELD, 0);
            // 3. 关闭门极驱动寄存器使能
            tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_GDRV_DRV_EN_BIT_FIELD, 0);
            // 4. 将硬件 DRV_EN 引脚拉低，彻底断开硬件功率驱动
            HAL_GPIO_WritePin(DRV_EN_GPIO_Port, DRV_EN_Pin, GPIO_PIN_RESET);
            break;
            
        case MOTOR_MODE_TORQUE: {
            s_current_mode = MOTOR_MODE_TORQUE;
            s_current_target_pos = 0x7FFFFFFF;
            // 直接将 target_copy 视为目标电流 (单位: mA RMS)，与官方 example 保持一致
            int32_t torque_internal = current_RMS_mA_to_internal(target_copy);
            
            HAL_GPIO_WritePin(DRV_EN_GPIO_Port, DRV_EN_Pin, GPIO_PIN_SET);
            tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_GDRV_DRV_EN_BIT_FIELD, 1);
            tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_PWM_CHOP_FIELD, 7); 
            tmc6460_writeRegister(MOTOR_IC_ID, TMC6460_FOC_PID_TORQUE_FLUX_TARGET, 0);
            tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_MOTOR_MOTION_MOTION_MODE_FIELD, 2); // Torque 模式
            
            tmc6460_writeField(MOTOR_IC_ID, TMC6460_FOC_PID_TORQUE_FLUX_TARGET_TORQUE_FIELD, torque_internal);
            break;
        }
        
        case MOTOR_MODE_VELOCITY: {
            s_current_mode = MOTOR_MODE_VELOCITY;
            s_current_target_pos = 0x7FFFFFFF;
            int32_t velocity_internal = velocity_RPM_to_internal(target_copy);
            
            HAL_GPIO_WritePin(DRV_EN_GPIO_Port, DRV_EN_Pin, GPIO_PIN_SET);
            tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_GDRV_DRV_EN_BIT_FIELD, 1);
            tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_PWM_CHOP_FIELD, 7); // CENTERED
            
            // 先把目标速度清零，保证安全
            tmc6460_writeRegister(MOTOR_IC_ID, TMC6460_FOC_PID_VELOCITY_TARGET, 0); 
            
            // 将运动模式改为 3：VELOCITY (速度模式)
            tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_MOTOR_MOTION_MOTION_MODE_FIELD, 3); 
            
            // 下发目标速度
            tmc6460_writeField(MOTOR_IC_ID, TMC6460_FOC_PID_VELOCITY_TARGET_FIELD, velocity_internal);
            break;
        }
        
        case MOTOR_MODE_POSITION: {
            // 固件内置软件限位：弯曲关节限位 [-45.0°, +45.0°]，超限拒绝执行运动指令
            if (target_copy < -110.0f || target_copy > 90.0f) {
                break;
            }

            // ================================================================
            // 方案 A: 全闭环五次多项式 S 型规划触发 (默认模式)
                        // ================================================================
            // 方案 A: 全闭环五次多项式 S 型规划与流式前馈跟踪
            // ================================================================
            if (g_outer_ctrl.mode == OUTER_LOOP_MODE_S_CURVE_VELOCITY) {
                float target_change = target_copy - s_user_target_deg;
                float abs_target_change = (target_change >= 0.0f) ? target_change : -target_change;
                uint32_t now = HAL_GetTick();
                uint32_t dt_cmd = now - s_target_update_tick;

                // 首次切入位置模式 (唤醒功率级并无缝对齐)
                if (s_current_mode != MOTOR_MODE_POSITION) {
                    s_user_target_deg = target_copy;
                    s_target_update_tick = now;

                    // 1. 唤醒并使能 TMC6460 功率门极
                    g_outer_ctrl.enable = true;
                    HAL_GPIO_WritePin(DRV_EN_GPIO_Port, DRV_EN_Pin, GPIO_PIN_SET);
                    tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_GDRV_DRV_EN_BIT_FIELD, 1);
                    tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_PWM_CHOP_FIELD, 7); // CENTERED

                    // 2. 清零初速度并切入速度模式 (MOTION_MODE = 3)
                    tmc6460_writeRegister(MOTOR_IC_ID, TMC6460_FOC_PID_VELOCITY_TARGET, 0);
                    tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_MOTOR_MOTION_MOTION_MODE_FIELD, 3);

                    // 3. 规划从当前手指磁编码实际角度到新目标的轨迹
                    extern volatile float g_hall_angle_deg;
                    float initial_diff = target_copy - g_hall_angle_deg;
                    if (fabsf(initial_diff) > g_outer_ctrl.deadband_enter) {
                        TMC_OuterLoop_Plan(g_hall_angle_deg, target_copy);
                    } else {
                        g_outer_ctrl.scurve.start_pos       = g_hall_angle_deg;
                        g_outer_ctrl.scurve.target_pos      = target_copy;
                        g_outer_ctrl.scurve.current_ref_pos = target_copy;
                        g_outer_ctrl.scurve.current_ref_vel = 0.0f;
                        g_outer_ctrl.scurve.is_planning     = false;
                        g_outer_ctrl.integral_err           = 0.0f;
                        s_in_deadband                       = true;
                    }

                    s_current_mode = MOTOR_MODE_POSITION;
                    break;
                }

                // 连续位置更新处理 (区分【上位机密集插补点流】与【单步阶跃目标】)
                extern volatile float g_hall_angle_deg;
                float diff_to_actual = target_copy - g_hall_angle_deg;
                float abs_diff_to_actual = (diff_to_actual >= 0.0f) ? diff_to_actual : -diff_to_actual;

                if (abs_target_change > 0.02f) {
                    // 收到上位机新目标变动：立即解除死区锁存，放行动力跟随，杜绝微小步长卡顿顿挫！
                    s_in_deadband = false;

                    // 判断是否为上位机高频密集流式插补 (间隔 <= 70ms 且单步位移 < 5.0°，覆盖 120°/s @ 40Hz 约 3.0° 步长并容忍 Windows 调度抖动)
                    if (dt_cmd <= 70U && abs_target_change < 5.00f) {
                        QuinticScurve_t *sc = &g_outer_ctrl.scurve;
                        // 【流式跟踪模式】：绝不打断/重置时间与积分，直接计算速度前馈跟随！
                        // 下限设为 25ms (对齐上位机 40Hz 插补周期)，防止因总线抖动两帧间隔变短导致前馈速度虚高冲过头
                        float dt_s = (float)dt_cmd * 0.001f;
                        if (dt_s < 0.025f) dt_s = 0.025f;
                        float v_stream = (target_change / dt_s) * 0.60f;
                        if (v_stream > g_outer_ctrl.max_vel_deg_s)  v_stream = g_outer_ctrl.max_vel_deg_s;
                        if (v_stream < -g_outer_ctrl.max_vel_deg_s) v_stream = -g_outer_ctrl.max_vel_deg_s;

                        sc->current_ref_vel = (0.40f * sc->current_ref_vel) + (0.60f * v_stream);
                        sc->current_ref_pos = target_copy;
                        sc->target_pos      = target_copy;
                        sc->is_planning     = false;
                    } else {
                        // 【离散阶跃模式】：上位机未做插补或目标突变，在 MCU 内启动完整的五次多项式 S 型规划
                        TMC_OuterLoop_Plan(g_hall_angle_deg, target_copy);
                    }
                    s_user_target_deg = target_copy;
                    s_target_update_tick = now;
                } else if (!g_outer_ctrl.scurve.is_planning) {
                    // 目标停止变化：立即清除流式前馈速度残留，确保进入死区锁存
                    g_outer_ctrl.scurve.current_ref_vel = 0.0f;
                }
                break;
            }

            // ================================================================
            // 备用: 原生 TMC6460 硬件位置模式 (MOTION_MODE = 4)
            // ================================================================

            // 将浮点角度 (度) 转换为内部脉冲计数
            int32_t position_internal = position_float_to_internal(target_copy);
            
            // 【关键保护 1】：如果当前已处于位置模式，且目标位置与当前执行目标一致：
            // 直接退出！绝不产生任何 SPI 阻塞，绝不打断 TMC6460 硬件轨迹规划器 (Ramper)
            if (s_current_mode == MOTOR_MODE_POSITION && position_internal == s_current_target_pos) {
                break;
            }
            
            // 【关键保护 2】：如果当前已处于位置模式，但目标位置发生了改变（例如用户拖动了滑块）：
            // 仅单次向 PID_POSITION_TARGET 写入新目标，绝不能清零速度或重置 Ramper，确保运动平滑变轨！
            if (s_current_mode == MOTOR_MODE_POSITION) {
                s_current_target_pos = position_internal;
                tmc6460_writeRegister(MOTOR_IC_ID, TMC6460_FOC_PID_POSITION_TARGET, position_internal);
                break;
            }
            
            // 【模式切换一次性初始化】：从 STOP / 速度 / 力矩等模式首次切入位置模式
            s_current_mode = MOTOR_MODE_POSITION;
            s_current_target_pos = position_internal;
            
            // 0. 拉高硬件 DRV_EN 引脚，唤醒功率门极
            HAL_GPIO_WritePin(DRV_EN_GPIO_Port, DRV_EN_Pin, GPIO_PIN_SET);

            // 1. 使能驱动
            tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_GDRV_DRV_EN_BIT_FIELD, 1);
            
            // 2. 设置 PWM 中心对齐模式
            tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_PWM_CHOP_FIELD, 7); 
            
            // 3. 首次切入位置模式时将目标速度清零，消除切入瞬间的历史残留干扰
            tmc6460_writeRegister(MOTOR_IC_ID, TMC6460_FOC_PID_VELOCITY_TARGET, 0); 
            
            // 4. 同步 Ramper 的起始位置为当前编码器实际物理位置，防止因外力拨动导致轨迹从旧位置起跳
            int32_t current_actual_pos = 0;
            tmc6460_readRegister(MOTOR_IC_ID, TMC6460_FOC_PID_POSITION_ACTUAL, (uint32_t*)&current_actual_pos);
            tmc6460_writeRegister(MOTOR_IC_ID, 0x1D1 /* TMC6460_RAMPER_POSITION */, current_actual_pos);

            // 5. 设置为位置模式 (MOTION_MODE = 4)
            tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_MOTOR_MOTION_MOTION_MODE_FIELD, 4); 
            
            // 6. 启用硬件轨迹规划器 (Ramp Generator)
            tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_MOTOR_MOTION_RAMP_EN_FIELD, 1);
            
            // 7. 将 Ramp 发生器配置为位置剖面模式 (RAMP_MODE = 0)
            tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_MOTOR_MOTION_RAMP_MODE_FIELD, 0); 
            
            // +++ 力矩前馈配置 (使能温和静摩擦补偿与速度前馈，彻底关闭加速度前馈以防冲力堵转) +++
            tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_MOTOR_MOTION_TORQUE_FF_COULOMB_FRICTION_EN_FIELD, 1);
            tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_MOTOR_MOTION_TORQUE_FF_ACC_EN_FIELD, 0); // 彻底关闭加速度力矩前馈！消除暴冲、打齿咔哒声与反冲堵转
            tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_MOTOR_MOTION_VELOCITY_FF_EN_FIELD, 1);

            // 8. 写入目标位置到 FOC.PID_POSITION_TARGET 寄存器
            tmc6460_writeRegister(MOTOR_IC_ID, TMC6460_FOC_PID_POSITION_TARGET, position_internal);
            break;
        }
        
        case MOTOR_MODE_ZEROING: {
            s_current_target_pos = 0; // 置零后强制刷新下一次位置目标为0
            s_user_target_deg    = 0.0f;
            s_applied_target_deg = 0.0f;
            g_outer_ctrl.scurve.is_planning     = false;
            g_outer_ctrl.scurve.start_pos       = 0.0f;
            g_outer_ctrl.scurve.target_pos      = 0.0f;
            g_outer_ctrl.scurve.current_ref_pos = 0.0f;
            g_outer_ctrl.scurve.current_ref_vel = 0.0f;
            g_outer_ctrl.integral_err           = 0.0f;
            g_outer_ctrl.current_cmd_vel        = 0.0f;
            // 将 0 写入实际位置寄存器 FOC.PID_POSITION_ACTUAL (0x155)，实现机械零点直接清零
            tmc6460_writeRegister(MOTOR_IC_ID, 0x155 /* TMC6460_FOC_PID_POSITION_ACTUAL */, 0);
            // 关键：同时将目标位置、Ramper起始位置以及速度目标全部清零，消除误差阶跃，杜绝标零瞬间电机暴冲与卡顿！
            tmc6460_writeRegister(MOTOR_IC_ID, TMC6460_FOC_PID_POSITION_TARGET, 0);
            tmc6460_writeRegister(MOTOR_IC_ID, 0x1D1 /* TMC6460_RAMPER_POSITION */, 0);
            tmc6460_writeRegister(MOTOR_IC_ID, TMC6460_FOC_PID_VELOCITY_TARGET, 0);
            break;
        }
        
        default:
            break;
    }
}

/* ==================================================================== */
/* 读取电机反馈状态                                                      */
/* ==================================================================== */
void TMC_Get_Motor_State(int32_t *pos, int32_t *vel, int32_t *tqe) {
    if (pos) {
        tmc6460_readRegister(MOTOR_IC_ID, TMC6460_FOC_PID_POSITION_ACTUAL, (uint32_t*)pos);
        debug_tmc_current_angle = (*pos) / 1858149.0 * 360.0 / 40.0; // 实时更新手指角度(传动比40:1)，方便 Debug 观察
    }
    if (vel) {
			tmc6460_readRegister(MOTOR_IC_ID, TMC6460_FOC_PID_VELOCITY_ACTUAL, (uint32_t*)vel);
			debug_tmc_current_rpm = (*vel) / 10078.8517819733f;
			
		}
    if (tqe){
        tmc6460_readRegister(MOTOR_IC_ID, TMC6460_FOC_PID_TORQUE_FLUX_ACTUAL, (uint32_t*)tqe);
        // [31:16] 为有符号转矩实际电流 Iq，在 LS_RES_ON=0 时换算为实际 mA RMS (系数 27.594411f)
        int16_t torque_raw = (int16_t)(((*tqe) >> 16) & 0xFFFF);
        debug_tmc_current_ma = (float)torque_raw / 27.594411f;
    }
}

///* ==================================================================== */
///* TMC6460 单项测试函数 (直接控制电机转动)                              */
///* ==================================================================== */

//void TMC_Test_Direct_Run(float speed_rpm) {
//    int32_t velocity_internal = velocity_RPM_to_internal(speed_rpm);
//    // 使能驱动
//    tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_GDRV_DRV_EN_BIT_FIELD, 1);
//    // 设置PWM中心对齐模式
//    tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_PWM_CHOP_FIELD, 7); 
//    // 设置模式为速度模式
//    tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_MOTOR_MOTION_MOTION_MODE_FIELD, 3); 
//    // 写入速度指令
//    tmc6460_writeField(MOTOR_IC_ID, TMC6460_FOC_PID_VELOCITY_TARGET_FIELD, velocity_internal);
//}

//void TMC_Test_Direct_Stop(void) {
//    // 设置目标速度为0
//    tmc6460_writeField(MOTOR_IC_ID, TMC6460_FOC_PID_VELOCITY_TARGET_FIELD, 0);
//    // 切换为待机(PWM ON)模式
//    tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_MOTOR_MOTION_MOTION_MODE_FIELD, 1);
//}
///* ==================================================================== */
///* TMC6460 单项测试函数 (直接控制电机位置)                              */
///* ==================================================================== */

//void TMC_Test_Direct_Position(float target_angle_deg) {
//    // +++ 新增：读取指定寄存器以供 Debug 观察 +++
//    tmc6460_readRegister(MOTOR_IC_ID, TMC6460_FEEDBACK_OUTPUT_CONF, (uint32_t*)&debug_FEEDBACK_OUTPUT_CONF);
//    tmc6460_readRegister(MOTOR_IC_ID, TMC6460_FOC_PID_POSITION_COEFF, (uint32_t*)&debug_foc_pid_position_coeff);
//    tmc6460_readRegister(MOTOR_IC_ID, TMC6460_FOC_PID_POSITION_ACTUAL, (uint32_t*)&debug_foc_pid_position_actual);
//    // +++ 结束 +++

//    // 将浮点角度 (度) 转换为内部表示
//    int32_t position_internal = position_float_to_internal(target_angle_deg);
//    // 1. 使能驱动
//    tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_GDRV_DRV_EN_BIT_FIELD, 1);
//    // 2. 设置 PWM 中心对齐模式
//    tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_PWM_CHOP_FIELD, 7); 
//    // 3. 将目标速度清零，防止在模式切换时产生干扰
//    tmc6460_writeRegister(MOTOR_IC_ID, TMC6460_FOC_PID_VELOCITY_TARGET, 0); 
//    // 4. 设置为位置模式 (MOTION_MODE = 4)
//    tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_MOTOR_MOTION_MOTION_MODE_FIELD, 4); 
//    // 5. 启用硬件轨迹规划器 (Ramp Generator)
//    tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_MOTOR_MOTION_RAMP_EN_FIELD, 1);
//    // 6. 将 Ramp 发生器配置为位置剖面模式 (RAMP_MODE = 0)
//    tmc6460_writeField(MOTOR_IC_ID, TMC6460_MCC_CONFIG_MOTOR_MOTION_RAMP_MODE_FIELD, 0); 
//    // 7. 写入目标位置到 RAMPER.POSITION 寄存器
//    tmc6460_writeRegister(MOTOR_IC_ID, 0x152 /* TMC6460_FOC_PID_POSITION_TARGET */, position_internal);
//}