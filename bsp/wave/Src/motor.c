#include "motor.h"
#include "wave_node_config.h"
#include "tim.h"
#include "gpio.h"
#include "PID.h"
#include <math.h>
PIDController pos_pid;
PIDController speed_pid;
extern uint32_t SystemCoreClock; // 170MHz
volatile float motor_real_rpm = 0.0f;
volatile float motor_current_angle = 0.0f; // 当前的绝对角度 (度)

// 堵转与外力干涉自保护变量
static uint32_t s_wave_stall_start_tick = 0;
static uint8_t  s_wave_derate_active = 0;
static uint8_t  s_wave_stall_fault_latched = 0;

// 死区锁存状态机参数与变量 (策略 B: 进入 ±1.5° 死区即停，被外力掰偏超过 ±5.0° 才拉回)
#define WAVE_DEADBAND_ENTER_DEG  1.5f
#define WAVE_DEADBAND_EXIT_DEG   5.0f
static uint8_t  s_wave_in_deadband = 0;
static float    s_wave_latched_target = 0.0f;

volatile uint8_t  wave_test_mode = 0; // 0: 正常CAN控制, 1: 闭环位置测试, 2: 开环PWM测试
volatile float    wave_test_target_angle = 180.0f;
volatile uint8_t  wave_test_dir = 1;
volatile uint16_t wave_test_pwm = 0;

#include "can_app.h"
#include "hall.h"
volatile uint32_t last_capture = 0;
volatile uint32_t tim15_overflow_count = 0;

// 0. 使能电机 (打开 PWM)
void motor_enable(void)
{
    HAL_TIM_MspPostInit(&htim15); // 确保 PB15 恢复为定时器 PWM 复用模式
    HAL_TIM_PWM_Start(&htim15, TIM_CHANNEL_2);
}

// 0. 失能电机 (关闭 PWM，彻底卸力)
void motor_disable(void)
{
    HAL_TIM_PWM_Stop(&htim15, TIM_CHANNEL_2);
    // 强制将 PB15 配置为普通推挽输出低电平，确保外部驱动 NMOS 彻底可靠关断
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = GPIO_PIN_15;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_RESET);
}

// 1. 设置电机 PWM 速度
// pwm 取值范围 0 ~ 100
void motor_set_pwm(uint16_t pwm)
{
    if (pwm > 100) pwm = 100;
    // 实测验证：PB15 输出高电平 (3.3V) 时，NMOS 导通，电机获得全压供电并旋转
    // 因此占空比 100% 对应 real_pwm = ARR (高电平全开)，占空比 0% 对应 real_pwm = 0 (低电平关断)
    uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&htim15);
    uint32_t real_pwm = (uint32_t)pwm * arr / 100;
    __HAL_TIM_SET_COMPARE(&htim15, TIM_CHANNEL_2, real_pwm);
}

// 2. 设置电机正反转方向
// dir: 1 为正转, 0 为反转 (可根据实际硬件连线调整)
void motor_set_dir(uint8_t dir)
{
    uint8_t pin_high = (dir ? 1U : 0U) ^ (g_wave_cfg->motor_dir_invert ? 1U : 0U);
    HAL_GPIO_WritePin(MOTOR_DIR_GPIO_Port, MOTOR_DIR_Pin, pin_high ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

// 按本节点配置的镜像方向计算归一化相对角度 [-180.0°, 180.0°]
float motor_calc_rel_angle_deg(uint16_t raw_angle, uint16_t zero_offset)
{
    float m_angle = (float)raw_angle / 65536.0f * 360.0f;
    float o_angle = (float)zero_offset / 65536.0f * 360.0f;
    float rel_angle = (m_angle - o_angle) * g_wave_cfg->angle_sign;
    if (rel_angle > 180.0f) {
        rel_angle -= 360.0f;
    } else if (rel_angle < -180.0f) {
        rel_angle += 360.0f;
    }
    return rel_angle;
}

// 3. 测速函数 (使用绝对值编码器计算差值的方法)
int32_t motor_calc_speed(MotorSpeed_t *m, uint16_t current_angle, float dt)
{
    int32_t delta = (int32_t)current_angle - (int32_t)m->last_angle;
    
    if (delta > 32767) {
        delta -= 65536;
    } else if (delta < -32767) {
        delta += 65536;
    }
    
    m->last_angle = current_angle;
    m->speed = (int32_t)((float)delta / dt);
    
    return m->speed;
}

// ==================== M/T 法 (输入捕获 + 高频时钟测速) ====================
volatile uint32_t global_m1_pulses = 0; 
uint32_t last_pulse_count = 0;
uint32_t last_time_count = 0;

// 4. 定时器输入捕获中断回调函数 (硬件自动调用)
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM15 && htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1)
    {
        global_m1_pulses++;
        uint32_t cap = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
        uint32_t ovf = tim15_overflow_count;
        if (__HAL_TIM_GET_FLAG(htim, TIM_FLAG_UPDATE) && (cap < 32768))
        {
            ovf++;
        }
        last_capture = (ovf << 16) | cap;
    }
}

// 5. 定时器溢出中断回调函数
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM15)
    {
        tim15_overflow_count++;
        return;
    }

    if (htim->Instance == TIM7) 
    {
        uint32_t current_pulse_count = global_m1_pulses;
        uint32_t delta_m1 = current_pulse_count - last_pulse_count; 
        last_pulse_count = current_pulse_count;

        float raw_RPM = (float)delta_m1 * (1200.0f / 9.0f); // 9个脉冲/圈
        if (raw_RPM < 20000.0f)
        {
            motor_real_rpm = (0.25f * raw_RPM) + (0.75f * motor_real_rpm);
        }
    }
}

// 6. 实时堵转、过载与外力干涉监测 (由 main.c 10ms 时间片轮询调用)
void motor_check_timeout(void)
{
    uint32_t now = HAL_GetTick();

    static float s_last_mon_angle = 0.0f;
    static uint32_t s_last_mon_tick = 0;
    static uint32_t s_last_progress_tick = 0;

    if (!can_motor_enable || s_wave_in_deadband) {
        s_wave_stall_start_tick = 0;
        s_wave_derate_active = 0;
        s_last_mon_angle = motor_current_angle;
        s_last_mon_tick = now;
        s_last_progress_tick = now;
        if (s_wave_stall_fault_latched && s_wave_in_deadband) {
            s_wave_stall_fault_latched = 0;
            CAN_Send_Fault_Code(0x0000U, 0U, 0U);
            CAN_Send_Error_Code(0x0000U, 0U, 0U);
        }
        return;
    }

    float abs_error = fabsf(can_motor_target_angle - motor_current_angle);
    float abs_rpm   = fabsf(motor_real_rpm);

    if (s_last_progress_tick == 0) {
        s_last_mon_angle = motor_current_angle;
        s_last_mon_tick = now;
        s_last_progress_tick = now;
    }

    if (now - s_last_mon_tick >= 100) {
        if (fabsf(motor_current_angle - s_last_mon_angle) >= 0.15f) {
            s_last_progress_tick = now;
            if (s_wave_stall_fault_latched) {
                // 检测到电机恢复正常转动，主动上报 0x0000 通知主控解除堵转锁死
                s_wave_stall_fault_latched = 0;
                CAN_Send_Fault_Code(0x0000U, 0U, 0U);
                CAN_Send_Error_Code(0x0000U, 0U, 0U);
            }
        }
        s_last_mon_angle = motor_current_angle;
        s_last_mon_tick = now;
    }

    // 堵转与外力强行干涉判据 (放宽判据，避免水泵管线牵拉正常转动时误报堵转)
    uint8_t is_stuck = (abs_error > 8.0f && abs_rpm < 20.0f && (now - s_last_progress_tick > 1000));

    if (is_stuck) {
        if (s_wave_stall_start_tick == 0) {
            s_wave_stall_start_tick = now;
        } else {
            uint32_t duration = now - s_wave_stall_start_tick;
            // 阶段 1 (持续严重受阻 2500ms): 自动顺应降力
            if (duration >= 2500 && duration < 5000) {
                s_wave_derate_active = 1;
            }
            // 阶段 2 (持续严重卡死 5000ms): 停止驱动，上报故障
            else if (duration >= 5000) {
                can_motor_enable = 0;
                s_wave_stall_start_tick = 0;
                s_wave_derate_active = 0;
                s_wave_stall_fault_latched = 1;
                motor_disable();
                PIDController_Init(&pos_pid);
                PIDController_Init(&speed_pid);
                // 主动向主控上报 0x0402 (FAULT_MOTOR_STALL_OVERLOAD) 和 0x0301 (ERR_MOTOR_OVER_CURRENT)
                CAN_Send_Fault_Code(0x0402U, 3U, 0x01U);
                CAN_Send_Error_Code(0x0301U, 2U, 0x01U);
            }
        }
    } else {
        // 只要脱离受阻条件立即清零计时器，防止历史时间戳残留导致瞬间误报
        s_wave_stall_start_tick = 0;
        s_wave_derate_active = 0;
        if (s_wave_stall_fault_latched && abs_error <= WAVE_DEADBAND_ENTER_DEG) {
            s_wave_stall_fault_latched = 0;
            CAN_Send_Fault_Code(0x0000U, 0U, 0U);
            CAN_Send_Error_Code(0x0000U, 0U, 0U);
        }
    }
}

void motor_cascade_pid_init(void)
{
    // 速度环 PID 参数 (内环)
    speed_pid = (PIDController) {
        .Kp = 1.0f,     
        .Ki = 0.0f,     
        .Kd = 0.0f,
        .tau = 0.02f,
        .limMin = -100.0f,
        .limMax = 100.0f,
        .limMinInt = -40.0f,
        .limMaxInt = 40.0f,
        .T = 0.002f, // 2ms
        .is_angle = 0 
    };
    PIDController_Init(&speed_pid);

    // 位置环 PID 参数 (针对水泵管路负载牵拉优化：增大 Kp 与 Ki，增强抗阻能力)
    pos_pid = (PIDController) {
        .Kp = 10.0f,    
        .Ki = 0.8f,     
        .Kd = 0.15f,    
        .tau = 0.02f,
        .limMin = -100.0f, 
        .limMax = 100.0f,
        .limMinInt = -40.0f,
        .limMaxInt = 40.0f,
        .T = 0.002f, 
        .is_angle = 1 
    };
    PIDController_Init(&pos_pid);
}

void Wave_Test_Direct_Position(float target_angle_deg)
{
    // 固件内置侧摆关节软件限位：[-5.0°, 90.0°]，超限拒绝执行运动指令
    if (target_angle_deg < -5.0f || target_angle_deg > 90.0f) {
        return;
    }
    wave_test_mode = 1;
    wave_test_target_angle = target_angle_deg;
    can_motor_enable = 1;
    can_motor_target_angle = target_angle_deg;
    motor_enable();
}

void Wave_Test_Direct_Run(uint8_t dir, uint16_t pwm)
{
    wave_test_mode = 2;
    wave_test_dir = dir;
    wave_test_pwm = pwm;
    motor_enable();
    motor_set_dir(dir);
    motor_set_pwm(pwm);
}

void Wave_Test_Direct_Stop(void)
{
    wave_test_mode = 0;
    can_motor_enable = 0;
    s_wave_stall_start_tick = 0;
    s_wave_derate_active = 0;
    s_wave_in_deadband = 0;
    motor_disable();
    PIDController_Init(&pos_pid);
    PIDController_Init(&speed_pid);
}

void motor_zero_calib_reset(void)
{
    motor_set_pwm(0);
    PIDController_Init(&pos_pid);
    PIDController_Init(&speed_pid);
    pos_pid.prevMeasurement = 0.0f;
    can_motor_target_angle = 0.0f;
    motor_current_angle = 0.0f;
    s_wave_stall_start_tick = 0;
    s_wave_derate_active = 0;
    s_wave_in_deadband = 0;
    s_wave_latched_target = 0.0f;
}

void Wave_Test_Hardware_Diagnose(uint8_t test_type)
{
    wave_test_mode = 3; 

    if (test_type == 0 || test_type == 1)
    {
        HAL_TIM_PWM_Stop(&htim15, TIM_CHANNEL_2);
        
        GPIO_InitTypeDef GPIO_InitStruct = {0};
        GPIO_InitStruct.Pin = GPIO_PIN_15;
        GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
        GPIO_InitStruct.Pull = GPIO_NOPULL;
        GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
        HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

        motor_set_dir(1);

        if (test_type == 0) {
            HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_RESET); 
        } else {
            HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_SET);   
        }
        return;
    }

    HAL_TIM_MspPostInit(&htim15);
    motor_enable();

    if (test_type == 2) {
        motor_set_dir(1);
        motor_set_pwm(100);
    } else if (test_type == 3) {
        motor_set_dir(0);
        motor_set_pwm(100);
    } else if (test_type == 4) {
        motor_set_dir(1);
        motor_set_pwm(0);
    } else if (test_type == 5) {
        motor_set_dir(0);
        motor_set_pwm(0);
    }
}

void motor_can_ctrl_handler(void)
{
    // 0. 无论任何模式，优先按节点配置方向计算当前相对角度(度)，归一化至 [-180.0°, 180.0°]
    motor_current_angle = motor_calc_rel_angle_deg(hall_angle, hall_offset);

    // 硬件直接诊断模式 (模式 3)
    if (wave_test_mode == 3) return;

    // 开环测试模式 (模式 2)
    if (wave_test_mode == 2) {
        motor_enable();
        motor_set_dir(wave_test_dir);
        motor_set_pwm(wave_test_pwm);
        return;
    }

    // 闭环位置测试模式 (模式 1)
    if (wave_test_mode == 1) {
        can_motor_enable = 1;
        can_motor_target_angle = wave_test_target_angle;
    }

    if (can_motor_enable == 0) {
        motor_set_pwm(0);
        motor_disable();
        PIDController_Init(&pos_pid);
        pos_pid.prevMeasurement = motor_current_angle;
        PIDController_Init(&speed_pid);
        s_wave_in_deadband = 0;
        return;
    }

    // 固件内置侧摆关节软件限位：[-5.0°, 90.0°]，超限拒绝执行运动指令
    if (can_motor_target_angle < -5.0f || can_motor_target_angle > 90.0f) {
        motor_set_pwm(0);
        motor_disable();
        return;
    }

    motor_enable();

    // =================================================================
    // 【全新重写的：高鲁棒性单环位置控制】
    // =================================================================
    
    // 1. 计算最短路径误差
    float pos_error = can_motor_target_angle - motor_current_angle;
    if (pos_error > 180.0f) pos_error -= 360.0f;
    else if (pos_error < -180.0f) pos_error += 360.0f;
    float abs_error = (pos_error >= 0.0f) ? pos_error : -pos_error;

    // 2. 死区迟滞锁存与动态跟踪判定
    // 当上位机下发新目标 (变动 > 0.05°) 时，立即刷新锁存目标并解除死区，放行动力
    uint32_t now_tick = HAL_GetTick();
    static uint32_t s_last_target_change_tick = 0;
    float target_diff = fabsf(can_motor_target_angle - s_wave_latched_target);
    if (target_diff > 0.05f) {
        s_wave_in_deadband = 0;
        s_wave_latched_target = can_motor_target_angle;
        s_last_target_change_tick = now_tick;
    }

    // 判断上位机目标是否正在流式连续插补/连续下发中 (150ms 时间窗)
    uint8_t is_streaming = (now_tick - s_last_target_change_tick < 150) ? 1 : 0;

    // 仅在目标不再连续变化 (静止) 且当前跟踪误差已收敛至死区容差 (1.5°) 内时，才进入停机锁存状态
    if (!is_streaming && abs_error <= WAVE_DEADBAND_ENTER_DEG) {
        s_wave_in_deadband = 1;
    } else if (abs_error > WAVE_DEADBAND_EXIT_DEG) {
        s_wave_in_deadband = 0; // 外力强力扰动超出 5.0°，拉回校正
    }

    if (s_wave_in_deadband) {
        // 死区锁存态：停止 PID 计算与静摩擦补偿，清空积分并关断 PWM，彻底不再找目标角度
        pos_pid.integrator = 0.0f;
        pos_pid.prevError = 0.0f;
        pos_pid.prevMeasurement = motor_current_angle;
        motor_set_pwm(0);
        return;
    }

    // 3. PID 计算 (直接当做单环用)
    float pwm_out = PIDController_Update(&pos_pid, can_motor_target_angle, motor_current_angle);

    // 【极性反转】如果你发现转的方向总是远离目标，请把这里的 1.0f 改为 -1.0f
    pwm_out = pwm_out *-1.0f; // 默认使用 1.0f 正向极性

    // 4. 确定方向和占空比
    float abs_pwm = (pwm_out >= 0.0f) ? pwm_out : -pwm_out;
    uint8_t last_dir = (pwm_out >= 0.0f) ? 1 : 0;

    // 5. 死区外驱动底力补偿 (针对水泵水管牵拉负载大幅拉大 PWM：基准底力提升至 45%，临近死区软着陆 28%)
    float friction_ff = 45.0f;
    if (abs_error < 3.5f) {
        float ff_scale = (abs_error - WAVE_DEADBAND_ENTER_DEG) / (3.5f - WAVE_DEADBAND_ENTER_DEG);
        if (ff_scale < 0.0f) ff_scale = 0.0f;
        friction_ff = 28.0f + 17.0f * ff_scale;
    }
    if (abs_pwm < friction_ff) {
        abs_pwm = friction_ff;
    }

    // 动态降力限幅: 遭遇受阻干涉触发一级降力时允许最高 80% PWM，正常全开 100%
    float max_pwm_limit = (s_wave_derate_active) ? 80.0f : 100.0f;
    if (abs_pwm > max_pwm_limit) abs_pwm = max_pwm_limit;

    motor_set_dir(last_dir);
    motor_set_pwm((uint16_t)abs_pwm);
}
