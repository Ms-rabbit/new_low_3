#ifndef TMC_CONTRL_H_
#define TMC_CONTRL_H_

/* 包含必要的系统头文件 */
#include "main.h"      // 提供 STM32 HAL 库和引脚宏定义
#include <stdint.h>    // 提供标准整数类型 (uint8_t, uint32_t 等)
#include <stdbool.h>   // 提供布尔类型 (bool, true, false)

/* 包含 TMC6460 官方头文件 */
#include "TMC6460.h"

/* ==================================================================== */
/* 宏定义区域                                                           */
/* ==================================================================== */
#define MOTOR_IC_ID  0   // 定义TMC6460 芯片 ID，默认用 0

/* ==================================================================== */
/* 关节末端全闭环控制器 (五次多项式 S 型规划 + 位置 PI + 速度前馈)       */
/* 基于 KTH7823 霍尔磁编码绝对角度，驱动 TMC6460 内环速度 FOC           */
/* ==================================================================== */

// 减速比：电机转 40 圈，关节转 360° (传动比 40:1)
#define GEAR_RATIO_MOTOR_TO_JOINT  40.0f

typedef struct {
    float start_pos;       // 规划起点角度 (°)
    float target_pos;      // 规划终点角度 (°)
    float delta_pos;       // 规划总行程位移 (°)
    float total_time_s;    // 规划总耗时 T_sync (秒)
    float elapsed_time_s;  // 当前已经过时间 (秒)
    bool  is_planning;     // 是否正在执行 S 型轨迹生成
    float current_ref_pos; // 当拍规划输出期望位置 θ_ref (°)
    float current_ref_vel; // 当拍规划输出期望速度 v_ref (°/s，前馈量)
} QuinticScurve_t;

typedef enum {
    OUTER_LOOP_MODE_S_CURVE_VELOCITY = 0, // 方案 A: MCU 五次多项式 S 型插补 + 位置 PI + 速度前馈 (全闭环，默认推荐)
    OUTER_LOOP_MODE_TRIM_POSITION    = 1, // 原 20ms 位置微调补偿模式 (备用)
    OUTER_LOOP_MODE_DISABLED         = 2  // 关闭外环
} OuterLoopMode_t;

typedef struct {
    OuterLoopMode_t mode;             // 外环工作模式
    float           Kp;               // 位置环比例增益
    float           Ki;               // 位置环积分增益
    float           Kd;               // 速度阻尼微分增益 (抑制端点前后抖动与超调)
    float           deadband_enter;   // 到位进入死区阈值 (默认 0.20°)
    float           deadband_exit;    // 退出死区迟滞阈值 (默认 0.40°, 彻底消除极限环抖动)
    float           deadband_deg;     // 兼容保留字段
    float           max_vel_deg_s;    // 手指最大运行角速度 (°/s)
    float           max_acc_deg_s2;   // 手指最大加速度 (°/s²)
    float           integral_err;     // 积分累加量
    float           integral_clamp;   // 积分限幅
    float           current_cmd_vel;  // 当前下发的综合速度指令 (RPM)
    bool            enable;           // 全闭环使能开关
    QuinticScurve_t scurve;           // 五次多项式 S 型轨迹发生器
} OuterLoopController_t;

extern OuterLoopController_t g_outer_ctrl;

/* ==================================================================== */
/* 函数声明区域                                                         */
/* ==================================================================== */

void TMC_Control_Init(void);

typedef enum {
    MOTOR_MODE_NONE = 0,
    MOTOR_MODE_STOP,
    MOTOR_MODE_CURRENT,
    MOTOR_MODE_TORQUE,
    MOTOR_MODE_VELOCITY,
    MOTOR_MODE_POSITION,
    MOTOR_MODE_ZEROING
} MotorControlMode_t;

/* 双阶段弯曲控制状态机 */
typedef enum {
    FINGER_STAGE_BASE = 0,    // 第一阶段：基节弯曲（磁编码器全闭环控制）
    FINGER_STAGE_MID  = 1     // 第二阶段：指中蜷缩（电机脉冲增量闭环控制）
} FingerControlStage_t;

extern volatile FingerControlStage_t g_finger_stage;
extern volatile float g_mid_target_deg;
extern volatile float g_mid_actual_deg;
extern volatile int32_t g_motor_stage2_zero;
extern volatile float g_base_lock_deg;

void TMC_Set_Motor_Cmd(MotorControlMode_t mode, float target_val);
void TMC_Set_DualStage_Target(float base_deg, float mid_deg);
void TMC_Motor_Execute_1ms(void);
void TMC_Get_Motor_State(int32_t *pos, int32_t *vel, int32_t *tqe);

void TMC_OuterLoop_Init(void);
void TMC_OuterLoop_Plan(float current_joint_deg, float target_joint_deg);
void TMC_OuterLoop_Process(float actual_joint_deg, uint32_t current_tick);
void TMC_OuterLoop_SetEnable(bool enable);
void TMC_OuterLoop_SetMode(OuterLoopMode_t mode);

void TMC_Test_Direct_Run(float speed_rpm);
void TMC_Test_Direct_Stop(void);
void TMC_Test_Direct_Position(float target_angle_deg);

#endif /* TMC_CONTRL_H_ */
