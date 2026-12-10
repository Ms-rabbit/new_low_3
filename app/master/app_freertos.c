/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    app_freertos.c
  * @brief   主控板（low_master）FreeRTOS 多任务调度入口（Layer 3）
  * @details 任务架构与职责：
  *          - USB 通信与协议解析任务：收发上位机 CustomHID 帧，分发控制/参数/OTA 指令；
  *          - 运动规划与 CAN 下发任务（10ms 周期）：执行导纳柔顺控制、软限位保护并广播 5 轴指令；
  *          - 状态监控与热管理任务：轮询关节掉线/故障码，通过 MasterApp_Bridge 驱动风扇与 RGB 灯；
  *          - OTA 网关任务：处理主控自身 Bank2 升级与 5 个手指板 CAN 串行透传升级。
  * @note    用法说明：由 app/master/main.c 在初始化外设后调用 MX_FREERTOS_Init() 创建任务。
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "protocol.h"
#include "usbd_custom_hid_if.h"
#include "admittance.h"
#include "flash_storage.h"
#include "master_app_bridge.h"
#include "can_app.h"
#include "sensor_conversion.h"
#include "ota_master_gw.h"
#include <math.h>
#include <stdlib.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
// 全局反馈状态，CAN接收任务负责更新它，其它任务可以读取它
Fb_Snapshot_t g_sys_feedback;

// 5 关节独立使能状态 (0: 失能卸力, 1: 伺服使能)
volatile uint8_t g_joint_enable[5] = {0, 0, 0, 0, 0};

// ==========================================
// Protection Logic States
// ==========================================
typedef enum {
    PROTECT_NONE = 0,
    PROTECT_STALL,       // 电机堵转 / 过载: 单轴电流持续高于阈值 -> 逐级降低 PWM 功率，超限切断动力 -> 红灯闪烁
    PROTECT_OVERHEAT,    // 腔体过热: 温度＞65℃ -> 整机动力锁死，降温后方可复位 -> 红灯常亮
    PROTECT_OVERLIMIT,   // 行程超限: 霍尔上限开关触发 -> 电机反向回缩限位区间 -> 黄灯闪烁
    PROTECT_COMM_LOSS,   // 通信中断: 1s 未接收到上位机指令 -> 手指缓慢张开，退回安全待机位 -> 黄灯常亮
    PROTECT_VOLTAGE      // 电源电压异常: 供电电压偏离额定区间 -> 整机硬件断电保护 -> 红灯快速闪烁
} System_Protect_State_t;

volatile System_Protect_State_t g_protect_state = PROTECT_NONE;
extern uint32_t g_last_host_cmd_tick;

// 模拟外部供电电压，需要替换为真实的 ADC 读取或从 CAN 接收
volatile float g_SysVoltage = 24.0f; 
#define SYS_VOLTAGE_MIN 20.0f
#define SYS_VOLTAGE_MAX 28.0f

#define TEMP_THRESHOLD 65
#define TEMP_RESET_THRESHOLD 60

// ==========================================
// 关节负载力矩、堵转与外力干涉保护参数
// ==========================================
// 各关节独立阈值 (mA):
// 关节 0 (Bend 1): 硬件限幅 1187mA -> 降力 900mA, 堵转 1050mA, 恢复 550mA
// 关节 1 (Bend 2): 硬件限幅  900mA (过流能力更弱) -> 降力 820mA, 堵转 860mA, 恢复 480mA
// 关节 2 (Bend 3): 硬件限幅 1187mA -> 降力 900mA, 堵转 1050mA, 恢复 550mA
// 关节 3 (Wave 4): 直流侧摆电机     -> 降力 450mA, 堵转 650mA, 恢复 250mA
// 关节 4 (Wave 5): 直流侧摆电机     -> 降力 450mA, 堵转 650mA, 恢复 250mA
static const int32_t JOINT_CURRENT_DERATE_THRES[5]  = { 900, 1150, 900, 450, 450 };
static const int32_t JOINT_CURRENT_STALL_THRES[5]   = { 1050, 1050, 1050, 650, 650 };
static const int32_t JOINT_CURRENT_RECOVER_THRES[5] = { 550, 550, 550, 250, 250 };

#define DERATE_DURATION_MS              150   // 弯曲电机持续 150ms 触发一级顺应降力 (避开快速起步 80~100ms 动态加速峰值，避免误判)
#define OVERCURRENT_DURATION_MS         400   // 弯曲电机持续 400ms 触发二级死卡停机保护

// 侧摆电机 (J4~J5 微型减速直流电机，转速与目标偏差估算，放宽阈值避免水管/水泵牵拉误触降力)
#define WAVE_DERATE_DURATION_MS         3500  // 侧摆电机持续受阻 3500ms 触发顺应降力保持
#define WAVE_OVERCURRENT_DURATION_MS    6000  // 侧摆电机持续受阻 6000ms 触发严重堵转停机保护
#define WAVE_STALL_POS_ERR_DEG          12.0f // 侧摆堵转位置误差阈值 (度，需大于水管牵拉常规滞后)
#define WAVE_STALL_RPM_THRESH           20.0f // 侧摆堵转转速上限 (RPM)

uint32_t over_current_start[5] = {0};
uint32_t derate_start[5] = {0};
uint32_t derate_recover_start[5] = {0};
volatile uint8_t g_joint_derated[5] = {0};       // 0: 正常刚度伺服, 1: 自动顺应降力保持
static uint8_t s_derate_by_force[3] = {0};      // 1: 当前降力锁存由应变片力超限触发 (用于模式切换/故障屏蔽释放及报错管理)
static float s_derate_latched_pos[5] = {0.0f};  // 降力触发时静态锁存的物理接触角度
static int8_t s_derate_dir[5] = {0};

static inline uint8_t Is_JointFaultOverridden(uint8_t joint_idx)
{
    if ((g_fault_override_mask & 0x80U) == 0U) {
        return 0U;
    }
    uint8_t jmask = (uint8_t)(g_fault_override_mask & 0x1FU);
    return (jmask == 0U || (jmask & (1U << joint_idx)) != 0U) ? 1U : 0U;
}
static int16_t s_wave_zero_offset[2] = {0, 0};            // 受阻运动方向: +1(正向推进受阻), -1(负向推进受阻)
static uint32_t s_zero_calib_blind_tick = 0;              // 标零防抖盲区时间戳 (ms)，避免标零瞬间误判堵转
static float    g_wave_cmd_sent_deg[2] = {0.0f, 0.0f};    // 侧摆实际已下发目标角度 (限幅后，防止超限未下发误判堵转)
static uint32_t s_stall_fault_tick[5] = {0};              // 各关节堵转故障触发时间戳 (用于恢复冷却检测)
static uint32_t s_stall_recover_start[5] = {0};           // 各关节堵转恢复稳定计时
static volatile uint8_t s_wave_stall_reset_req = 0;       // 人工复位/清错时同步重置侧摆堵转计时基准

// ==========================================
// ST-Link 实时调试专用的变量
// ==========================================
volatile uint8_t  dbg_node_id = 2;         // 目标控制的电机 ID (1~5)
volatile float    dbg_target_torque = 0.0f;// 目标力矩 (mA)
volatile float    dbg_target_velocity = 0.0f;// 目标速度 (dps 或 rad/s，视电机协议而定)
volatile float    dbg_target_position = 0.0f;// 目标位置
volatile uint8_t  dbg_pos_trigger = 0;     // 触发一次位置控制 (置1触发，不需要目标时间/倒计时)
volatile uint32_t dbg_run_timer = 0;       // 运行倒计时 (ms)，用于速度和力矩控制
/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .priority = (osPriority_t) osPriorityNormal,
  .stack_size = 512 * 4
};
/* Definitions for myCANRouterTask */
osThreadId_t myCANRouterTaskHandle;
const osThreadAttr_t myCANRouterTask_attributes = {
  .name = "myCANRouterTask",
  .priority = (osPriority_t) osPriorityRealtime,
  .stack_size = 512 * 4
};
/* Definitions for myMotionPlanTas */
osThreadId_t myMotionPlanTasHandle;
const osThreadAttr_t myMotionPlanTas_attributes = {
  .name = "myMotionPlanTas",
  .priority = (osPriority_t) osPriorityHigh,
  .stack_size = 512 * 4
};
/* Definitions for myPumpControlTa */
osThreadId_t myPumpControlTaHandle;
const osThreadAttr_t myPumpControlTa_attributes = {
  .name = "myPumpControlTa",
  .priority = (osPriority_t) osPriorityNormal,
  .stack_size = 256 * 4
};
/* Definitions for myRGBTask */
osThreadId_t myRGBTaskHandle;
const osThreadAttr_t myRGBTask_attributes = {
  .name = "myRGBTask",
  .priority = (osPriority_t) osPriorityLow,
  .stack_size = 256 * 4
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
void StartCANRouterTask(void *argument);
void StartMotionPlanTask(void *argument);
void StartPumpControlTask(void *argument);
void StartRGBTasksk05(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  FlashStorage_Init();
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of myCANRouterTask */
  myCANRouterTaskHandle = osThreadNew(StartCANRouterTask, NULL, &myCANRouterTask_attributes);

  /* creation of myMotionPlanTas */
  myMotionPlanTasHandle = osThreadNew(StartMotionPlanTask, NULL, &myMotionPlanTas_attributes);

  /* creation of myPumpControlTa */
  myPumpControlTaHandle = osThreadNew(StartPumpControlTask, NULL, &myPumpControlTa_attributes);

  /* creation of myRGBTask */
  myRGBTaskHandle = osThreadNew(StartRGBTasksk05, NULL, &myRGBTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  (void)argument;
  /* USB 外设已在 main() 启动 RTOS 调度器前完成初始化，严禁在任务内重复初始化硬件 */
  /* USER CODE BEGIN StartDefaultTask */
  Ota_MasterInitAndConfirm();
  /* Infinite loop */
  for(;;)
  {
    Ota_MasterPoll();
    osDelay(1);
  }
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_StartCANRouterTask */
/**
* @brief Function implementing the myCANRouterTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartCANRouterTask */
void StartCANRouterTask(void *argument)
{
  /* USER CODE BEGIN StartCANRouterTask */
  (void)argument;
  // 1. 初始化协议缓冲区与反馈数据，并绑定底层 USB CustomHID 逻辑总线
  Protocol_Init();
  Protocol_BindUsbBus(BspMaster_GetUsbHidBus());
  SensorConv_Init();
  g_sys_feedback.sys_state = 0x00; // 默认停机
  g_sys_feedback.err_code = 0;

  /* Infinite loop */
  for(;;)
  {
    if (Ota_MasterIsBusy()) {
        osDelay(10);
        continue;
    }
    uint32_t current_tick = HAL_GetTick();

    // 2. 巡检 5 路霍尔与 3 路弯曲指应变片状态 (满足 FRSAF004 / FRSAF005 / BR-GL-063 / BR-GL-065)
    uint8_t hall_fault_mask = FaultError_CheckHallSensors(current_tick);
    /* FRSAF004 霍尔传感器故障检测：停止对应关节输出，上报霍尔异常故障码 */
    for (int i = 0; i < 5; i++) {
        if ((hall_fault_mask & (1 << i)) != 0 || g_FaultErrMgr.fault_cat_sensor.hall_data_valid[i] == 0) {
            if (g_joint_enable[i]) {
                g_joint_enable[i] = 0; /* 停止对应故障关节输出 */
                if (i < 3) {
                    CAN_Send_BendMotor_Stop(i + 1);
                } else {
                    CAN_Send_Motor_Ctrl(i + 1, 0, 0, 0);
                }
            }
        }
    }

    uint8_t strain_fault_mask = FaultError_CheckStrainSensors(current_tick);
    /* FRSAF005 应变片传感故障检测：可配置停止力控模式并上报故障码 */
    if (g_strain_fault_policy == STRAIN_FAULT_POLICY_STOP_FORCE) {
        for (int i = 0; i < 3; i++) {
            if ((strain_fault_mask & (1 << i)) != 0 || g_FaultErrMgr.fault_cat_sensor.strain_data_valid[i] == 0) {
                if (g_joint_derated[i]) {
                    g_joint_derated[i] = 0; /* 退出力控自动降力/力饱和 */
                    s_derate_dir[i] = 0;
                }
                g_joint_force_cfg[i].contact_state = 0;
                g_joint_force_cfg[i].current_force_N = 0.0f;
            }
        }
    }

    /* FRSAF006 散热系统故障监测：检测风扇工作状态、识别水冷回路异常，散热部件异常时限制电机最大输出力矩 */
    uint16_t max_module_temp = g_sys_feedback.temp[0];
    for (int k = 1; k < 5; k++) {
        if (g_sys_feedback.temp[k] > max_module_temp) max_module_temp = g_sys_feedback.temp[k];
    }
    FaultError_CheckCoolingSystem(current_tick, g_sys_feedback.pump_state, max_module_temp);

    // 3. 从外设获取真实的反馈状态 (大 MCU 统一换算模块集成)
    for (int i = 0; i < 3; i++) {
        // [电机控制角度] 基于 KTH7823 磁编码换算关节物理实际角度 (对齐下位机全闭环，支持开机姿态无缝自锁与到位判定)
        float real_angle = 0.0f;
        if (g_BendNodes[i].LastUpdateTick != 0U) {
            real_angle = SensorConv_BendKth7823ToDeg(g_BendNodes[i].Angle, (uint8_t)i);
        }
        g_sys_feedback.cur_p[i] = (int16_t)(real_angle * 100.0f);
        
        // 提取 TMC6460 力矩电流 Iq 并转换为实际物理电流 mA RMS
        g_sys_feedback.cur_i[i] = SensorConv_BendTorqueToCurrentMa(g_BendNodes[i].MotorTqe);
        
        // 弯曲温度与应变片采样
        g_sys_feedback.temp[i] = (uint16_t)SensorConv_NtcAdcToDegC01(g_BendNodes[i].Temperature, (uint8_t)i);
        g_sys_feedback.raw_temp[i] = g_BendNodes[i].Temperature; // 保存弯曲指 12 位裸 ADC 原始码
        g_sys_feedback.strain1[i] = g_BendNodes[i].Strain1;
        g_sys_feedback.strain2[i] = g_BendNodes[i].Strain2;
        g_sys_feedback.stage[i] = g_BendNodes[i].Stage;
        g_sys_feedback.cur_mid_p[i] = (int16_t)(g_BendNodes[i].MidAngle * 100.0f);

        // [手指观测磁编码] 严格区分：存储 KTH7823 芯片磁编码原始16位计数值 (0~65535)，供上位机第二页芯片磁编码观测使用！
        g_sys_feedback.mag_raw[i] = g_BendNodes[i].Angle;

        // 科研调试原始数据缓存
        g_sys_feedback.motor_pos[i] = g_BendNodes[i].MotorPos;
        g_sys_feedback.motor_tqe[i] = (int16_t)(g_BendNodes[i].MotorTqe >> 16);

        /* FR-FC-007: 微力精密感知与受力工程值换算 (含单通道损坏隔离与去皮) */
        float force_val = 0.0f;
        if (g_FaultErrMgr.fault_cat_sensor.strain_data_valid[i] != 0U) {
            uint8_t sr = g_FaultErrMgr.fault_cat_sensor.strain_sub_reason[i];
            int16_t s1_eff = ((sr & 0x05U) != 0U) ? 0 : (int16_t)g_BendNodes[i].Strain1;
            int16_t s2_eff = (((sr >> 4U) & 0x05U) != 0U) ? 0 : (int16_t)g_BendNodes[i].Strain2;
            force_val = SensorConv_StrainToForceN(s1_eff, s2_eff, (uint8_t)i);
        }
        g_joint_force_cfg[i].current_force_N = force_val;

        /* 触觉微力接触识别 (以 0.50N 为基准，采用 0.05N 窄带迟滞) */
        float release_th = g_joint_force_cfg[i].sensitivity_N - 0.05f;
        if (release_th < g_joint_force_cfg[i].sensitivity_N * 0.85f) {
            release_th = g_joint_force_cfg[i].sensitivity_N * 0.85f;
        }
        if (force_val >= g_joint_force_cfg[i].sensitivity_N) {
            g_joint_force_cfg[i].contact_state = 1; /* 触发微力接触 (>=0.50N) */
        } else if (force_val < release_th) {
            g_joint_force_cfg[i].contact_state = 0; /* 释放接触 (<0.45N) */
        }
    }
    for (int i = 0; i < 2; i++) {
        // [侧摆霍尔滤波] 通过统一滤波函数 SensorConv_WaveHallToDeg001 补齐侧摆手指滤波平滑功能
        // [侧摆霍尔滤波] 侧摆小板 Flash 已固化零点偏置并上报相对角度(0.01°)，主控直读不再重复扣除偏置
        int16_t rel_wave_angle = g_WaveNodes[i].Angle;
        int16_t filtered_angle = SensorConv_WaveHallToDeg001(rel_wave_angle, (uint8_t)i);
        g_sys_feedback.cur_p[3+i]   = filtered_angle; 
        g_sys_feedback.mag_raw[3+i] = (uint16_t)filtered_angle;

        // 动态估算侧摆电机等效负载电流 (mA)
        Cmd_Snapshot_t cmd_tmp;
        Protocol_GetCmd(&cmd_tmp);
        float target_ang = (float)cmd_tmp.target_val[3+i] / 100.0f;
        float actual_ang = (float)filtered_angle / 100.0f;
        g_sys_feedback.cur_i[3+i] = SensorConv_WaveEstimateCurrentMa(target_ang, actual_ang, g_WaveNodes[i].RPM, g_joint_enable[3+i]);
        
        // [侧摆温度换算] 侧摆小 MCU 采集的 12 位裸 ADC 统一在大 MCU 换算为物理摄氏度 (0.1°C)
        g_sys_feedback.temp[3+i] = (uint16_t)SensorConv_NtcAdcToDegC01(g_WaveNodes[i].Temperature, (uint8_t)(3 + i));

        // 侧摆原始 NTC ADC 读数存入 wave_raw_temp 与 raw_temp 供科研调试包上报
        g_sys_feedback.wave_raw_temp[i] = g_WaveNodes[i].Temperature;
        g_sys_feedback.raw_temp[3+i]    = g_WaveNodes[i].Temperature;
    }
    
    // 主控状态 (先给默认值，如果后续有专门任务更新可被覆盖)
    g_sys_feedback.rgb_state = 0;
    g_sys_feedback.pump_state = 0;

    // 4. 安全处理机制 (故障码与错误码分级检测及链路汇总)
    if (g_target_out_of_range_err) {
        FaultError_ReportError(ERR_JOINT_OUT_LIMIT, 0U, 0U);
        FaultError_ReportFault(FAULT_JOINT_POS_OVERLIMIT, 0U, 0U);
    }
    if (g_estop_active) {
        FaultError_ReportError(ERR_HW_EMERGENCY_STOP, 0U, 0U);
    }

    // 保护优先级检测 (高优先级优先响应)
    System_Protect_State_t new_state = PROTECT_NONE;

    // (5) 母线/电源电压异常: 供电电压偏离额定区间 [BR-GL-072: 0x0304 / 3.12: 0x0802]
    if (g_SysVoltage < SYS_VOLTAGE_MIN || g_SysVoltage > SYS_VOLTAGE_MAX) {
        new_state = PROTECT_VOLTAGE;
        FaultError_ReportFault(FAULT_BUS_VOLTAGE_ABNORMAL, 0U, 1U);
        FaultError_ReportError(ERR_ESD_SURGE_DETECT, 0U, 0U);
    } else {
        /* BR-GL-072: 电压回归正常范围自动清除 */
        FaultError_AutoClearIfRecovered(ERR_ESD_SURGE_DETECT, FAULT_BUS_VOLTAGE_ABNORMAL, 0U);
    }

    // (4) 通信超时检测: 仅在有关节处于使能/运行状态时生效；全关节待机失能/泄力态下不触发超时，避免误报警
    uint8_t any_joint_active = 0;
    for (int i = 0; i < 5; i++) {
        if (g_joint_enable[i]) {
            any_joint_active = 1;
            break;
        }
    }

    /* FRSAF007 通信异常安全保护：通信超时判定阈值可配置 (默认 1000ms) */
    if (any_joint_active && (current_tick - g_last_host_cmd_tick > g_comm_timeout_limit_ms)) {
        if (new_state == PROTECT_NONE) {
            new_state = PROTECT_COMM_LOSS;
        }
        g_FaultErrMgr.fault_cat_comm.comm_stable_start_tick = 0U;
        FaultError_ReportFault(FAULT_CAN_COMM_TIMEOUT, 0U, 0U);
        FaultError_ReportError(ERR_CMD_TIMEOUT, 0U, 0U);
    } else {
        /* 收到上位机指令后或处于待机失能态时，自动清除通信超时故障状态 */
        if (g_FaultErrMgr.fault_cat_comm.can_comm_timeout != 0U ||
            g_FaultErrMgr.err_cat_comm.cmd_timeout != 0U) {
            FaultError_AutoClearIfRecovered(ERR_CMD_TIMEOUT, FAULT_CAN_COMM_TIMEOUT, 0U);
            g_FaultErrMgr.fault_cat_comm.comm_stable_start_tick = 0U;
        }
    }

    // (2) 电机温度三级保护 [BR-GL-069: ≥110℃预警, BR-GL-070: ≥120℃降额, BR-GL-071: ≥130℃切断]
    {
        uint8_t is_overheat = 0;
        uint8_t all_cool = 1;
        // 临时屏蔽温度保护，避免因为下位机发送的温度值异常导致误报
        // for (int i = 0; i < 3; i++) {
        //     uint16_t t = g_BendNodes[i].Temperature;
        //     if (t >= 130) { is_overheat = 1; FaultError_ReportFault(FAULT_MOTOR_TEMP_CUTOFF, i + 1, 1U); FaultError_ReportError(ERR_MOTOR_TEMP_OVER, i + 1, 1U); }
        //     else if (t >= 120) { FaultError_ReportFault(FAULT_MOTOR_TEMP_DERATE, i + 1, 1U); }
        //     else if (t >= 110) { FaultError_ReportFault(FAULT_MOTOR_TEMP_WARN, i + 1, 1U); FaultError_ReportError(ERR_MOTOR_TEMP_WARN, i + 1, 1U); }
        //     else if (t < 105)  { FaultError_AutoClearIfRecovered(ERR_MOTOR_TEMP_WARN, FAULT_MOTOR_TEMP_WARN, i + 1); }
        //     if (t >= TEMP_RESET_THRESHOLD) all_cool = 0;
        // }

        if (g_protect_state == PROTECT_OVERHEAT) {
            if (!all_cool) new_state = PROTECT_OVERHEAT;
        } else if (is_overheat) {
            new_state = PROTECT_OVERHEAT;
        }

        if (new_state == PROTECT_OVERHEAT) {
            FaultError_ReportFault(FAULT_MOTOR_TEMP_CUTOFF, 0U, 1U);
            FaultError_ReportError(ERR_MOTOR_TEMP_OVER, 0U, 0U);
        }
    }

    // (3) 行程超限与底层驱动芯片故障检测 [BR-GL-073: 0x0401 / 3.12: 0x0102 & 0x0304]
    if (new_state == PROTECT_NONE) {
        for (int i = 0; i < 3; i++) {
            if (g_BendNodes[i].MotorFault & 0x01) {
                new_state = PROTECT_OVERLIMIT;
                FaultError_ReportFault(FAULT_JOINT_POS_OVERLIMIT, (uint8_t)(i + 1), 1U);
                FaultError_ReportError(ERR_JOINT_OUT_LIMIT, (uint8_t)(i + 1), 0U);
                break;
            }
            /* Bit 1 为霍尔传感器故障 (已在上方 FaultError_CheckHallSensors 处理)，其余高位 Bit2~7 为驱动芯片故障 */
            if (g_BendNodes[i].MotorFault & 0xFC) {
                new_state = PROTECT_STALL;
                FaultError_ReportError(ERR_MOTOR_DRIVER_FAULT, (uint8_t)(i + 1), 1U);
                break;
            }
        }
    }

    // (1) 实时关节负载力矩监测与堵转、过载、外力强行干涉分级保护 [BR-GL-074: 0x0402 / 3.12: 0x0301]
    if (new_state == PROTECT_NONE || new_state == PROTECT_OVERLIMIT) {
        uint8_t is_stall = 0;
        Cmd_Snapshot_t cmd_chk;
        Protocol_GetCmd(&cmd_chk);

        // --- 1. 弯曲关节 (J1~J3) 监测与保护 ---
        for (int i = 0; i < 3; i++) {
            // 堵转/过流恢复自检：即使该关节已保护停机，只要冷却 >=1s 且电流回落正常、无驱动芯片故障并稳定 800ms，自动清除锁死放行行动
            uint8_t bend_stall_active = ((g_FaultErrMgr.fault_cat_motion.motor_stall_overload & (1U << i)) != 0U) ||
                                        (g_BendNodes[i].LatestFaultCode == FAULT_MOTOR_STALL_OVERLOAD);
            if (bend_stall_active) {
                if (s_stall_fault_tick[i] == 0U) {
                    s_stall_fault_tick[i] = current_tick;
                }
                int32_t chk_ma = abs((int32_t)g_sys_feedback.cur_i[i]);
                if ((current_tick - s_stall_fault_tick[i] >= 1000U) &&
                    (chk_ma < JOINT_CURRENT_RECOVER_THRES[i]) &&
                    ((g_BendNodes[i].MotorFault & 0xFCU) == 0U)) {
                    if (s_stall_recover_start[i] == 0U) {
                        s_stall_recover_start[i] = current_tick;
                    } else if (current_tick - s_stall_recover_start[i] >= 800U) {
                        g_BendNodes[i].LatestFaultCode = FAULT_CODE_NONE;
                        g_BendNodes[i].LatestErrorCode = ERR_OK;
                        over_current_start[i] = 0U;
                        s_stall_fault_tick[i] = 0U;
                        s_stall_recover_start[i] = 0U;
                        FaultError_AutoClearIfRecovered(ERR_MOTOR_OVER_CURRENT, FAULT_MOTOR_STALL_OVERLOAD, (uint8_t)(i + 1));
                    }
                } else {
                    s_stall_recover_start[i] = 0U;
                }
            } else {
                s_stall_fault_tick[i] = 0U;
                s_stall_recover_start[i] = 0U;
            }

            if (!g_joint_enable[i]) {
                over_current_start[i] = 0;
                derate_start[i] = 0;
                derate_recover_start[i] = 0;
                g_joint_derated[i] = 0;
                if (s_derate_by_force[i]) {
                    s_derate_by_force[i] = 0;
                    FaultError_AutoClearIfRecovered(ERR_FORCE_LIMIT_LATCH, 0U, (uint8_t)(i + 1));
                }
                s_derate_dir[i] = 0;
                continue;
            }
            int32_t current_ma = abs((int32_t)g_sys_feedback.cur_i[i]);
            float target_ang = (float)cmd_chk.target_val[i] / 100.0f;
            float actual_ang = (float)g_sys_feedback.cur_p[i] / 100.0f;
            float cmd_ang = g_bend_cmd_sent_deg[i];
            float pos_err = fabsf(cmd_ang - actual_ang);

            // 电机速度停滞判断 (TMC6460 MotorVel 单位约 10078 脉冲/RPM, 40000 对应 ~4 RPM 电机轴转速)
            int32_t vel_raw = g_BendNodes[i].MotorVel;
            if (vel_raw < 0) vel_raw = -vel_raw;
            uint8_t is_speed_stalled = (vel_raw < 40000) ? 1 : 0;

            // 一级顺应降力与力控限幅 (FR-FC-006):
            // 条件 A: 电流达到关节专属降力阈值且存在位置跟踪差 (>=3.8°) (硬堵转/强干涉，全模式生效)
            // 条件 B: 仅在柔顺/力控模式 (CTRL_MODE_COMPLIANT) 且未开启故障屏蔽时，应变片超限才触发力控锁存
            float cur_force = g_joint_force_cfg[i].current_force_N;
            uint8_t force_protect_active = (cmd_chk.ctrl_mode == CTRL_MODE_COMPLIANT && !Is_JointFaultOverridden((uint8_t)i)) ? 1U : 0U;
            uint8_t force_limit_hit = (force_protect_active && (cur_force >= g_joint_force_cfg[i].max_force_N)) ? 1U : 0U;

            // 若切回位置模式或开启故障屏蔽，立即解除此前由应变片力超限触发的锁存并清除告警
            if (!force_protect_active && s_derate_by_force[i]) {
                g_joint_derated[i] = 0;
                s_derate_by_force[i] = 0;
                s_derate_dir[i] = 0;
                derate_start[i] = 0;
                derate_recover_start[i] = 0;
                FaultError_AutoClearIfRecovered(ERR_FORCE_LIMIT_LATCH, 0U, (uint8_t)(i + 1));
            }

            /* FRSAF006 限制电机最大输出力矩：散热异常时降额阈值自动下调 40%~50% */
            int32_t derate_th = JOINT_CURRENT_DERATE_THRES[i];
            int32_t stall_th  = JOINT_CURRENT_STALL_THRES[i];
            if (g_cooling_derate_active || g_FaultErrMgr.power_derate_active) {
                derate_th = derate_th * 6 / 10;
                stall_th  = stall_th * 6 / 10;
            }
            uint8_t in_stage2_zone = (i < 3 && target_ang < -40.0f && actual_ang <= -35.0f);
            if (in_stage2_zone || !((current_ma >= derate_th && pos_err >= 3.8f && is_speed_stalled) || force_limit_hit)) {
                derate_start[i] = 0;
            } else {
                if (derate_start[i] == 0) {
                    derate_start[i] = current_tick;
                } else if (current_tick - derate_start[i] > DERATE_DURATION_MS) {
                    if (!g_joint_derated[i]) {
                        g_joint_derated[i] = 1; // 触发自动降力/力控锁存
                        s_derate_by_force[i] = force_limit_hit;
                        s_derate_latched_pos[i] = actual_ang; // 静态锁存物理接触角度
                        s_derate_dir[i] = (target_ang >= actual_ang) ? 1 : -1;
                        if (force_limit_hit) {
                            /* 上报力控超限锁存告警 (0x0407 WARN)，让上位机明确感知手指进入力锁存状态 */
                            FaultError_ReportError(ERR_FORCE_LIMIT_LATCH, (uint8_t)(i + 1), 0U);
                        }
                    }
                }
            }

            // 退出降力判断
            if (g_joint_derated[i]) {
                // (1) 上位机主动下发反向退回指令 -> 立即退出降力，顺畅脱困
                uint8_t user_retreated = 0;
                if (s_derate_dir[i] > 0 && target_ang <= s_derate_latched_pos[i] - 0.3f) user_retreated = 1;
                if (s_derate_dir[i] < 0 && target_ang >= s_derate_latched_pos[i] + 0.3f) user_retreated = 1;

                if (user_retreated) {
                    g_joint_derated[i] = 0;
                    if (s_derate_by_force[i]) {
                        s_derate_by_force[i] = 0;
                        FaultError_AutoClearIfRecovered(ERR_FORCE_LIMIT_LATCH, 0U, (uint8_t)(i + 1));
                    }
                    s_derate_dir[i] = 0;
                    derate_start[i] = 0;
                    derate_recover_start[i] = 0;
                    g_force_saturated_flag = 0;
                } else if (current_ma < JOINT_CURRENT_RECOVER_THRES[i] &&
                           (!force_protect_active || cur_force < g_joint_force_cfg[i].max_force_N * 0.85f)) {
                    // (2) 外部干涉撤除且电流和平稳力值均偏低 (>300ms) -> 滞后平稳退出降力，消除往复振荡
                    if (derate_recover_start[i] == 0) {
                        derate_recover_start[i] = current_tick;
                    } else if (current_tick - derate_recover_start[i] > 300) {
                        g_joint_derated[i] = 0;
                        if (s_derate_by_force[i]) {
                            s_derate_by_force[i] = 0;
                            FaultError_AutoClearIfRecovered(ERR_FORCE_LIMIT_LATCH, 0U, (uint8_t)(i + 1));
                        }
                        s_derate_dir[i] = 0;
                        derate_start[i] = 0;
                        derate_recover_start[i] = 0;
                        g_force_saturated_flag = 0;
                    }
                } else {
                    derate_recover_start[i] = 0;
                }
            } else {
                derate_recover_start[i] = 0;
            }

            // 二级严重堵转/超负荷切断: 电流持续超过 STALL 阈值 (电机2为 860mA, 电机1/3为 1050mA) 且电机停滞死卡
            // 单轴隔离切断：仅失能堵转关节本身，不连坐锁死其余健康关节，恢复后自动放行
            if (current_ma >= stall_th && pos_err >= 3.8f && is_speed_stalled) {
                if (over_current_start[i] == 0) {
                    over_current_start[i] = current_tick;
                } else if (current_tick - over_current_start[i] > OVERCURRENT_DURATION_MS) {
                    g_joint_enable[i] = 0;
                    over_current_start[i] = 0;
                    s_stall_fault_tick[i] = current_tick;
                    s_stall_recover_start[i] = 0U;
                    FaultError_ReportFault(FAULT_MOTOR_STALL_OVERLOAD, (uint8_t)(i + 1), 1U);
                    FaultError_ReportError(ERR_MOTOR_OVER_CURRENT, (uint8_t)(i + 1), 1U);
                }
            } else {
                over_current_start[i] = 0;
            }

            // 下位机主动上报堵转故障码 (0x0402) -> 单轴隔离停机
            if (g_BendNodes[i].LatestFaultCode == FAULT_MOTOR_STALL_OVERLOAD) {
                g_joint_enable[i] = 0;
                if (s_stall_fault_tick[i] == 0U) {
                    s_stall_fault_tick[i] = current_tick;
                }
            }
        }

        // 动态判定 3 指弯曲关节力控饱和状态 (仅在柔顺模式、关节已使能且未开启故障屏蔽时置位)
        uint8_t any_saturated = 0;
        for (int k = 0; k < 3; k++) {
            if (g_joint_enable[k] &&
                (cmd_chk.ctrl_mode == CTRL_MODE_COMPLIANT) &&
                !Is_JointFaultOverridden((uint8_t)k) &&
                (g_joint_force_cfg[k].current_force_N >= g_joint_force_cfg[k].max_force_N)) {
                any_saturated = 1;
                break;
            }
        }
        g_force_saturated_flag = any_saturated;

        // --- 2. 侧摆关节 (J4~J5) 监测与保护 ---
        static float s_last_wave_actual_ang[2] = {0.0f, 0.0f};
        static uint32_t s_last_wave_progress_tick[2] = {0, 0};
        static float s_last_wave_target_ang[2] = {0.0f, 0.0f};
        if (s_wave_stall_reset_req) {
            s_wave_stall_reset_req = 0;
            for (int k = 0; k < 2; k++) {
                float cur_a = (float)g_sys_feedback.cur_p[3 + k] / 100.0f;
                s_last_wave_actual_ang[k] = cur_a;
                s_last_wave_target_ang[k] = cur_a;
                s_last_wave_progress_tick[k] = current_tick;
                s_stall_fault_tick[3 + k] = 0U;
                s_stall_recover_start[3 + k] = 0U;
            }
        }
        for (int i = 0; i < 2; i++) {
            uint8_t j_idx = 3 + i;
            float actual_ang = (float)g_sys_feedback.cur_p[j_idx] / 100.0f;

            // 侧摆堵转/过流恢复自检：触发停机保护并冷却 >=1500ms 后，若当前未再处于受阻状态（已停机卸力或误差回落），自动解除锁死放行行动
            uint8_t wave_stall_active = ((g_FaultErrMgr.fault_cat_motion.motor_stall_overload & (1U << j_idx)) != 0U) ||
                                        (g_WaveNodes[i].LatestFaultCode == FAULT_MOTOR_STALL_OVERLOAD);
            if (wave_stall_active) {
                if (s_stall_fault_tick[j_idx] == 0U) {
                    s_stall_fault_tick[j_idx] = current_tick;
                }
                if (current_tick - s_stall_fault_tick[j_idx] >= 1500U) {
                    float cur_err = fabsf(g_wave_cmd_sent_deg[i] - actual_ang);
                    if (!g_joint_enable[j_idx] || cur_err < WAVE_STALL_POS_ERR_DEG) {
                        g_WaveNodes[i].LatestFaultCode = FAULT_CODE_NONE;
                        g_WaveNodes[i].LatestErrorCode = ERR_OK;
                        over_current_start[j_idx] = 0U;
                        s_stall_fault_tick[j_idx] = 0U;
                        s_stall_recover_start[j_idx] = 0U;
                        s_last_wave_progress_tick[i] = current_tick;
                        s_last_wave_actual_ang[i] = actual_ang;
                        FaultError_AutoClearIfRecovered(ERR_MOTOR_OVER_CURRENT, FAULT_MOTOR_STALL_OVERLOAD, (uint8_t)(j_idx + 1));
                    }
                }
            } else {
                s_stall_fault_tick[j_idx] = 0U;
                s_stall_recover_start[j_idx] = 0U;
            }

            if (!g_joint_enable[j_idx]) {
                over_current_start[j_idx] = 0;
                derate_start[j_idx] = 0;
                derate_recover_start[j_idx] = 0;
                g_joint_derated[j_idx] = 0;
                s_derate_dir[j_idx] = 0;
                s_last_wave_actual_ang[i] = actual_ang;
                s_last_wave_progress_tick[i] = current_tick;
                continue;
            }
            // 使用实际限幅后下发给侧摆电机的目标角度计算误差，避免超限被拒下发却误判堵转
            float target_ang = g_wave_cmd_sent_deg[i];
            float pos_err = fabsf(target_ang - actual_ang);
            float rpm = fabsf(g_WaveNodes[i].RPM);

            // 当目标变动 (>0.5°) 时，重置堵转与进展计时基准，给予充分的机电加速与移动响应窗口
            if (fabsf(target_ang - s_last_wave_target_ang[i]) > 0.5f) {
                s_last_wave_target_ang[i] = target_ang;
                s_last_wave_progress_tick[i] = current_tick;
                s_last_wave_actual_ang[i] = actual_ang;
                over_current_start[j_idx] = 0;
                derate_start[j_idx] = 0;
            }

            // 检测关节是否有实际角位移进展 (若在动说明未卡死)
            if (fabsf(actual_ang - s_last_wave_actual_ang[i]) >= 0.20f) {
                s_last_wave_actual_ang[i] = actual_ang;
                s_last_wave_progress_tick[i] = current_tick;
            }

            // 侧摆真实受阻堵转判据: 误差显著 (>=12.0°)、转速低 (<20RPM) 且在 2000ms 内实际角度毫无进展
            uint8_t wave_is_stalled = ((current_tick - s_zero_calib_blind_tick > 500) &&
                                       (pos_err >= WAVE_STALL_POS_ERR_DEG) &&
                                       (rpm < WAVE_STALL_RPM_THRESH) &&
                                       (current_tick - s_last_wave_progress_tick[i] > 2000));

            // 侧摆一级降力判定: 持续受阻死卡 > 1500ms
            if (wave_is_stalled) {
                if (derate_start[j_idx] == 0) {
                    derate_start[j_idx] = current_tick;
                } else if (current_tick - derate_start[j_idx] > WAVE_DERATE_DURATION_MS) {
                    if (!g_joint_derated[j_idx]) {
                        g_joint_derated[j_idx] = 1;
                        s_derate_latched_pos[j_idx] = actual_ang;
                        s_derate_dir[j_idx] = (target_ang >= actual_ang) ? 1 : -1;
                    }
                }
            } else {
                derate_start[j_idx] = 0;
            }

            // 退出降力判断
            if (g_joint_derated[j_idx]) {
                uint8_t user_retreated = 0;
                if (s_derate_dir[j_idx] > 0 && target_ang <= s_derate_latched_pos[j_idx] - 0.3f) user_retreated = 1;
                if (s_derate_dir[j_idx] < 0 && target_ang >= s_derate_latched_pos[j_idx] + 0.3f) user_retreated = 1;

                if (user_retreated) {
                    g_joint_derated[j_idx] = 0;
                    s_derate_dir[j_idx] = 0;
                    derate_start[j_idx] = 0;
                    derate_recover_start[j_idx] = 0;
                } else if (pos_err <= 1.5f) {
                    if (derate_recover_start[j_idx] == 0) {
                        derate_recover_start[j_idx] = current_tick;
                    } else if (current_tick - derate_recover_start[j_idx] > 300) {
                        g_joint_derated[j_idx] = 0;
                        s_derate_dir[j_idx] = 0;
                        derate_start[j_idx] = 0;
                        derate_recover_start[j_idx] = 0;
                    }
                } else {
                    derate_recover_start[j_idx] = 0;
                }
            } else {
                derate_recover_start[j_idx] = 0;
            }

            // 侧摆二级堵转检测: 持续受阻死卡 > 6000ms，或下位机主动上报堵转 -> 单轴隔离停机，不锁死其余健康关节
            if (wave_is_stalled) {
                if (over_current_start[j_idx] == 0) {
                    over_current_start[j_idx] = current_tick;
                } else if (current_tick - over_current_start[j_idx] > WAVE_OVERCURRENT_DURATION_MS) {
                    g_joint_enable[j_idx] = 0;
                    over_current_start[j_idx] = 0;
                    s_stall_fault_tick[j_idx] = current_tick;
                    s_stall_recover_start[j_idx] = 0U;
                    FaultError_ReportFault(FAULT_MOTOR_STALL_OVERLOAD, (uint8_t)(j_idx + 1), 1U);
                    FaultError_ReportError(ERR_MOTOR_OVER_CURRENT, (uint8_t)(j_idx + 1), 1U);
                }
            } else {
                over_current_start[j_idx] = 0;
            }

            if (g_WaveNodes[i].LatestFaultCode == FAULT_MOTOR_STALL_OVERLOAD) {
                g_joint_enable[j_idx] = 0;
                if (s_stall_fault_tick[j_idx] == 0U) {
                    s_stall_fault_tick[j_idx] = current_tick;
                }
            }
        }

        if (is_stall) {
            new_state = PROTECT_STALL;
        }
    }

    // 更新全局保护状态
    g_protect_state = new_state;

    // 16 位 Bitfield 故障掩码计算 (覆盖全 5 关节过流堵转位)
    uint16_t usb_err = 0;
    if (g_SysVoltage > SYS_VOLTAGE_MAX) usb_err |= USB_ERR_BUS_OVER_VOLTAGE;
    if (g_SysVoltage < SYS_VOLTAGE_MIN) usb_err |= USB_ERR_BUS_UNDER_VOLTAGE;
    for (int i = 0; i < 5; i++) {
        if (over_current_start[i] != 0 && (current_tick - over_current_start[i] > OVERCURRENT_DURATION_MS)) {
            usb_err |= (1 << (2 + i));
        }
    }
    if (g_target_out_of_range_err) usb_err |= USB_ERR_TARGET_OUT_OF_RANGE;
    if (g_estop_active)            usb_err |= USB_ERR_ESTOP_ACTIVE;
    if (g_protect_state == PROTECT_OVERHEAT) usb_err |= USB_ERR_OVER_TEMPERATURE;
    if (g_protect_state == PROTECT_COMM_LOSS && any_joint_active) usb_err |= USB_ERR_USB_TIMEOUT;
    if (g_FaultErrMgr.fault_cat_sensor.strain_open_short != 0 ||
        g_FaultErrMgr.fault_cat_sensor.strain_zero_drift != 0 ||
        g_FaultErrMgr.err_cat_sensor.strain_disconnect != 0 ||
        g_FaultErrMgr.err_cat_sensor.strain_saturate != 0) {
        usb_err |= USB_ERR_STRAIN_FAULT;
    }

    g_sys_feedback.usb_err_code = usb_err;

    // 同步最高优先级全局错误码、故障码、致命等级与通道号到反馈结构体 (IR-12-002 / IR-12-003)
    g_sys_feedback.err_code       = (g_FaultErrMgr.top_error_code != ERR_OK)
                                    ? g_FaultErrMgr.top_error_code
                                    : g_FaultErrMgr.top_fault_code;
    g_sys_feedback.fault_code     = g_FaultErrMgr.top_fault_code;
    g_sys_feedback.fault_level    = g_FaultErrMgr.top_fault_level;
    g_sys_feedback.fault_joint_id = g_FaultErrMgr.top_joint_id;

    // 如果有硬件保护或急停锁止，系统状态置为 0xFF
    if (g_estop_active ||
        (g_FaultErrMgr.active_count > 0 && g_FaultErrMgr.top_fault_level >= FAULT_LEVEL_FATAL) ||
        (g_protect_state != PROTECT_NONE && g_protect_state != PROTECT_OVERLIMIT && g_protect_state != PROTECT_COMM_LOSS)) {
        /* 若开启了故障码屏蔽调试模式，反馈置为 0x01 运行态放行测试 (消除使能死锁，单关节直接使能) */
        if (g_fault_override_mask & 0x80U) {
            g_sys_feedback.sys_state = 0x01;
        } else {
            g_sys_feedback.sys_state = 0xFF;
        }
    }

    // 4. 将打包好的状态写入协议层，USB 会在后台自动回传上位机
    Protocol_UpdateFeedback(&g_sys_feedback);

    // 后台低频自动补齐 1~5 节点的版本、UID 与磁编码 Flash 零偏缓存 (仅对未就绪节点每 100ms 查 1 次)
    static uint8_t s_poll_node = 1;
    static uint32_t s_last_version_poll_tick = 0;
    if (current_tick - s_last_version_poll_tick >= 100U) {
        s_last_version_poll_tick = current_tick;
        for (uint8_t k = 0; k < 5U; k++) {
            uint8_t n = (uint8_t)(((s_poll_node - 1U + k) % 5U) + 1U);
            if (!g_node_version_table[n].valid) {
                CAN_SendVersionQuery(n);
                s_poll_node = (uint8_t)((n % 5U) + 1U);
                break;
            }
        }
    }

    osDelay(5); // 较高频的轮询或等待队列
  }
  /* USER CODE END StartCANRouterTask */
}

/* USER CODE BEGIN Header_StartMotionPlanTask */
/**
* @brief Function implementing the myMotionPlanTas thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartMotionPlanTask */
void StartMotionPlanTask(void *argument)
{
  /* USER CODE BEGIN StartMotionPlanTask */
  (void)argument;
  Cmd_Snapshot_t cmd;
  static uint8_t s_estop_prev_active = 0;
  static uint8_t s_comm_hold_inited = 0;
  static float s_estop_hold_pos[5] = {0.0f};
  static uint32_t s_last_estop_send_tick = 0;
  static float s_last_sent_bend[3] = {-9999.0f, -9999.0f, -9999.0f};
  static float s_last_sent_wave[2] = {-9999.0f, -9999.0f};
  static uint32_t s_last_bend_tick[3] = {0, 0, 0};
  static uint32_t s_last_wave_tick[2] = {0, 0};
  static uint32_t s_last_adm_tick[3] = {0, 0, 0};

  /* Infinite loop */
  for(;;)
  {
      if (Ota_MasterIsBusy()) {
          osDelay(5);
          continue;
      }
      Protocol_GetCmd(&cmd);
      uint32_t current_tick = osKernelGetTickCount();

      // ==========================================
      // 处理 USB 下发的应变片 100 次采样去皮基准标定指令
      // ==========================================
      if (g_strain_tare_trigger) {
          uint8_t tare_node = g_strain_tare_node;
          g_strain_tare_trigger = 0;
          CAN_SendStrainTare(tare_node);
      }

      // ==========================================
      // 处理 USB 下发的绝对角度置零指令
      // ==========================================
      if (g_zero_calib_trigger) {
          uint8_t target_node = g_zero_calib_node;
          g_zero_calib_trigger = 0;

          // 1. 下发 CAN 置零报文 (MSG_TYPE_ZEROING)
          if (target_node == 0) {
              // 全节点置零: 1~3 为 Bend 弯曲节点，4~5 为 Wave 侧摆节点
              for (uint8_t id = 1; id <= 5; id++) {
                  CAN_Send_Zeroing(id);
              }
          } else {
              CAN_Send_Zeroing(target_node);
          }

          // 2. 同步重置主控本地缓存的实际位置与反馈角度，并校验清除零点偏移告警 (BR-GL-063 / BR-GL-064)
          FaultError_ClearHallFaultOnZeroing(target_node);
          for (int i = 0; i < 3; i++) {
              if (target_node == 0 || target_node == (i + 1)) {
                  g_BendNodes[i].Angle = 0;
                  g_BendNodes[i].MotorPos = 0;
                  g_sys_feedback.cur_p[i] = 0;
                  s_last_sent_bend[i] = 0.0f;
                  s_last_bend_tick[i] = current_tick;
              }
          }
          for (int i = 0; i < 2; i++) {
              if (target_node == 0 || target_node == (i + 4)) {
                  g_WaveNodes[i].Angle = 0;
                  s_wave_zero_offset[i] = 0; // 零位由侧摆小板 Flash 维护，主控无需额外叠加偏移
                  uint8_t j_idx = 3 + i;
                  over_current_start[j_idx] = 0;
                  derate_start[j_idx] = 0;
                  derate_recover_start[j_idx] = 0;
                  g_joint_derated[j_idx] = 0;
                  s_derate_dir[j_idx] = 0;
                  g_sys_feedback.cur_p[3 + i] = 0;
                  s_last_sent_wave[i] = 0.0f;
                  s_last_wave_tick[i] = current_tick;
              }
          }
          Protocol_UpdateFeedback(&g_sys_feedback);
          s_zero_calib_blind_tick = current_tick; // 激活 300ms 标零防抖盲区，防止过渡期误判堵转
      }

      // ==========================================
      // 处理故障清除/人工复位指令 (遵循 IR-12-004: 故障源已消除才允许清除 FAULT/FATAL)
      // ==========================================
      static uint32_t s_last_clear_seq = 0;
      if (g_sys_ctrl_seq != s_last_clear_seq && (cmd.sys_ctrl == SYS_CTRL_CLEAR_FAULT || cmd.sys_ctrl == SYS_CTRL_CLEAR_NON_FATAL)) {
          s_last_clear_seq = g_sys_ctrl_seq;
          if (cmd.sys_ctrl == SYS_CTRL_CLEAR_NON_FATAL) {
              /* 需求2 / FRSAF008: 清除非严重故障码，不影响手转动，保留错误码记录 */
              FaultError_ClearNonFatalFaults();
              g_target_out_of_range_err = 0;
          } else {
          uint8_t fault_src_present = 0U;
          if (g_SysVoltage < SYS_VOLTAGE_MIN || g_SysVoltage > SYS_VOLTAGE_MAX) {
              fault_src_present = 1U;
          }
          for (int i = 0; i < 3; i++) {
              int32_t cur_ma = abs((int32_t)g_sys_feedback.cur_i[i]);
              /* 仅当处于使能态的关节当前仍在真实过流，或存在驱动芯片硬件故障(Bit2~7)时阻止复位，避免离线节点连坐死锁 */
              if ((g_joint_enable[i] && cur_ma > JOINT_CURRENT_STALL_THRES[i]) ||
                  (g_BendNodes[i].MotorFault & 0xFCU) != 0U) {
                  fault_src_present = 1U;
              }
          }
          if (FaultError_ManualReset(fault_src_present) == ERR_OK) {
              for (int i = 0; i < 3; i++) {
                  g_BendNodes[i].LatestFaultCode = FAULT_CODE_NONE;
                  g_BendNodes[i].LatestErrorCode = ERR_OK;
                  g_BendNodes[i].MotorFault &= (uint8_t)~0x02U;
              }
              for (int i = 0; i < 2; i++) {
                  g_WaveNodes[i].LatestFaultCode = FAULT_CODE_NONE;
                  g_WaveNodes[i].LatestErrorCode = ERR_OK;
                  g_wave_cmd_sent_deg[i] = (float)g_sys_feedback.cur_p[3 + i] / 100.0f;
              }
              for (int i = 0; i < 5; i++) {
                  over_current_start[i]   = 0U;
                  derate_start[i]         = 0U;
                  derate_recover_start[i] = 0U;
                  g_joint_derated[i]      = 0U;
                  if (i < 3) s_derate_by_force[i] = 0U;
                  s_derate_dir[i]         = 0;
                  s_stall_fault_tick[i]   = 0U;
                  s_stall_recover_start[i]= 0U;
              }
              s_wave_stall_reset_req    = 1U;
              g_protect_state           = PROTECT_NONE;
              g_sys_feedback.usb_err_code = 0;
              g_sys_feedback.err_code   = ERR_OK;
              g_sys_feedback.fault_code = FAULT_CODE_NONE;
              g_sys_feedback.fault_level = FAULT_LEVEL_INFO;
              g_target_out_of_range_err = 0;
              g_estop_active            = 0;
              s_estop_prev_active       = 0;
          }
          }
      }

      // 根据安全状态覆盖指令或执行保护动作
      if (g_protect_state == PROTECT_COMM_LOSS && g_comm_timeout_policy == TIMEOUT_POLICY_HOLD_POSE) {
          // =================================================================
          // FRSAF007: 通信链路超时触发安全策略 -> 支持可配置：保持当前姿态就地锁死
          // =================================================================
          // s_comm_hold_inited 提升至任务静态作用域
          static float s_comm_hold_pos[5] = {0.0f};
          static uint32_t s_last_comm_hold_tick = 0;

          if (!s_comm_hold_inited) {
              s_comm_hold_inited = 1;
              for (int i = 0; i < 3; i++) {
                  float cur_ang = (float)g_sys_feedback.cur_p[i] / 100.0f;
                  if (cur_ang < JOINT_BEND_MIN_LIMIT_DEG) cur_ang = JOINT_BEND_MIN_LIMIT_DEG;
                  if (cur_ang > JOINT_BEND_MAX_LIMIT_DEG) cur_ang = JOINT_BEND_MAX_LIMIT_DEG;
                  s_comm_hold_pos[i] = cur_ang;
                  g_joint_enable[i] = 1;
                  CAN_Send_BendMotor_Position(i + 1, cur_ang);
              }
              for (int i = 0; i < 2; i++) {
                  float cur_ang = (float)g_sys_feedback.cur_p[3 + i] / 100.0f;
                  if (cur_ang < JOINT_WAVE_MIN_LIMIT_DEG) cur_ang = JOINT_WAVE_MIN_LIMIT_DEG;
                  if (cur_ang > JOINT_WAVE_MAX_LIMIT_DEG) cur_ang = JOINT_WAVE_MAX_LIMIT_DEG;
                  s_comm_hold_pos[3 + i] = cur_ang;
                  g_joint_enable[3 + i] = 1;
                  CAN_Send_WaveMotor_Position(4 + i, cur_ang);
              }
              s_last_comm_hold_tick = current_tick;
          } else {
              if (current_tick - s_last_comm_hold_tick >= 50) {
                  s_last_comm_hold_tick = current_tick;
                  for (int i = 0; i < 3; i++) {
                      CAN_Send_BendMotor_Position(i + 1, s_comm_hold_pos[i]);
                  }
                  for (int i = 0; i < 2; i++) {
                      CAN_Send_WaveMotor_Position(4 + i, s_comm_hold_pos[3 + i]);
                  }
              }
          }
      }
      else if (g_protect_state != PROTECT_NONE) {
          s_estop_prev_active = 0;
          s_comm_hold_inited = 0;
          // 其他故障或失能策略 (TIMEOUT_POLICY_DISABLE): 强制失能卸力停机保持，绝不自主驱动或回零
          for (int i = 0; i < 5; i++) {
              g_joint_enable[i] = 0;
          }
          // 节拍下发停机保持（每 200ms 下发一次，避免 CAN 总线高频拥堵）
          static uint32_t s_last_protect_tick = 0;
          if (current_tick - s_last_protect_tick >= 200) {
              s_last_protect_tick = current_tick;
              CAN_Send_BendMotor_Stop(1);
              CAN_Send_BendMotor_Stop(2);
              CAN_Send_BendMotor_Stop(3);
              CAN_Send_Motor_Ctrl(4, 0, 0, 0);
              CAN_Send_Motor_Ctrl(5, 0, 0, 0);
          }
      }
      else if (g_estop_active) {
          // =================================================================
          // FR007: 急停停止控制 (瞬时锁定当前实际物理角度高刚度就地刹停抱死)
          // =================================================================

          // 1. 响应急停触发瞬间 (第 1 个控制周期)
          if (!s_estop_prev_active) {
              s_estop_prev_active = 1;

              // 采集当前各关节瞬时最新实际物理角度
              for (int i = 0; i < 3; i++) {
                  float cur_ang = (float)g_sys_feedback.cur_p[i] / 100.0f;
                  if (cur_ang < JOINT_BEND_MIN_LIMIT_DEG) cur_ang = JOINT_BEND_MIN_LIMIT_DEG;
                  if (cur_ang > JOINT_BEND_MAX_LIMIT_DEG) cur_ang = JOINT_BEND_MAX_LIMIT_DEG;
                  s_estop_hold_pos[i] = cur_ang;
                  g_joint_enable[i] = 1; // 保持伺服使能以维持闭环制动力矩
                  CAN_Send_BendMotor_Position(i + 1, cur_ang);
              }
              for (int i = 0; i < 2; i++) {
                  float cur_ang = (float)g_sys_feedback.cur_p[3 + i] / 100.0f;
                  if (cur_ang < JOINT_WAVE_MIN_LIMIT_DEG) cur_ang = JOINT_WAVE_MIN_LIMIT_DEG;
                  if (cur_ang > JOINT_WAVE_MAX_LIMIT_DEG) cur_ang = JOINT_WAVE_MAX_LIMIT_DEG;
                  s_estop_hold_pos[3 + i] = cur_ang;
                  g_joint_enable[3 + i] = 1;
                  CAN_Send_WaveMotor_Position(4 + i, cur_ang);
              }
              s_last_estop_send_tick = current_tick;
          } else {
              // 2. 停机完成后的高刚度保持阶段：50ms 节拍发送防超时保活
              if (current_tick - s_last_estop_send_tick >= 50) {
                  s_last_estop_send_tick = current_tick;
                  for (int i = 0; i < 3; i++) {
                      CAN_Send_BendMotor_Position(i + 1, s_estop_hold_pos[i]);
                  }
                  for (int i = 0; i < 2; i++) {
                      CAN_Send_WaveMotor_Position(4 + i, s_estop_hold_pos[3 + i]);
                  }
              }
          }
      }
      else {
          // 退出急停状态：彻底复位急停状态机标志，保证下次触发时能新鲜采样当前角度
          s_estop_prev_active = 0;
          s_comm_hold_inited = 0;

          // 正常运行态: 根据 5 关节独立使能状态与无缝接管逻辑驱动电机
          /* s_last_sent_bend/wave 已提升至任务共享作用域，便于标零时同步归零 */
          static uint32_t s_last_sys_ctrl_seq = 0;

          // 1. 响应新接收到的使能 / 失能 / 清错命令
          if (g_sys_ctrl_seq != s_last_sys_ctrl_seq) {
              s_last_sys_ctrl_seq = g_sys_ctrl_seq;
              uint8_t ctrl = cmd.sys_ctrl;
              uint8_t mask = cmd.joint_mask;
              if (mask == 0) mask = 0x1F; // 默认全部关节

              if (ctrl == SYS_CTRL_ENABLE) {
                  for (int i = 0; i < 5; i++) {
                      if (mask & (1 << i)) {
                          if (g_joint_enable[i] == 0) {
                              // 【安全核心：使能无缝接管 Bumpless Transfer】
                              // 关节在失能卸力期间可能被外力自由拨动到了新位置
                              // 必须先读取编码器当前实际物理角度，将目标值同步为当前角度，再进入闭环
                              cmd.target_val[i] = g_sys_feedback.cur_p[i];
                              if (i < 3) {
                                  float cur_ang = (float)g_sys_feedback.cur_p[i] / 100.0f;
                                  if (cur_ang < JOINT_BEND_MIN_LIMIT_DEG) cur_ang = JOINT_BEND_MIN_LIMIT_DEG;
                                  if (cur_ang > JOINT_BEND_MAX_LIMIT_DEG) cur_ang = JOINT_BEND_MAX_LIMIT_DEG;
                                  s_last_sent_bend[i] = cur_ang;
                                  s_last_bend_tick[i] = current_tick;
                                  CAN_Send_BendMotor_Position(i + 1, cur_ang);
                              } else {
                                  float cur_ang = (float)g_sys_feedback.cur_p[i] / 100.0f;
                                  if (cur_ang < JOINT_WAVE_MIN_LIMIT_DEG) cur_ang = JOINT_WAVE_MIN_LIMIT_DEG;
                                  if (cur_ang > JOINT_WAVE_MAX_LIMIT_DEG) cur_ang = JOINT_WAVE_MAX_LIMIT_DEG;
                                  s_last_sent_wave[i - 3] = cur_ang;
                                  g_wave_cmd_sent_deg[i - 3] = cur_ang;
                                  s_last_wave_tick[i - 3] = current_tick;
                                  CAN_Send_WaveMotor_Position(i + 1, cur_ang);
                              }
                              g_joint_enable[i] = 1;
                          }
                      }
                  }
              } else if (ctrl == SYS_CTRL_DISABLE) {
                  for (int i = 0; i < 5; i++) {
                      if (mask & (1 << i)) {
                          g_joint_enable[i] = 0;
                          // 立即发送停止指令卸力
                          if (i < 3) {
                              s_last_sent_bend[i] = -9999.0f;
                              s_last_bend_tick[i] = current_tick;
                              CAN_Send_BendMotor_Stop(i + 1);
                          } else {
                              s_last_sent_wave[i - 3] = -9999.0f;
                              s_last_wave_tick[i - 3] = current_tick;
                              CAN_Send_Motor_Ctrl(i + 1, 0, 0, 0);
                          }
                      }
                  }
              } else if (ctrl == SYS_CTRL_CLEAR_FAULT) {
                  /* 已在上方统一调用 FaultError_ManualReset 处理 */
              }
          }

          // 2. 更新整机反馈运行状态
          uint8_t any_enabled = 0;
          for (int i = 0; i < 5; i++) {
              if (g_joint_enable[i]) any_enabled = 1;
          }
          g_sys_feedback.sys_state = any_enabled ? 0x01 : 0x00;

          // 3. 驱动 1, 2, 3 号 Bend 弯曲电机
          for (int i = 0; i < 3; i++) {
              /* FRSAF004: 霍尔传感器故障时停止对应关节输出 (屏蔽调试模式下放行) */
              if (!(g_fault_override_mask & 0x80U) && (g_FaultErrMgr.fault_cat_sensor.hall_open_circuit & (1 << i))) {
                  CAN_Send_BendMotor_Stop(i + 1);
                  continue;
              }
              if (g_joint_enable[i]) {
                  float target_bend = (float)cmd.target_val[i] / 100.0f;
                  float actual_bend = (float)g_sys_feedback.cur_p[i] / 100.0f;
                  (void)actual_bend;

                  // 软件限位防线：使用可配置限位参数 (默认 [-40.0°, +90.0°])
                  float bend_min_deg = (float)g_joint_min_limit_0_01deg[i] / 100.0f;
                  float bend_max_deg = (float)g_joint_max_limit_0_01deg[i] / 100.0f;
                  if (bend_min_deg > -110.0f) bend_min_deg = -110.0f;
                  if (bend_max_deg < 30.0f)   bend_max_deg = 30.0f;
                  if (target_bend < bend_min_deg || target_bend > bend_max_deg) {
                      continue;
                  }

                  // 【导纳柔顺控制解算 Admittance Control】
                  // 仅在柔顺/力控模式 (CTRL_MODE_COMPLIANT) 且开启导纳、未启用故障屏蔽时运行；纯位置模式解耦不叠加应变片退让
                  if (cmd.ctrl_mode == CTRL_MODE_COMPLIANT && g_joint_force_cfg[i].adm_enable && !Is_JointFaultOverridden((uint8_t)i)) {
                      if (current_tick - s_last_adm_tick[i] >= ADM_PERIOD_MS) {
                          s_last_adm_tick[i] = current_tick;
                          if (g_FaultErrMgr.fault_cat_sensor.strain_data_valid[i] != 0U) {
                              float f_ref = g_joint_force_cfg[i].sensitivity_N;
                              Adm_Step(i, g_joint_force_cfg[i].current_force_N, f_ref, current_tick);
                          } else {
                              // 传感器故障/断线: 冻结当前导纳量防止突变跳动
                              Adm_Freeze(i, current_tick);
                          }
                      }
                  } else {
                      // 位置控制模式、未开启导纳或开启故障屏蔽时，平滑斜坡衰减至零
                      Adm_DecayToZero(i, current_tick);
                  }

                  // 叠加导纳柔顺位移修正 (ADM_OPEN_DIR[i] 为 -1.0f，受压时反向开指释放压力)
                  target_bend += ADM_OPEN_DIR[i] * Adm_GetOffset(i);

                  // 【自动顺应降力位移拦截】(防止堵转降力后目标继续向堵死方向推进)
                  if (g_joint_derated[i]) {
                      if (s_derate_dir[i] > 0 && target_bend > s_derate_latched_pos[i]) {
                          target_bend = s_derate_latched_pos[i];
                      } else if (s_derate_dir[i] < 0 && target_bend < s_derate_latched_pos[i]) {
                          target_bend = s_derate_latched_pos[i];
                      }
                  }

                  // 限位区间最终防线裁切 (确保导纳偏移后仍不会超越机械极限)
                  if (target_bend < bend_min_deg) target_bend = bend_min_deg;
                  if (target_bend > bend_max_deg) target_bend = bend_max_deg;

                  float delta = target_bend - s_last_sent_bend[i];
                  if (delta < 0.0f) delta = -delta;
                  uint32_t elapsed = current_tick - s_last_bend_tick[i];

                  // 触发条件：目标微小变动 >= 0.005° (且防总线拥堵间隔 >= 10ms，即上限 100Hz)，或 50ms 心跳超时
                  // 移除原 0.05° 粗大死区抑制，保证多关节插补微小位移点位流平稳下发，彻底消除阶梯卡顿
                  if ((delta >= 0.005f && elapsed >= 10) || elapsed >= 50) {
                      float target_mid = (float)cmd.target_mid[i] / 100.0f;
                      CAN_Send_BendMotor_DualPosition(i + 1, target_bend, target_mid);
                      s_last_sent_bend[i] = target_bend;
                      g_bend_cmd_sent_deg[i] = target_bend;
                      s_last_bend_tick[i] = current_tick;
                  }
              } else {
                  // 失能态：重置导纳状态，每 200ms 下发一次卸力停机保持
                  Adm_Reset(i, current_tick);
                  if (current_tick - s_last_bend_tick[i] >= 200) {
                      s_last_bend_tick[i] = current_tick;
                      CAN_Send_BendMotor_Stop(i + 1);
                  }
              }
          }

          // 4. 驱动 4, 5 号 Wave 侧摆电机
          for (int i = 0; i < 2; i++) {
              /* FRSAF004: 霍尔传感器故障时停止对应关节输出 (屏蔽调试模式下放行) */
              if (!(g_fault_override_mask & 0x80U) && (g_FaultErrMgr.fault_cat_sensor.hall_open_circuit & (1 << (3 + i)))) {
                  CAN_Send_Motor_Ctrl(4 + i, 0, 0, 0);
                  continue;
              }
              if (g_joint_enable[3 + i]) {
                  float target_wave = (float)cmd.target_val[3 + i] / 100.0f;
                  float actual_wave = (float)g_sys_feedback.cur_p[3 + i] / 100.0f;
                  (void)actual_wave;

                  // 软件限位防线：使用可配置限位参数 (默认 [-40.0°, +90.0°])
                  float wave_min_deg = (float)g_joint_min_limit_0_01deg[3 + i] / 100.0f;
                  float wave_max_deg = (float)g_joint_max_limit_0_01deg[3 + i] / 100.0f;
                  if (target_wave < wave_min_deg || target_wave > wave_max_deg) {
                      continue;
                  }

                  // 【侧摆电机自动顺应降力机制】
                  if (g_joint_derated[3 + i]) {
                      if (s_derate_dir[3 + i] > 0) {
                          if (target_wave > s_derate_latched_pos[3 + i]) {
                              target_wave = s_derate_latched_pos[3 + i];
                          }
                      } else if (s_derate_dir[3 + i] < 0) {
                          if (target_wave < s_derate_latched_pos[3 + i]) {
                              target_wave = s_derate_latched_pos[3 + i];
                          }
                      }
                  }

                  float delta = target_wave - s_last_sent_wave[i];
                  if (delta < 0.0f) delta = -delta;
                  uint32_t elapsed = current_tick - s_last_wave_tick[i];

                  // 触发条件：目标微小变动 >= 0.005° (且防总线拥堵间隔 >= 10ms)，或 50ms 心跳超时
                  if ((delta >= 0.005f && elapsed >= 10) || elapsed >= 50) {
                      CAN_Send_WaveMotor_Position(4 + i, target_wave);
                      s_last_sent_wave[i] = target_wave;
                      g_wave_cmd_sent_deg[i] = target_wave;
                      s_last_wave_tick[i] = current_tick;
                  }
              } else {
                  // 失能态：每 200ms 下发一次卸力停机保持
                  if (current_tick - s_last_wave_tick[i] >= 200) {
                      s_last_wave_tick[i] = current_tick;
                      CAN_Send_Motor_Ctrl(4 + i, 0, 0, 0);
                  }
              }
          }
      }

//      // ==========================================
//      // 调试控制覆写逻辑 (优先级最高，覆盖前面的指令)
//      // ==========================================
//      
//      // 【1. 位置测试模式】 (触发一次)
//      // 在 Keil Watch 窗口中将 dbg_pos_trigger 改为 1，即可触发一次位置下发
//      if (dbg_pos_trigger == 1) {
//          dbg_pos_trigger = 0; // 发完立刻清零
//          if (dbg_node_id >= 1 && dbg_node_id <= 3) {
//              CAN_Send_BendMotor_Position(dbg_node_id, dbg_target_position);
//          }
//      }
//      
//      // 【2. 速度/力矩测试模式】 (持续下发)
//      // 在 Watch 窗口中给 dbg_run_timer 赋值 (如 999999)，即可持续下发。倒计时到 0 时会自动停机。
//      if (dbg_run_timer > 0) {
//          dbg_run_timer--;
//          
//          if (dbg_run_timer == 0) {
//              // 时间到了，发送停止指令
//              if (dbg_node_id >= 1 && dbg_node_id <= 3) {
//                  CAN_Send_BendMotor_Stop(dbg_node_id);
//              } else if (dbg_node_id == 4 || dbg_node_id == 5) {
//                  CAN_Send_Motor_Ctrl(dbg_node_id, 0, 0, 0); // 停止使能
//              }
//          } else {
//              if (dbg_node_id >= 1 && dbg_node_id <= 3) {
//                  // 发送速度控制或力矩控制
//                  CAN_Send_BendMotor_Velocity(dbg_node_id, dbg_target_velocity);
//              } else if (dbg_node_id == 4 || dbg_node_id == 5) {
//                  uint8_t dir = (dbg_target_velocity >= 0) ? 1 : 0;
//                  float abs_val = (dbg_target_velocity >= 0) ? dbg_target_velocity : -dbg_target_velocity;
//                  uint8_t pwm = (abs_val > 100.0f) ? 100 : (uint8_t)abs_val;
//                  CAN_Send_Motor_Ctrl(dbg_node_id, 1, dir, pwm);
//              }
//          }
//      }
      osDelay(1); 
  }
  /* USER CODE END StartMotionPlanTask */
}

/* USER CODE BEGIN Header_StartPumpControlTask */
/**
* @brief Function implementing the myPumpControlTa thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartPumpControlTask */
void StartPumpControlTask(void *argument)
{
  /* USER CODE BEGIN StartPumpControlTask */
  (void)argument;
  (void)MasterApp_Bridge_SetFanDuty(100U);
  Cmd_Snapshot_t cmd;
  
  /* Infinite loop */
  for(;;)
  {
    Protocol_GetCmd(&cmd);
    
    // 如果系统进入了运行态，则开启气泵和风扇，否则关闭
    if (g_sys_feedback.sys_state == 0x01) {
        // Pump_Enable();
        // Fan_SetSpeed(100);
    } else {
        // Pump_Disable();
        // Fan_SetSpeed(0);
    }
    
    osDelay(50);
  }
  /* USER CODE END StartPumpControlTask */
}

/* USER CODE BEGIN Header_StartRGBTasksk05 */
/**
* @brief Function implementing the myRGBTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartRGBTasksk05 */
void StartRGBTasksk05(void *argument)
{
  /* USER CODE BEGIN StartRGBTasksk05 */
  (void)argument;
  /* Infinite loop */
  for(;;)
  {
//    switch (g_protect_state) {
//        case PROTECT_VOLTAGE:
//            // 电源电压异常 -> 红灯快速闪烁
//            RGB_SetColor(RGB_RED);
//            osDelay(50);
//            RGB_SetColor(RGB_OFF);
//            osDelay(50);
//            break;
//            
//        case PROTECT_STALL:
//            // 电机堵转 / 过载 -> 红灯闪烁
//            RGB_SetColor(RGB_RED);
//            osDelay(200);
//            RGB_SetColor(RGB_OFF);
//            osDelay(200);
//            break;
//            
//        case PROTECT_OVERHEAT:
//            // 腔体过热 -> 红灯常亮
//            RGB_SetColor(RGB_RED);
//            osDelay(500);
//            break;
//            
//        case PROTECT_OVERLIMIT:
//            // 行程超限 -> 黄灯闪烁
//            RGB_SetColor(RGB_YELLOW);
//            osDelay(200);
//            RGB_SetColor(RGB_OFF);
//            osDelay(200);
//            break;
//            
//        case PROTECT_COMM_LOSS:
//            // 通信中断 -> 黄灯常亮
//            RGB_SetColor(RGB_YELLOW);
//            osDelay(500);
//            break;
//            
//        case PROTECT_NONE:
//        default:
//            if (g_sys_feedback.sys_state == 0x01) {
//                // 运行中：绿灯
//                RGB_SetColor(RGB_GREEN);
//                osDelay(500);
//            } else if (g_sys_feedback.sys_state == 0xFF) {
//                // 一般故障
//                RGB_SetColor(RGB_RED);
//                osDelay(200);
//                RGB_SetColor(RGB_OFF);
//                osDelay(200);
//            } else {
//                // 停机待命：蓝灯
//                RGB_SetColor(RGB_BLUE);
//                osDelay(500);
//            }
//            break;
//    }
  }
  /* USER CODE END StartRGBTasksk05 */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
  (void)xTask;
  (void)pcTaskName;
  taskDISABLE_INTERRUPTS();
  for (;;);
}
/* USER CODE END Application */

