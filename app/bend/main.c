/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
#include "main.h"
#include "adc.h"
#include "dac.h"
#include "dma.h"
#include "fdcan.h"
#include "opamp.h"
#include "spi.h"
#include "tim.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "bend_node_config.h"
#include "bend_app_bridge.h"
#include "ota_shared.h"
#include "strains.h"
#include "kth7823.h"
#include "temperature.h"
#include "can_app.h"
extern volatile uint8_t g_fault_override_active;
#include "tmc_contrl.h" // 包含你的控制头文件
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

/* USER CODE BEGIN PV */
volatile uint16_t adc1_buf[1];
volatile uint16_t adc2_buf[1];

int32_t motor_pos = 0;
int32_t motor_vel = 0;
int32_t motor_tqe = 0;
int16_t real_torque=0;
int16_t real_flux =0;

/* +++ 手指3 自动摆动测试宏开关与参数配置 +++ */
#define ENABLE_SWING_TEST         0      // 1: 开启自动摆动测试; 0: 关闭测试(恢复正常运行)
#define SWING_ANGLE_DEG           90.0f   // 目标摆动幅度: ±90.0度
#define SWING_INTERVAL_MS         2500    // 摆动换向周期: 2500ms (2.5秒)，确保平稳走满行程并停顿观察
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
  /* 根据编译模式设置中断向量表基址：OTA App 偏移至 0x08004000，Standalone 位于 0x08000000 */
#ifdef VECT_TAB_OFFSET
  SCB->VTOR = FLASH_BASE | VECT_TAB_OFFSET;
#else
  SCB->VTOR = FLASH_BASE;
#endif
  __enable_irq();
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_ADC2_Init();
  MX_DAC1_Init();
  MX_FDCAN1_Init();
  MX_OPAMP2_Init();
  MX_OPAMP3_Init();
  MX_SPI1_Init();
  MX_TIM1_Init();
  MX_SPI2_Init();
  /* USER CODE BEGIN 2 */
  static uint8_t s_prev_strain_fault_reported = 0U;
  // ?????????? Tick
  uint32_t tick_1ms  = HAL_GetTick();
	uint32_t tick_2ms  = HAL_GetTick();
  uint32_t tick_5ms  = HAL_GetTick();
  uint32_t tick_10ms = HAL_GetTick();
  uint32_t tick_20ms = HAL_GetTick();
  uint32_t tick_50ms = HAL_GetTick();
#if ENABLE_SWING_TEST
  uint32_t tick_swing_test = HAL_GetTick(); // 摆动测试专用计时基准
  int8_t   swing_direction = 1;              // 1 表示下一次切换至 -90度, -1 表示切换至 +90度
#endif
  
	
  /* 1. ?? DAC3 Channel 1,????????? */
  HAL_DAC_Start(&hdac1, DAC_CHANNEL_1);
  HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_12B_R, 2048);

  /* 2. ???????(??,???????????)*/
  HAL_OPAMP_Start(&hopamp2);
  HAL_OPAMP_Start(&hopamp3);

  /* 3. ? ADC ??????(??????,?? Start_DMA ????)*/
  HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);
  HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED);
  
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4); // 
  HAL_ADCEx_InjectedStart_IT(&hadc1);
  HAL_ADCEx_InjectedStart_IT(&hadc2);
  /* 5. ?? ADC DMA,???????(???? calibration_done=0,????? DAC)*/
 // HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc1_buf, 1); // adc1 has no DMA configured!
  HAL_ADC_Start_DMA(&hadc2, (uint32_t *)adc2_buf,1);

  /* 优先加载节点独立配置 (Flash Page 62 / 默认表)，确保 CAN ID、电机与传感器参数就绪 */
  BendNodeConfig_Init();
  BendApp_Bridge_Init(g_bend_cfg->can_device_id);

  /* 启动 FDCAN 通信，确保硬件自检与故障具备对外传输链路 */
  kth7823_read_flash_offset();
  CAN_App_Init();

  /* 初始化应变片基础结构体与滤波器 */
  Strains_Init(&hstrains1);
  Strains_Init(&hstrains2);

  /* 硬件 DAC 动态乒乓补偿校准与断线/失衡自检 */
  HAL_Delay(30);
  Strains_Hardware_Calibrate();
  HAL_Delay(50); 
	
  /* 仅在通道未出现断线或校准失败时，启动去皮 (断线通道严禁去皮，防止掩盖故障) */
  if (!(hstrains1.fault_status & (STRAIN_FAULT_OPEN_CIRCUIT | STRAIN_FAULT_CALIB_FAIL))) {
      Strains_StartTare(&hstrains1, 100);
  }
  if (hstrains2_connected && !(hstrains2.fault_status & (STRAIN_FAULT_OPEN_CIRCUIT | STRAIN_FAULT_CALIB_FAIL))) {
      Strains_StartTare(&hstrains2, 100);
  }

  /* 传感器与电机驱动初始化 */
  kth7823_init();
  CAN_Send_Version_Report();
  HAL_Delay(10);
  g_hall_angle = kth7823_read(); // 上电第一时间完成霍尔角度初次有效读取，供外环对齐开机姿态
  Temperature_Init();
  TMC_Control_Init();
	
  HAL_Delay(50);

	// 上电默认确保处于停机卸力状态 (DRV_EN=0, PWM_OFF, 三态完全泄力，电机保持原有物理姿态不动)
	TMC_Set_Motor_Cmd(MOTOR_MODE_STOP, 0.0f);
	TMC_Motor_Execute_1ms();

#if ENABLE_SWING_TEST
  /* 手指3摆动测试初始化：将上电当前位置设为0度机械零点，并开始向 +90度 目标运动 */
  TMC_Set_Motor_Cmd(MOTOR_MODE_ZEROING, 0.0f);
  TMC_Motor_Execute_1ms();
  TMC_Set_Motor_Cmd(MOTOR_MODE_POSITION, SWING_ANGLE_DEG);
  tick_swing_test = HAL_GetTick(); // 刷新测试起始时间戳
#endif

//TMC_Test_Direct_Run(200.0f);
 //TMC_Test_Direct_Position(180.0f);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  // TMC_Get_Motor_State(&motor_pos, &motor_vel, &motor_tqe); // 移除主循环高频打架调用，对齐手指2由10ms任务安全读取
		if (g_ota_enter_boot_pending) {
		    g_ota_enter_boot_pending = 0U;
		    TMC_Set_Motor_Cmd(MOTOR_MODE_STOP, 0.0f);
		    TMC_Motor_Execute_1ms();
		    HAL_GPIO_WritePin(DRV_EN_GPIO_Port, DRV_EN_Pin, GPIO_PIN_RESET);
		    *(volatile uint32_t *)OTA_SRAM_FLAG_ADDR = OTA_SRAM_BOOT_MAGIC;
		    __DSB();
		    NVIC_SystemReset();
		}
		uint32_t current_tick = HAL_GetTick();
		if (current_tick - tick_1ms >= 1)
		{
			  tick_1ms = current_tick;
		      Strains_Process(); // 集中处理应变片更新
			  
			  /* BR-GL-065 / 3.12: 检测到应变片断路/饱和/异常时，瞬时主动上报对应故障码与错误码 (以主应变片 S1 为准) */
			  if ((g_strain_fault_status & (STRAIN_FAULT_OPEN_CIRCUIT | STRAIN_FAULT_CALIB_FAIL | STRAIN_FAULT_SATURATE)) != 0U)
			  {
			      if (g_strain_fault_just_triggered)
			      {
			          g_strain_fault_just_triggered = 0U;
			          if (g_strain_fault_status & (STRAIN_FAULT_OPEN_CIRCUIT | STRAIN_FAULT_CALIB_FAIL))
			          {
			              s_prev_strain_fault_reported = 1U;
			              CAN_Send_Fault_Code(0x0103U, 1U, g_strain_fault_status); /* 0x0103 应变片力传感断路/短路 [FATAL/P0] */
			              CAN_Send_Error_Code(0x0402U, 2U, g_strain_fault_status); /* 0x0402 ERR_STRAIN_DISCONNECT [FAULT] */
			          }
			          else if (g_strain_fault_status & STRAIN_FAULT_SATURATE)
			          {
			              s_prev_strain_fault_reported = 1U;
			              CAN_Send_Error_Code(0x0403U, 1U, g_strain_fault_status); /* 0x0403 ERR_STRAIN_SATURATE [WARN] */
			          }
			      }
			  }
			  else
			  {
			      /* 故障自愈恢复联动：若先前上报过故障，恢复正常后主动发送 0x0000 解除主控锁定 */
			      if (s_prev_strain_fault_reported)
			      {
			          s_prev_strain_fault_reported = 0U;
			          CAN_Send_Fault_Code(0x0000U, 0U, 0U);
			          CAN_Send_Error_Code(0x0000U, 0U, 0U);
			      }
			  }

			  /* 从常规通道 DMA 的 adc2_buf 中读取温度 */
			  Temperature_Update(adc2_buf[0]);
			  (void)BendApp_Bridge_Step1kHz((uint16_t)g_hall_angle, adc2_buf[0],
			                                hstrains1.raw_adc_value, hstrains2.raw_adc_value);
			  
			  /* 电机控制周期执行 (执行修改后的参数) */
			  TMC_Motor_Execute_1ms();
		}
		if (current_tick - tick_2ms >= 2)
		{
			  tick_2ms = current_tick;
		      g_hall_angle = kth7823_read();
		      /* BR-GL-063: 检测到霍尔断线/无反馈/数据异常时，瞬时主动上报对应故障码 */
		      if (g_hall_fault_status != HALL_FAULT_NONE)
		      {
		          if (g_hall_fault_just_triggered)
		          {
		              g_hall_fault_just_triggered = 0U;
		              CAN_Send_Fault_Code(0x0101U, 3U, g_hall_fault_status); /* 0x0101 单轴霍尔传感器断路 [FATAL/P0] */
		              CAN_Send_Error_Code(0x0401U, 2U, g_hall_fault_status); /* 0x0401 ERR_HALL_DISCONNECT [FAULT] */
		          }
		      }

		      /* 2ms 周期执行关节末端全闭环控制 (基于 KTH7823 霍尔磁编码实际角度，驱动 TMC6460 速度环) */
		      TMC_OuterLoop_Process(g_hall_angle_deg, current_tick);
		}
		if (current_tick - tick_5ms >= 5)
		{
			  tick_5ms = current_tick;

			  

		}
		
		if (current_tick - tick_10ms >= 10)
		{
			  tick_10ms = current_tick;
			  
//			  /* 每 10ms 向主机发送一次传感器和电机状态反馈 */
			  CAN_Send_Sensor_FB();
			  CAN_Send_Motor_State_FB();

		}
		
		if (current_tick - tick_20ms >= 20)
		{
			  tick_20ms = current_tick;

		}
		
		if (current_tick - tick_50ms >= 50)
		{
			  tick_50ms = current_tick;
			  /* BR-GL-063: 故障持续期间周期推送故障码报文 (0x0101) */
			  if (g_hall_fault_status != HALL_FAULT_NONE)
			  {
			      CAN_Send_Fault_Code(0x0101U, 3U, g_hall_fault_status);
			  }
			  /* BR-GL-065: 主应变片 S1 断路严重故障持续期间周期推送故障码报文 (0x0103) */
			  if (!g_fault_override_active && (g_strain_fault_status & STRAIN_FAULT_OPEN_CIRCUIT))
			  {
			      s_prev_strain_fault_reported = 1U;
			      CAN_Send_Fault_Code(0x0103U, 1U, g_strain_fault_status);
			  }
		}

#if ENABLE_SWING_TEST
		/* +++ 手指3 自动来回摆动测试 (-90° ~ +90°) 非阻塞分时切换 +++ */
		if (current_tick - tick_swing_test >= SWING_INTERVAL_MS)
		{
			  tick_swing_test = current_tick;
			  if (swing_direction == 1)
			  {
				    // 当前为 +90度，切换目标为 -90度
				    TMC_Set_Motor_Cmd(MOTOR_MODE_POSITION, -SWING_ANGLE_DEG);
				    swing_direction = -1;
			  }
			  else
			  {
				    // 当前为 -90度，切换目标为 +90度
				    TMC_Set_Motor_Cmd(MOTOR_MODE_POSITION, SWING_ANGLE_DEG);
				    swing_direction = 1;
			  }
		}
#endif

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
		
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV6;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
