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
#include "dma.h"
#include "fdcan.h"
#include "spi.h"
#include "tim.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "wave_node_config.h"
#include "wave_app_bridge.h"
#include "ota_shared.h"
#include "temperature.h"
#include "hall.h"
#include "can_app.h"
#include "motor.h"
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
uint16_t temperature;
volatile uint8_t can_motor_enable = 0;
volatile uint8_t can_motor_dir = 0;
volatile uint8_t can_motor_pwm = 0;

// SPI 监视与调试变量 (供 Keil Watch 窗口观察)
volatile HAL_StatusTypeDef g_spi_status = HAL_OK;
volatile uint8_t  g_spi_rx_buf[2] = {0, 0};
volatile uint16_t g_spi_raw_angle = 0;
volatile uint32_t g_spi_ok_cnt = 0;
volatile uint32_t g_spi_err_cnt = 0;
volatile uint32_t g_spi_sr = 0;
volatile uint32_t g_main_loop_cnt = 0; // 主循环心跳计数器，用于判断 while(1) 是否在跑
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
  MX_ADC2_Init();
  MX_FDCAN1_Init();
  MX_SPI1_Init();
  MX_TIM6_Init();
  MX_TIM7_Init();
  MX_TIM15_Init();
  /* USER CODE BEGIN 2 */
  uint32_t tick_1ms = HAL_GetTick();
  uint32_t tick_2ms = HAL_GetTick();
  uint32_t tick_10ms = HAL_GetTick();
  uint32_t tick_30ms = HAL_GetTick();
	
  // 优先加载节点独立配置 (Flash Page 62 / 默认表)，确保 CAN ID 与方向极性就绪
  WaveNodeConfig_Init();
  WaveApp_Bridge_Init(g_wave_cfg->can_device_id);

	hall_init();
  
  // 启动 FDCAN 通信
  CAN_App_Init();
  HAL_Delay(20);
  CAN_Send_Version_Report();

  // 1. ??? ADC ?? (???????)
	HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED);
	// 2. ?? ADC ? DMA ??
	HAL_ADC_Start_DMA(&hadc2, (uint32_t*)&temperature, 1);
	// 3. 启动 TIM6 定时器，用于触发 ADC 采样
	HAL_TIM_Base_Start(&htim6);
  Temperature_Init(); // 初始化温敏电阻卡尔曼滤波器
	// 启动 TIM15 更新中断 (用于 32 位时间戳溢出累加)
	__HAL_TIM_ENABLE_IT(&htim15, TIM_IT_UPDATE);
	// 启动 TIM15 通道 1 输入捕获中断 (MOTOR-FG PB14 测速)
	HAL_TIM_IC_Start_IT(&htim15, TIM_CHANNEL_1);
	// 启动 TIM15 通道 2 PWM 输出 (MOTOR-PWM PB15 调速)
	HAL_TIM_PWM_Start(&htim15, TIM_CHANNEL_2);
	// 启动 TIM7 定时中断 (50ms 测速结算周期)
	HAL_TIM_Base_Start_IT(&htim7);
  
  motor_cascade_pid_init(); // 初始化级联 PID (位置环+速度环)
  motor_disable();          // 上电默认确保彻底关断 PWM 并拉低驱动，电机保持原样不动

  // ====================================================================
  // Wave 电机单项测试函数 (取消对应行的注释进行测试)
  // ====================================================================
  // --- 步骤 1：硬件直通诊断 (完全跳过定时器PWM，直控PB15电平，排查供电与驱动) ---
//  Wave_Test_Hardware_Diagnose(1);   // 强行输出高电平 3.3V (NMOS全导通)
  // Wave_Test_Hardware_Diagnose(0);   // 强行输出低电平 0.0V (NMOS全截止)
  // Wave_Test_Hardware_Diagnose(3);   // 反向全速 dir=0, pwm=100 (排查是否卡在正向限位)

  // 闭环位置控制测试 (注释掉此行，即可进入正常的 CAN 通信控制模式)
  // 你可以在 Keil 的 Watch 窗口中添加 wave_test_target_angle 测试，或通过上位机发送 CAN 报文
  // Wave_Test_Direct_Position(wave_test_target_angle);

  // 进入主循环前先读取一次角度
  hall_angle = hall_read_angle();
          Temperature_Update(temperature); // 实时执行卡尔曼滤波
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
		g_main_loop_cnt++; // 主循环心跳累加
		if (g_ota_enter_boot_pending) {
		    g_ota_enter_boot_pending = 0U;
		    motor_disable();
		    *(volatile uint32_t *)OTA_SRAM_FLAG_ADDR = OTA_SRAM_BOOT_MAGIC;
		    __DSB();
		    NVIC_SystemReset();
		}
		uint32_t current_tick = HAL_GetTick();

      /* ==================== 异步绝对零位标定处理 ==================== */
      if (g_zero_calib_pending)
      {
          g_zero_calib_pending = 0U;
          motor_zero_calib_reset();
          hall_clear_fault();
          hall_offset = hall_read_angle();
          hall_angle  = hall_offset;
          Write_Flash_Raw(hall_offset);
          CAN_Send_Version_Report();
          g_hall_zero_offset_fault = 0U;
          motor_zero_calib_reset();
          if (g_hall_fault_status == HALL_FAULT_NONE) {
              CAN_Send_Fault_Code(0x0000U, 0U, 0U);
              CAN_Send_Error_Code(0x0000U, 0U, 0U);
          }
      }
      
      /* ==================== 1ms 周期 ==================== */
      if (current_tick - tick_1ms >= 1)
      {
          tick_1ms = current_tick;
          hall_angle = hall_read_angle();
          Temperature_Update(temperature); // 实时执行卡尔曼滤波
          (void)WaveApp_Bridge_Step1kHz(hall_angle, temperature);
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
          else if (g_hall_fault_recovered)
          {
              g_hall_fault_recovered = 0U;
              CAN_Send_Fault_Code(0x0000U, 0U, 0U);
              CAN_Send_Error_Code(0x0000U, 0U, 0U);
          }
      }
      
      /* ==================== 2ms 周期 (500Hz) ==================== */
      if (current_tick - tick_2ms >= 2)
      {
          tick_2ms = current_tick;
          motor_can_ctrl_handler();
      }
      
      /* ==================== 10ms ?? ==================== */
      if (current_tick - tick_10ms >= 10)
      {
          tick_10ms = current_tick;
          motor_check_timeout(); // 检测电机是否停转
          CAN_Send_Feedback();   // 向主控发送状态反馈报文
      }
      
      /* ==================== 30ms ?? ==================== */
      if (current_tick - tick_30ms >= 30)
      {
          tick_30ms = current_tick;
          /* BR-GL-063 / BR-GL-064: 故障持续期间周期推送对应故障码 */
          if (g_hall_fault_status != HALL_FAULT_NONE)
          {
              CAN_Send_Fault_Code(0x0101U, 3U, g_hall_fault_status);
          }
          else if (g_hall_zero_offset_fault != 0U)
          {
              CAN_Send_Fault_Code(0x0102U, 2U, HALL_FAULT_ZERO_OFFSET);
          }
      }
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
