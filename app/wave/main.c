/**
  ******************************************************************************
  * @file    main.c
  * @brief   侧摆指（low_finger_wave，STM32G431）固件主入口（Layer 3）
  * @details 启动与运行流程：
  *          1. 若编译定义了 VECT_TAB_OFFSET（OTA App 模式），优先重映射 SCB->VTOR；
  *          2. 初始化 HAL、170MHz 系统时钟与 CubeMX 外设（SPI1/ADC2/FDCAN/TIM15）；
  *          3. 加载 Flash Page 62 节点配置（WaveNodeConfig_Init），读取本板 CAN ID 与限位；
  *          4. 绑定极薄硬件层 bsp_wave_hw 与全 SDK 桥接层 WaveApp_BridgeInit()；
  *          5. 主循环按 1kHz 节拍执行位置闭环、CAN 收发、霍尔零点标定与 OTA 跳 Boot。
  * @note    对应 CMake 目标：low_finger_wave_{4,5}_{standalone,ota_app}（单固件通刷）。
  ******************************************************************************
  */

#include "main.h"
#include "adc.h"
#include "dma.h"
#include "fdcan.h"
#include "gpio.h"
#include "spi.h"
#include "tim.h"

#include "bsp_wave_hw.h"
#include "can_app.h"
#include "low3_can_protocol.h"
#include "ota_shared.h"
#include "wave_app_bridge.h"
#include "wave_node_config.h"

volatile uint16_t temperature = 0U;
volatile uint8_t can_motor_enable = 0U;
volatile uint32_t g_main_loop_cnt = 0U;

void SystemClock_Config(void);

int main(void) {
#ifdef VECT_TAB_OFFSET
    SCB->VTOR = FLASH_BASE | VECT_TAB_OFFSET;
#else
    SCB->VTOR = FLASH_BASE;
#endif
    __enable_irq();

    HAL_Init();
    SystemClock_Config();

    /* 1. STM32G431 外设初始化 */
    MX_GPIO_Init();
    MX_DMA_Init();
    MX_ADC2_Init();
    MX_FDCAN1_Init();
    MX_SPI1_Init();
    MX_TIM6_Init();
    MX_TIM7_Init();
    MX_TIM15_Init();

    HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED);
    HAL_ADC_Start_DMA(&hadc2, (uint32_t *)&temperature, 1U);
    HAL_TIM_Base_Start(&htim6);
    __HAL_TIM_ENABLE_IT(&htim15, TIM_IT_UPDATE);
    HAL_TIM_IC_Start_IT(&htim15, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim15, TIM_CHANNEL_2);
    HAL_TIM_Base_Start_IT(&htim7);

    /* 2. 加载节点配置（Page 62）与零点偏置（Page 63） */
    WaveNodeConfig_Init();
    BspWave_BindTempAdcBuf(&temperature);
    const uint16_t zero_offset = BspWave_ZeroOffset_ReadFlash();

    /* 3. 注入薄 BSP 操作表，初始化 Layer 2/3 WaveFingerApp */
    (void)WaveApp_Bridge_Init(g_wave_cfg->can_device_id, BspWave_GetHwOps(), NULL, zero_offset);
    WaveApp_Bridge_SetMotorEnable(false);

    CAN_App_Init();
    HAL_Delay(20U);
    CAN_Send_Version_Report();

    uint32_t tick_1ms = HAL_GetTick();
    uint32_t tick_10ms = tick_1ms;
    uint32_t tick_30ms = tick_1ms;
    uint8_t prev_hall_fault = LOW3_HALL_FAULT_NONE;

    while (1) {
        g_main_loop_cnt++;

        if (g_ota_enter_boot_pending != 0U) {
            g_ota_enter_boot_pending = 0U;
            WaveApp_Bridge_SetMotorEnable(false);
            *(volatile uint32_t *)OTA_SRAM_FLAG_ADDR = OTA_SRAM_BOOT_MAGIC;
            __DSB();
            NVIC_SystemReset();
        }

        if (g_zero_calib_pending != 0U) {
            g_zero_calib_pending = 0U;
            WaveApp_Bridge_SetMotorEnable(false);
            WaveApp_Bridge_ClearFaults();
            (void)WaveApp_Bridge_Step1kHz();
            const uint16_t raw_now = WaveApp_Bridge_GetRawAngle();
            WaveApp_Bridge_SetZeroOffset(raw_now);
            BspWave_ZeroOffset_WriteFlash(raw_now);
            CAN_Send_Version_Report();
            if (WaveApp_Bridge_GetHallFaultMask() == LOW3_HALL_FAULT_NONE) {
                CAN_Send_Fault_Code(0x0000U, 0U, 0U);
                CAN_Send_Error_Code(0x0000U, 0U, 0U);
            }
        }

        const uint32_t now_ms = HAL_GetTick();

        /* 1kHz 控制与采样步进 */
        if ((uint32_t)(now_ms - tick_1ms) >= 1U) {
            tick_1ms = now_ms;
            WaveApp_Bridge_SetMotorEnable(can_motor_enable != 0U);
            WaveApp_Bridge_SetTargetAngle(can_motor_target_angle);
            (void)WaveApp_Bridge_Step1kHz();

            const uint8_t hall_fault = WaveApp_Bridge_GetHallFaultMask();
            if (hall_fault != LOW3_HALL_FAULT_NONE && prev_hall_fault == LOW3_HALL_FAULT_NONE) {
                CAN_Send_Fault_Code(0x0101U, 3U, hall_fault);
                CAN_Send_Error_Code(0x0401U, 2U, hall_fault);
            } else if (hall_fault == LOW3_HALL_FAULT_NONE && prev_hall_fault != LOW3_HALL_FAULT_NONE) {
                CAN_Send_Fault_Code(0x0000U, 0U, 0U);
                CAN_Send_Error_Code(0x0000U, 0U, 0U);
            }
            prev_hall_fault = hall_fault;
        }

        /* 100Hz 状态反馈上报 */
        if ((uint32_t)(now_ms - tick_10ms) >= 10U) {
            tick_10ms = now_ms;
            CAN_Send_Feedback();
        }

        /* 33Hz 持续故障补发 */
        if ((uint32_t)(now_ms - tick_30ms) >= 30U) {
            tick_30ms = now_ms;
            const uint8_t hall_fault = WaveApp_Bridge_GetHallFaultMask();
            if (hall_fault != LOW3_HALL_FAULT_NONE) {
                CAN_Send_Fault_Code(0x0101U, 3U, hall_fault);
            }
        }
    }
}

void SystemClock_Config(void) {
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_ON;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV6;
    RCC_OscInitStruct.PLL.PLLN = 85U;
    RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
    RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType =
        RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK) {
        Error_Handler();
    }
}

void Error_Handler(void) {
    __disable_irq();
    while (1) {
    }
}
