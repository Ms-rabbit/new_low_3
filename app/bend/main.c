/**
  ******************************************************************************
  * @file    main.c
  * @brief   弯曲指（low_finger_bend，STM32G431）固件主入口（Layer 3）
  * @details 启动与运行流程：
  *          1. 若编译定义了 VECT_TAB_OFFSET（OTA App 模式），优先重映射 SCB->VTOR；
  *          2. 初始化 HAL、170MHz 系统时钟与 CubeMX 外设（SPI1/ADC/DAC/OPAMP/FDCAN/TIM）；
  *          3. 加载 Flash Page 62 节点配置（BendNodeConfig_Init），确定本板 CAN ID 与限位；
  *          4. 绑定极薄硬件层 bsp_bend_hw 与全 SDK 桥接层 BendApp_BridgeInit()；
  *          5. 主循环按 1kHz 节拍执行闭环控制、CAN 收发、零点标定与 OTA 跳 Boot 处理。
  * @note    对应 CMake 目标：low_finger_bend_{1,2,3}_{standalone,ota_app}（单固件通刷）。
  ******************************************************************************
  */

#include "main.h"
#include "adc.h"
#include "dac.h"
#include "dma.h"
#include "fdcan.h"
#include "gpio.h"
#include "opamp.h"
#include "spi.h"
#include "tim.h"

#include "bend_app_bridge.h"
#include "bend_node_config.h"
#include "bsp_bend_hw.h"
#include "can_app.h"
#include "low3_can_protocol.h"
#include "ota_shared.h"

volatile uint16_t adc2_buf[1] = {0U};

void SystemClock_Config(void);

int main(void) {
    /* 根据编译模式设置中断向量表基址：OTA App 偏移至 0x08004000，Standalone 位于 0x08000000 */
#ifdef VECT_TAB_OFFSET
    SCB->VTOR = FLASH_BASE | VECT_TAB_OFFSET;
#else
    SCB->VTOR = FLASH_BASE;
#endif
    __enable_irq();

    HAL_Init();
    SystemClock_Config();

    /* 1. STM32G431 外设初始化（严格在主循环前完成） */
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

    HAL_DAC_Start(&hdac1, DAC_CHANNEL_1);
    HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_12B_R, 2048U);
    HAL_OPAMP_Start(&hopamp2);
    HAL_OPAMP_Start(&hopamp3);

    HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);
    HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
    HAL_ADCEx_InjectedStart_IT(&hadc1);
    HAL_ADCEx_InjectedStart_IT(&hadc2);
    HAL_ADC_Start_DMA(&hadc2, (uint32_t *)adc2_buf, 1U);

    /* 2. 加载节点配置（Flash Page 62）与磁编零点（Flash Page 63） */
    BendNodeConfig_Init();
    BspBend_BindTempAdcBuf(adc2_buf);
    const uint16_t zero_offset = BspBend_ZeroOffset_ReadFlash();

    /* 3. 注入薄 BSP 硬件操作表，初始化全套 Layer 2 SDK 组件 */
    BendBridge_HwBundle_t hw = {
        .kth_ops = BspBend_GetKth7823HwOps(),
        .strain_ops = BspBend_GetStrainHwOps(),
        .tmc_ops = BspBend_GetTmc6460HwOps(),
        .read_temp_adc = BspBend_ReadTempAdc,
        .get_tick_ms = BspBend_GetTickMs,
        .hw_ctx = NULL,
    };
    (void)BendApp_Bridge_Init(g_bend_cfg->can_device_id, &hw, zero_offset);

    /* 启动 FDCAN 通信 */
    CAN_App_Init();

    /* 执行双路应变片硬件二分调零并开启中断 DAC 乒乓切换 */
    BspBend_StrainSetCalibDone(false);
    HAL_Delay(30U);
    (void)BendApp_Bridge_CalibrateStrains();
    BspBend_StrainSetCalibDone(true);

    CAN_Send_Version_Report();
    BendApp_Bridge_SetMotorCmd(BEND_CMD_MODE_STOP, 0.0f);

    uint32_t tick_1ms = HAL_GetTick();
    uint32_t tick_10ms = tick_1ms;
    uint32_t tick_50ms = tick_1ms;
    uint8_t prev_hall_fault = LOW3_HALL_FAULT_NONE;
    uint8_t prev_strain_fault = 0U;

    while (1) {
        if (g_ota_enter_boot_pending != 0U) {
            g_ota_enter_boot_pending = 0U;
            BendApp_Bridge_SetMotorCmd(BEND_CMD_MODE_STOP, 0.0f);
            HAL_GPIO_WritePin(DRV_EN_GPIO_Port, DRV_EN_Pin, GPIO_PIN_RESET);
            *(volatile uint32_t *)OTA_SRAM_FLAG_ADDR = OTA_SRAM_BOOT_MAGIC;
            __DSB();
            NVIC_SystemReset();
        }

        const uint32_t now_ms = HAL_GetTick();

        /* 1kHz 主控步进：编码器 + 应变片 + NTC + S 曲线 + TMC6460 */
        if ((uint32_t)(now_ms - tick_1ms) >= 1U) {
            tick_1ms = now_ms;
            (void)BendApp_Bridge_Step1kHz();

            const uint8_t hall_fault = BendApp_Bridge_GetHallFaultMask();
            if (hall_fault != LOW3_HALL_FAULT_NONE && prev_hall_fault == LOW3_HALL_FAULT_NONE) {
                CAN_Send_Fault_Code(0x0101U, 3U, hall_fault);
                CAN_Send_Error_Code(0x0401U, 2U, hall_fault);
            } else if (hall_fault == LOW3_HALL_FAULT_NONE && prev_hall_fault != LOW3_HALL_FAULT_NONE) {
                CAN_Send_Fault_Code(0x0000U, 0U, 0U);
                CAN_Send_Error_Code(0x0000U, 0U, 0U);
            }
            prev_hall_fault = hall_fault;

            const uint8_t strain_fault = BendApp_Bridge_GetStrainFaultMask();
            if (strain_fault != 0U && prev_strain_fault == 0U) {
                if ((strain_fault & 0x05U) != 0U) {
                    CAN_Send_Fault_Code(0x0103U, 1U, strain_fault);
                    CAN_Send_Error_Code(0x0402U, 2U, strain_fault);
                } else if ((strain_fault & 0x02U) != 0U) {
                    CAN_Send_Error_Code(0x0403U, 1U, strain_fault);
                }
            } else if (strain_fault == 0U && prev_strain_fault != 0U) {
                CAN_Send_Fault_Code(0x0000U, 0U, 0U);
                CAN_Send_Error_Code(0x0000U, 0U, 0U);
            }
            prev_strain_fault = strain_fault;
        }

        /* 100Hz 遥测上报：传感器快照 + 电机状态 */
        if ((uint32_t)(now_ms - tick_10ms) >= 10U) {
            tick_10ms = now_ms;
            CAN_Send_Sensor_FB();
            CAN_Send_Motor_State_FB();
        }

        /* 20Hz 持续故障心跳补发 */
        if ((uint32_t)(now_ms - tick_50ms) >= 50U) {
            tick_50ms = now_ms;
            const uint8_t hall_fault = BendApp_Bridge_GetHallFaultMask();
            if (hall_fault != LOW3_HALL_FAULT_NONE) {
                CAN_Send_Fault_Code(0x0101U, 3U, hall_fault);
            }
            const uint8_t strain_fault = BendApp_Bridge_GetStrainFaultMask();
            if (g_fault_override_active == 0U && (strain_fault & 0x01U) != 0U) {
                CAN_Send_Fault_Code(0x0103U, 1U, strain_fault);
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
