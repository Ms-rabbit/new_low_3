/**
  ******************************************************************************
  * @file    bsp_wave_hw.c
  * @brief   侧摆指极薄 STM32G431 硬件适配层实现（Layer 3 BSP）
  * @details 关键硬件细节：
  *          - 实现 SPI1 KTH7823 事务、TIM15 电机 PWM 占空比与方向 GPIO 驱动、ADC2 NTC 采样
  *            及 Flash Page 63 霍尔零点持久化；所有闭环算法均由 Layer 2 SDK 承担。
  * @note    用法说明：实现 bsp_wave_hw.h 声明的接口，供 app/wave/main.c 注入 WaveApp_Bridge。
  ******************************************************************************
  */

#include "bsp_wave_hw.h"

#include "gpio.h"
#include "main.h"
#include "spi.h"
#include "tim.h"
#include "wave_node_config.h"

static volatile uint16_t *s_temp_adc_buf = NULL;
static volatile uint32_t s_fg_pulse_cnt = 0U;
static volatile float s_real_rpm = 0.0f;

static void delayShortNops(uint32_t count) {
    while (count-- > 0U) {
        __NOP();
    }
}

static Status_t waveReadHallRaw(void *ctx, uint16_t *out_raw_angle) {
    (void)ctx;
    if (out_raw_angle == NULL) {
        return STATUS_ERR_PARAM;
    }

    if (hspi1.State != HAL_SPI_STATE_READY) {
        hspi1.State = HAL_SPI_STATE_READY;
    }
    __HAL_SPI_CLEAR_OVRFLAG(&hspi1);
    __HAL_SPI_CLEAR_MODFFLAG(&hspi1);
    while (__HAL_SPI_GET_FLAG(&hspi1, SPI_FLAG_RXNE)) {
        volatile uint8_t dummy = *(__IO uint8_t *)&hspi1.Instance->DR;
        (void)dummy;
    }

    uint8_t tx_buf[2] = {0x00U, 0x00U};
    uint8_t rx_buf[2] = {0x00U, 0x00U};

    HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_RESET);
    delayShortNops(50U);
    const HAL_StatusTypeDef st = HAL_SPI_TransmitReceive(&hspi1, tx_buf, rx_buf, 2U, 20U);
    delayShortNops(50U);
    HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_SET);
    delayShortNops(50U);

    if (st != HAL_OK) {
        return STATUS_ERR_HARDWARE;
    }
    *out_raw_angle = (uint16_t)(((uint16_t)rx_buf[0] << 8U) | (uint16_t)rx_buf[1]);
    return STATUS_OK;
}

static Status_t waveReadTempAdc(void *ctx, uint16_t *out_raw_adc) {
    (void)ctx;
    if (out_raw_adc == NULL || s_temp_adc_buf == NULL) {
        return STATUS_ERR_PARAM;
    }
    *out_raw_adc = *s_temp_adc_buf;
    return STATUS_OK;
}

static Status_t waveMotorEnable(void *ctx, bool enable) {
    (void)ctx;
    if (enable) {
        HAL_TIM_MspPostInit(&htim15);
        return (HAL_TIM_PWM_Start(&htim15, TIM_CHANNEL_2) == HAL_OK) ? STATUS_OK : STATUS_ERR_HARDWARE;
    }
    (void)HAL_TIM_PWM_Stop(&htim15, TIM_CHANNEL_2);
    GPIO_InitTypeDef gpio_cfg = {0};
    gpio_cfg.Pin = GPIO_PIN_15;
    gpio_cfg.Mode = GPIO_MODE_OUTPUT_PP;
    gpio_cfg.Pull = GPIO_NOPULL;
    gpio_cfg.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &gpio_cfg);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_RESET);
    return STATUS_OK;
}

static Status_t waveMotorSetOutput(void *ctx, uint8_t dir, uint16_t pwm_permille) {
    (void)ctx;
    const uint8_t invert = (g_wave_cfg != NULL && g_wave_cfg->motor_dir_invert != 0U) ? 1U : 0U;
    const uint8_t pin_high = (uint8_t)((dir != 0U ? 1U : 0U) ^ invert);
    HAL_GPIO_WritePin(MOTOR_DIR_GPIO_Port, MOTOR_DIR_Pin, pin_high ? GPIO_PIN_SET : GPIO_PIN_RESET);

    const uint16_t clamped = (pwm_permille > 1000U) ? 1000U : pwm_permille;
    const uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&htim15);
    const uint32_t ccr = ((uint32_t)clamped * arr) / 1000U;
    __HAL_TIM_SET_COMPARE(&htim15, TIM_CHANNEL_2, ccr);
    return STATUS_OK;
}

static uint32_t waveGetTickMs(void *ctx) {
    (void)ctx;
    return HAL_GetTick();
}

static const Wave_HwOps_t kWaveHwOps = {
    .read_hall_raw = waveReadHallRaw,
    .read_temp_adc = waveReadTempAdc,
    .motor_enable = waveMotorEnable,
    .motor_set_output = waveMotorSetOutput,
    .get_tick_ms = waveGetTickMs,
};

void BspWave_BindTempAdcBuf(volatile uint16_t *temp_adc_buf) {
    s_temp_adc_buf = temp_adc_buf;
}

uint16_t BspWave_ZeroOffset_ReadFlash(void) {
    const uint64_t data = *(const volatile uint64_t *)BSP_WAVE_ZERO_FLASH_ADDR;
    const uint16_t raw_offset = (uint16_t)(data & 0xFFFFU);
    return (raw_offset != 0xFFFFU) ? raw_offset : 0U;
}

void BspWave_ZeroOffset_WriteFlash(uint16_t offset) {
    HAL_FLASH_Unlock();
    FLASH_EraseInitTypeDef erase_cfg = {0};
    uint32_t page_error = 0U;
    erase_cfg.TypeErase = FLASH_TYPEERASE_PAGES;
    erase_cfg.Banks = FLASH_BANK_1;
    erase_cfg.Page = BSP_WAVE_ZERO_FLASH_PAGE;
    erase_cfg.NbPages = 1U;
    if (HAL_FLASHEx_Erase(&erase_cfg, &page_error) == HAL_OK) {
        (void)HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, BSP_WAVE_ZERO_FLASH_ADDR, (uint64_t)offset);
    }
    HAL_FLASH_Lock();
}

const Wave_HwOps_t *BspWave_GetHwOps(void) {
    return &kWaveHwOps;
}

float BspWave_GetRealRpm(void) {
    return s_real_rpm;
}

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance == TIM15 && htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1) {
        s_fg_pulse_cnt++;
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance == TIM7) {
        /* TIM7 50ms 测速结算周期 */
        const uint32_t pulses = s_fg_pulse_cnt;
        s_fg_pulse_cnt = 0U;
        s_real_rpm = ((float)pulses * 20.0f) * 60.0f / 12.0f;
    }
}
