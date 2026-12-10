/**
  ******************************************************************************
  * @file    bsp_bend_hw.c
  * @brief   弯曲指极薄 STM32G431 硬件适配层实现（Layer 3 BSP）
  * @details 关键硬件细节：
  *          1. KTH7823（CPOL=1/CPHA=1，SPI1_CS）与 TMC6460（CPOL=0/CPHA=1，TMC_CS）共用 SPI1，
  *             每次事务前自动切换 SPI1->CR1 极性并拉低对应片选；
  *          2. HAL_ADCEx_InjectedConvCpltCallback 中断内读取 ADC1/ADC2 双路应变片原始值并
  *             乒乓更新 DAC1 CH1 零点偏置；
  *          3. 所有算法（角度解算、卡尔曼滤波、热保护、FOC/S 曲线）均在 Layer 2 SDK 中实现。
  * @note    用法说明：实现 bsp_bend_hw.h 声明的接口，切勿在此文件编写业务逻辑。
  ******************************************************************************
  */

#include "bsp_bend_hw.h"

#include "adc.h"
#include "dac.h"
#include "gpio.h"
#include "main.h"
#include "spi.h"

static volatile uint16_t *s_temp_adc_buf = NULL;
static volatile uint16_t s_strain_raw[2] = {2048U, 2048U};
static volatile uint16_t s_dac_bias[2] = {2048U, 2048U};
static volatile uint8_t s_calib_done = 0U;

static void delayShortNops(uint32_t count) {
    while (count-- > 0U) {
        __NOP();
    }
}

/* 切换 SPI1 至 TMC6460 模式 (CPOL=0, CPHA=1)，并锁死 KTH7823 片选 */
static void spi1SwitchToTmc(void) {
    HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_SET);
    while ((hspi1.Instance->SR & SPI_SR_BSY) != 0U) {
    }
    CLEAR_BIT(hspi1.Instance->CR1, SPI_CR1_SPE);
    MODIFY_REG(hspi1.Instance->CR1, SPI_CR1_CPOL | SPI_CR1_CPHA, SPI_CR1_CPHA);
    SET_BIT(hspi1.Instance->CR1, SPI_CR1_SPE);
    hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
}

/* 恢复 SPI1 至 KTH7823 模式 (CPOL=1, CPHA=1)，并锁死 TMC6460 片选 */
static void spi1SwitchToKth(void) {
    HAL_GPIO_WritePin(TMC_CS_GPIO_Port, TMC_CS_Pin, GPIO_PIN_SET);
    while ((hspi1.Instance->SR & SPI_SR_BSY) != 0U) {
    }
    CLEAR_BIT(hspi1.Instance->CR1, SPI_CR1_SPE);
    SET_BIT(hspi1.Instance->CR1, SPI_CR1_CPOL | SPI_CR1_CPHA);
    SET_BIT(hspi1.Instance->CR1, SPI_CR1_SPE);
    hspi1.Init.CLKPolarity = SPI_POLARITY_HIGH;
}

static bool kth7823SpiInit(void *ctx) {
    (void)ctx;
    HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_SET);
    spi1SwitchToKth();
    return true;
}

static bool kth7823SpiTransferU16(void *ctx, uint16_t tx_val, uint16_t *p_rx_val) {
    (void)ctx;
    if (p_rx_val == NULL) {
        return false;
    }

    spi1SwitchToKth();
    if (hspi1.State != HAL_SPI_STATE_READY) {
        hspi1.State = HAL_SPI_STATE_READY;
    }
    __HAL_SPI_CLEAR_OVRFLAG(&hspi1);
    while (__HAL_SPI_GET_FLAG(&hspi1, SPI_FLAG_RXNE)) {
        volatile uint8_t dummy = *(__IO uint8_t *)&hspi1.Instance->DR;
        (void)dummy;
    }

    uint8_t tx_buf[2] = {(uint8_t)(tx_val >> 8U), (uint8_t)(tx_val & 0xFFU)};
    uint8_t rx_buf[2] = {0U, 0U};

    HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_RESET);
    delayShortNops(50U);
    const HAL_StatusTypeDef st = HAL_SPI_TransmitReceive(&hspi1, tx_buf, rx_buf, 2U, 20U);
    delayShortNops(50U);
    HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_SET);
    delayShortNops(50U);

    if (st != HAL_OK) {
        return false;
    }
    *p_rx_val = (uint16_t)(((uint16_t)rx_buf[0] << 8U) | (uint16_t)rx_buf[1]);
    return true;
}

static bool strainGetRawAdc(void *ctx, uint8_t channel, uint16_t *p_raw_adc_lsb) {
    (void)ctx;
    if (p_raw_adc_lsb == NULL || channel >= 2U) {
        return false;
    }
    *p_raw_adc_lsb = s_strain_raw[channel];
    return true;
}

static bool strainSetDacBias(void *ctx, uint8_t channel, uint16_t dac_bias_lsb) {
    (void)ctx;
    if (channel >= 2U) {
        return false;
    }
    const uint16_t clamped = (dac_bias_lsb > 4095U) ? 4095U : dac_bias_lsb;
    s_dac_bias[channel] = clamped;
    return HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_12B_R, clamped) == HAL_OK;
}

static void hwDelayMs(void *ctx, uint32_t ms) {
    (void)ctx;
    HAL_Delay(ms);
}

static bool tmcSpiInit(void *ctx) {
    (void)ctx;
    HAL_GPIO_WritePin(TMC_CS_GPIO_Port, TMC_CS_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(DRV_EN_GPIO_Port, DRV_EN_Pin, GPIO_PIN_RESET);
    return true;
}

static bool tmcSpiTransfer(void *ctx, uint8_t *tx_rx_buf, size_t len) {
    (void)ctx;
    if (tx_rx_buf == NULL || len == 0U) {
        return false;
    }
    spi1SwitchToTmc();
    HAL_GPIO_WritePin(TMC_CS_GPIO_Port, TMC_CS_Pin, GPIO_PIN_RESET);
    const HAL_StatusTypeDef st = HAL_SPI_TransmitReceive(&hspi1, tx_rx_buf, tx_rx_buf, (uint16_t)len, 100U);
    HAL_GPIO_WritePin(TMC_CS_GPIO_Port, TMC_CS_Pin, GPIO_PIN_SET);
    spi1SwitchToKth();
    return st == HAL_OK;
}

static void tmcSetEnablePin(void *ctx, bool enable) {
    (void)ctx;
    HAL_GPIO_WritePin(DRV_EN_GPIO_Port, DRV_EN_Pin, enable ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static const Kth7823HwOps_t kKth7823HwOps = {
    .init = kth7823SpiInit,
    .transfer_u16 = kth7823SpiTransferU16,
};

static const StrainHwOps_t kStrainHwOps = {
    .init = NULL,
    .get_raw_adc = strainGetRawAdc,
    .set_dac_bias = strainSetDacBias,
    .delay_ms = hwDelayMs,
};

static const Tmc6460HwOps_t kTmc6460HwOps = {
    .init = tmcSpiInit,
    .spi_transfer = tmcSpiTransfer,
    .set_enable_pin = tmcSetEnablePin,
    .delay_ms = hwDelayMs,
};

void BspBend_BindTempAdcBuf(volatile uint16_t *temp_adc_buf) {
    s_temp_adc_buf = temp_adc_buf;
}

uint16_t BspBend_ZeroOffset_ReadFlash(void) {
    const uint64_t data = *(const volatile uint64_t *)BSP_BEND_ZERO_FLASH_ADDR;
    const uint16_t raw_offset = (uint16_t)(data & 0xFFFFU);
    return (raw_offset != 0xFFFFU) ? raw_offset : 0U;
}

void BspBend_ZeroOffset_WriteFlash(uint16_t offset) {
    HAL_FLASH_Unlock();
    FLASH_EraseInitTypeDef erase_cfg = {0};
    uint32_t page_error = 0U;
    erase_cfg.TypeErase = FLASH_TYPEERASE_PAGES;
    erase_cfg.Banks = FLASH_BANK_1;
    erase_cfg.Page = BSP_BEND_ZERO_FLASH_PAGE;
    erase_cfg.NbPages = 1U;
    if (HAL_FLASHEx_Erase(&erase_cfg, &page_error) == HAL_OK) {
        (void)HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, BSP_BEND_ZERO_FLASH_ADDR, (uint64_t)offset);
    }
    HAL_FLASH_Lock();
}

void BspBend_StrainSetCalibDone(bool done) {
    s_calib_done = done ? 1U : 0U;
}

uint16_t BspBend_StrainGetDacBias(uint8_t ch) {
    return (ch < 2U) ? s_dac_bias[ch] : 2048U;
}

const Kth7823HwOps_t *BspBend_GetKth7823HwOps(void) {
    return &kKth7823HwOps;
}

const StrainHwOps_t *BspBend_GetStrainHwOps(void) {
    return &kStrainHwOps;
}

const Tmc6460HwOps_t *BspBend_GetTmc6460HwOps(void) {
    return &kTmc6460HwOps;
}

Status_t BspBend_ReadTempAdc(void *ctx, uint16_t *out_raw) {
    (void)ctx;
    if (out_raw == NULL || s_temp_adc_buf == NULL) {
        return STATUS_ERR_PARAM;
    }
    *out_raw = *s_temp_adc_buf;
    return STATUS_OK;
}

uint32_t BspBend_GetTickMs(void *ctx) {
    (void)ctx;
    return HAL_GetTick();
}

/* ADC1/ADC2 注入中断：读取双路应变片原始值并乒乓切换 DAC1 偏置 */
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc) {
    if (hadc->Instance == ADC1) {
        s_strain_raw[0] = (uint16_t)HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1);
        if (s_calib_done != 0U) {
            (void)HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_12B_R, s_dac_bias[1]);
        }
    } else if (hadc->Instance == ADC2) {
        s_strain_raw[1] = (uint16_t)HAL_ADCEx_InjectedGetValue(&hadc2, ADC_INJECTED_RANK_1);
        if (s_calib_done != 0U) {
            (void)HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_12B_R, s_dac_bias[0]);
        }
    }
}
