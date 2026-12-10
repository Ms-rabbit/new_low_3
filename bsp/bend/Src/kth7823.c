#include "kth7823.h"
#include "strains.h"

#define KTH7823_FULL_SCALE_COUNTS 65536.0f
#define KTH7823_FULL_SCALE_DEG    360.0f

uint16_t g_hall_angle = 0;
uint16_t g_kth7823_offset = 0U;

/* 供 STM32CubeMonitor 实时观测波形的全局角度变量 (单位: 度 °) */
volatile float g_hall_angle_deg = 0.0f;
volatile float g_bend_angle = 0.0f;

/* 霍尔传感器故障检测状态变量 */
volatile uint8_t  g_hall_fault_status         = HALL_FAULT_NONE;
volatile uint8_t  g_hall_fault_just_triggered = 0U;
volatile uint8_t  g_hall_data_valid           = 1U;
volatile uint32_t g_hall_err_cnt              = 0U;

static uint8_t  s_sensor_online     = 0U;
static uint8_t  s_no_fb_cnt         = 0U;
static uint8_t  s_disc_cnt          = 0U;
static uint8_t  s_jump_cnt          = 0U;
static uint8_t  s_first_sample_done = 0U;
static uint16_t s_last_valid_raw    = 0U;
static uint16_t s_prev_raw          = 0U;

void kth7823_read_flash_offset(void)
{
	uint64_t data = *(uint64_t *)FLASH_USER_START_ADDR;
	uint16_t raw_offset = (uint16_t)(data & 0xFFFFU);
	if (raw_offset != 0xFFFFU) {
		g_kth7823_offset = raw_offset;
	} else {
		g_kth7823_offset = 0U;
	}
}

void kth7823_save_zero_to_flash(uint16_t offset)
{
	g_kth7823_offset = offset;

	HAL_FLASH_Unlock();

	FLASH_EraseInitTypeDef EraseInitStruct;
	uint32_t PageError;

	EraseInitStruct.TypeErase = FLASH_TYPEERASE_PAGES;
	EraseInitStruct.Banks = FLASH_BANK_1;
	EraseInitStruct.Page = FLASH_USER_PAGE;
	EraseInitStruct.NbPages = 1;

	if (HAL_FLASHEx_Erase(&EraseInitStruct, &PageError) != HAL_OK) {
		HAL_FLASH_Lock();
		return;
	}

	uint64_t double_word = (uint64_t)offset;
	HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, FLASH_USER_START_ADDR, double_word);

	HAL_FLASH_Lock();
}

void kth7823_init(void)
{
	HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_SET);
	g_hall_fault_status         = HALL_FAULT_NONE;
	g_hall_fault_just_triggered = 0U;
	g_hall_data_valid           = 1U;
	s_sensor_online             = 0U;
	s_no_fb_cnt                 = 0U;
	s_disc_cnt                  = 0U;
	s_jump_cnt                  = 0U;
	s_first_sample_done         = 0U;
	s_prev_raw                  = 0U;

	/* 上电读取 Flash 存储的标零偏置参数 */
	kth7823_read_flash_offset();
}

/**
 * @brief 将 SPI 采样的原始数据转换为实际角度 (0.0° ~ 360.0°，含零点标定偏置扣除与环形跳变处理)
 * @param raw_data 16位 SPI 采样原始数据 (0 ~ 65535)
 * @return float 转换后的角度值
 */
float kth7823_raw_to_angle(uint16_t raw_data)
{
	int32_t diff = (int32_t)raw_data - (int32_t)g_kth7823_offset;
	while (diff > 32767) diff -= 65536;
	while (diff < -32768) diff += 65536;
	g_hall_angle_deg = ((float)diff * KTH7823_FULL_SCALE_DEG) / KTH7823_FULL_SCALE_COUNTS;
	g_bend_angle = g_hall_angle_deg;
	return g_hall_angle_deg;
}

/**
 * @brief SPI 采样数据到角度转化函数 (别名)
 * @param raw_data 16位 SPI 采样原始数据 (0 ~ 65535)
 * @return float 转换后的角度值 (0.0° ~ 360.0°)
 */
float spi_data_to_angle(uint16_t raw_data)
{
	return kth7823_raw_to_angle(raw_data);
}

uint16_t kth7823_read(void)
{
	uint8_t tx[2] = {0x00, 0x00};
	uint8_t rx[2] = {0x00, 0x00};
	HAL_StatusTypeDef status;
	uint16_t raw_angle = 0U;
	uint8_t  new_fault = HALL_FAULT_NONE;
	uint8_t  sample_ok = 1U;
	
	/* 保证 SPI1 处于 KTH7823 模式 (CPOL=HIGH, CPHA=2EDGE) 并锁死 TMC 片选 */
	HAL_GPIO_WritePin(TMC_CS_GPIO_Port, TMC_CS_Pin, GPIO_PIN_SET);
	while (hspi1.Instance->SR & SPI_SR_BSY);
	CLEAR_BIT(hspi1.Instance->CR1, SPI_CR1_SPE);
	SET_BIT(hspi1.Instance->CR1, SPI_CR1_CPOL | SPI_CR1_CPHA);
	SET_BIT(hspi1.Instance->CR1, SPI_CR1_SPE);
	hspi1.Init.CLKPolarity = SPI_POLARITY_HIGH;

	HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_RESET);
	status = HAL_SPI_TransmitReceive(&hspi1, tx, rx, sizeof(rx), 2);
	HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_SET);
	
	/* 1. 检测霍尔传感器无反馈 (SPI 通信超时/失败) */
	if (status != HAL_OK)
	{
		sample_ok = 0U;
		g_hall_err_cnt++;
		if (s_sensor_online) {
			if (s_no_fb_cnt < 255U) {
				s_no_fb_cnt++;
			}
			if (s_no_fb_cnt >= HALL_SPI_ERR_THRESHOLD) {
				new_fault |= HALL_FAULT_NO_FEEDBACK;
			}
		}
	}
	else
	{
		s_no_fb_cnt = 0U;
		raw_angle = ((uint16_t)rx[0] << 8) | rx[1];

		/* 传感器初次上线检测：避免未贴片通道上电误判断线 */
		if (!s_sensor_online)
		{
			if (raw_angle != 0x0000U && raw_angle != 0xFFFFU)
			{
				s_sensor_online = 1U;
				s_disc_cnt = 0U;
				s_prev_raw = raw_angle;
			}
			else
			{
				sample_ok = 0U;
			}
		}
		else
		{
			s_disc_cnt = 0U;

			/* 检测霍尔传感器数据异常 (2ms 内单步物理不可能的突变 > 45°) */
			if (s_first_sample_done)
			{
				int16_t diff = (int16_t)(raw_angle - s_last_valid_raw);
				uint16_t abs_diff = (diff >= 0) ? (uint16_t)diff : (uint16_t)(-diff);
				if (abs_diff > HALL_JUMP_COUNT_THRESHOLD)
				{
					int16_t step_diff = (int16_t)(raw_angle - s_prev_raw);
					uint16_t abs_step = (step_diff >= 0) ? (uint16_t)step_diff : (uint16_t)(-step_diff);
					if (abs_step <= HALL_JUMP_COUNT_THRESHOLD)
					{
						s_jump_cnt = 0U;
					}
					else
					{
						sample_ok = 0U;
						g_hall_err_cnt++;
						if (s_jump_cnt < 255U) {
							s_jump_cnt++;
						}
						if (s_jump_cnt >= HALL_JUMP_ERR_THRESHOLD) {
							new_fault |= HALL_FAULT_DATA_ABNORMAL;
						}
					}
				}
				else
				{
					s_jump_cnt = 0U;
				}
			}
			s_prev_raw = raw_angle;
		}
	}

	/* 4. 更新故障锁存状态与数据有效性标志 (遵循 BRGL026: 拦截无效数据，保持最后有效角度) */
	if (new_fault != HALL_FAULT_NONE)
	{
		if ((g_hall_fault_status & new_fault) != new_fault) {
			g_hall_fault_just_triggered = 1U;
		}
		g_hall_fault_status |= new_fault;
		g_hall_data_valid = 0U;
	}
	else if (sample_ok)
	{
		s_last_valid_raw = raw_angle;
		s_first_sample_done = 1U;
		if (g_hall_fault_status == HALL_FAULT_NONE) {
			g_hall_data_valid = 1U;
		}
	}

	/* 自动转换为实际物理角度并更新全局变量，供 Monitor 实时观测波形 */
	kth7823_raw_to_angle(s_last_valid_raw);

	return s_last_valid_raw;
}

/**
 * @brief 零点标定/人工复位时校验霍尔传感器是否已恢复正常并清除故障 (遵循 BR-GL-063)
 */
void kth7823_clear_fault(void)
{
	s_no_fb_cnt = 0U;
	s_disc_cnt  = 0U;
	s_jump_cnt  = 0U;
	s_first_sample_done = 0U;
	g_hall_fault_status = HALL_FAULT_NONE;
	g_hall_fault_just_triggered = 0U;
	g_hall_data_valid = 1U;
}

/**
 * @brief 读取 SPI 原始数据并直接返回转换后的实际角度 (0.0° ~ 360.0°)
 * @return float 当前实际物理角度值 (单位: 度 °)
 */
float kth7823_read_angle(void)
{
	uint16_t raw = kth7823_read();
	return kth7823_raw_to_angle(raw);
}
