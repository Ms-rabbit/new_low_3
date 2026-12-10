#include "hall.h"

uint16_t hall_angle;
uint8_t hall_calibrate_flag;
uint16_t hall_offset;

/* 霍尔传感器故障检测状态变量 */
volatile uint8_t g_hall_fault_status         = HALL_FAULT_NONE;
volatile uint8_t g_hall_fault_just_triggered = 0U;
volatile uint8_t g_hall_fault_recovered      = 0U;
volatile uint8_t g_hall_zero_offset_fault    = 0U;
volatile uint8_t g_hall_data_valid           = 1U;

static uint8_t  s_no_fb_cnt         = 0U;
static uint8_t  s_disc_cnt          = 0U;
static uint8_t  s_jump_cnt          = 0U;
static uint8_t  s_first_sample_done = 0U;
static uint16_t s_prev_raw_angle    = 0U;
static uint16_t s_last_valid_angle  = 0U;

void hall_init(void)
{
	HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_SET);
	g_hall_fault_status         = HALL_FAULT_NONE;
	g_hall_fault_just_triggered = 0U;
	g_hall_zero_offset_fault    = 0U;
	g_hall_data_valid           = 1U;
	s_no_fb_cnt                 = 0U;
	s_disc_cnt                  = 0U;
	s_jump_cnt                  = 0U;
	s_first_sample_done         = 0U;
	s_prev_raw_angle            = 0U;
	s_last_valid_angle          = 0U;
	Read_Flash_Offset();
}

static void hall_delay_ns(uint32_t count)
{
    while(count--) {
        __NOP();
    }
}

uint16_t hall_read_angle(void)
{
    uint8_t tx_buf[2] __ALIGNED(4) = {0x00, 0x00};
    uint8_t rx_buf[2] __ALIGNED(4) = {0x00, 0x00};
    // s_last_valid_angle 统一提升至文件静态作用域，支持清故障与重初始化复位
    uint8_t new_fault = HALL_FAULT_NONE;
    uint8_t sample_ok = 1U;

    // 0. 核心防护：恢复可能因异常卡死的 SPI 状态，清空残留 FIFO 与溢出(OVR)标志
    if (hspi1.State != HAL_SPI_STATE_READY)
    {
        hspi1.State = HAL_SPI_STATE_READY;
    }
    __HAL_SPI_CLEAR_OVRFLAG(&hspi1);
    __HAL_SPI_CLEAR_MODFFLAG(&hspi1);
    while (__HAL_SPI_GET_FLAG(&hspi1, SPI_FLAG_RXNE))
    {
        volatile uint8_t dummy = *(__IO uint8_t *)&hspi1.Instance->DR;
        (void)dummy;
    }

    // 1. 片选拉低，满足 KTH7823 建立时间 t_CSS (>= 120ns)
    HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_RESET);
    hall_delay_ns(50);

    // 2. SPI 收发 16 位角度数据 (超时时间设为 20ms，避免因中断延迟导致误判超时)
    g_spi_status = HAL_SPI_TransmitReceive(&hspi1, tx_buf, rx_buf, 2, 20);
    g_spi_sr = hspi1.Instance->SR;

    // 3. 满足保持时间 t_CSH 后拉高片选，并给与芯片休止时间
    hall_delay_ns(50);
    HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_SET);
    hall_delay_ns(50);

    // 4. 保存原始接收数据供实时监控
    g_spi_rx_buf[0] = rx_buf[0];
    g_spi_rx_buf[1] = rx_buf[1];

    if (g_spi_status == HAL_OK)
    {
        g_spi_ok_cnt++;
        s_no_fb_cnt = 0U;
        g_spi_raw_angle = (uint16_t)((rx_buf[0] << 8) | rx_buf[1]);

        /* 检测霍尔传感器断线 (MISO 悬空高电平持续全 1: 0xFFFF) */
        if (!s_first_sample_done && (g_spi_raw_angle == 0x0000U || g_spi_raw_angle == 0xFFFFU))
        {
            /* 上电建立初期芯片未就绪时 MISO 上拉为 0xFFFF 或 0x0000，忽略该暂态，防止开机误报断线 */
            sample_ok = 0U;
        }
        else if (g_spi_raw_angle == 0xFFFFU)
        {
            sample_ok = 0U;
            g_spi_err_cnt++;
            if (s_disc_cnt < 255U) {
                s_disc_cnt++;
            }
            if (s_disc_cnt >= HALL_STUCK_ERR_THRESHOLD) {
                new_fault |= HALL_FAULT_DISCONNECT;
            }
        }
        else
        {
            s_disc_cnt = 0U;

            /* 检测霍尔传感器数据异常 (1ms 内单步物理不可能的突变 > 45°) */
            if (s_first_sample_done)
            {
                int16_t diff = (int16_t)(g_spi_raw_angle - s_last_valid_angle);
                uint16_t abs_diff = (diff >= 0) ? (uint16_t)diff : (uint16_t)(-diff);
                if (abs_diff > (HALL_JUMP_COUNT_THRESHOLD * 2))
                {
                    int16_t step_diff = (int16_t)(g_spi_raw_angle - s_prev_raw_angle);
                    uint16_t abs_step = (step_diff >= 0) ? (uint16_t)step_diff : (uint16_t)(-step_diff);
                    if (abs_step <= (HALL_JUMP_COUNT_THRESHOLD * 2))
                    {
                        /* 连续两次采样稳定在新位置，说明是真实物理角度更新而非单次毛刺，同步基准防死锁 */
                        s_jump_cnt = 0U;
                    }
                    else
                    {
                        sample_ok = 0U;
                        g_spi_err_cnt++;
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
            s_prev_raw_angle = g_spi_raw_angle;
        }
    }
    else
    {
        sample_ok = 0U;
        g_spi_err_cnt++;
        __HAL_SPI_CLEAR_OVRFLAG(&hspi1);
        if (s_no_fb_cnt < 255U) {
            s_no_fb_cnt++;
        }
        if (s_no_fb_cnt >= HALL_SPI_ERR_THRESHOLD) {
            new_fault |= HALL_FAULT_NO_FEEDBACK;
        }
    }

    /* 更新故障锁存状态与数据有效性标志 (遵循 BRGL026: 拦截无效数据，保持最后有效角度) */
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
        s_last_valid_angle = g_spi_raw_angle;
        s_first_sample_done = 1U;
        g_hall_data_valid = 1U;
        if (g_hall_fault_status != HALL_FAULT_NONE) {
            g_hall_fault_recovered = 1U;
        }
        g_hall_fault_status = HALL_FAULT_NONE;
    }

    return s_last_valid_angle;
}

void hall_clear_fault(void)
{
    s_no_fb_cnt = 0U;
    s_disc_cnt  = 0U;
    s_jump_cnt  = 0U;
    s_first_sample_done = 0U;
    s_last_valid_angle  = 0U;
    g_hall_fault_status = HALL_FAULT_NONE;
    g_hall_fault_just_triggered = 0U;
    g_hall_fault_recovered = 1U;
    g_hall_zero_offset_fault = 0U;
    g_hall_data_valid = 1U;
    (void)hall_read_angle();
}

void Write_Flash_Raw(uint16_t value)
{
    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);
    
    FLASH_EraseInitTypeDef EraseInitStruct;
    uint32_t PageError;
    
    EraseInitStruct.TypeErase = FLASH_TYPEERASE_PAGES;
    EraseInitStruct.Banks = FLASH_BANK_1;
    EraseInitStruct.Page = FLASH_USER_PAGE; 
    EraseInitStruct.NbPages = 1;
    
    if (HAL_FLASHEx_Erase(&EraseInitStruct, &PageError)!= HAL_OK)
    {
				HAL_FLASH_Lock();
        return;
		}
		
		uint64_t double_word = (uint64_t)value;
		HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, FLASH_USER_START_ADDR, double_word);
    
    HAL_FLASH_Lock();
}

void Read_Flash_Offset(void)
{
    uint32_t data = *(uint32_t*)FLASH_USER_START_ADDR;
    
    if (data != 0xFFFFFFFFU && (uint16_t)data != 0xFFFFU) {
        hall_offset = (uint16_t)data;
        g_hall_zero_offset_fault = 0U;
    } else {
        hall_offset = 0U;
        g_hall_zero_offset_fault = 0U;
    }
}
