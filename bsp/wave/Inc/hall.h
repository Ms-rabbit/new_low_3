#ifndef __HALL_H_
#define __HALL_H_

#include "spi.h"
#include "main.h"

#define FLASH_USER_START_ADDR   0x0801F800   // ?????????
#define FLASH_USER_PAGE         63           // ? 63 ?

extern uint16_t hall_angle;
extern uint8_t hall_calibrate_flag;
extern uint16_t hall_offset;

// SPI 诊断变量
extern volatile HAL_StatusTypeDef g_spi_status;
extern volatile uint8_t  g_spi_rx_buf[2];
extern volatile uint16_t g_spi_raw_angle;
extern volatile uint32_t g_spi_ok_cnt;
extern volatile uint32_t g_spi_err_cnt;
extern volatile uint32_t g_spi_sr;

/* ============================================================================
 * 霍尔传感器故障检测子状态位掩码与阈值定义 (对应 0x0101 / 0x0102 / 0x0401)
 * ============================================================================ */
#define HALL_FAULT_NONE             0x00U /* 正常无故障 */
#define HALL_FAULT_NO_FEEDBACK      0x01U /* Bit0: SPI 通信超时/无反馈 */
#define HALL_FAULT_DISCONNECT       0x02U /* Bit1: 信号线断路/短路 (原始值持续卡死在 0x0000 或 0xFFFF) */
#define HALL_FAULT_DATA_ABNORMAL    0x04U /* Bit2: 采样数据异常/单步超限跳变 */
#define HALL_FAULT_ZERO_OFFSET      0x08U /* Bit3: 零点偏移未标定或超限 (0x0102) */

#define HALL_SPI_ERR_THRESHOLD      20U   /* 连续 20 次(20ms) SPI 无响应判定无反馈 (过滤毛刺) */
#define HALL_STUCK_ERR_THRESHOLD    30U   /* 连续 30 次(30ms) 原始值卡死判定断线 */
#define HALL_JUMP_ERR_THRESHOLD     20U   /* 连续 20 次(20ms) 单周期跳变超限判定数据异常 (过滤直流电机换相火花干扰) */
#define HALL_JUMP_COUNT_THRESHOLD   4096U /* 1ms 内最大合理跳变阈值 (4096 counts = 22.5°) */

extern volatile uint8_t g_hall_fault_status;         /* 当前霍尔故障状态位掩码 (HALL_FAULT_xxx) */
extern volatile uint8_t g_hall_fault_just_triggered; /* 故障首次触发瞬时标志 (用于立即主动上报 CAN) */
extern volatile uint8_t g_hall_fault_recovered;      /* 故障自愈恢复标志 (用于向主控发送 0x0000 解除故障) */
extern volatile uint8_t g_hall_zero_offset_fault;    /* 零点偏移超限/未标定标志 (对应 0x0102) */
extern volatile uint8_t g_hall_data_valid;           /* 当前霍尔数据有效标志 (1:有效, 0:异常拦截) */

void hall_init(void);
uint16_t hall_read_angle(void);
void hall_clear_fault(void);
void Write_Flash_Raw(uint16_t value);
void Read_Flash_Offset(void);


#endif
