#ifndef _KTH7823_H_
#define _KTH7823_H_

#include "main.h"
#include "spi.h"

#define FLASH_USER_START_ADDR   0x0801F800U  /* STM32G431 128KB Flash 第63页基地址 */
#define FLASH_USER_PAGE         63           /* 第63页 */

extern uint16_t g_hall_angle;
extern uint16_t g_kth7823_offset;

/* 供 STM32CubeMonitor 等调试工具实时观测波形的全局变量 (单位: 度 °) */
extern volatile float g_hall_angle_deg;
extern volatile float g_bend_angle;

/* ============================================================================
 * 霍尔传感器故障检测子状态位掩码与阈值定义 (对应 0x0101 / 0x0401)
 * ============================================================================ */
#define HALL_FAULT_NONE             0x00U /* 正常无故障 */
#define HALL_FAULT_NO_FEEDBACK      0x01U /* Bit0: SPI 通信超时/无反馈 */
#define HALL_FAULT_DISCONNECT       0x02U /* Bit1: 信号线断路/短路 (原始值持续卡死在 0x0000 或 0xFFFF) */
#define HALL_FAULT_DATA_ABNORMAL    0x04U /* Bit2: 采样数据异常/单步超限跳变 */

#define HALL_SPI_ERR_THRESHOLD      5U    /* 连续 5 次 SPI 无响应判定无反馈 */
#define HALL_STUCK_ERR_THRESHOLD    10U   /* 连续 10 次原始值卡死判定断线 */
#define HALL_JUMP_ERR_THRESHOLD     10U   /* 连续 10 次单周期跳变 >45° 判定数据异常 (增强手掰消抖抗扰) */
#define HALL_JUMP_COUNT_THRESHOLD   8192U /* 2ms 内最大合理跳变阈值 (8192 counts = 45.0°) */
#define HALL_RECOVERY_HEALTHY_CNT   50U   /* 连续 50 次 (100ms) 采样正常稳定判定自愈恢复 */

extern volatile uint8_t  g_hall_fault_status;         /* 当前霍尔故障状态位掩码 (HALL_FAULT_xxx) */
extern volatile uint8_t  g_hall_fault_just_triggered; /* 故障首次触发瞬时标志 (用于立即主动上报 CAN) */
extern volatile uint8_t  g_hall_just_recovered;       /* 霍尔自愈恢复瞬时标志 (用于通知主控解除故障) */
extern volatile uint8_t  g_hall_data_valid;           /* 当前霍尔数据有效标志 (1:有效, 0:异常拦截) */
extern volatile uint32_t g_hall_err_cnt;              /* 累计霍尔异常计数 */

void kth7823_init(void);
uint16_t kth7823_read(void);
void kth7823_clear_fault(void);
void kth7823_read_flash_offset(void);
void kth7823_save_zero_to_flash(uint16_t offset);

/* SPI 采样数据到角度转化函数 */
float kth7823_raw_to_angle(uint16_t raw_data);
float spi_data_to_angle(uint16_t raw_data);
float kth7823_read_angle(void);

#endif
