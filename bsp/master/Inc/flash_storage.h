/**
  ******************************************************************************
  * @file    flash_storage.h
  * @brief   主控板（STM32G474）系统运行参数 Flash 掉电存储接口（Layer 3 BSP）
  * @details 架构职责：
  *          - 将主控板运行参数（关节软限位、导纳 M/B/K 参数、传感器滤波系数、
  *            保护阈值等）打包写入 STM32G474 内部 Flash 末页（Page 255，0x0807F800）；
  *          - 使用魔数（0x48414E44 "HAND"）、版本号与 CRC 校验确保掉电不损坏。
  * @note    用法说明：
  *          1. 上电由 app/master/main.c 调用 Flash_LoadConfig() 加载参数（校验失败自动用默认值）；
  *          2. 上位机下发保存指令时，protocol/master/protocol.c 调用 Flash_SaveConfig() 落盘。
  ******************************************************************************
  */
#ifndef __FLASH_STORAGE_H
#define __FLASH_STORAGE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stdint.h"
#include "stm32g4xx_hal.h"

#define CONFIG_MAGIC_WORD   0x48414E44U /* ASCII "HAND" */
#define CONFIG_STRUCT_VER   0x00010001U /* 数据结构版本号 v1.0.1 */

/* STM32G474RETx 最后一页 Page 255 基地址 (512KB Flash, 每页 2KB) */
#define FLASH_STORAGE_ADDR  0x0807F800U

#pragma pack(push, 1)

/**
 * @brief 掉电保存配置块结构体
 * 包含魔数、结构版本、擦写计数器、业务参数载荷与 CRC32
 */
typedef struct {
    uint32_t magic;          /* 0x48414E44 */
    uint32_t struct_ver;     /* 0x00010001 */
    uint32_t write_counter;  /* 写入计数器 */

    /* 1. 系统与通信参数 */
    uint16_t telemetry_period_ms;
    uint8_t  telemetry_mode;
    uint16_t comm_timeout_ms;
    uint8_t  comm_timeout_policy;
    uint8_t  strain_fault_policy;

    /* 2. 运动控制参数 */
    int16_t  joint_min_limit[5]; /* 0.01° */
    int16_t  joint_max_limit[5]; /* 0.01° */
    uint32_t bend_max_vel;       /* pulse/s */
    uint16_t wave_pid_kp;        /* 0.01 */

    /* 3. 力控参数 (J1~J3) */
    uint16_t max_force_mN[3];    /* mN */
    uint16_t stiffness_Kp[3];    /* 0.01 N/° */
    uint16_t sensitivity_mN[3];  /* mN */

    /* 4. 应变片标定参数 */
    int16_t  strain_zero_offset[6]; /* S1, S2 for J1~J3 */
    uint16_t strain_scale;          /* 0.0001 N/ct, 默认 85 即 0.0085 */

    /* 5. 霍尔零点标定参数 (J1~J5) */
    uint16_t hall_zero_offset[5];

    /* 6. 滤波参数 */
    uint8_t  filter_alpha_wave; /* 0.01, 默认 35 即 0.35 */
    uint8_t  filter_alpha_kth;  /* 0.01, 默认 30 即 0.30 */
    uint8_t  filter_alpha_temp; /* 0.01, 默认 15 即 0.15 */
    uint16_t ekf_q;             /* 0.001, 默认 50 即 0.050 */
    uint16_t ekf_r;             /* 0.01, 默认 1012 即 10.12 */

    /* 7. 导纳控制参数 */
    uint16_t adm_damp_B[3];     /* 0.0001 N·s/° (500 -> 0.05) */
    uint16_t adm_mass_M[3];     /* 1e-6 N·s²/° (2000 -> 0.002) */
    uint16_t adm_max_offset;    /* 0.01° (1500 -> 15.00°) */
    uint8_t  adm_enable;        /* 0: 禁用, 1: 启用 */
    uint8_t  reserved[9];       /* 预留扩展 (24 - 15 = 9 字节) */

    uint32_t crc32;             /* 前序字节 CRC32 校验 */
} Flash_Config_Block_t;

#pragma pack(pop)

/* 全局运行时配置变量声明 */
extern int16_t  g_joint_min_limit_0_01deg[5];
extern int16_t  g_joint_max_limit_0_01deg[5];
extern uint32_t g_bend_max_velocity;
extern uint16_t g_wave_pid_kp;

extern int16_t  g_strain_zero_offset[6];
extern uint16_t g_strain_scale_factor;
extern uint16_t g_hall_zero_offset[5];

extern uint8_t  g_filter_alpha_wave;
extern uint8_t  g_filter_alpha_kth;
extern uint8_t  g_filter_alpha_temp;
extern uint16_t g_filter_ekf_q;
extern uint16_t g_filter_ekf_r;

/* 接口函数 */
void FlashStorage_Init(void);
uint8_t FlashStorage_Save(void);
void FlashStorage_RestoreDefault(void);
uint32_t FlashStorage_CalculateCRC32(const uint8_t *data, uint32_t length);

#ifdef __cplusplus
}
#endif

#endif /* __FLASH_STORAGE_H */
