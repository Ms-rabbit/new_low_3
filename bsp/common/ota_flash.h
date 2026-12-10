/**
  ******************************************************************************
  * @file    ota_flash.h
  * @brief   STM32G4 系列公共 OTA Flash 底层读写与 CRC32 校验接口（Layer 3 BSP）
  * @details 架构职责：
  *          - 为主控（STM32G474）和手指板（STM32G431）的 App 与 Bootloader 提供统一的
  *            内部 Flash 擦除、64-bit 双字编程、镜像校验、SRAM 跳 Boot 标志读写及 IEEE 802.3 CRC32；
  *          - 同时向 bootloader/master_boot_main.c 提供 sdk::boot_record 所需的 StorageHwOps_t 适配。
  * @note    用法说明：
  *          - App 端收到 OTA 升级指令后，通过本模块写入待升级区或置位 SRAM 标志并软复位；
  *          - Bootloader 端通过本模块校验/搬运镜像并执行安全跳转。
  ******************************************************************************
  */
#ifndef __OTA_FLASH_H
#define __OTA_FLASH_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32g4xx_hal.h"
#include "ota_shared.h"

/* 标准 IEEE 802.3 CRC32 (多项式 0xEDB88320，与 Python zlib.crc32 / C# 一致) */
uint32_t Ota_CalcCrc32(const uint8_t *data, uint32_t len);
uint32_t Ota_CalcFlashCrc32(uint32_t flash_addr, uint32_t len);

/* STM32G4 Flash 区域按页擦除与 64-bit Double-Word 对齐编程 */
bool     Ota_FlashEraseRange(uint32_t start_addr, uint32_t byte_len);
bool     Ota_FlashWrite(uint32_t dst_addr, const uint8_t *src, uint32_t len);

/* 校验存储于 flash_storage_addr 处的固件向量表栈顶/复位入口(指向 APP_FLASH_ADDR 执行区)及 CRC32 */
bool     Ota_IsVectorTablePlausible(uint32_t flash_storage_addr);
bool     Ota_VerifyAppImage(uint32_t flash_storage_addr, uint32_t image_size, uint32_t expected_crc);

/* 清理中断/SysTick/外设并通过寄存器级汇编安全切换 MSP 跳转至 App */
void     Ota_JumpToApp(uint32_t app_addr);

/* Master 双页交替 Meta 读写辅助接口 (Bootloader 与 App 共用) */
#if defined(STM32G474xx)
bool     Ota_MasterLoadMeta(Ota_Meta_t *out_meta);
bool     Ota_MasterSaveMeta(Ota_Meta_t *meta);
#endif

/* Finger Page 61 Meta 读写与 Page 62 硬件身份只读识别接口 */
#if defined(STM32G431xx)
bool     Ota_FingerLoadMeta(Ota_Meta_t *out_meta);
bool     Ota_FingerSaveMeta(Ota_Meta_t *meta);
void     Ota_FingerDetectIdentityFromCfgPage(uint8_t *out_dev_id, uint8_t *out_hw_type);
#endif

/* STM32G4 FDCAN DLC 编码 (0x0~0xF) 与真实字节长度双向转换 */
uint8_t  Ota_FdcanDlcToBytes(uint32_t dlc_code);
uint32_t Ota_BytesToFdcanDlc(uint8_t payload_len, uint8_t *out_padded_len);

#ifdef __cplusplus
}
#endif

#endif /* __OTA_FLASH_H */
