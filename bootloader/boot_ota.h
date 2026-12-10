/**
  ******************************************************************************
  * @file    boot_ota.h
  * @brief   low_3 统一 Bootloader / OTA 试运行适配层头文件（基于 sdk::boot_record）
  * @details 通过注入 StorageHwOps_t 硬件操作表实现双扇区安全升级与超限自动回滚。
  ******************************************************************************
  */
#ifndef LOW3_BOOTLOADER_BOOT_OTA_H
#define LOW3_BOOTLOADER_BOOT_OTA_H

#include <stdbool.h>
#include <stdint.h>

#include "plat/base/status.h"
#include "sdk/ota/boot_record.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
  * @brief  Bootloader 启动仲裁：推进 OTA 试运行计数并判断是否允许跳转至 App
  * @note   在 Bootloader 跳转 App 前调用；若连续试运行超限未确认将自动回滚并置 out_allow_boot = false。
  * @param  hw_ops:           底层 Flash 读写擦除操作表指针（非空）
  * @param  hw_ctx:           透传给 hw_ops 的上下文指针（允许为 NULL）
  * @param  record_base_addr: 双扇区 BootRecord 存储区起始物理地址
  * @param  sector_size:      单个 Flash 扇区字节大小（须 > 0，例如 STM32G4 为 2048）
  * @param  out_allow_boot:   [输出] true 表示允许引导当前 App，false 表示禁止引导/触发回滚（非空）
  * @retval STATUS_OK:           仲裁完成，out_allow_boot 有效
  * @retval STATUS_ERR_PARAM:    空指针或 sector_size == 0
  * @retval STATUS_ERR_HARDWARE: Flash 读写异常或无有效 BootRecord 记录
  */
Status_t Low3_BootOta_DecideBoot(const StorageHwOps_t *hw_ops,
                                 void *hw_ctx,
                                 uint32_t record_base_addr,
                                 uint32_t sector_size,
                                 bool *out_allow_boot);

/**
  * @brief  App 稳定运行自检通过后调用：确认当前固件为正式版本（TRIAL -> CONFIRMED）
  * @note   建议在 App 初始化外设并完成通信自检后调用一次，支持幂等重复调用。
  * @param  hw_ops:           底层 Flash 读写擦除操作表指针（非空）
  * @param  hw_ctx:           透传给 hw_ops 的上下文指针（允许为 NULL）
  * @param  record_base_addr: 双扇区 BootRecord 存储区起始物理地址
  * @param  sector_size:      单个 Flash 扇区字节大小（须 > 0）
  * @retval STATUS_OK:           确认成功
  * @retval STATUS_ERR_PARAM:    空指针或 sector_size == 0
  * @retval STATUS_ERR_HARDWARE: 当前状态不可确认（如已回滚）或 Flash 写入失败
  */
Status_t Low3_BootOta_ConfirmApp(const StorageHwOps_t *hw_ops,
                                 void *hw_ctx,
                                 uint32_t record_base_addr,
                                 uint32_t sector_size);

#ifdef __cplusplus
}
#endif

#endif /* LOW3_BOOTLOADER_BOOT_OTA_H */
