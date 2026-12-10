/**
  ******************************************************************************
  * @file    boot_ota.c
  * @brief   low_3 统一 Bootloader / OTA 试运行适配层实现（基于 sdk::boot_record）
  ******************************************************************************
  */

#include "boot_ota.h"

/** @addtogroup Low3_Bootloader_Exported_Functions
  * @{
  */

/**
  * @brief  Bootloader 启动仲裁：推进试运行状态机并输出是否允许跳转 App
  * @param  hw_ops:           Flash 硬件操作表指针（非空）
  * @param  hw_ctx:           硬件上下文指针
  * @param  record_base_addr: 双扇区 BootRecord 起始地址
  * @param  sector_size:      单扇区大小 (字节，> 0)
  * @param  out_allow_boot:   [输出] 是否允许跳转 App（非空）
  * @retval STATUS_OK / STATUS_ERR_PARAM / STATUS_ERR_HARDWARE
  */
Status_t Low3_BootOta_DecideBoot(const StorageHwOps_t *hw_ops,
                                 void *hw_ctx,
                                 uint32_t record_base_addr,
                                 uint32_t sector_size,
                                 bool *out_allow_boot) {
    if (hw_ops == NULL || out_allow_boot == NULL || sector_size == 0U) {
        return STATUS_ERR_PARAM;
    }

    const BootRecord_Store_t store =
        BootRecord_MakeStore(hw_ops, hw_ctx, record_base_addr, sector_size);
    BootRecord_t rec;
    bool allow = false;

    if (!BootRecord_AdvanceTrial(&store, &rec, &allow)) {
        *out_allow_boot = false;
        return STATUS_ERR_HARDWARE;
    }

    *out_allow_boot = allow;
    return STATUS_OK;
}

/**
  * @brief  App 确认当前试运行镜像有效，将其持久化标记为 CONFIRMED
  * @param  hw_ops:           Flash 硬件操作表指针（非空）
  * @param  hw_ctx:           硬件上下文指针
  * @param  record_base_addr: 双扇区 BootRecord 起始地址
  * @param  sector_size:      单扇区大小 (字节，> 0)
  * @retval STATUS_OK / STATUS_ERR_PARAM / STATUS_ERR_HARDWARE
  */
Status_t Low3_BootOta_ConfirmApp(const StorageHwOps_t *hw_ops,
                                 void *hw_ctx,
                                 uint32_t record_base_addr,
                                 uint32_t sector_size) {
    if (hw_ops == NULL || sector_size == 0U) {
        return STATUS_ERR_PARAM;
    }

    const BootRecord_Store_t store =
        BootRecord_MakeStore(hw_ops, hw_ctx, record_base_addr, sector_size);
    if (!BootRecord_Confirm(&store)) {
        return STATUS_ERR_HARDWARE;
    }
    return STATUS_OK;
}

/**
  * @}
  */
