/**
  ******************************************************************************
  * @file    master_boot_main.c
  * @brief   STM32G474 主控 Bootloader 入口（0x08000000, 32KB）
  * @details 直接接入 Layer 2 sdk::boot_record 与 ota_flash 硬件适配层：
  *          负责试运行仲裁、向量表校验与安全跳转至 Bank1 App 区（0x08008000）。
  ******************************************************************************
  */

#include "ota_flash.h"
#include "ota_shared.h"
#include "sdk/ota/boot_record.h"
#include "stm32g4xx_hal.h"

#include <string.h>

static int bootFlashRead(void *ctx, uint32_t addr, void *dst, uint32_t len) {
    (void)ctx;
    if (dst == NULL || len == 0U) {
        return -1;
    }
    memcpy(dst, (const void *)(uintptr_t)addr, len);
    return 0;
}

static int bootFlashProgram8(void *ctx, uint32_t addr, uint64_t value) {
    (void)ctx;
    return Ota_FlashWrite(addr, (const uint8_t *)&value, sizeof(value)) ? 0 : -1;
}

static int bootFlashEraseBlock(void *ctx, uint32_t addr) {
    (void)ctx;
    return Ota_FlashEraseRange(addr, (OTA_META_ADDR_B - OTA_META_ADDR_A)) ? 0 : -1;
}

static const StorageHwOps_t kMasterBootFlashOps = {
    .begin_read = NULL,
    .end_read = NULL,
    .begin_write = NULL,
    .end_write = NULL,
    .read = bootFlashRead,
    .program8 = bootFlashProgram8,
    .erase_block = bootFlashEraseBlock,
};

void SysTick_Handler(void) {
    HAL_IncTick();
}

int main(void) {
    HAL_Init();

    volatile uint32_t *const sram_flag = (volatile uint32_t *)OTA_SRAM_FLAG_ADDR;
    const bool stay_in_boot = (*sram_flag == OTA_SRAM_BOOT_MAGIC);
    if (stay_in_boot) {
        *sram_flag = 0U;
    }

    const BootRecord_Store_t boot_store = BootRecord_MakeStore(
        &kMasterBootFlashOps, NULL, OTA_META_ADDR_A, (OTA_META_ADDR_B - OTA_META_ADDR_A));
    BootRecord_t rec;
    bool allow_boot = true;
    const StorageBlock_Result_t res = BootRecord_AdvanceTrial(&boot_store, &rec, &allow_boot);
    /* 首次空白 Meta 页（无记录）允许直接引导已有有效 App */
    if (res != STORAGE_BLOCK_OK) {
        allow_boot = true;
    }

    if (!stay_in_boot && allow_boot && Ota_IsVectorTablePlausible(APP_FLASH_ADDR)) {
        Ota_JumpToApp(APP_FLASH_ADDR);
    }

    /* 停留在 Bootloader 等待后续 OTA 烧录或复位 */
    for (;;) {
        __WFI();
    }
}
