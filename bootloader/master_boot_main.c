/**
  ******************************************************************************
  * @file    master_boot_main.c
  * @brief   主控板 Bootloader 主入口（STM32G474，0x08000000，32KB）
  * @details 架构职责：
  *          - 位于 STM32G474 复位向量入口（Layer 3 独立可执行程序，CMake 目标 master_boot）；
  *          - 直接调用 Layer 2 sdk::boot_record（BootRecord_MakeStore / BootRecord_AdvanceTrial）
  *            与 bsp/common/ota_flash 实现双 Bank 试运行计数、超时自动回滚、Bank2->Bank1 搬运；
  *          - 校验 Bank1 App（0x08008000）栈顶与复位向量合法后关中断并安全跳转。
  * @note    用法说明：OTA 模式时，先烧录 master_boot.bin 到 0x08000000，再烧录或
  *          通过上位机推送 low_master_ota_app.ota（链接地址 0x08008000）。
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
