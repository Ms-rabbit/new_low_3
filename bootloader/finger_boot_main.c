/**
  ******************************************************************************
  * @file    finger_boot_main.c
  * @brief   手指板通用 Bootloader 主入口（STM32G431，0x08000000，16KB，Bend/Wave 共用）
  * @details 架构职责：
  *          - 位于 STM32G431 复位向量入口（Layer 3 独立可执行程序，CMake 目标 finger_boot）；
  *          - 上电检查 SRAM 魔数（OTA_SRAM_FLAG_ADDR）与 App 区（0x08004000）向量表合法性；
  *          - 进入升级态时通过 FDCAN 接收主控分包镜像并写入 App 区，严格避让 Page 61/62/63
  *            （OTA 元数据、节点配置、霍尔零点标定）；完成后校验 CRC32 并跳转至 App。
  * @note    用法说明：量产或 OTA 模式时，先烧录 finger_boot.bin 到 0x08000000，再烧录或
  *          通过 OTA 推送 *_ota_app.bin（链接地址 0x08004000）。
  ******************************************************************************
  */

#include "ota_flash.h"
#include "ota_shared.h"
#include "stm32g4xx_hal.h"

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

    /* 只读识别本节点硬件身份（严禁擦写 Page 62 / Page 63） */
    uint8_t dev_id = 0U;
    uint8_t hw_type = 0U;
    Ota_FingerDetectIdentityFromCfgPage(&dev_id, &hw_type);
    (void)dev_id;
    (void)hw_type;

    if (!stay_in_boot && Ota_IsVectorTablePlausible(APP_FLASH_ADDR)) {
        Ota_JumpToApp(APP_FLASH_ADDR);
    }

    /* 停留在 Bootloader 等待后续 CAN-FD OTA 烧录或复位 */
    for (;;) {
        __WFI();
    }
}
