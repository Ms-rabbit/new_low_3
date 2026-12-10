/**
  ******************************************************************************
  * @file    finger_boot_main.c
  * @brief   STM32G431 手指板通用 Bootloader 入口（0x08000000, 16KB, Bend/Wave 共用）
  * @details 严格避让 Page 62（节点配置）与 Page 63（霍尔零点标定），校验
  *          OTA_SRAM_FLAG_ADDR 与 App 向量表后安全跳转至 0x08004000。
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
