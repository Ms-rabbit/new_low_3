/**
  ******************************************************************************
  * @file    ota_flash.c
  * @brief   STM32G4 系列公共 OTA Flash 底层读写与 CRC32 校验实现（Layer 3 BSP）
  * @details 实现标准 IEEE 802.3 CRC32（与 tools/pack_ota.py 完全一致）、STM32G4 双 Bank /
  *          单 Bank 页擦写、硬件写保护检查以及跨复位 SRAM 标志操作。
  * @note    用法说明：接口定义见 ota_flash.h，被 bootloader/、protocol/master/ota_master_gw.c
  *          及 protocol/{bend,wave}/can_app.c 共用。
  ******************************************************************************
  */
#include "ota_flash.h"
#include <string.h>

/* ==================== 1. 标准 IEEE 802.3 CRC32 ==================== */
uint32_t Ota_CalcCrc32(const uint8_t *data, uint32_t len)
{
    uint32_t crc = 0xFFFFFFFFU;
    for (uint32_t i = 0U; i < len; i++) {
        crc ^= (uint32_t)data[i];
        for (uint8_t bit = 0U; bit < 8U; bit++) {
            if ((crc & 1U) != 0U) {
                crc = (crc >> 1U) ^ 0xEDB88320U;
            } else {
                crc >>= 1U;
            }
        }
    }
    return ~crc;
}

uint32_t Ota_CalcFlashCrc32(uint32_t flash_addr, uint32_t len)
{
    return Ota_CalcCrc32((const uint8_t *)flash_addr, len);
}

/* ==================== 2. STM32G4 Flash 页信息解析 ==================== */
static void GetFlashPageInfo(uint32_t addr, uint32_t *bank, uint32_t *page, uint32_t *page_size)
{
#if defined(STM32G474xx)
    /* 动态读取 Option Bytes 的 DBANK 位 (Bit 22)，自适应双 Bank (2KB/页) 与单 Bank (4KB/页) */
    if (READ_BIT(FLASH->OPTR, FLASH_OPTR_DBANK) != 0U) {
        *page_size = 0x800U; /* Dual-Bank: 2 KB / 页 */
        if (addr < 0x08040000U) {
            *bank = FLASH_BANK_1;
            *page = (addr - FLASH_BASE) / 0x800U;
        } else {
            *bank = FLASH_BANK_2;
            *page = (addr - 0x08040000U) / 0x800U;
        }
    } else {
        *page_size = 0x1000U; /* Single-Bank: 4 KB / 页 */
        *bank = FLASH_BANK_1;
        *page = (addr - FLASH_BASE) / 0x1000U;
    }
#else
    /* STM32G431CBUx (Category 2): 固定 Single-Bank, 2 KB / 页 */
    *page_size = 0x800U;
    *bank = FLASH_BANK_1;
    *page = (addr - FLASH_BASE) / 0x800U;
#endif
}

bool Ota_FlashEraseRange(uint32_t start_addr, uint32_t byte_len)
{
    if (byte_len == 0U) {
        return true;
    }

    /* 安全红线检查：严禁任何 OTA 擦除指令触碰末尾参数/标定保护页 */
#if defined(STM32G474xx)
    if ((start_addr + byte_len) > SYS_CFG_FLASH_ADDR) {
        return false;
    }
#elif defined(STM32G431xx)
    if ((start_addr + byte_len) > NODE_CFG_FLASH_ADDR) {
        return false;
    }
#endif

    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);

    uint32_t curr_addr = start_addr;
    uint32_t end_addr  = start_addr + byte_len;

    while (curr_addr < end_addr) {
        uint32_t bank = 0U, page = 0U, page_size = 0U;
        GetFlashPageInfo(curr_addr, &bank, &page, &page_size);

        /* 对齐到所在页起始地址，确保跨页推进准确 */
        uint32_t page_base = FLASH_BASE + ((curr_addr - FLASH_BASE) & ~(page_size - 1U));

        FLASH_EraseInitTypeDef erase_init = {0};
        uint32_t page_error = 0U;

        erase_init.TypeErase = FLASH_TYPEERASE_PAGES;
        erase_init.Banks     = bank;
        erase_init.Page      = page;
        erase_init.NbPages   = 1U;

        if (HAL_FLASHEx_Erase(&erase_init, &page_error) != HAL_OK) {
            HAL_FLASH_Lock();
            return false;
        }
        curr_addr = page_base + page_size;
    }

    /* 擦除后刷新指令与数据缓存，防止 STM32G4 ART Accelerator 读到旧缓存行 */
    __HAL_FLASH_DATA_CACHE_DISABLE();
    __HAL_FLASH_INSTRUCTION_CACHE_DISABLE();
    __HAL_FLASH_DATA_CACHE_RESET();
    __HAL_FLASH_INSTRUCTION_CACHE_RESET();
    __HAL_FLASH_INSTRUCTION_CACHE_ENABLE();
    __HAL_FLASH_DATA_CACHE_ENABLE();

    HAL_FLASH_Lock();
    return true;
}

/* ==================== 3. STM32G4 64-bit Double-Word 编程 ==================== */
bool Ota_FlashWrite(uint32_t dst_addr, const uint8_t *src, uint32_t len)
{
    if ((dst_addr & 0x7U) != 0U || src == NULL) {
        return false;
    }
    if (len == 0U) {
        return true;
    }

#if defined(STM32G474xx)
    if ((dst_addr + len) > SYS_CFG_FLASH_ADDR) {
        return false;
    }
#elif defined(STM32G431xx)
    if ((dst_addr + len) > NODE_CFG_FLASH_ADDR) {
        return false;
    }
#endif

    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);

    uint32_t offset = 0U;
    while (offset < len) {
        uint64_t dword = 0xFFFFFFFFFFFFFFFFULL;
        uint32_t copy_bytes = ((len - offset) >= 8U) ? 8U : (len - offset);
        memcpy(&dword, src + offset, copy_bytes);

        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, dst_addr + offset, dword) != HAL_OK) {
            HAL_FLASH_Lock();
            return false;
        }

        /* 立即回读校验，捕获任何潜在的总线或 ECC 写入异常 */
        if (*(volatile uint64_t *)(dst_addr + offset) != dword) {
            HAL_FLASH_Lock();
            return false;
        }

        offset += 8U;
    }

    HAL_FLASH_Lock();
    return true;
}

/* ==================== 4. 向量表合法性与 CRC32 校验 ====================
 * 关键底层细节：即使固件暂存在 DL_FLASH_ADDR (0x08040000)，其链接期生成的向量表 Reset_Handler
 * 依然指向实际执行区 [APP_FLASH_ADDR, APP_FLASH_ADDR + APP_FLASH_SIZE)，而非暂存区地址！ */
bool Ota_IsVectorTablePlausible(uint32_t flash_storage_addr)
{
    uint32_t msp           = *(volatile uint32_t *)flash_storage_addr;
    uint32_t reset_handler = *(volatile uint32_t *)(flash_storage_addr + 4U);

    /* 1. MSP 必须 4 字节对齐且落在合法 SRAM 区间内 */
    if ((msp & 0x3U) != 0U || msp < SRAM1_BASE || msp > SRAM_VALID_END_ADDR) {
        return false;
    }

    /* 2. Cortex-M Thumb 指令集要求 Reset_Handler 最低位 (Bit 0) 必须为 1，且入口落在 APP_FLASH 执行区 */
    if ((reset_handler & 1U) == 0U) {
        return false;
    }
    uint32_t entry_addr = reset_handler & ~1U;
    if (entry_addr < APP_FLASH_ADDR || entry_addr >= (APP_FLASH_ADDR + APP_FLASH_SIZE)) {
        return false;
    }

    return true;
}

bool Ota_VerifyAppImage(uint32_t flash_storage_addr, uint32_t image_size, uint32_t expected_crc)
{
    if (image_size < 256U || image_size > APP_FLASH_SIZE) {
        return false;
    }
    if (!Ota_IsVectorTablePlausible(flash_storage_addr)) {
        return false;
    }
    uint32_t actual_crc = Ota_CalcFlashCrc32(flash_storage_addr, image_size);
    return (actual_crc == expected_crc);
}

/* ==================== 5. 寄存器级安全跳转 (防编译器栈帧偏移踩空) ==================== */
void Ota_JumpToApp(uint32_t app_addr)
{
    uint32_t msp           = *(volatile uint32_t *)app_addr;
    uint32_t reset_handler = *(volatile uint32_t *)(app_addr + 4U);

    /* 1. 关闭全局中断 */
    __disable_irq();

    /* 2. 彻底关闭 SysTick，防止在 App 初始化 FreeRTOS 调度器前触发悬挂的定时中断 */
    SysTick->CTRL = 0U;
    SysTick->LOAD = 0U;
    SysTick->VAL  = 0U;

    /* 3. 清除全部 NVIC 中断使能与挂起标志 */
    for (uint32_t i = 0U; i < 8U; i++) {
        NVIC->ICER[i] = 0xFFFFFFFFU;
        NVIC->ICPR[i] = 0xFFFFFFFFU;
    }

    /* 4. 反初始化外设与 RCC 时钟树，恢复到复位态 HSI，避免 App 中 HAL_RCC_OscConfig 因 PLL 已锁死而报错 */
    HAL_RCC_DeInit();
    HAL_DeInit();

    /* 5. 重定位中断向量表偏移寄存器 */
    SCB->VTOR = app_addr;
    __DSB();
    __ISB();

    /* 6. 此时 SysTick 与全部 NVIC 中断源已清零关闭，恢复 PRIMASK=0 (匹配硬件复位态)，
     *    否则裸机 App (如 Bend/Wave) 跳转后不会主动开全局中断，导致 HAL_Delay 与 FDCAN 中断卡死！ */
    __enable_irq();

    /* 7. 通过内联汇编提前将 msp 与 reset_handler 锁入通用寄存器，切换 MSP 后直接 BX 跳转，
     *    彻底杜绝在 -O0/-O2 下修改 SP 后从新栈帧读取局部变量引发的 HardFault */
    __asm volatile (
        "msr msp, %0     \n"
        "msr control, %1 \n"
        "isb             \n"
        "bx  %2          \n"
        :
        : "r" (msp), "r" (0U), "r" (reset_handler)
        : "memory"
    );

    while (1) {
    }
}

/* ==================== 6. Meta 元数据持久化接口 ==================== */
#if defined(STM32G474xx)
bool Ota_MasterLoadMeta(Ota_Meta_t *out_meta)
{
    const Ota_Meta_t *ma = (const Ota_Meta_t *)OTA_META_ADDR_A;
    const Ota_Meta_t *mb = (const Ota_Meta_t *)OTA_META_ADDR_B;

    bool va = (ma->magic == OTA_META_MAGIC) &&
              (Ota_CalcCrc32((const uint8_t *)ma, sizeof(Ota_Meta_t) - 4U) == ma->meta_crc32);
    bool vb = (mb->magic == OTA_META_MAGIC) &&
              (Ota_CalcCrc32((const uint8_t *)mb, sizeof(Ota_Meta_t) - 4U) == mb->meta_crc32);

    if (va && vb) {
        *out_meta = (ma->seq >= mb->seq) ? *ma : *mb;
        return true;
    } else if (va) {
        *out_meta = *ma;
        return true;
    } else if (vb) {
        *out_meta = *mb;
        return true;
    }
    return false;
}

bool Ota_MasterSaveMeta(Ota_Meta_t *meta)
{
    meta->magic      = OTA_META_MAGIC;
    meta->seq       += 1U;
    meta->meta_crc32 = Ota_CalcCrc32((const uint8_t *)meta, sizeof(Ota_Meta_t) - 4U);

    uint32_t target_addr = ((meta->seq & 1U) != 0U) ? OTA_META_ADDR_A : OTA_META_ADDR_B;
    if (!Ota_FlashEraseRange(target_addr, sizeof(Ota_Meta_t))) {
        return false;
    }
    return Ota_FlashWrite(target_addr, (const uint8_t *)meta, sizeof(Ota_Meta_t));
}
#endif

#if defined(STM32G431xx)
void Ota_FingerDetectIdentityFromCfgPage(uint8_t *out_dev_id, uint8_t *out_hw_type)
{
    /* BendNodeConfig_t 与 WaveNodeConfig_t 在 Page 62 (0x0801F000) 前 8 字节布局完全一致:
     *   Offset 0..3: uint32_t magic ("BEND" = 0x42454E44 / "WAVE" = 0x57415645)
     *   Offset 4..5: uint16_t version
     *   Offset 6   : uint8_t  can_device_id (1~3 或 4~5) */
    uint32_t magic  = *(volatile uint32_t *)(NODE_CFG_FLASH_ADDR + 0U);
    uint8_t  dev_id = *(volatile uint8_t  *)(NODE_CFG_FLASH_ADDR + 6U);

    if (magic == FINGER_CFG_MAGIC_BEND && dev_id >= 1U && dev_id <= 3U) {
        *out_dev_id  = dev_id;
        *out_hw_type = HW_TYPE_FINGER_BEND;
    } else if (magic == FINGER_CFG_MAGIC_WAVE && (dev_id == 4U || dev_id == 5U)) {
        *out_dev_id  = dev_id;
        *out_hw_type = HW_TYPE_FINGER_WAVE;
    } else {
        *out_dev_id  = 1U;
        *out_hw_type = 0U; /* 未初始化配置页时允许首次通刷 */
    }
}

bool Ota_FingerLoadMeta(Ota_Meta_t *out_meta)
{
    const Ota_Meta_t *m = (const Ota_Meta_t *)OTA_META_ADDR_A;
    if (m->magic == OTA_META_MAGIC &&
        Ota_CalcCrc32((const uint8_t *)m, sizeof(Ota_Meta_t) - 4U) == m->meta_crc32) {
        *out_meta = *m;
        return true;
    }
    return false;
}

bool Ota_FingerSaveMeta(Ota_Meta_t *meta)
{
    meta->magic      = OTA_META_MAGIC;
    meta->seq       += 1U;
    meta->meta_crc32 = Ota_CalcCrc32((const uint8_t *)meta, sizeof(Ota_Meta_t) - 4U);

    /* 仅擦写 Page 61 (0x0801E800, 2KB)，严格保护 Page 62 节点配置与 Page 63 零点页 */
    if (!Ota_FlashEraseRange(OTA_META_ADDR_A, 0x800U)) {
        return false;
    }
    return Ota_FlashWrite(OTA_META_ADDR_A, (const uint8_t *)meta, sizeof(Ota_Meta_t));
}
#endif

/* ==================== 7. STM32G4 FDCAN DLC 长度映射 ==================== */
static const uint8_t s_dlc_to_bytes[16] = {
    0U, 1U, 2U, 3U, 4U, 5U, 6U, 7U, 8U, 12U, 16U, 20U, 24U, 32U, 48U, 64U
};

uint8_t Ota_FdcanDlcToBytes(uint32_t dlc_code)
{
    /* 兼容 STM32G4 HAL (0x0~0xF) */
    uint32_t idx = dlc_code & 0x0FU;
    return s_dlc_to_bytes[idx];
}

uint32_t Ota_BytesToFdcanDlc(uint8_t payload_len, uint8_t *out_padded_len)
{
    for (uint32_t code = 0U; code < 16U; code++) {
        if (s_dlc_to_bytes[code] >= payload_len) {
            if (out_padded_len != NULL) {
                *out_padded_len = s_dlc_to_bytes[code];
            }
            return code;
        }
    }
    if (out_padded_len != NULL) {
        *out_padded_len = 64U;
    }
    return FDCAN_DLC_BYTES_64;
}
