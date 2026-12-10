/**
  ******************************************************************************
  * @file      bend_node_config.c
  * @brief     弯曲指节点板（ID 1~3）出厂默认参数表与 Flash Page 62 持久化实现
  * @version   v1.0.0
  * @date      2026-12-10
  * @details   1. 静态集中维护 ID 1~3 的硬件标定差异，消除同型号板卡代码分叉；
  *            2. 采用 IEEE 802.3 CRC32 校验与 STM32G4 64-bit 双字编程保障数据完整性；
  *            3. 编译期通过 BEND_DEFAULT_NODE_ID 指定空白片首次上电写入的默认节点号。
  * @attention 结构体总长度受编译期断言约束为 8 字节整数倍，修改字段后请保持对齐。
  ******************************************************************************
  */

#include "bend_node_config.h"
#include "main.h"
#include <stddef.h>
#include <string.h>

/* 编译期断言: 确保结构体总大小为 8 字节整数倍，适配 STM32G4 双字 Flash 编程 */
typedef char bend_cfg_size_check[(sizeof(BendNodeConfig_t) % 8U == 0U) ? 1 : -1];

/* ============================================================================
 * 3 块弯曲指板子的出厂默认参数表 (集中管理全部硬件差异)
 * ============================================================================ */
static const BendNodeConfig_t s_default_cfgs[3] = {
    /* [0] 弯曲指 1 (原 low_finger_bend_1) */
    {
        .magic            = BEND_NODE_CFG_MAGIC,
        .version          = BEND_NODE_CFG_VERSION,
        .can_device_id    = 0x01U,
        .reserved0        = 0U,
        .flux_p           = 689U,
        .flux_i           = 64U,
        .torque_p         = 689U,
        .torque_i         = 64U,
        .phi_e_offset     = 22500U,
        .reserved1        = 0U,
        .strain_ekf_r_def = 29.77f,
        .strain_ekf_r1    = 29.77f,
        .strain_ekf_r2    = 43.09f,
        .reserved2        = 0U,
        .crc32            = 0U
    },
    /* [1] 弯曲指 2 (原 low_finger_bend_2) */
    {
        .magic            = BEND_NODE_CFG_MAGIC,
        .version          = BEND_NODE_CFG_VERSION,
        .can_device_id    = 0x02U,
        .reserved0        = 0U,
        .flux_p           = 682U,
        .flux_i           = 63U,
        .torque_p         = 682U,
        .torque_i         = 63U,
        .phi_e_offset     = 10500U,
        .reserved1        = 0U,
        .strain_ekf_r_def = 18.33f,
        .strain_ekf_r1    = 0.00f,
        .strain_ekf_r2    = 18.33f,
        .reserved2        = 0U,
        .crc32            = 0U
    },
    /* [2] 弯曲指 3 (原 low_finger_bend_3) */
    {
        .magic            = BEND_NODE_CFG_MAGIC,
        .version          = BEND_NODE_CFG_VERSION,
        .can_device_id    = 0x03U,
        .reserved0        = 0U,
        .flux_p           = 676U,
        .flux_i           = 62U,
        .torque_p         = 676U,
        .torque_i         = 62U,
        .phi_e_offset     = 17500U,
        .reserved1        = 0U,
        .strain_ekf_r_def = 14.67f,
        .strain_ekf_r1    = 14.67f,
        .strain_ekf_r2    = 12.65f,
        .reserved2        = 0U,
        .crc32            = 0U
    }
};

/* 当前生效的运行时配置副本 (默认兜底初始化为 ID1，防止初始化前出现空指针访问) */
static BendNodeConfig_t s_active_cfg = {
    .magic            = BEND_NODE_CFG_MAGIC,
    .version          = BEND_NODE_CFG_VERSION,
    .can_device_id    = 0x01U,
    .reserved0        = 0U,
    .flux_p           = 689U,
    .flux_i           = 64U,
    .torque_p         = 689U,
    .torque_i         = 64U,
    .phi_e_offset     = 22500U,
    .reserved1        = 0U,
    .strain_ekf_r_def = 29.77f,
    .strain_ekf_r1    = 29.77f,
    .strain_ekf_r2    = 43.09f,
    .reserved2        = 0U,
    .crc32            = 0U
};

const BendNodeConfig_t *g_bend_cfg = &s_active_cfg;

/* 标准 IEEE 802.3 CRC32 计算 (不占查表 RAM) */
static uint32_t calc_crc32(const uint8_t *data, size_t len)
{
    uint32_t crc = 0xFFFFFFFFU;
    for (size_t i = 0U; i < len; ++i) {
        crc ^= (uint32_t)data[i];
        for (uint8_t bit = 0U; bit < 8U; ++bit) {
            if ((crc & 1U) != 0U) {
                crc = (crc >> 1U) ^ 0xEDB88320U;
            } else {
                crc >>= 1U;
            }
        }
    }
    return ~crc;
}

static uint32_t calc_cfg_crc(const BendNodeConfig_t *cfg)
{
    return calc_crc32((const uint8_t *)cfg, offsetof(BendNodeConfig_t, crc32));
}

static uint8_t is_cfg_valid(const BendNodeConfig_t *cfg)
{
    if (cfg->magic != BEND_NODE_CFG_MAGIC) {
        return 0U;
    }
    if (cfg->version != BEND_NODE_CFG_VERSION) {
        return 0U;
    }
    if (cfg->can_device_id == 0U || cfg->can_device_id > 0x1FU) {
        return 0U;
    }
    if (cfg->crc32 != calc_cfg_crc(cfg)) {
        return 0U;
    }
    return 1U;
}

/**
  * @brief  按节点编号（1/2/3）获取弯曲指出厂默认配置指针
  * @note   仅返回静态常量表指针，不触发 Flash 读写。
  * @param  node_id: 节点编号（1=弯曲指1, 2=弯曲指2, 3=弯曲指3）
  * @retval 指向出厂默认配置的只读指针；编号非法返回 NULL
  */
const BendNodeConfig_t *BendNodeConfig_GetDefaultById(uint8_t node_id)
{
    if (node_id >= 1U && node_id <= 3U) {
        return &s_default_cfgs[node_id - 1U];
    }
    return NULL;
}

/**
  * @brief  将弯曲指节点配置写入 STM32G431 Flash Page 62 并刷新 g_bend_cfg
  * @note   前台阻塞擦写（擦除 2KB Page 62 + 8 字节对齐双字编程），不可在 ISR 中调用。
  * @param  new_cfg: 待固化的配置结构体指针（非空）
  * @retval  0: 成功；-1: 空指针；-2: 擦除失败；-3: 编程失败
  */
int BendNodeConfig_SaveToFlash(const BendNodeConfig_t *new_cfg)
{
    if (new_cfg == NULL) {
        return -1;
    }

    BendNodeConfig_t to_save;
    memcpy(&to_save, new_cfg, sizeof(BendNodeConfig_t));
    to_save.magic     = BEND_NODE_CFG_MAGIC;
    to_save.version   = BEND_NODE_CFG_VERSION;
    to_save.reserved0 = 0U;
    to_save.reserved1 = 0U;
    to_save.reserved2 = 0U;
    to_save.crc32     = calc_cfg_crc(&to_save);

    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);

    FLASH_EraseInitTypeDef erase_init;
    uint32_t page_error = 0U;
    erase_init.TypeErase = FLASH_TYPEERASE_PAGES;
    erase_init.Banks     = FLASH_BANK_1;
    erase_init.Page      = BEND_NODE_CFG_FLASH_PAGE;
    erase_init.NbPages   = 1U;

    if (HAL_FLASHEx_Erase(&erase_init, &page_error) != HAL_OK) {
        HAL_FLASH_Lock();
        return -2;
    }

    const uint8_t *raw = (const uint8_t *)&to_save;
    for (size_t offset = 0U; offset < sizeof(BendNodeConfig_t); offset += 8U) {
        uint64_t dw = 0ULL;
        memcpy(&dw, raw + offset, sizeof(uint64_t));
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD,
                              BEND_NODE_CFG_FLASH_ADDR + (uint32_t)offset,
                              dw) != HAL_OK) {
            HAL_FLASH_Lock();
            return -3;
        }
    }

    HAL_FLASH_Lock();

    /* 更新当前内存中的生效配置 */
    memcpy(&s_active_cfg, &to_save, sizeof(BendNodeConfig_t));
    g_bend_cfg = &s_active_cfg;
    return 0;
}

/**
  * @brief  恢复当前编译宏 BEND_DEFAULT_NODE_ID 对应的出厂默认配置并写入 Flash Page 62
  * @retval 0: 成功；非 0: Flash 擦写失败
  */
int BendNodeConfig_ResetToDefault(void)
{
    const BendNodeConfig_t *def = BendNodeConfig_GetDefaultById((uint8_t)BEND_DEFAULT_NODE_ID);
    if (def == NULL) {
        def = &s_default_cfgs[0];
    }
    return BendNodeConfig_SaveToFlash(def);
}

/**
  * @brief  弯曲指节点配置上电初始化（在 main.c 外设就绪后、CAN/App 初始化前调用）
  * @note   优先读取 Flash Page 62；仅当空白/CRC 校验失败或开启 BEND_CFG_FORCE_OVERWRITE 时
  *         回退到出厂默认表并回写 Flash，确保 OTA 升级后节点 ID 与标定参数不丢失。
  * @retval None
  */
void BendNodeConfig_Init(void)
{
    BendNodeConfig_t flash_cfg;
    memcpy(&flash_cfg, (const void *)BEND_NODE_CFG_FLASH_ADDR, sizeof(BendNodeConfig_t));

#if (BEND_CFG_FORCE_OVERWRITE == 0U)
    if (is_cfg_valid(&flash_cfg)) {
        memcpy(&s_active_cfg, &flash_cfg, sizeof(BendNodeConfig_t));
        g_bend_cfg = &s_active_cfg;
        return;
    }
#endif

    /* Flash 参数页为空、校验失败或启用强制覆盖：加载当前 Target 默认配置并写入 Flash */
    const BendNodeConfig_t *def = BendNodeConfig_GetDefaultById((uint8_t)BEND_DEFAULT_NODE_ID);
    if (def == NULL) {
        def = &s_default_cfgs[0];
    }
    memcpy(&s_active_cfg, def, sizeof(BendNodeConfig_t));
    s_active_cfg.crc32 = calc_cfg_crc(&s_active_cfg);
    g_bend_cfg = &s_active_cfg;

    (void)BendNodeConfig_SaveToFlash(&s_active_cfg);
}
