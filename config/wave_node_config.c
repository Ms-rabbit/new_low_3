/**
  ******************************************************************************
  * @file      wave_node_config.c
  * @brief     侧摆指节点板（ID 4~5）出厂默认参数表与 Flash Page 62 持久化实现
  * @version   v1.0.0
  * @date      2026-12-10
  * @details   1. 静态集中维护 ID 4 与 ID 5 的镜像极性差异，实现两块侧摆板共用同一套源码；
  *            2. 采用 IEEE 802.3 CRC32 校验与 STM32G4 64-bit 双字编程保障数据完整性；
  *            3. 编译期通过 WAVE_DEFAULT_NODE_ID 指定空白片首次上电写入的默认节点号。
  * @attention 结构体总长度受编译期断言约束为 8 字节整数倍，修改字段后请保持对齐。
  ******************************************************************************
  */

#include "wave_node_config.h"
#include "main.h"
#include <stddef.h>
#include <string.h>

/* 编译期断言: 确保结构体总大小为 8 字节整数倍，适配 STM32G4 双字 Flash 编程 */
typedef char wave_cfg_size_check[(sizeof(WaveNodeConfig_t) % 8U == 0U) ? 1 : -1];

/* ============================================================================
 * 2 块侧摆指板子的出厂默认参数表 (集中管理 ID 与镜像方向差异)
 * ============================================================================ */
static const WaveNodeConfig_t s_default_cfgs[2] = {
    /* [0] 侧摆指 4 (原 low_finger_wave_4) */
    {
        .magic            = WAVE_NODE_CFG_MAGIC,
        .version          = WAVE_NODE_CFG_VERSION,
        .can_device_id    = 0x04U,
        .motor_dir_invert = 1U,      /* dir=1 -> GPIO_PIN_RESET, dir=0 -> GPIO_PIN_SET */
        .angle_sign       = -1.0f,   /* rel_angle = offset_angle - m_angle */
        .reserved0        = 0U,
        .reserved1        = 0U,
        .crc32            = 0U
    },
    /* [1] 侧摆指 5 (原 low_finger_wave_5) */
    {
        .magic            = WAVE_NODE_CFG_MAGIC,
        .version          = WAVE_NODE_CFG_VERSION,
        .can_device_id    = 0x05U,
        .motor_dir_invert = 0U,      /* dir=1 -> GPIO_PIN_SET, dir=0 -> GPIO_PIN_RESET */
        .angle_sign       = 1.0f,    /* rel_angle = m_angle - offset_angle */
        .reserved0        = 0U,
        .reserved1        = 0U,
        .crc32            = 0U
    }
};

/* 当前生效的运行时配置副本 (默认兜底初始化为 ID4，防止初始化前出现空指针访问) */
static WaveNodeConfig_t s_active_cfg = {
    .magic            = WAVE_NODE_CFG_MAGIC,
    .version          = WAVE_NODE_CFG_VERSION,
    .can_device_id    = 0x04U,
    .motor_dir_invert = 1U,
    .angle_sign       = -1.0f,
    .reserved0        = 0U,
    .reserved1        = 0U,
    .crc32            = 0U
};

const WaveNodeConfig_t *g_wave_cfg = &s_active_cfg;

/* 标准 IEEE 802.3 CRC32 计算 */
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

static uint32_t calc_cfg_crc(const WaveNodeConfig_t *cfg)
{
    return calc_crc32((const uint8_t *)cfg, offsetof(WaveNodeConfig_t, crc32));
}

static uint8_t is_cfg_valid(const WaveNodeConfig_t *cfg)
{
    if (cfg->magic != WAVE_NODE_CFG_MAGIC) {
        return 0U;
    }
    if (cfg->version != WAVE_NODE_CFG_VERSION) {
        return 0U;
    }
    if (cfg->can_device_id == 0U || cfg->can_device_id > 0x1FU) {
        return 0U;
    }
    if (cfg->motor_dir_invert > 1U) {
        return 0U;
    }
    if (cfg->angle_sign != 1.0f && cfg->angle_sign != -1.0f) {
        return 0U;
    }
    if (cfg->crc32 != calc_cfg_crc(cfg)) {
        return 0U;
    }
    return 1U;
}

/**
  * @brief  按节点编号（4/5）获取侧摆指出厂默认配置指针
  * @note   仅返回静态常量表指针，不触发 Flash 读写。
  * @param  node_id: 节点编号（4=侧摆指4, 5=侧摆指5）
  * @retval 指向出厂默认配置的只读指针；编号非法返回 NULL
  */
const WaveNodeConfig_t *WaveNodeConfig_GetDefaultById(uint8_t node_id)
{
    if (node_id == 4U) {
        return &s_default_cfgs[0];
    }
    if (node_id == 5U) {
        return &s_default_cfgs[1];
    }
    return NULL;
}

/**
  * @brief  将侧摆指节点配置写入 STM32G431 Flash Page 62 并刷新 g_wave_cfg
  * @note   前台阻塞擦写（擦除 2KB Page 62 + 8 字节对齐双字编程），不可在 ISR 中调用。
  * @param  new_cfg: 待固化的配置结构体指针（非空）
  * @retval  0: 成功；-1: 空指针；-2: 擦除失败；-3: 编程失败
  */
int WaveNodeConfig_SaveToFlash(const WaveNodeConfig_t *new_cfg)
{
    if (new_cfg == NULL) {
        return -1;
    }

    WaveNodeConfig_t to_save;
    memcpy(&to_save, new_cfg, sizeof(WaveNodeConfig_t));
    to_save.magic            = WAVE_NODE_CFG_MAGIC;
    to_save.version          = WAVE_NODE_CFG_VERSION;
    to_save.motor_dir_invert = (to_save.motor_dir_invert != 0U) ? 1U : 0U;
    to_save.angle_sign       = (to_save.angle_sign < 0.0f) ? -1.0f : 1.0f;
    to_save.reserved0        = 0U;
    to_save.reserved1        = 0U;
    to_save.crc32            = calc_cfg_crc(&to_save);

    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);

    FLASH_EraseInitTypeDef erase_init;
    uint32_t page_error = 0U;
    erase_init.TypeErase = FLASH_TYPEERASE_PAGES;
    erase_init.Banks     = FLASH_BANK_1;
    erase_init.Page      = WAVE_NODE_CFG_FLASH_PAGE;
    erase_init.NbPages   = 1U;

    if (HAL_FLASHEx_Erase(&erase_init, &page_error) != HAL_OK) {
        HAL_FLASH_Lock();
        return -2;
    }

    const uint8_t *raw = (const uint8_t *)&to_save;
    for (size_t offset = 0U; offset < sizeof(WaveNodeConfig_t); offset += 8U) {
        uint64_t dw = 0ULL;
        memcpy(&dw, raw + offset, sizeof(uint64_t));
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD,
                              WAVE_NODE_CFG_FLASH_ADDR + (uint32_t)offset,
                              dw) != HAL_OK) {
            HAL_FLASH_Lock();
            return -3;
        }
    }

    HAL_FLASH_Lock();

    /* 更新当前内存中的生效配置 */
    memcpy(&s_active_cfg, &to_save, sizeof(WaveNodeConfig_t));
    g_wave_cfg = &s_active_cfg;
    return 0;
}

/**
  * @brief  恢复当前编译宏 WAVE_DEFAULT_NODE_ID 对应的出厂默认配置并写入 Flash Page 62
  * @retval 0: 成功；非 0: Flash 擦写失败
  */
int WaveNodeConfig_ResetToDefault(void)
{
    const WaveNodeConfig_t *def = WaveNodeConfig_GetDefaultById((uint8_t)WAVE_DEFAULT_NODE_ID);
    if (def == NULL) {
        def = &s_default_cfgs[0];
    }
    return WaveNodeConfig_SaveToFlash(def);
}

/**
  * @brief  侧摆指节点配置上电初始化（在 main.c 外设就绪后、CAN/App 初始化前调用）
  * @note   优先读取 Flash Page 62；仅当空白/CRC 校验失败或开启 WAVE_CFG_FORCE_OVERWRITE 时
  *         回退到出厂默认表并回写 Flash，确保 OTA 升级后节点 ID 与镜像方向不丢失。
  * @retval None
  */
void WaveNodeConfig_Init(void)
{
    WaveNodeConfig_t flash_cfg;
    memcpy(&flash_cfg, (const void *)WAVE_NODE_CFG_FLASH_ADDR, sizeof(WaveNodeConfig_t));

#if (WAVE_CFG_FORCE_OVERWRITE == 0U)
    if (is_cfg_valid(&flash_cfg)) {
        memcpy(&s_active_cfg, &flash_cfg, sizeof(WaveNodeConfig_t));
        g_wave_cfg = &s_active_cfg;
        return;
    }
#endif

    /* Flash 参数页为空、校验失败或启用强制覆盖：加载当前 Target 默认配置并写入 Flash */
    const WaveNodeConfig_t *def = WaveNodeConfig_GetDefaultById((uint8_t)WAVE_DEFAULT_NODE_ID);
    if (def == NULL) {
        def = &s_default_cfgs[0];
    }
    memcpy(&s_active_cfg, def, sizeof(WaveNodeConfig_t));
    s_active_cfg.crc32 = calc_cfg_crc(&s_active_cfg);
    g_wave_cfg = &s_active_cfg;

    (void)WaveNodeConfig_SaveToFlash(&s_active_cfg);
}
