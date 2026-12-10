#ifndef __WAVE_NODE_CONFIG_H__
#define __WAVE_NODE_CONFIG_H__

#include <stdint.h>

/* ============================================================================
 * 侧摆指节点独立配置区定义 (Flash Page 62: 0x0801F000 ~ 0x0801F7FF)
 * 说明:
 *   - Page 63 (0x0801F800) 已被 hall 霍尔标零使用，严禁混用；
 *   - Page 62 (0x0801F000) 专用于保存本板设备 ID 及电机/角度方向配置；
 *   - 后续 OTA 升级仅擦写 App 区 (Page 0 ~ 61)，本页内容永久保留。
 * ============================================================================ */

#define WAVE_NODE_CFG_FLASH_ADDR       0x0801F000U
#define WAVE_NODE_CFG_FLASH_PAGE       62U

#define WAVE_NODE_CFG_MAGIC            0x57415645U  /* "WAVE" */
#define WAVE_NODE_CFG_VERSION          1U

/* 默认节点编号 (由 Keil 多 Target 宏 WAVE_DEFAULT_NODE_ID=4/5 注入) */
#ifndef WAVE_DEFAULT_NODE_ID
#define WAVE_DEFAULT_NODE_ID           4U
#endif

/* 调试期强制覆盖开关:
 *   0 = 正常/OTA模式: 优先读取 Flash Page 62，仅当参数页为空或校验失败时写入默认配置
 *   1 = 强制覆盖模式: 上电直接用当前 Target 默认参数覆盖写入 Flash Page 62 */
#ifndef WAVE_CFG_FORCE_OVERWRITE
#define WAVE_CFG_FORCE_OVERWRITE       0U
#endif

/* 侧摆指节点硬件与方向配置结构体 (24 字节，严格 8 字节对齐，适配 STM32G4 双字编程) */
typedef struct {
    uint32_t magic;             /* 魔数: WAVE_NODE_CFG_MAGIC */
    uint16_t version;           /* 结构体版本: WAVE_NODE_CFG_VERSION */
    uint8_t  can_device_id;     /* CAN 设备 ID: 0x04 / 0x05 */
    uint8_t  motor_dir_invert;  /* 电机方向反转: 1=(Wave4: dir=1->RESET), 0=(Wave5: dir=1->SET) */
    float    angle_sign;        /* 霍尔相对角度符号: -1.0f=(Wave4: offset-m), +1.0f=(Wave5: m-offset) */
    uint32_t reserved0;         /* 预留扩展字段 */
    uint32_t reserved1;         /* 预留扩展字段 */
    uint32_t crc32;             /* 前 20 字节的 CRC32 校验码 */
} WaveNodeConfig_t;

/* 全局只读配置指针，供 can_app / motor 等模块访问 */
extern const WaveNodeConfig_t *g_wave_cfg;

/* 上电加载配置 (优先读 Flash Page 62，无效时自动加载当前 Target 默认配置并写入 Flash) */
void WaveNodeConfig_Init(void);

/* 将指定配置写入 Flash Page 62 并更新当前运行配置 (供后续 CAN 在线改参调用)
 * 返回值: 0 成功, 非 0 失败 */
int WaveNodeConfig_SaveToFlash(const WaveNodeConfig_t *new_cfg);

/* 恢复当前 Target 出厂默认配置并写入 Flash Page 62 */
int WaveNodeConfig_ResetToDefault(void);

/* 获取指定节点编号 (4/5) 的出厂默认配置指针，无效编号返回 NULL */
const WaveNodeConfig_t *WaveNodeConfig_GetDefaultById(uint8_t node_id);

#endif /* __WAVE_NODE_CONFIG_H__ */
