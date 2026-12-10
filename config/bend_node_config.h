#ifndef __BEND_NODE_CONFIG_H__
#define __BEND_NODE_CONFIG_H__

#include <stdint.h>

/* ============================================================================
 * 弯曲指节点独立配置区定义 (Flash Page 62: 0x0801F000 ~ 0x0801F7FF)
 * 说明:
 *   - Page 63 (0x0801F800) 已被 kth7823 霍尔标零使用，严禁混用；
 *   - Page 62 (0x0801F000) 专用于保存本板设备 ID 及电机/传感器标定参数；
 *   - 后续 OTA 升级仅擦写 App 区 (Page 0 ~ 61)，本页内容永久保留。
 * ============================================================================ */

#define BEND_NODE_CFG_FLASH_ADDR       0x0801F000U
#define BEND_NODE_CFG_FLASH_PAGE       62U

#define BEND_NODE_CFG_MAGIC            0x42454E44U  /* "BEND" */
#define BEND_NODE_CFG_VERSION          1U

/* 默认节点编号 (由 Keil 多 Target 宏 BEND_DEFAULT_NODE_ID=1/2/3 注入) */
#ifndef BEND_DEFAULT_NODE_ID
#define BEND_DEFAULT_NODE_ID           1U
#endif

/* 调试期强制覆盖开关:
 *   0 = 正常/OTA模式: 优先读取 Flash Page 62，仅当参数页为空或校验失败时写入默认配置
 *   1 = 强制覆盖模式: 上电直接用当前 Target 默认参数覆盖写入 Flash Page 62 */
#ifndef BEND_CFG_FORCE_OVERWRITE
#define BEND_CFG_FORCE_OVERWRITE       0U
#endif

/* 弯曲指节点硬件与标定配置结构体 (40 字节，严格 8 字节对齐，适配 STM32G4 双字编程) */
typedef struct {
    uint32_t magic;             /* 魔数: BEND_NODE_CFG_MAGIC */
    uint16_t version;           /* 结构体版本: BEND_NODE_CFG_VERSION */
    uint8_t  can_device_id;     /* CAN 设备 ID: 0x01 / 0x02 / 0x03 */
    uint8_t  reserved0;         /* 对齐保留字节 */
    uint16_t flux_p;            /* TMC6460 电流环 Flux P */
    uint16_t flux_i;            /* TMC6460 电流环 Flux I */
    uint16_t torque_p;          /* TMC6460 电流环 Torque P */
    uint16_t torque_i;          /* TMC6460 电流环 Torque I */
    uint16_t phi_e_offset;      /* TMC6460 电角度零偏 PHI_E_OFFSET */
    uint16_t reserved1;         /* 对齐保留字节 */
    float    strain_ekf_r_def;  /* 应变片/温度 EKF 默认观测方差 R (tune_r) */
    float    strain_ekf_r1;     /* 应变片通道 1 观测方差 R (tune_r1) */
    float    strain_ekf_r2;     /* 应变片通道 2 观测方差 R (tune_r2) */
    uint32_t reserved2;         /* 预留扩展字段 */
    uint32_t crc32;             /* 前 36 字节的 CRC32 校验码 */
} BendNodeConfig_t;

/* 全局只读配置指针，供 can_app / tmc_contrl / strains 等模块访问 */
extern const BendNodeConfig_t *g_bend_cfg;

/* 上电加载配置 (优先读 Flash Page 62，无效时自动加载当前 Target 默认配置并写入 Flash) */
void BendNodeConfig_Init(void);

/* 将指定配置写入 Flash Page 62 并更新当前运行配置 (供后续 CAN 在线改参调用)
 * 返回值: 0 成功, 非 0 失败 */
int BendNodeConfig_SaveToFlash(const BendNodeConfig_t *new_cfg);

/* 恢复当前 Target 出厂默认配置并写入 Flash Page 62 */
int BendNodeConfig_ResetToDefault(void);

/* 获取指定节点编号 (1/2/3) 的出厂默认配置指针，无效编号返回 NULL */
const BendNodeConfig_t *BendNodeConfig_GetDefaultById(uint8_t node_id);

#endif /* __BEND_NODE_CONFIG_H__ */
