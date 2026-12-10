/**
  ******************************************************************************
  * @file      bend_node_config.h
  * @brief     弯曲指节点板（STM32G431, ID 1~3）Flash Page 62 独立配置接口
  * @version   v1.0.0
  * @date      2026-12-10
  * @details   管理弯曲指节点的 CAN 设备 ID、TMC6460 电流环 PI、电角度零偏及
  *            应变片滤波方差参数，固化于片内 Flash Page 62（0x0801F000，2KB）：
  *            - 上电调用 BendNodeConfig_Init() 自动加载并校验 CRC32；
  *            - 运行期各模块通过全局只读指针 g_bend_cfg 读取生效参数；
  *            - OTA 升级仅擦写 App 区（Page 8~60），Page 62 配置永久保留。
  * @attention 严禁与 Page 63（0x0801F800 霍尔零点标定页）混用地址；
  *            严禁在中断（ISR）中调用写入/重置接口。
  ******************************************************************************
  */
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

/**
  * @brief  上电初始化并加载弯曲指节点独立配置（Flash Page 62 -> 运行时全局指针 g_bend_cfg）
  * @note   用法：在 app/bend/main.c 外设初始化后、CAN_App_Init() 与 BendApp_Bridge_Init() 之前调用一次。
  *         - 若 Flash Page 62 已有合法配置（魔数/版本/CRC32 均通过），直接加载，OTA 升级不丢 ID 与参数；
  *         - 若为空白片或校验失败（或开启 BEND_CFG_FORCE_OVERWRITE=1），自动加载 BEND_DEFAULT_NODE_ID
  *           对应的出厂默认表并固化到 Flash Page 62。
  * @retval None
  */
void BendNodeConfig_Init(void);

/**
  * @brief  将新的弯曲指节点配置写入 Flash Page 62，并同步更新内存中的 g_bend_cfg
  * @note   用法：供上位机/主控 CAN 在线改参或产线写号时调用；函数内部自动填充魔数、版本号并重算 CRC32。
  *         注意：内部会擦除 Page 62 并以 64-bit 双字编程，严禁在中断（ISR）中调用。
  * @param  new_cfg: 待写入的新配置结构体指针（非空）
  * @retval  0: 写入成功并已生效
  * @retval -1: 参数为空指针
  * @retval -2: Flash Page 62 擦除失败
  * @retval -3: Flash 双字编程失败
  */
int BendNodeConfig_SaveToFlash(const BendNodeConfig_t *new_cfg);

/**
  * @brief  恢复当前编译目标（BEND_DEFAULT_NODE_ID = 1/2/3）的出厂默认配置并写入 Flash Page 62
  * @note   用法：在参数误改、恢复出厂设置指令或调试重置时在前台主循环调用。
  * @retval  0: 恢复并固化成功
  * @retval 非 0: Flash 擦写失败（同 BendNodeConfig_SaveToFlash）
  */
int BendNodeConfig_ResetToDefault(void);

/**
  * @brief  按节点编号查询弯曲指出厂默认配置表（只读，驻留 Flash .rodata）
  * @note   用法：用于参数比对、恢复默认或产线初始化前预览默认参数。
  * @param  node_id: 弯曲指节点编号（仅支持 1 / 2 / 3）
  * @retval 非 NULL: 对应节点的只读默认配置指针
  * @retval NULL:    node_id 不在 1..3 范围内
  */
const BendNodeConfig_t *BendNodeConfig_GetDefaultById(uint8_t node_id);

#endif /* __BEND_NODE_CONFIG_H__ */
