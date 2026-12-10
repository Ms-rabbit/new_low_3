/**
  ******************************************************************************
  * @file      wave_node_config.h
  * @brief     侧摆指节点板（STM32G431, ID 4~5）Flash Page 62 独立配置接口
  * @version   v1.0.0
  * @date      2026-12-10
  * @details   管理侧摆指节点的 CAN 设备 ID、左右镜像电机方向极性（motor_dir_invert）
  *            及相对角度符号（angle_sign），固化于片内 Flash Page 62（0x0801F000，2KB）：
  *            - 上电调用 WaveNodeConfig_Init() 自动加载并校验 CRC32；
  *            - 运行期各模块通过全局只读指针 g_wave_cfg 读取生效参数；
  *            - OTA 升级仅擦写 App 区（Page 8~60），Page 62 配置永久保留。
  * @attention 严禁与 Page 63（0x0801F800 霍尔零点标定页）混用地址；
  *            严禁在中断（ISR）中调用写入/重置接口。
  ******************************************************************************
  */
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

/**
  * @brief  上电初始化并加载侧摆指节点独立配置（Flash Page 62 -> 运行时全局指针 g_wave_cfg）
  * @note   用法：在 app/wave/main.c 外设初始化后、CAN_App_Init() 与 WaveApp_Bridge_Init() 之前调用一次。
  *         - 若 Flash Page 62 已有合法配置（魔数/版本/方向极性/CRC32 均通过），直接加载；
  *         - 若为空白片或校验失败（或开启 WAVE_CFG_FORCE_OVERWRITE=1），自动加载 WAVE_DEFAULT_NODE_ID
  *           （4 或 5）对应的镜像方向与 CAN ID 出厂默认值并固化到 Flash Page 62。
  * @retval None
  */
void WaveNodeConfig_Init(void);

/**
  * @brief  将新的侧摆指节点配置写入 Flash Page 62，并同步更新内存中的 g_wave_cfg
  * @note   用法：供上位机/主控 CAN 在线改参或产线写号时调用；自动归一化方向极性并重算 CRC32。
  *         注意：内部执行 Flash 擦写，严禁在中断（ISR）中调用。
  * @param  new_cfg: 待写入的新配置结构体指针（非空）
  * @retval  0: 写入成功并已生效
  * @retval -1: 参数为空指针
  * @retval -2: Flash Page 62 擦除失败
  * @retval -3: Flash 双字编程失败
  */
int WaveNodeConfig_SaveToFlash(const WaveNodeConfig_t *new_cfg);

/**
  * @brief  恢复当前编译目标（WAVE_DEFAULT_NODE_ID = 4/5）的出厂默认配置并写入 Flash Page 62
  * @note   用法：在参数误改、恢复出厂设置指令或调试重置时在前台主循环调用。
  * @retval  0: 恢复并固化成功
  * @retval 非 0: Flash 擦写失败（同 WaveNodeConfig_SaveToFlash）
  */
int WaveNodeConfig_ResetToDefault(void);

/**
  * @brief  按节点编号查询侧摆指出厂默认配置表（只读，驻留 Flash .rodata）
  * @note   用法：用于参数比对或恢复默认（ID4 与 ID5 的 motor_dir_invert、angle_sign 互为镜像）。
  * @param  node_id: 侧摆指节点编号（仅支持 4 / 5）
  * @retval 非 NULL: 对应节点的只读默认配置指针
  * @retval NULL:    node_id 不是 4 或 5
  */
const WaveNodeConfig_t *WaveNodeConfig_GetDefaultById(uint8_t node_id);

#endif /* __WAVE_NODE_CONFIG_H__ */
