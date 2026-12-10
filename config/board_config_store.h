/**
  ******************************************************************************
  * @file      board_config_store.h
  * @brief     板级参数出厂默认查询与双扇区 Flash 安全持久化对外接口
  * @version   v1.0.0
  * @date      2026-12-10
  * @details   基于 plat::storage 双副本 Ping-Pong 块存储引擎实现板级配置掉电保存：
  *            1. 写入自带 CRC32 校验与 64-bit 提交标记，抗写入中途掉电损坏；
  *            2. 内置等值写入去重，减少片内 Flash 擦写磨损；
  *            3. 空白 Flash 自动回退至出厂默认参数表，无需人工干预。
  * @attention 严禁在中断服务函数（ISR）中调用 Load / Save 接口。
  ******************************************************************************
  */
#ifndef LOW3_CONFIG_BOARD_CONFIG_STORE_H
#define LOW3_CONFIG_BOARD_CONFIG_STORE_H

#include <stdbool.h>
#include <stdint.h>

#include "board_config.h"
#include "plat/base/status.h"
#include "plat/storage/storage_block.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
  * @brief  获取指定节点（BEND_1~3 / WAVE_4~5）的出厂默认配置
  * @param  node_id: 目标节点枚举
  * @param  out_cfg: [输出] 配置结构体指针（非空）
  * @retval STATUS_OK / STATUS_ERR_PARAM
  */
Status_t Low3_BoardConfig_GetDefault(Low3_NodeId_t node_id, Low3_JointBoardConfig_t *out_cfg);

/**
  * @brief  从双扇区 Flash 参数区加载板级配置；若为空白 Flash 则自动回退到出厂默认表
  * @param  hw_ops:           底层 Flash 操作表指针（非空）
  * @param  hw_ctx:           透传给 hw_ops 的硬件上下文指针（允许为 NULL）
  * @param  param_base_addr:  双扇区参数存储起始物理地址
  * @param  sector_size:      单扇区字节大小（须 > 0）
  * @param  fallback_node_id: 空白 Flash 回退时使用的默认节点 ID
  * @param  out_cfg:          [输出] 加载后的板级配置指针（非空）
  * @param  out_used_default: [可选输出] true 表示本次回退使用了出厂默认值（允许为 NULL）
  * @retval STATUS_OK:           加载成功
  * @retval STATUS_ERR_PARAM:    参数非法或空指针
  * @retval STATUS_ERR_HARDWARE: Flash 损坏或 IO 读取失败
  */
Status_t Low3_BoardConfig_Load(const StorageHwOps_t *hw_ops,
                               void *hw_ctx,
                               uint32_t param_base_addr,
                               uint32_t sector_size,
                               Low3_NodeId_t fallback_node_id,
                               Low3_JointBoardConfig_t *out_cfg,
                               bool *out_used_default);

/**
  * @brief  将在线修改后的板级参数安全写入双扇区 Flash（带 CRC32 校验与等值免擦除）
  * @param  hw_ops:          底层 Flash 操作表指针（非空）
  * @param  hw_ctx:          透传给 hw_ops 的硬件上下文指针（允许为 NULL）
  * @param  param_base_addr: 双扇区参数存储起始物理地址
  * @param  sector_size:     单扇区字节大小（须 > 0）
  * @param  in_cfg:          待持久化的只读板级配置指针（非空）
  * @retval STATUS_OK:           写入成功（内容未变时免擦除直接返回 OK）
  * @retval STATUS_ERR_PARAM:    参数非法或空指针
  * @retval STATUS_ERR_HARDWARE: Flash 擦除或编程失败
  */
Status_t Low3_BoardConfig_Save(const StorageHwOps_t *hw_ops,
                               void *hw_ctx,
                               uint32_t param_base_addr,
                               uint32_t sector_size,
                               const Low3_JointBoardConfig_t *in_cfg);

#ifdef __cplusplus
}
#endif

#endif /* LOW3_CONFIG_BOARD_CONFIG_STORE_H */
