/**
  ******************************************************************************
  * @file      board_config_store.c
  * @brief     板级参数双扇区 Ping-Pong Flash 持久化实现
  * @version   v1.0.0
  * @date      2026-12-10
  * @details   通过注入 StorageHwOps_t 硬件操作表解耦底层芯片 Flash 驱动，
  *            支持 STM32G4 实机运行与 PC 宿主机模拟 Flash 回归测试。
  * @attention 调用 Save 接口前需确保传入的 sector_size 与物理 Flash 页大小一致。
  ******************************************************************************
  */

#include "board_config_store.h"

#include <string.h>

/** @addtogroup Low3_BoardConfig_Private_Variables
  * @{
  */

static const Low3_JointBoardConfig_t s_factory_defaults[] = {
    /* node_id,          rx_id,  tx_id,   min,     max,   dir */
    {LOW3_NODE_BEND_1, 0x481U, 0x101U, -100.0f, 30.0f, 1},
    {LOW3_NODE_BEND_2, 0x482U, 0x102U, -100.0f, 30.0f, 1},
    {LOW3_NODE_BEND_3, 0x483U, 0x103U, -100.0f, 30.0f, 1},
    {LOW3_NODE_WAVE_4, 0x484U, 0x104U, -5.0f,   90.0f, 1},
    {LOW3_NODE_WAVE_5, 0x485U, 0x105U, -5.0f,   90.0f, -1},
};

/**
  * @}
  */

/** @addtogroup Low3_BoardConfig_Private_Functions
  * @{
  */

/**
  * @brief  构造 plat::storage 双副本块存储引擎所需的几何与硬件注入配置
  * @param  hw_ops:          底层 Flash 操作表指针
  * @param  hw_ctx:          硬件上下文指针
  * @param  param_base_addr: 参数区起始地址
  * @param  sector_size:     单扇区大小 (字节)
  * @retval 初始化完成的 StorageBlock_Config_t 结构体
  */
static StorageBlock_Config_t makeBlockCfg(const StorageHwOps_t *hw_ops,
                                          void *hw_ctx,
                                          uint32_t param_base_addr,
                                          uint32_t sector_size) {
    StorageBlock_Config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.hw_ops = hw_ops;
    cfg.hw_ctx = hw_ctx;
    cfg.base_addr = param_base_addr;
    cfg.block_size = sector_size;
    cfg.magic = STORAGE_BLOCK_MAGIC_DEFAULT;
    cfg.commit_token = STORAGE_BLOCK_COMMIT_DEFAULT;
    cfg.payload_size = (uint16_t)sizeof(Low3_JointBoardConfig_t);
    return cfg;
}

/**
  * @}
  */

/** @addtogroup Low3_BoardConfig_Exported_Functions
  * @{
  */

/**
  * @brief  查询指定关节节点的出厂默认板级配置（CAN ID、软限位与电机方向极性）
  * @note   当 Flash 参数区空白或恢复出厂设置时调用。
  * @param  node_id: 目标关节节点枚举（LOW3_NODE_BEND_1 ~ LOW3_NODE_WAVE_5）
  * @param  out_cfg: [输出] 板级配置结构体指针（非空）
  * @retval STATUS_OK:        查询成功，out_cfg 已填充
  * @retval STATUS_ERR_PARAM: out_cfg 为空或 node_id 不在出厂默认表中
  */
Status_t Low3_BoardConfig_GetDefault(Low3_NodeId_t node_id, Low3_JointBoardConfig_t *out_cfg) {
    if (out_cfg == NULL) {
        return STATUS_ERR_PARAM;
    }

    const size_t count = sizeof(s_factory_defaults) / sizeof(s_factory_defaults[0]);
    for (size_t i = 0U; i < count; ++i) {
        if (s_factory_defaults[i].node_id == node_id) {
            *out_cfg = s_factory_defaults[i];
            return STATUS_OK;
        }
    }
    return STATUS_ERR_PARAM;
}

/**
  * @brief  从双扇区 Flash 加载板级配置；空白态自动回退至出厂默认表
  * @param  hw_ops:           底层 Flash 操作表指针（非空）
  * @param  hw_ctx:           硬件上下文指针
  * @param  param_base_addr:  参数区起始物理地址
  * @param  sector_size:      单扇区字节大小（> 0）
  * @param  fallback_node_id: 空白 Flash 回退使用的节点 ID
  * @param  out_cfg:          [输出] 加载后的板级配置指针（非空）
  * @param  out_used_default: [可选输出] 是否使用了出厂默认配置（允许为 NULL）
  * @retval STATUS_OK / STATUS_ERR_PARAM / STATUS_ERR_HARDWARE
  */
Status_t Low3_BoardConfig_Load(const StorageHwOps_t *hw_ops,
                               void *hw_ctx,
                               uint32_t param_base_addr,
                               uint32_t sector_size,
                               Low3_NodeId_t fallback_node_id,
                               Low3_JointBoardConfig_t *out_cfg,
                               bool *out_used_default) {
    if (hw_ops == NULL || out_cfg == NULL || sector_size == 0U ||
        sizeof(Low3_JointBoardConfig_t) > STORAGE_BLOCK_PAYLOAD_MAX) {
        return STATUS_ERR_PARAM;
    }

    const StorageBlock_Config_t bcfg =
        makeBlockCfg(hw_ops, hw_ctx, param_base_addr, sector_size);
    StorageBlock_Snapshot_t snap;
    memset(&snap, 0, sizeof(snap));

    const StorageBlock_Result_t res = StorageBlock_Read(&bcfg, &snap);
    if (res == STORAGE_BLOCK_OK && snap.payload_len == sizeof(Low3_JointBoardConfig_t)) {
        memcpy(out_cfg, snap.payload, sizeof(Low3_JointBoardConfig_t));
        if (out_used_default != NULL) {
            *out_used_default = false;
        }
        return STATUS_OK;
    }

    if (res == STORAGE_BLOCK_EMPTY) {
        if (out_used_default != NULL) {
            *out_used_default = true;
        }
        return Low3_BoardConfig_GetDefault(fallback_node_id, out_cfg);
    }

    return STATUS_ERR_HARDWARE;
}

/**
  * @brief  将板级配置双扇区 Ping-Pong 安全写入 Flash（带 CRC32 与等值去重）
  * @param  hw_ops:          底层 Flash 操作表指针（非空）
  * @param  hw_ctx:          硬件上下文指针
  * @param  param_base_addr: 参数区起始物理地址
  * @param  sector_size:     单扇区字节大小（> 0）
  * @param  in_cfg:          待保存的配置只读指针（非空）
  * @retval STATUS_OK / STATUS_ERR_PARAM / STATUS_ERR_HARDWARE
  */
Status_t Low3_BoardConfig_Save(const StorageHwOps_t *hw_ops,
                               void *hw_ctx,
                               uint32_t param_base_addr,
                               uint32_t sector_size,
                               const Low3_JointBoardConfig_t *in_cfg) {
    if (hw_ops == NULL || in_cfg == NULL || sector_size == 0U ||
        sizeof(Low3_JointBoardConfig_t) > STORAGE_BLOCK_PAYLOAD_MAX) {
        return STATUS_ERR_PARAM;
    }

    const StorageBlock_Config_t bcfg =
        makeBlockCfg(hw_ops, hw_ctx, param_base_addr, sector_size);
    uint8_t payload[STORAGE_BLOCK_PAYLOAD_MAX];
    memset(payload, 0, sizeof(payload));
    memcpy(payload, in_cfg, sizeof(Low3_JointBoardConfig_t));

    const StorageBlock_Result_t res = StorageBlock_Write(&bcfg, payload);
    return (res == STORAGE_BLOCK_OK) ? STATUS_OK : STATUS_ERR_HARDWARE;
}

/**
  * @}
  */
