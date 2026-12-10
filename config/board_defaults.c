/**
  ******************************************************************************
  * @file    board_defaults.c
  * @brief   low_3 各关节节点板（BEND_1~3 / WAVE_4~5）出厂默认参数表实现
  ******************************************************************************
  */

#include "board_config_store.h"

#include <stddef.h>

/** @addtogroup Low3_BoardConfig_Private_Variables
  * @{
  */

static const Low3_JointBoardConfig_t s_factory_defaults[] = {
    /* node_id,          rx_id,  tx_id,  min,    max,   dir */
    {LOW3_NODE_BEND_1, 0x481U, 0x101U, 0.0f, 90.0f, 1},
    {LOW3_NODE_BEND_2, 0x482U, 0x102U, 0.0f, 90.0f, 1},
    {LOW3_NODE_BEND_3, 0x483U, 0x103U, 0.0f, 90.0f, 1},
    {LOW3_NODE_WAVE_4, 0x484U, 0x104U, -30.0f, 30.0f, 1},
    {LOW3_NODE_WAVE_5, 0x485U, 0x105U, -30.0f, 30.0f, -1},
};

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
  * @}
  */
