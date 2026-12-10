/**
  ******************************************************************************
  * @file      board_config.h
  * @brief     三指五自由度灵巧手板级节点标识与统一参数配置结构定义
  * @version   v1.0.0
  * @date      2026-12-10
  * @details   本文件定义了整手 6 个节点（Master 主控、Bend 弯曲指 1~3、Wave 侧摆指 4~5）
  *            的统一枚举标识及板级通用配置结构体，纯 C11 零芯片依赖，供应用层装配、
  *            Flash 参数持久化及宿主机单元测试共同引用。
  * @attention 本文件为对外发布接口契约，修改结构体字段布局时需同步升级配置版本号。
  ******************************************************************************
  */
#ifndef LOW3_CONFIG_BOARD_CONFIG_H
#define LOW3_CONFIG_BOARD_CONFIG_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    LOW3_NODE_MASTER = 0U,
    LOW3_NODE_BEND_1 = 1U,
    LOW3_NODE_BEND_2 = 2U,
    LOW3_NODE_BEND_3 = 3U,
    LOW3_NODE_WAVE_4 = 4U,
    LOW3_NODE_WAVE_5 = 5U
} Low3_NodeId_t;

typedef struct {
    Low3_NodeId_t node_id;
    uint16_t can_rx_id;
    uint16_t can_tx_id;
    float pos_min_deg;
    float pos_max_deg;
    int8_t motor_dir;
} Low3_JointBoardConfig_t;

#ifdef __cplusplus
}
#endif

#endif /* LOW3_CONFIG_BOARD_CONFIG_H */
