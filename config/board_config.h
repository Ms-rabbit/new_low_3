/*!
    \file       board_config.h
    \brief      low_3 三指五自由度灵巧手板级统一配置表（Layer 3）
    \details    收口原 Keil 多 Target（Bend_ID1/2/3、Wave_ID4/5）的节点 ID 与限位差异，
                消除同型号板卡代码复制。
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
