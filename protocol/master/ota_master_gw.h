#ifndef __OTA_MASTER_GW_H
#define __OTA_MASTER_GW_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "ota_shared.h"

/* 上电启动后在 FreeRTOS 任务上下文调用一次：
 * 1. 若处于 PENDING_CONFIRM 状态，清零计数并确认启动成功 (防误回滚)
 * 2. 若处于 ROLLBACK_DONE 状态，上报 ERR_OTA_BOOT_ROLLBACK (0x0704) 告警供上位机感知 */
void Ota_MasterInitAndConfirm(void);

/* USB 中断快速入队接口 (零阻塞，耗时 <1us) */
void Ota_MasterEnqueueUsbCmd(uint8_t cmd, const uint8_t *payload, uint8_t len);

/* FDCAN2 接收中断回调入口：捕获 Bit6 UPGRADE == 1 的从节点应答帧 */
void Ota_MasterOnCanRx(uint32_t std_id, const uint8_t *rx_data, uint8_t dlc_bytes);

/* FreeRTOS StartDefaultTask 主循环轮询入口 (执行耗时 Flash 擦写与 CAN 网关超时重试状态机) */
void Ota_MasterPoll(void);

/* 当前是否处于 OTA 升级会话期 (为 true 时暂停周期电机控制 CAN 报文与传感器断线误报) */
bool Ota_MasterIsBusy(void);

#ifdef __cplusplus
}
#endif

#endif /* __OTA_MASTER_GW_H */
