/**
  ******************************************************************************
  * @file    ota_master_gw.c
  * @brief   主控板 OTA 升级网关实现（Layer 3 protocol/master/）
  * @details 架构职责：
  *          - 实现 USB ISR -> FreeRTOS Task 单槽异步解耦，避免在中断中执行 Flash 擦写；
  *          - 实现主控 Bank2 写入/CRC 校验/BootRecord 切换及手指板 FDCAN 升级状态机；
  *          - 升级期间自动失能各关节电机（g_joint_enable 清零）保障安全。
  * @note    用法说明：接口定义见 protocol/master/ota_master_gw.h，底层写 Flash 依赖 bsp/common/ota_flash。
  ******************************************************************************
  */
#include "ota_master_gw.h"
#include "ota_flash.h"
#include "protocol.h"
#include "can_app.h"
#include "fault_error.h"
#include "fdcan.h"
#include "cmsis_os.h"
#include <string.h>

extern volatile uint8_t g_joint_enable[5];

/* ==================== 1. USB ISR -> Task 异步请求单槽队列 ==================== */
typedef struct {
    uint8_t cmd;
    uint8_t len;
    uint8_t payload[60];
} Ota_UsbReq_t;

static Ota_UsbReq_t     s_usb_req;
static volatile uint8_t s_usb_req_pending = 0U;

/* ==================== 2. CAN ISR -> Task 从节点应答缓存 ==================== */
static Ota_AckPayload_t s_can_ack;
static volatile uint8_t s_can_ack_ready = 0U;

/* ==================== 3. 主控自升级 & 从节点网关状态机 ==================== */
typedef enum {
    GW_PHASE_IDLE = 0,
    GW_PHASE_WAIT_ENTER_BOOT,
    GW_PHASE_WAIT_START_ACK,
    GW_PHASE_WAIT_CMD_ACK
} Ota_GwPhase_t;

static volatile uint8_t s_ota_busy          = 0U;
static uint32_t         s_last_activity_ms  = 0U;

/* Master 自身 Download 区写状态 */
static uint32_t         s_dl_total_size     = 0U;
static uint32_t         s_dl_expected_crc   = 0U;
static uint32_t         s_dl_fw_ver         = 0U;
static uint16_t         s_dl_expect_seq     = 0U;
static bool             s_dl_erased         = false;

/* Finger CAN FD 网关状态 */
static Ota_GwPhase_t    s_gw_phase          = GW_PHASE_IDLE;
static uint8_t          s_gw_target_id      = 0U;
static uint8_t          s_gw_pending_cmd    = 0U;
static uint16_t         s_gw_pending_seq    = 0U;
static uint32_t         s_gw_sent_tick      = 0U;
static uint32_t         s_gw_timeout_ms     = 0U;
static uint8_t          s_gw_enter_retries  = 0U;
static Ota_CmdStartPayload_t s_gw_cached_start;

/* 10 秒无 OTA 报文自动释放总线锁，防止上位机异常退出后手掌永久静默 */
#define OTA_SESSION_INACTIVE_TIMEOUT_MS  10000U

static void SendUsbOtaAck(uint8_t target_id, uint8_t cmd_echo, uint16_t seq, uint16_t err_code)
{
    Ota_AckPayload_t ack;
    ack.target_id = target_id;
    ack.cmd_echo  = cmd_echo;
    ack.seq       = seq;
    ack.err_code  = err_code;
    Protocol_SendOtaAck(&ack);
}

static bool SendCanOtaFrame(uint8_t target_id, const uint8_t *buf, uint8_t payload_len)
{
    FDCAN_TxHeaderTypeDef tx_hdr = {0};
    uint8_t tx_padded[64] = {0};
    uint8_t padded_len    = 0U;

    if (payload_len > 64U) {
        return false;
    }
    memcpy(tx_padded, buf, payload_len);

    /* Downlink (Bit10=1), MSG_TYPE=0x4, Bit6 UPGRADE=1, Bit0..4 DEV_ID (0x1F) */
    tx_hdr.Identifier          = (1U << 10) | (0x4U << 7) | (1U << 6) | ((uint32_t)target_id & 0x1FU);
    tx_hdr.IdType              = FDCAN_STANDARD_ID;
    tx_hdr.TxFrameType         = FDCAN_DATA_FRAME;
    tx_hdr.DataLength          = Ota_BytesToFdcanDlc(payload_len, &padded_len);
    tx_hdr.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx_hdr.BitRateSwitch       = FDCAN_BRS_ON;
    tx_hdr.FDFormat            = FDCAN_FD_CAN;
    tx_hdr.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    tx_hdr.MessageMarker       = 0U;

    uint32_t wait_cnt = 4000U;
    while ((HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan2) == 0U) && (--wait_cnt > 0U)) {
        __NOP();
    }
    return (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &tx_hdr, tx_padded) == HAL_OK);
}

static bool IsAnyMotorEnabled(void)
{
    for (int i = 0; i < 5; i++) {
        if (g_joint_enable[i] != 0U) {
            return true;
        }
    }
    return false;
}

/* ==================== 公共 API 实现 ==================== */
void Ota_MasterInitAndConfirm(void)
{
    Ota_Meta_t meta;
    if (!Ota_MasterLoadMeta(&meta)) {
        memset(&meta, 0, sizeof(meta));
        meta.dev_id      = 0U;
        meta.hw_type     = HW_TYPE_MASTER_G474;
        meta.app_version = 0x00020200U; /* v2.2.0 */
        meta.state       = OTA_STATE_IDLE;
        (void)Ota_MasterSaveMeta(&meta);
        return;
    }

    if (meta.state == OTA_STATE_PENDING_CONFIRM) {
        /* 新固件已顺利跑通时钟、外设、USB 与 FreeRTOS 调度，正式提交确认防止回滚 */
        meta.state         = OTA_STATE_IDLE;
        meta.boot_attempts = 0U;
        meta.last_error    = OTA_ERR_OK;
        (void)Ota_MasterSaveMeta(&meta);
    } else if (meta.state == OTA_STATE_ROLLBACK_DONE) {
        /* 向系统错误表登记 0x0704 回滚告警，供上位机故障列表读取感知 */
        FaultError_ReportError(ERR_OTA_BOOT_ROLLBACK, 0U, 1U);
        meta.state = OTA_STATE_IDLE;
        (void)Ota_MasterSaveMeta(&meta);
    }
}

bool Ota_MasterIsBusy(void)
{
    return (s_ota_busy != 0U);
}

void Ota_MasterEnqueueUsbCmd(uint8_t cmd, const uint8_t *payload, uint8_t len)
{
    if (len > sizeof(s_usb_req.payload)) {
        return;
    }
    if (s_usb_req_pending != 0U) {
        return; /* 上一条请求尚未处理完，忽略重复突发包 */
    }
    s_usb_req.cmd = cmd;
    s_usb_req.len = len;
    if (payload != NULL && len > 0U) {
        memcpy(s_usb_req.payload, payload, len);
    }
    __DMB();
    s_usb_req_pending = 1U;
}

void Ota_MasterOnCanRx(uint32_t std_id, const uint8_t *rx_data, uint8_t dlc_bytes)
{
    /* 仅捕获上行 (Bit10=0)、升级模式 (Bit6=1) 的 6 字节以上应答帧 */
    if (((std_id >> 10U) & 1U) != 0U) {
        return;
    }
    if (((std_id >> 6U) & 1U) == 0U || dlc_bytes < 6U) {
        return;
    }

    uint8_t node_id = (uint8_t)(std_id & 0x1FU);
    if (node_id < 1U || node_id > 5U) {
        return;
    }

    s_can_ack.target_id = rx_data[0];
    s_can_ack.cmd_echo  = rx_data[1];
    s_can_ack.seq       = (uint16_t)rx_data[2] | ((uint16_t)rx_data[3] << 8U);
    s_can_ack.err_code  = (uint16_t)rx_data[4] | ((uint16_t)rx_data[5] << 8U);
    __DMB();
    s_can_ack_ready = 1U;
}

/* 处理针对 Master 本机 (target_id == 0) 的升级指令 */
static void HandleMasterSelfCmd(uint8_t cmd, const uint8_t *payload, uint8_t len)
{
    switch (cmd) {
        case OTA_CMD_START: {
            if (len < sizeof(Ota_CmdStartPayload_t)) {
                SendUsbOtaAck(0U, cmd, 0U, OTA_ERR_NOT_ALLOW);
                return;
            }
            if (IsAnyMotorEnabled()) {
                FaultError_ReportError(ERR_OTA_NOT_ALLOW, 0U, 1U);
                SendUsbOtaAck(0U, cmd, 0U, OTA_ERR_NOT_ALLOW);
                return;
            }

            Ota_CmdStartPayload_t sp;
            memcpy(&sp, payload, sizeof(sp));

            if (sp.hw_type != HW_TYPE_MASTER_G474) {
                FaultError_ReportError(ERR_OTA_HW_MISMATCH, 0U, 1U);
                SendUsbOtaAck(0U, cmd, 0U, OTA_ERR_HW_MISMATCH);
                return;
            }
            if (sp.total_size < 256U || sp.total_size > DL_FLASH_SIZE) {
                SendUsbOtaAck(0U, cmd, 0U, OTA_ERR_SIZE_INVALID);
                return;
            }

            s_ota_busy         = 1U;
            s_last_activity_ms = HAL_GetTick();

            /* 擦除 Bank 2 Download 暂存区 (0x08040000 起对应长度)，严格不碰 0x0807F800 配置页 */
            if (!Ota_FlashEraseRange(DL_FLASH_ADDR, sp.total_size)) {
                s_dl_erased = false;
                FaultError_ReportError(ERR_OTA_FLASH_WRITE, 0U, 1U);
                SendUsbOtaAck(0U, cmd, 0U, OTA_ERR_FLASH_WRITE);
                return;
            }

            s_dl_total_size   = sp.total_size;
            s_dl_expected_crc = sp.image_crc32;
            s_dl_fw_ver       = sp.fw_version;
            s_dl_expect_seq   = 0U;
            s_dl_erased       = true;
            SendUsbOtaAck(0U, cmd, 0U, OTA_ERR_OK);
            break;
        }

        case OTA_CMD_DATA: {
            if (len < 5U) {
                SendUsbOtaAck(0U, cmd, 0U, OTA_ERR_NOT_ALLOW);
                return;
            }
            uint16_t seq  = (uint16_t)payload[1] | ((uint16_t)payload[2] << 8U);
            uint8_t  dlen = payload[3];

            if (!s_dl_erased || dlen == 0U || dlen > OTA_DATA_CHUNK_SIZE || (uint8_t)(4U + dlen) > len) {
                SendUsbOtaAck(0U, cmd, seq, OTA_ERR_NOT_ALLOW);
                return;
            }

            s_last_activity_ms = HAL_GetTick();

            /* 幂等支持上位机超时重传上一包 */
            if (s_dl_expect_seq > 0U && (uint16_t)(seq + 1U) == s_dl_expect_seq) {
                SendUsbOtaAck(0U, cmd, seq, OTA_ERR_OK);
                return;
            }
            if (seq != s_dl_expect_seq) {
                SendUsbOtaAck(0U, cmd, seq, OTA_ERR_NOT_ALLOW);
                return;
            }

            uint32_t write_offset = (uint32_t)seq * OTA_DATA_CHUNK_SIZE;
            if ((write_offset + dlen) > s_dl_total_size) {
                SendUsbOtaAck(0U, cmd, seq, OTA_ERR_SIZE_INVALID);
                return;
            }

            if (!Ota_FlashWrite(DL_FLASH_ADDR + write_offset, &payload[4], dlen)) {
                FaultError_ReportError(ERR_OTA_FLASH_WRITE, 0U, 1U);
                SendUsbOtaAck(0U, cmd, seq, OTA_ERR_FLASH_WRITE);
                return;
            }

            s_dl_expect_seq++;
            SendUsbOtaAck(0U, cmd, seq, OTA_ERR_OK);
            break;
        }

        case OTA_CMD_VERIFY: {
            if (!s_dl_erased || s_dl_total_size == 0U) {
                SendUsbOtaAck(0U, cmd, 0U, OTA_ERR_NOT_ALLOW);
                return;
            }
            s_last_activity_ms = HAL_GetTick();

            if (!Ota_VerifyAppImage(DL_FLASH_ADDR, s_dl_total_size, s_dl_expected_crc)) {
                FaultError_ReportError(ERR_OTA_CRC_FAIL, 0U, 1U);
                SendUsbOtaAck(0U, cmd, 0U, OTA_ERR_CRC_FAIL);
                return;
            }

            Ota_Meta_t meta;
            if (!Ota_MasterLoadMeta(&meta)) {
                memset(&meta, 0, sizeof(meta));
                meta.dev_id  = 0U;
                meta.hw_type = HW_TYPE_MASTER_G474;
            }
            meta.dl_size    = s_dl_total_size;
            meta.dl_crc32   = s_dl_expected_crc;
            meta.dl_version = s_dl_fw_ver;
            meta.last_error = OTA_ERR_OK;
            meta.state      = OTA_STATE_UPDATE_READY;

            if (!Ota_MasterSaveMeta(&meta)) {
                FaultError_ReportError(ERR_OTA_FLASH_WRITE, 0U, 1U);
                SendUsbOtaAck(0U, cmd, 0U, OTA_ERR_FLASH_WRITE);
                return;
            }

            SendUsbOtaAck(0U, cmd, 0U, OTA_ERR_OK);
            break;
        }

        case OTA_CMD_REBOOT: {
            SendUsbOtaAck(0U, cmd, 0U, OTA_ERR_OK);
            osDelay(20); /* 留足时间让 USB EP1 IN 将最后一包 ACK 送达主机 */
            NVIC_SystemReset();
            break;
        }

        default:
            break;
    }
}

/* 启动向 Finger (1~5) 发送真正 START 擦除命令的第二阶段 */
static void SendFingerStartAfterBootReady(void)
{
    uint8_t can_buf[16] = {0};
    can_buf[0] = OTA_CMD_START;
    memcpy(&can_buf[1],  &s_gw_cached_start.total_size,  4U);
    memcpy(&can_buf[5],  &s_gw_cached_start.hw_type,     2U);
    memcpy(&can_buf[7],  &s_gw_cached_start.fw_version,  4U);
    memcpy(&can_buf[11], &s_gw_cached_start.image_crc32, 4U);

    s_can_ack_ready    = 0U;
    s_gw_phase         = GW_PHASE_WAIT_START_ACK;
    s_gw_pending_cmd   = OTA_CMD_START;
    s_gw_pending_seq   = 0U;
    s_gw_sent_tick     = HAL_GetTick();
    s_gw_timeout_ms    = 3000U; /* 擦除最多 53 页 (106KB) 预留 3s 充裕窗口 */

    if (!SendCanOtaFrame(s_gw_target_id, can_buf, 15U)) {
        s_gw_phase = GW_PHASE_IDLE;
        SendUsbOtaAck(s_gw_target_id, OTA_CMD_START, 0U, OTA_ERR_CMD_TIMEOUT);
    }
}

/* 处理针对 Finger (target_id == 1~5) 的 CAN FD 网关指令 */
static void HandleFingerGatewayCmd(uint8_t target_id, uint8_t cmd, const uint8_t *payload, uint8_t len)
{
    switch (cmd) {
        case OTA_CMD_START: {
            if (len < sizeof(Ota_CmdStartPayload_t) || IsAnyMotorEnabled()) {
                SendUsbOtaAck(target_id, cmd, 0U, OTA_ERR_NOT_ALLOW);
                return;
            }
            memcpy(&s_gw_cached_start, payload, sizeof(Ota_CmdStartPayload_t));

            /* 预校验目标指节类型是否自洽 (1~3 必须为 Bend, 4~5 必须为 Wave) */
            uint16_t expect_hw = (target_id <= 3U) ? HW_TYPE_FINGER_BEND : HW_TYPE_FINGER_WAVE;
            if (s_gw_cached_start.hw_type != expect_hw) {
                FaultError_ReportError(ERR_OTA_HW_MISMATCH, target_id, 1U);
                SendUsbOtaAck(target_id, cmd, 0U, OTA_ERR_HW_MISMATCH);
                return;
            }

            s_ota_busy         = 1U;
            s_last_activity_ms = HAL_GetTick();

            /* 第一阶段：发送 ENTER_BOOT (0x1F) 触发 Finger App 安全关断电机并软复位进 Bootloader */
            uint8_t enter_cmd  = OTA_CMD_ENTER_BOOT;
            s_can_ack_ready    = 0U;
            s_gw_target_id     = target_id;
            s_gw_phase         = GW_PHASE_WAIT_ENTER_BOOT;
            s_gw_pending_cmd   = OTA_CMD_START;
            s_gw_pending_seq   = 0U;
            s_gw_enter_retries = 0U;
            s_gw_sent_tick     = HAL_GetTick();
            s_gw_timeout_ms    = 80U;

            if (!SendCanOtaFrame(target_id, &enter_cmd, 1U)) {
                s_gw_phase = GW_PHASE_IDLE;
                s_ota_busy = 0U;
                SendUsbOtaAck(target_id, cmd, 0U, OTA_ERR_CMD_TIMEOUT);
            }
            break;
        }

        case OTA_CMD_DATA: {
            if (len < 5U || !s_ota_busy) {
                SendUsbOtaAck(target_id, cmd, 0U, OTA_ERR_NOT_IN_MODE);
                return;
            }
            uint16_t seq  = (uint16_t)payload[1] | ((uint16_t)payload[2] << 8U);
            uint8_t  dlen = payload[3];
            if (dlen == 0U || dlen > OTA_DATA_CHUNK_SIZE || (uint8_t)(4U + dlen) > len) {
                SendUsbOtaAck(target_id, cmd, seq, OTA_ERR_NOT_ALLOW);
                return;
            }

            s_last_activity_ms = HAL_GetTick();

            /* CAN FD 单帧 64B 直通：cmd(1) + seq(2) + dlen(1) + data[dlen] (最大 52B，无需拆包) */
            uint8_t can_buf[56] = {0};
            can_buf[0] = OTA_CMD_DATA;
            can_buf[1] = payload[1];
            can_buf[2] = payload[2];
            can_buf[3] = dlen;
            memcpy(&can_buf[4], &payload[4], dlen);

            s_can_ack_ready  = 0U;
            s_gw_target_id   = target_id;
            s_gw_phase       = GW_PHASE_WAIT_CMD_ACK;
            s_gw_pending_cmd = OTA_CMD_DATA;
            s_gw_pending_seq = seq;
            s_gw_sent_tick   = HAL_GetTick();
            s_gw_timeout_ms  = 250U;

            if (!SendCanOtaFrame(target_id, can_buf, (uint8_t)(4U + dlen))) {
                s_gw_phase = GW_PHASE_IDLE;
                SendUsbOtaAck(target_id, cmd, seq, OTA_ERR_CMD_TIMEOUT);
            }
            break;
        }

        case OTA_CMD_VERIFY:
        case OTA_CMD_REBOOT: {
            if (!s_ota_busy) {
                SendUsbOtaAck(target_id, cmd, 0U, OTA_ERR_NOT_IN_MODE);
                return;
            }
            s_last_activity_ms = HAL_GetTick();

            uint8_t can_cmd  = cmd;
            s_can_ack_ready  = 0U;
            s_gw_target_id   = target_id;
            s_gw_phase       = GW_PHASE_WAIT_CMD_ACK;
            s_gw_pending_cmd = cmd;
            s_gw_pending_seq = 0U;
            s_gw_sent_tick   = HAL_GetTick();
            s_gw_timeout_ms  = (cmd == OTA_CMD_VERIFY) ? 1500U : 300U;

            if (!SendCanOtaFrame(target_id, &can_cmd, 1U)) {
                s_gw_phase = GW_PHASE_IDLE;
                SendUsbOtaAck(target_id, cmd, 0U, OTA_ERR_CMD_TIMEOUT);
            }
            break;
        }

        default:
            break;
    }
}

void Ota_MasterPoll(void)
{
    uint32_t now = HAL_GetTick();

    /* 1. 会话静默看门狗：超时自动解除总线静默 */
    if (s_ota_busy != 0U && (now - s_last_activity_ms) > OTA_SESSION_INACTIVE_TIMEOUT_MS) {
        s_ota_busy  = 0U;
        s_dl_erased = false;
        s_gw_phase  = GW_PHASE_IDLE;
    }

    /* 2. 推进 Finger CAN FD 网关异步等待状态机 */
    if (s_gw_phase != GW_PHASE_IDLE) {
        if (s_can_ack_ready != 0U) {
            Ota_AckPayload_t rx_ack = s_can_ack;
            s_can_ack_ready = 0U;

            if (rx_ack.target_id == s_gw_target_id) {
                if (s_gw_phase == GW_PHASE_WAIT_ENTER_BOOT && rx_ack.cmd_echo == OTA_CMD_ENTER_BOOT) {
                    /* Finger 已驻留 Bootloader 并就绪，立即下发 START 擦除命令 */
                    SendFingerStartAfterBootReady();
                } else if (s_gw_phase == GW_PHASE_WAIT_START_ACK && rx_ack.cmd_echo == OTA_CMD_START) {
                    s_gw_phase = GW_PHASE_IDLE;
                    SendUsbOtaAck(rx_ack.target_id, OTA_CMD_START, 0U, rx_ack.err_code);
                } else if (s_gw_phase == GW_PHASE_WAIT_CMD_ACK && rx_ack.cmd_echo == s_gw_pending_cmd) {
                    uint8_t finished_cmd = s_gw_pending_cmd;
                    uint8_t finished_id  = s_gw_target_id;
                    s_gw_phase = GW_PHASE_IDLE;
                    SendUsbOtaAck(rx_ack.target_id, rx_ack.cmd_echo, rx_ack.seq, rx_ack.err_code);

                    if (finished_cmd == OTA_CMD_REBOOT) {
                        s_ota_busy = 0U;
                        osDelay(60); /* 等待从节点新 App 启动后刷新版本缓存 */
                        CAN_SendVersionQuery(finished_id);
                    }
                }
            }
        } else if ((now - s_gw_sent_tick) >= s_gw_timeout_ms) {
            if (s_gw_phase == GW_PHASE_WAIT_ENTER_BOOT && s_gw_enter_retries < 3U) {
                /* 重试发送 ENTER_BOOT 探测 */
                s_gw_enter_retries++;
                s_gw_sent_tick    = now;
                uint8_t enter_cmd = OTA_CMD_ENTER_BOOT;
                (void)SendCanOtaFrame(s_gw_target_id, &enter_cmd, 1U);
            } else {
                uint8_t  fail_cmd = s_gw_pending_cmd;
                uint16_t fail_seq = s_gw_pending_seq;
                uint8_t  fail_id  = s_gw_target_id;
                s_gw_phase = GW_PHASE_IDLE;
                s_ota_busy = 0U;
                SendUsbOtaAck(fail_id, fail_cmd, fail_seq, OTA_ERR_CMD_TIMEOUT);
            }
        }
    }

    /* 3. 消费 USB 中断推入的最新 OTA 指令 */
    if (s_usb_req_pending != 0U && s_gw_phase == GW_PHASE_IDLE) {
        Ota_UsbReq_t req = s_usb_req;
        __DMB();
        s_usb_req_pending = 0U;

        if (req.len < 1U) {
            return;
        }
        uint8_t target_id = req.payload[0];
        if (target_id == 0U) {
            HandleMasterSelfCmd(req.cmd, req.payload, req.len);
        } else if (target_id >= 1U && target_id <= 5U) {
            HandleFingerGatewayCmd(target_id, req.cmd, req.payload, req.len);
        } else {
            SendUsbOtaAck(target_id, req.cmd, 0U, OTA_ERR_NOT_ALLOW);
        }
    }
}
