/**
  ******************************************************************************
  * @file    protocol.c
  * @brief   主控板上位机 USB CustomHID 协议栈实现（Layer 3 protocol/master/）
  * @details 架构职责：
  *          - 实现 USB 帧头/校验和验证、控制指令双缓冲（USB 中断写 / 主任务读）、
  *            在线参数读写（软限位、导纳、滤波、保护阈值）、Flash 保存触发与 OTA 帧路由；
  *          - 组包 5 轴角度/力/温度/故障状态帧通过 USB CustomHID 上报上位机。
  * @note    用法说明：对外接口见 protocol/master/protocol.h，帧格式见 docs/usb_communication_specification.md。
  ******************************************************************************
  */
#include "protocol.h"
#include "admittance.h"
#include "string.h"
#include "main.h"
#include "flash_storage.h"
#include "sensor_conversion.h"
#include "can_app.h"
#include "ota_master_gw.h"
#include "ota_flash.h"
/* ============================================================
 * 方向 A 双缓冲：USB中断写，主循环读
 * 保护内容：target_val[5]、ctrl_mode、sys_ctrl（非原子的多字节写）
 * ============================================================
 *
 * 安全性：
 *   - USB中断是唯一的写方，不会被自身打断（单核无并发写）
 *   - 中断写完整个 write_buf 后，才做一次 STRB 切换索引（原子）
 *   - 主循环在切换完成后的下一次读取才看到新索引
 *   - 切换瞬间：若主循环正被中断打断，则主循环暂停，不存在同时读写
 * ============================================================ */
static Cmd_Snapshot_t   g_cmd_buf[2];           /* 双缓冲区                    */
static volatile uint8_t g_cmd_read_idx = 0;     /* 主循环从此索引读取（中断写） */

/* ============================================================
 * 方向 B 双缓冲：主循环写，USB中断读
 * 保护内容：cur_p[5]、cur_i[5]、err_code、sys_state
 * ============================================================
 *
 * 安全性：
 *   - 主循环是唯一的写方
 *   - 主循环写完整个 write_buf 后，才做一次 STRB 切换索引（原子）
 *   - 中断在切换完成后的下一次读取才看到新索引
 *   - 切换瞬间：中断只能在主循环的指令边界触发；切换本身是单条 STRB，
 *     不会被打断；中断此时若恰好触发，它读到的是新索引指向的刚写完的数据
 * ============================================================ */
static Fb_Snapshot_t    g_fb_buf[2];            /* 双缓冲区                    */
static volatile uint8_t g_fb_read_idx  = 0;    /* USB中断从此索引读取（主循环写）*/

volatile uint8_t g_zero_calib_trigger = 0;
volatile uint8_t g_zero_calib_node = 0;
volatile uint8_t g_strain_tare_trigger = 0;
volatile uint8_t g_strain_tare_node = 0;
volatile uint32_t g_sys_ctrl_seq = 0;
volatile uint8_t g_target_out_of_range_err = 0;
volatile uint8_t g_estop_active = 0;
volatile uint8_t g_estop_mode = STOP_MODE_SMOOTH;
volatile uint8_t g_fault_override_mask = 0; /* 故障码屏蔽与单指调试模式掩码 */
extern volatile uint8_t g_joint_enable[5];

/* 全局力控参数与微力感知配置 (FR-FC-006 / FR-FC-007) */
Joint_ForceConfig_t g_joint_force_cfg[3] = {
    {5.0f, 0.50f, 0.50f, 0, 0.0f, ADM_DEFAULT_DAMP_B, ADM_DEFAULT_MASS_M, 1},
    {5.0f, 0.50f, 0.50f, 0, 0.0f, ADM_DEFAULT_DAMP_B, ADM_DEFAULT_MASS_M, 1},
    {5.0f, 0.50f, 0.50f, 0, 0.0f, ADM_DEFAULT_DAMP_B, ADM_DEFAULT_MASS_M, 1}
};
volatile uint8_t g_force_saturated_flag = 0;
volatile uint8_t g_telemetry_mode = TELEMETRY_MODE_ALTERNATE;
volatile uint16_t g_telemetry_period_ms = 25;

/* 安全保护与超时策略配置变量 (FRSAF005, FRSAF006, FRSAF007) */
volatile uint16_t g_comm_timeout_limit_ms = 1000;
volatile uint8_t  g_comm_timeout_policy   = TIMEOUT_POLICY_HOLD_POSE;
volatile uint8_t  g_strain_fault_policy   = STRAIN_FAULT_POLICY_STOP_FORCE;
volatile uint8_t  g_cooling_derate_active = 0;

/* ============================================================
 * 解析器私有状态
 * ============================================================ */
static Protocol_State_t rx_state          = STATE_WAIT_HEADER_1;
static uint8_t          rx_buffer[256];
static uint16_t         rx_index          = 0;
static uint8_t          rx_expected_length = 0;
static uint8_t          rx_command        = 0;
static uint16_t         rx_crc            = 0;

/* ============================================================
 * CRC16 Modbus（多项式 0x8005，初始值 0xFFFF）
 * ============================================================ */
static uint16_t CRC16_Modbus(const uint8_t *data, uint16_t length)
{
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < length; i++) {
        crc ^= data[i];
        for (uint8_t j = 0; j < 8; j++) {
            if (crc & 1) {
                crc >>= 1;
                crc ^= 0xA001;
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

static UsbHidBus_t *s_usb_hid_bus = NULL;

static void s_on_usb_hid_rx(void *user_ctx, const uint8_t *report, uint16_t len, uint32_t timestamp_ms)
{
    (void)user_ctx;
    (void)timestamp_ms;
    Protocol_ParseBuffer((uint8_t *)(uintptr_t)report, len);
}

void Protocol_BindUsbBus(UsbHidBus_t *bus)
{
    s_usb_hid_bus = bus;
    if (bus != NULL) {
        UsbHidBus_RegisterRxNotifyCallback(bus, s_on_usb_hid_rx, NULL);
    }
}

void Protocol_SendPacket(uint8_t *data, uint16_t len)
{
    if (s_usb_hid_bus != NULL) {
        (void)UsbHidBus_SendReport(s_usb_hid_bus, data, len);
    }
}

/* ============================================================
 * 初始化
 * ============================================================ */
void Protocol_Init(void)
{
    rx_state = STATE_WAIT_HEADER_1;
    rx_index = 0;

    /* 初始化命令双缓冲区：默认失能，位置模式，目标角度全零 */
    for (int b = 0; b < 2; b++) {
        g_cmd_buf[b].sys_ctrl   = SYS_CTRL_DISABLE;
        g_cmd_buf[b].joint_mask = 0x1F;
        g_cmd_buf[b].stop_mode  = STOP_MODE_SMOOTH;
        g_cmd_buf[b].ctrl_mode  = CTRL_MODE_POSITION;
        for (int i = 0; i < 5; i++) {
            g_cmd_buf[b].target_val[i] = 0;
        }
        for (int i = 0; i < 3; i++) {
            g_cmd_buf[b].target_mid[i] = 0;
        }
    }
    g_cmd_read_idx = 0;

    /* 初始化反馈双缓冲区：系统停止，无故障，角度/电流全零 */
    for (int b = 0; b < 2; b++) {
        g_fb_buf[b].sys_state      = 0x00;
        g_fb_buf[b].usb_err_code   = 0;
        g_fb_buf[b].err_code       = ERR_OK;
        g_fb_buf[b].fault_code     = FAULT_CODE_NONE;
        g_fb_buf[b].fault_level    = FAULT_LEVEL_INFO;
        g_fb_buf[b].fault_joint_id = 0;
        for (int i = 0; i < 5; i++) {
            g_fb_buf[b].cur_p[i] = 0;
            g_fb_buf[b].cur_i[i] = 0;
            g_fb_buf[b].temp[i]  = 250;
            g_fb_buf[b].mag_raw[i] = 0;
            g_fb_buf[b].raw_temp[i] = 2048;
        }
        for (int i = 0; i < 3; i++) {
            g_fb_buf[b].strain1[i]   = 0;
            g_fb_buf[b].strain2[i]   = 0;
            g_fb_buf[b].motor_pos[i] = 0;
            g_fb_buf[b].motor_tqe[i] = 0;
        }
        g_fb_buf[b].wave_raw_temp[0] = 2048;
        g_fb_buf[b].wave_raw_temp[1] = 2048;
        g_fb_buf[b].rgb_state        = 0;
        g_fb_buf[b].pump_state       = 0;
    }
    g_fb_read_idx = 0;

    g_zero_calib_trigger = 0;
    g_zero_calib_node    = 0;
    g_target_out_of_range_err = 0;
    g_estop_active       = 0;
    g_estop_mode         = STOP_MODE_SMOOTH;
    g_fault_override_mask = 0;

    FaultError_Init();
}

/* ============================================================
 * 方向 A 读接口（主循环调用）
 * ============================================================ */

/**
 * @brief 读取最新指令快照（线程安全）
 *
 * 调用时机：主循环每个控制周期开始时
 * 实现原理：读取当前 read_idx 对应的缓冲区（中断只写另一个）
 *
 * 注意：g_cmd_read_idx 由中断写，STRB 原子；
 *       主循环读 read_idx 后，用该值整个周期内访问 g_cmd_buf，
 *       即使中断在此期间切换了 read_idx，影响的也是"下一次"读，
 *       本次读取的仍是切换前那份完整数据，不会撕裂。
 */
void Protocol_GetCmd(Cmd_Snapshot_t *out)
{
    /* 捕获索引一次，后续全程用 idx，防止 read_idx 被中断改变后影响本次读 */
    uint8_t idx = g_cmd_read_idx;
    *out = g_cmd_buf[idx];  /* 结构体整体拷贝到调用者的本地变量 */
}

/* ============================================================
 * 方向 B 写接口（主循环调用）
 * ============================================================ */

/**
 * @brief 更新反馈快照（线程安全）
 *
 * 调用时机：主循环每次读完编码器 / ADC 后
 * 实现原理：
 *   1. 始终写入"非读取侧"缓冲区（与中断当前正在读的那个不同）
 *   2. 写完后执行一次 STRB 原子切换索引，发布新数据
 *   3. 中断下次执行时会看到新索引，读到刚写完的完整数据
 */
void Protocol_UpdateFeedback(const Fb_Snapshot_t *snapshot)
{
    /* 写方永远写"非读取侧"，中断读方在写的过程中不会碰这里 */
    uint8_t write_idx = 1u - g_fb_read_idx;
    g_fb_buf[write_idx] = *snapshot;   /* 结构体整体赋值（等价于 memcpy） */

    /* 发布：ARM Cortex-M4 的 STRB 为单周期原子指令，
       中断不会在此指令"中间"触发，切换操作本身绝对安全 */
    g_fb_read_idx = write_idx;
}

/* ============================================================
 * 发送状态回包（USB中断上下文调用）
 * ============================================================ */
void Protocol_SendStatusFeedback(void)
{
    static uint8_t  tx_buf[64];
    memset(tx_buf, 0, sizeof(tx_buf));
    uint16_t tx_len     = 0;

    Protocol_Header_t *header = (Protocol_Header_t *)tx_buf;
    header->header  = PROTOCOL_HEADER_VALUE;
    header->length  = sizeof(Ack_Status_Payload_t);
    header->command = CMD_STATUS_FEEDBACK;

    /* 读取反馈缓冲区：
       此函数在 USB 中断中执行，执行过程中主循环被暂停，
       主循环无法修改 g_fb_read_idx，因此本次读全程使用同一份完整数据 */
    uint8_t idx = g_fb_read_idx;  /* 捕获索引一次，保证整个打包过程一致 */
    const Fb_Snapshot_t *fb = &g_fb_buf[idx];

    Ack_Status_Payload_t *payload =
        (Ack_Status_Payload_t *)&tx_buf[sizeof(Protocol_Header_t)];
    payload->sys_state = fb->sys_state;
    uint16_t out_err_code = fb->usb_err_code;
    /* 注入微力接触状态与力饱和状态 (FR-FC-006 / FR-FC-007) */
    if (g_joint_force_cfg[0].contact_state) out_err_code |= USB_STAT_CONTACT_J1;
    if (g_joint_force_cfg[1].contact_state) out_err_code |= USB_STAT_CONTACT_J2;
    if (g_joint_force_cfg[2].contact_state) out_err_code |= USB_STAT_CONTACT_J3;
    if (g_force_saturated_flag)            out_err_code |= USB_STAT_FORCE_SATURATED;
    payload->err_code  = out_err_code;
    for (int i = 0; i < 5; i++) {
        payload->cur_p[i] = fb->cur_p[i];
        payload->cur_i[i] = fb->cur_i[i];
        payload->temp[i]  = fb->temp[i];
    }
    for (int i = 0; i < 3; i++) {
        /* 直接发送去皮滤波之后的数据，不做无谓的转化 */
        payload->strain1[i] = fb->strain1[i];
        payload->strain2[i] = fb->strain2[i];
    }
    payload->rgb_state  = fb->rgb_state;
    payload->pump_state = fb->pump_state;
    for (int i = 0; i < 5; i++) {
        payload->mag_raw[i] = fb->mag_raw[i];
    }

    // 附加上行双阶段数据 (满 64 字节 HID 帧: 4B Header + 57B Ack_Status_Payload_t + 1B stage_mask + 2B CRC = 64B)
    header->length = sizeof(Ack_Status_Payload_t) + 1; // 57 + 1 = 58 字节
    uint8_t stage_mask = (fb->stage[0] & 1) | ((fb->stage[1] & 1) << 1) | ((fb->stage[2] & 1) << 2);
    // 载荷末尾 Byte 57 存放 stage_mask (Bit 0..2 对应 J1..J3 控制阶段: 0=基节闭环, 1=指中蜷缩)
    tx_buf[sizeof(Protocol_Header_t) + sizeof(Ack_Status_Payload_t)] = stage_mask;

    tx_len = sizeof(Protocol_Header_t) + header->length;

    /* CRC16 Modbus */
    uint16_t crc  = CRC16_Modbus(tx_buf, tx_len);
    tx_buf[tx_len++] = crc & 0xFF;
    tx_buf[tx_len++] = (crc >> 8) & 0xFF;

    /* 始终发满 64 字节：HID 报告描述符声明 REPORT_COUNT=64，
       Windows 会丢弃长度不匹配的短包 */
    Protocol_SendPacket(tx_buf, 64);
}

/* ============================================================
 * 指令处理（USB中断上下文调用）
 * ============================================================ */
uint32_t g_last_host_cmd_tick = 0;

static void Protocol_SendCustomFrame(uint8_t cmd, const void *payload_data, uint8_t payload_len)
{
    uint8_t tx_buf[64];
    memset(tx_buf, 0, sizeof(tx_buf));

    Protocol_Header_t *header = (Protocol_Header_t *)tx_buf;
    header->header  = PROTOCOL_HEADER_VALUE;
    header->length  = payload_len;
    header->command = cmd;

    if (payload_data != NULL && payload_len > 0 && payload_len <= (64 - sizeof(Protocol_Header_t) - 2)) {
        memcpy(&tx_buf[sizeof(Protocol_Header_t)], payload_data, payload_len);
    }

    uint16_t tx_len = sizeof(Protocol_Header_t) + payload_len;
    uint16_t crc = CRC16_Modbus(tx_buf, tx_len);
    tx_buf[tx_len++] = crc & 0xFF;
    tx_buf[tx_len++] = (crc >> 8) & 0xFF;

    Protocol_SendPacket(tx_buf, 64);
}

/* ============================================================
 * 发送科研调试原始数据回包 (CMD_RAW_DEBUG_FEEDBACK = 0x15, N=46)
 * ============================================================ */
void Protocol_SendRawDebugFeedback(void)
{
    static uint8_t  tx_buf[64];
    memset(tx_buf, 0, sizeof(tx_buf));

    Protocol_Header_t *header = (Protocol_Header_t *)tx_buf;
    header->header  = PROTOCOL_HEADER_VALUE;
    header->length  = sizeof(Ack_RawDebug_Payload_t); /* 46 */
    header->command = CMD_RAW_DEBUG_FEEDBACK;

    uint8_t idx = g_fb_read_idx;
    const Fb_Snapshot_t *fb = &g_fb_buf[idx];

    Ack_RawDebug_Payload_t *payload = (Ack_RawDebug_Payload_t *)&tx_buf[sizeof(Protocol_Header_t)];
    payload->data_type = DATA_TYPE_RAW_DEBUG; /* 0x02 */
    payload->reserved  = 0x00;

    for (int i = 0; i < 5; i++) {
        payload->raw_hall[i] = fb->mag_raw[i];
    }
    for (int i = 0; i < 3; i++) {
        int16_t b1 = (g_BendNodes[i].Strain1ZeroOffset > 0) ? (int16_t)g_BendNodes[i].Strain1ZeroOffset : 2048;
        int16_t b2 = (g_BendNodes[i].Strain2ZeroOffset > 0) ? (int16_t)g_BendNodes[i].Strain2ZeroOffset : 2048;
        payload->raw_strain1[i] = (int16_t)(b1 + fb->strain1[i]);
        payload->raw_strain2[i] = (int16_t)(b2 + fb->strain2[i]);
        payload->motor_pos[i]   = fb->motor_pos[i];
        payload->motor_tqe[i]   = fb->motor_tqe[i];
    }
    for (int i = 0; i < 5; i++) {
        payload->raw_temp[i] = fb->raw_temp[i];
    }

    uint16_t tx_len = sizeof(Protocol_Header_t) + header->length;
    uint16_t crc  = CRC16_Modbus(tx_buf, tx_len);
    tx_buf[tx_len++] = crc & 0xFF;
    tx_buf[tx_len++] = (crc >> 8) & 0xFF;

    Protocol_SendPacket(tx_buf, 64);
}

/* ============================================================
 * 统一遥测分发器 (依据上位机下发的遥测模式 1:观看, 2:调试, 3:交替)
 * ============================================================ */
void Protocol_SendTelemetry(void)
{
    static uint8_t s_alt_frame = 0;

    /* OTA 升级会话期间静默常规遥测，确保 USB EP1 IN 端点完全让渡给 CMD_OTA_ACK */
    if (Ota_MasterIsBusy()) {
        return;
    }

    /* 若下位机刚完成上电或去皮 100 次采样标定，优先向宿主推送最新标定基准与 DAC 补偿值 */
    if (g_strain_calib_push_pending_mask != 0) {
        for (uint8_t ch = 0; ch < 6; ch++) {
            if (g_strain_calib_push_pending_mask & (1U << ch)) {
                g_strain_calib_push_pending_mask &= (uint8_t)~(1U << ch);
                uint8_t idx = ch / 2;
                uint16_t z = ((ch & 1) == 0) ? g_BendNodes[idx].Strain1ZeroOffset : g_BendNodes[idx].Strain2ZeroOffset;
                uint16_t d = ((ch & 1) == 0) ? g_BendNodes[idx].Strain1Dac        : g_BendNodes[idx].Strain2Dac;
                if (z == 0) z = 2048;
                if (d == 0) d = 2048;
                Ack_Param_Payload_t ack;
                ack.param_id  = (uint8_t)(PARAM_ID_STRAIN_CALIB_J1_S1 + ch);
                ack.status    = 0;
                ack.param_val = (int32_t)(((uint32_t)d << 16) | (uint32_t)z);
                Protocol_SendParamAck(&ack);
                return;
            }
        }
    }

    if (g_telemetry_mode == TELEMETRY_MODE_RAW_DEBUG) {
        Protocol_SendRawDebugFeedback();
    } else if (g_telemetry_mode == TELEMETRY_MODE_OBSERVE) {
        Protocol_SendStatusFeedback();
    } else {
        /* 默认 TELEMETRY_MODE_ALTERNATE (3): 双模式交替轮询上报，保证实际物理数据与科研原始数据两路持续并流 */
        if (s_alt_frame == 0) {
            Protocol_SendStatusFeedback();
            s_alt_frame = 1;
        } else {
            Protocol_SendRawDebugFeedback();
            s_alt_frame = 0;
        }
    }
}

/* ============================================================
 * 参数应答与版本查询
 * ============================================================ */
void Protocol_SendParamAck(const Ack_Param_Payload_t *ack)
{
    Protocol_SendCustomFrame(CMD_PARAM_ACK, ack, sizeof(Ack_Param_Payload_t));
}

void Protocol_SendOtaAck(const void *ack_payload)
{
    Protocol_SendCustomFrame(CMD_OTA_ACK, ack_payload, (uint8_t)sizeof(Ota_AckPayload_t));
}

void Protocol_SendVersionInfo(uint8_t target_node)
{
    Ack_Version_Payload_t ver;
    memset(&ver, 0, sizeof(ver));
    ver.node_id = target_node;

    if (target_node == 0)
    {
        ver.hw_ver[0] = 1; ver.hw_ver[1] = 0; ver.hw_ver[2] = 0;
        ver.fw_ver[0] = 2; ver.fw_ver[1] = 2; ver.fw_ver[2] = 0;
        Ota_Meta_t meta;
        if (Ota_MasterLoadMeta(&meta) && meta.app_version != 0U) {
            ver.fw_ver[0] = (uint8_t)((meta.app_version >> 16U) & 0xFFU);
            ver.fw_ver[1] = (uint8_t)((meta.app_version >> 8U)  & 0xFFU);
            ver.fw_ver[2] = (uint8_t)(meta.app_version          & 0xFFU);
        }
        ver.dev_type  = 1;
        strncpy(ver.build_date, __DATE__, sizeof(ver.build_date) - 1);
        ver.build_date[sizeof(ver.build_date) - 1] = '\0';
        strncpy(ver.build_time, __TIME__, sizeof(ver.build_time) - 1);
        ver.build_time[sizeof(ver.build_time) - 1] = '\0';

        uint32_t uid0 = HAL_GetUIDw0();
        uint32_t uid1 = HAL_GetUIDw1();
        uint32_t uid2 = HAL_GetUIDw2();
        memcpy(&ver.chip_uid[0], &uid0, 4);
        memcpy(&ver.chip_uid[4], &uid1, 4);
        memcpy(&ver.chip_uid[8], &uid2, 4);
    }
    else if (target_node <= 5)
    {
        CAN_GetNodeVersionInfo(target_node, &ver);
    }

    Protocol_SendCustomFrame(CMD_VERSION_QUERY, &ver, sizeof(Ack_Version_Payload_t));
}

static void Process_Command(uint8_t cmd, const uint8_t *payload, uint8_t length)
{
    g_last_host_cmd_tick = HAL_GetTick();
    switch (cmd) {

        case CMD_SYS_CTRL:
            if (length >= 1) {
                const Cmd_SysCtrl_Payload_t *p = (const Cmd_SysCtrl_Payload_t *)payload;
                uint8_t sys_ctrl = p->sys_ctrl;
                uint8_t joint_mask = (length >= 2 && p->joint_mask != 0) ? p->joint_mask : 0x1F;
                uint8_t stop_mode = (length >= 3) ? p->stop_mode : STOP_MODE_SMOOTH;

                if (sys_ctrl == SYS_CTRL_CLEAR_FAULT) {
                    g_target_out_of_range_err = 0;
                    g_estop_active = 0;
                } else if (sys_ctrl == SYS_CTRL_CLEAR_NON_FATAL) {
                    /* FRSAF008 / 用户需求：清除非严重故障码，不影响手转动，保留错误码记录 */
                    FaultError_ClearNonFatalFaults();
                    g_target_out_of_range_err = 0;
                } else if (sys_ctrl == SYS_CTRL_SET_FAULT_OVERRIDE) {
                    /* 设置故障码屏蔽/单指测试放行模式 (joint_mask: 关节屏蔽掩码, stop_mode: 1使能/0禁用) */
                    if (stop_mode != 0) {
                        g_fault_override_mask = (uint8_t)(0x80U | (joint_mask & 0x1FU));
                    } else {
                        g_fault_override_mask = 0U;
                    }
                    CAN_BroadcastParamSync(PARAM_ID_FAULT_OVERRIDE_MASK, (int32_t)g_fault_override_mask);
                } else if (sys_ctrl == SYS_CTRL_DISABLE) {
                    /* 若下发失能指令，允许退出急停并转为失能卸力 */
                    g_estop_active = 0;
                } else if (sys_ctrl == SYS_CTRL_ESTOP) {
                    g_estop_active = 1;
                    g_estop_mode = stop_mode;
                    /* 0x0203 ERR_HW_EMERGENCY_STOP [FATAL]: 急停触发，禁止运动 */
                    FaultError_ReportError(ERR_HW_EMERGENCY_STOP, 0U, 1U);
                }

                /* 写入"非读取侧"命令缓冲区 */
                uint8_t write_idx = 1u - g_cmd_read_idx;
                /* 先把当前读侧的内容复制过来，保持其他字段不变 */
                g_cmd_buf[write_idx] = g_cmd_buf[g_cmd_read_idx];
                /* 更新本次指令涉及的字段 */
                g_cmd_buf[write_idx].sys_ctrl = sys_ctrl;
                g_cmd_buf[write_idx].joint_mask = joint_mask;
                g_cmd_buf[write_idx].stop_mode = stop_mode;

                if (sys_ctrl == SYS_CTRL_ENABLE || sys_ctrl == SYS_CTRL_DISABLE || sys_ctrl == SYS_CTRL_ESTOP) {
                    /* 【使能无缝接管、失能同步与急停就地锁死】
                     * 必须将命令缓冲区中的目标位置同步为当前编码器实际物理角度
                     * 彻底杜绝使能瞬间或急停瞬间因为历史残留值导致的关节冲位！ */
                    for (int i = 0; i < 5; i++) {
                        if (joint_mask & (1 << i)) {
                            if (sys_ctrl != SYS_CTRL_ENABLE || g_joint_enable[i] == 0) {
                                g_cmd_buf[write_idx].target_val[i] = g_fb_buf[g_fb_read_idx].cur_p[i];
                            }
                        }
                    }
                }

                /* 原子发布 */
                g_cmd_read_idx = write_idx;

                g_sys_ctrl_seq++;

                Protocol_SendTelemetry();
            }
            break;

        case CMD_TARGET_CTRL:
            if (g_estop_active) {
                /* 0x0203 ERR_HW_EMERGENCY_STOP: 处于急停状态时拒绝执行运动控制指令 */
                FaultError_ReportError(ERR_HW_EMERGENCY_STOP, 0U, 0U);
                Protocol_SendTelemetry();
                break;
            }
            if (length >= sizeof(Cmd_TargetCtrl_Payload_t)) {
                const Cmd_TargetCtrl_Payload_t *p = (const Cmd_TargetCtrl_Payload_t *)payload;
                const Cmd_TargetCtrl_DualStage_Payload_t *p_dual = (length >= sizeof(Cmd_TargetCtrl_DualStage_Payload_t)) ? (const Cmd_TargetCtrl_DualStage_Payload_t *)payload : NULL;

                /* 校验 5 个关节的目标角度是否在固件内置软件限位范围内:
                 * J1~J3 弯曲关节: [-45.00°, +45.00°] (单位 0.01°, 即 [-4500, 4500])
                 * J4~J5 侧摆关节: [-5.00°, +90.00°] (单位 0.01°, 即 [-500, 9000])
                 */
                const int16_t targets[5] = {
                    p->target_val0,
                    p->target_val1,
                    p->target_val2,
                    p->target_val3,
                    p->target_val4
                };

                uint8_t out_of_limit = 0;
                uint8_t limit_joint_id = 0;
                /* J1~J3 弯曲关节限位检查 (支持动态配置与最宽 [-40.00°, +90.00°]) */
                for (int i = 0; i < 3; i++) {
                    int16_t min_lim = (g_joint_min_limit_0_01deg[i] < JOINT_BEND_MIN_LIMIT_0_01DEG) ? g_joint_min_limit_0_01deg[i] : JOINT_BEND_MIN_LIMIT_0_01DEG;
                    int16_t max_lim = (g_joint_max_limit_0_01deg[i] > JOINT_BEND_MAX_LIMIT_0_01DEG) ? g_joint_max_limit_0_01deg[i] : JOINT_BEND_MAX_LIMIT_0_01DEG;
                    if (targets[i] < min_lim || targets[i] > max_lim) {
                        out_of_limit = 1;
                        limit_joint_id = (uint8_t)(i + 1);
                        break;
                    }
                }
                /* J4~J5 侧摆关节限位检查 */
                if (!out_of_limit) {
                    for (int i = 3; i < 5; i++) {
                        int16_t min_lim = (g_joint_min_limit_0_01deg[i] < JOINT_WAVE_MIN_LIMIT_0_01DEG) ? g_joint_min_limit_0_01deg[i] : JOINT_WAVE_MIN_LIMIT_0_01DEG;
                        int16_t max_lim = (g_joint_max_limit_0_01deg[i] > JOINT_WAVE_MAX_LIMIT_0_01DEG) ? g_joint_max_limit_0_01deg[i] : JOINT_WAVE_MAX_LIMIT_0_01DEG;
                        if (targets[i] < min_lim || targets[i] > max_lim) {
                            out_of_limit = 1;
                            limit_joint_id = (uint8_t)(i + 1);
                            break;
                        }
                    }
                }

                if (out_of_limit) {
                    /* 当目标角度超出限位范围，拒绝执行运动指令，防止机构超程损伤
                     * 触发 0x0102 ERR_JOINT_OUT_LIMIT [FAULT] 与 0x0401 FAULT_JOINT_POS_OVERLIMIT [P0] */
                    g_target_out_of_range_err = 1;
                    FaultError_ReportError(ERR_JOINT_OUT_LIMIT, limit_joint_id, 1U);
                    FaultError_ReportFault(FAULT_JOINT_POS_OVERLIMIT, limit_joint_id, 1U);

                    /* 在反馈中写入超限错误码与故障码并立即回包，保持当前电机运动目标不变 */
                    uint8_t fb_idx = 1u - g_fb_read_idx;
                    g_fb_buf[fb_idx] = g_fb_buf[g_fb_read_idx];
                    g_fb_buf[fb_idx].usb_err_code  |= USB_ERR_TARGET_OUT_OF_RANGE;
                    g_fb_buf[fb_idx].err_code       = ERR_JOINT_OUT_LIMIT;
                    g_fb_buf[fb_idx].fault_code     = FAULT_JOINT_POS_OVERLIMIT;
                    g_fb_buf[fb_idx].fault_level    = FAULT_LEVEL_FATAL;
                    g_fb_buf[fb_idx].fault_joint_id = limit_joint_id;
                    g_fb_read_idx = fb_idx;

                    Protocol_SendTelemetry();
                    break;
                }

                /* 目标角度退回安全区间：清除超限标志与超限故障码 (遵循 BR-GL-073) */
                g_target_out_of_range_err = 0;
                FaultError_AutoClearIfRecovered(ERR_JOINT_OUT_LIMIT, FAULT_JOINT_POS_OVERLIMIT, 0U);

                /* 写入"非读取侧"命令缓冲区 */
                uint8_t write_idx = 1u - g_cmd_read_idx;
                g_cmd_buf[write_idx] = g_cmd_buf[g_cmd_read_idx];  /* 保持其他字段 */
                g_cmd_buf[write_idx].ctrl_mode   = p->ctrl_mode;
                for (int i = 0; i < 5; i++) {
                    /* 仅当该关节已处于使能态时才更新其目标位置；失能泄力态下始终对齐当前实际物理角度 */
                    if (g_joint_enable[i]) {
                        g_cmd_buf[write_idx].target_val[i] = targets[i];
                    } else {
                        g_cmd_buf[write_idx].target_val[i] = g_fb_buf[g_fb_read_idx].cur_p[i];
                    }
                }
                for (int i = 0; i < 3; i++) {
                    if (p_dual != NULL) {
                        if (i == 0) g_cmd_buf[write_idx].target_mid[0] = p_dual->target_mid0;
                        else if (i == 1) g_cmd_buf[write_idx].target_mid[1] = p_dual->target_mid1;
                        else if (i == 2) g_cmd_buf[write_idx].target_mid[2] = p_dual->target_mid2;
                    } else {
                        g_cmd_buf[write_idx].target_mid[i] = 0;
                    }
                }
                /* 原子发布 */
                g_cmd_read_idx = write_idx;

                Protocol_SendTelemetry();
            } else {
                /* 参数长度非法 -> 0x0101 ERR_INVALID_ARG */
                FaultError_ReportError(ERR_INVALID_ARG, 0U, 1U);
                Protocol_SendTelemetry();
            }
            break;

        case CMD_FORCE_CTRL:
            if (length >= sizeof(Cmd_ForceCtrl_Payload_t)) {
                const Cmd_ForceCtrl_Payload_t *p = (const Cmd_ForceCtrl_Payload_t *)payload;
                uint8_t mask = (p->joint_mask == 0) ? 0x07 : p->joint_mask;
                for (int i = 0; i < 3; i++) {
                    if (mask & (1 << i)) {
                        /* 约束有效合法范围: 
                         * max_force: 200mN ~ 20000mN (0.2N ~ 20.0N)
                         * stiffness: 10 ~ 500 (0.10 ~ 5.00 N/°)
                         * sensitivity: 50 ~ 3000mN (0.05N ~ 3.00N)
                         */
                        uint16_t f_max = (p->max_force_mN < 200) ? 200 : ((p->max_force_mN > 20000) ? 20000 : p->max_force_mN);
                        uint16_t kp    = (p->stiffness_Kp < 10)  ? 10  : ((p->stiffness_Kp > 500)   ? 500   : p->stiffness_Kp);
                        uint16_t sens  = (p->sensitivity_mN < 50)? 50  : ((p->sensitivity_mN > 3000)? 3000 : p->sensitivity_mN);

                        g_joint_force_cfg[i].max_force_N   = (float)f_max / 1000.0f;
                        g_joint_force_cfg[i].stiffness_Kp  = (float)kp / 100.0f;
                        g_joint_force_cfg[i].sensitivity_N = (float)sens / 1000.0f;
                    }
                }
                Protocol_SendTelemetry();
            } else {
                FaultError_ReportError(ERR_INVALID_ARG, 0U, 1U);
                Protocol_SendTelemetry();
            }
            break;

        case CMD_ZERO_CALIB: {
            uint8_t target_node = 0;
            uint8_t calib_type  = CALIB_TYPE_HALL_ZERO;
            if (length >= 1) {
                target_node = payload[0];
            }
            if (length >= 2 && payload[1] != 0) {
                calib_type = payload[1];
            }

            if (calib_type == CALIB_TYPE_STRAIN_TARE) {
                /* 仅触发应变片 100 次采样去皮标定，严禁重置霍尔与电机零点 */
                FaultError_AutoClearIfRecovered(ERR_CALIB_DATA_INVALID, FAULT_STRAIN_ZERO_DRIFT, target_node);
                g_strain_tare_node    = target_node;
                g_strain_tare_trigger = 1;
            } else {
                /* 清零当前命令快照中的目标值，避免置零后电机驱动回旧目标 */
                uint8_t write_idx = 1u - g_cmd_read_idx;
                g_cmd_buf[write_idx] = g_cmd_buf[g_cmd_read_idx];
                for (int i = 0; i < 5; i++) {
                    if (target_node == 0 || target_node == (i + 1)) {
                        g_cmd_buf[write_idx].target_val[i] = 0;
                    }
                }
                g_cmd_read_idx = write_idx;

                /* 触发霍尔机械置零动作：根据 BR-GL-064，完成零点标定校准后自动清除零点偏移故障 */
                FaultError_AutoClearIfRecovered(ERR_CALIB_DATA_INVALID, FAULT_HALL_ZERO_OFFSET, target_node);

                g_zero_calib_node = target_node;
                g_zero_calib_trigger = 1;
            }

            Protocol_SendTelemetry();
            break;
        }

        case CMD_FAULT_LIST_REPORT: {
            /* IR-12-003: 批量读取多条激活故障列表，按 FATAL 优先排序 */
            CAN_MultiFault_Frame_t multi_frame;
            FaultError_BuildMultiFaultFrame(&multi_frame);
            Protocol_SendCustomFrame(CMD_FAULT_LIST_REPORT, &multi_frame, sizeof(CAN_MultiFault_Frame_t));
            break;
        }

        case CMD_FAULT_SNAPSHOT_READ: {
            /* 3.14.4 & IR-12-005: 上位机调取历史故障快照记录 (故障码、触发时间、温度/力值/角度工况快照) */
            uint16_t req_idx = (length >= 2U)
                             ? (uint16_t)((uint16_t)payload[0] | ((uint16_t)payload[1] << 8U))
                             : ((length >= 1U) ? (uint16_t)payload[0] : (uint16_t)0U);
            Fault_Snapshot_Log_t snap;
            if (!FaultError_GetHistorySnapshot(req_idx, &snap)) {
                memset(&snap, 0, sizeof(snap));
            }
            Protocol_SendCustomFrame(CMD_FAULT_SNAPSHOT_READ, &snap, sizeof(Fault_Snapshot_Log_t));
            break;
        }

        case CMD_PARAM_WRITE:
            if (length >= 5) {
                const Cmd_ParamWrite_Payload_t *p = (const Cmd_ParamWrite_Payload_t *)payload;
                Ack_Param_Payload_t ack;
                ack.param_id  = p->param_id;
                ack.param_val = p->param_val;
                ack.status    = 0; /* 0: 成功 */

                switch (p->param_id) {
                    case PARAM_ID_TELEMETRY_PERIOD:
                        if (p->param_val >= 10 && p->param_val <= 1000) {
                            g_telemetry_period_ms = (uint16_t)p->param_val;
                        } else {
                            ack.status = 2; /* 2: 参数值超限 */
                        }
                        break;
                    case PARAM_ID_TELEMETRY_MODE:
                        if (p->param_val >= 1 && p->param_val <= 3) {
                            g_telemetry_mode = (uint8_t)p->param_val;
                        } else {
                            ack.status = 2; /* 2: 参数值超限 */
                        }
                        break;
                    case PARAM_ID_COMM_TIMEOUT_LIMIT:
                        if (p->param_val >= 100 && p->param_val <= 10000) {
                            g_comm_timeout_limit_ms = (uint16_t)p->param_val;
                        } else {
                            ack.status = 2;
                        }
                        break;
                    case PARAM_ID_TIMEOUT_POLICY:
                        g_comm_timeout_policy = (p->param_val != 0) ? TIMEOUT_POLICY_HOLD_POSE : TIMEOUT_POLICY_DISABLE;
                        break;
                    case PARAM_ID_STRAIN_FAULT_POLICY:
                        g_strain_fault_policy = (p->param_val != 0) ? STRAIN_FAULT_POLICY_KEEP_FORCE : STRAIN_FAULT_POLICY_STOP_FORCE;
                        break;
                    case PARAM_ID_FAULT_OVERRIDE_MASK:
                        g_fault_override_mask = (uint8_t)(p->param_val & 0xFF);
                        CAN_BroadcastParamSync(PARAM_ID_FAULT_OVERRIDE_MASK, (int32_t)g_fault_override_mask);
                        break;
                    case PARAM_ID_BEND_LIMIT_MIN:
                        g_joint_min_limit_0_01deg[0] = g_joint_min_limit_0_01deg[1] = g_joint_min_limit_0_01deg[2] = (int16_t)p->param_val;
                        break;
                    case PARAM_ID_BEND_LIMIT_MAX:
                        g_joint_max_limit_0_01deg[0] = g_joint_max_limit_0_01deg[1] = g_joint_max_limit_0_01deg[2] = (int16_t)p->param_val;
                        break;
                    case PARAM_ID_WAVE_LIMIT_MIN:
                        g_joint_min_limit_0_01deg[3] = g_joint_min_limit_0_01deg[4] = (int16_t)p->param_val;
                        break;
                    case PARAM_ID_WAVE_LIMIT_MAX:
                        g_joint_max_limit_0_01deg[3] = g_joint_max_limit_0_01deg[4] = (int16_t)p->param_val;
                        break;
                    case PARAM_ID_BEND_MAX_VEL:
                        g_bend_max_velocity = (uint32_t)p->param_val;
                        break;
                    case PARAM_ID_WAVE_PID_KP:
                        g_wave_pid_kp = (uint16_t)p->param_val;
                        CAN_BroadcastParamSync(PARAM_ID_WAVE_PID_KP, p->param_val);
                        break;
                    case PARAM_ID_FORCE_LIMIT_ALL: {
                        int32_t f_max = (p->param_val < 200) ? 200 : ((p->param_val > 20000) ? 20000 : p->param_val);
                        for (int fi = 0; fi < 3; fi++) g_joint_force_cfg[fi].max_force_N = (float)f_max / 1000.0f;
                        break;
                    }
                    case PARAM_ID_FORCE_KP_ALL: {
                        int32_t kp = (p->param_val < 10) ? 10 : ((p->param_val > 500) ? 500 : p->param_val);
                        for (int fi = 0; fi < 3; fi++) g_joint_force_cfg[fi].stiffness_Kp = (float)kp / 100.0f;
                        break;
                    }
                    case PARAM_ID_FORCE_SENS_ALL: {
                        int32_t sens = (p->param_val < 50) ? 50 : ((p->param_val > 3000) ? 3000 : p->param_val);
                        for (int fi = 0; fi < 3; fi++) g_joint_force_cfg[fi].sensitivity_N = (float)sens / 1000.0f;
                        break;
                    }
                    case PARAM_ID_FORCE_DAMP_ALL: {
                        int32_t b_val = (p->param_val < 50) ? 50 : ((p->param_val > 10000) ? 10000 : p->param_val);
                        for (int fi = 0; fi < 3; fi++) g_joint_force_cfg[fi].adm_damp_B = (float)b_val / 10000.0f;
                        break;
                    }
                    case PARAM_ID_FORCE_MASS_ALL: {
                        int32_t m_val = (p->param_val < 100) ? 100 : ((p->param_val > 20000) ? 20000 : p->param_val);
                        for (int fi = 0; fi < 3; fi++) g_joint_force_cfg[fi].adm_mass_M = (float)m_val / 1000000.0f;
                        break;
                    }
                    case PARAM_ID_ADM_ENABLE: {
                        uint8_t en = (p->param_val != 0) ? 1 : 0;
                        for (int fi = 0; fi < 3; fi++) g_joint_force_cfg[fi].adm_enable = en;
                        break;
                    }
                    case PARAM_ID_ADM_MAX_OFFSET: {
                        int32_t max_off = (p->param_val < 100) ? 100 : ((p->param_val > 3000) ? 3000 : p->param_val);
                        g_adm_max_offset_deg = (float)max_off / 100.0f;
                        break;
                    }
                    case PARAM_ID_STRAIN_ZERO_OFFSET:
                        /* 零点基线由从机每次上电 DAC 调零并采样 100 次自动标定，无需上位机写入 */
                        break;
                    case PARAM_ID_STRAIN_SCALE:
                        /* 仅在主控侧进行 count -> N 换算，严禁广播至从机重复相乘 */
                        g_strain_scale_factor = (uint16_t)p->param_val;
                        SensorConv_UpdateConfig();
                        break;
                    case PARAM_ID_HALL_ZERO_J1:
                    case PARAM_ID_HALL_ZERO_J2:
                    case PARAM_ID_HALL_ZERO_J3:
                    case PARAM_ID_HALL_ZERO_J4:
                    case PARAM_ID_HALL_ZERO_J5: {
                        uint8_t j_idx = p->param_id - PARAM_ID_HALL_ZERO_J1;
                        if (j_idx < 5) {
                            g_hall_zero_offset[j_idx] = (uint16_t)p->param_val;
                            CAN_BroadcastParamSync(p->param_id, p->param_val);
                        }
                        break;
                    }
                    case PARAM_ID_FILTER_ALPHA_WAVE:
                        g_filter_alpha_wave = (uint8_t)p->param_val;
                        SensorConv_UpdateConfig();
                        break;
                    case PARAM_ID_FILTER_ALPHA_KTH:
                        g_filter_alpha_kth = (uint8_t)p->param_val;
                        SensorConv_UpdateConfig();
                        break;
                    case PARAM_ID_FILTER_ALPHA_TEMP:
                        g_filter_alpha_temp = (uint8_t)p->param_val;
                        SensorConv_UpdateConfig();
                        break;
                    case PARAM_ID_FILTER_EKF_Q:
                    case PARAM_ID_FILTER_EKF_R:
                        /* 应变片 EKF Q/R 固定使用下位机固件实测常量，无需上位机写入 */
                        break;
                    case PARAM_ID_RESTORE_DEFAULT:
                        FlashStorage_RestoreDefault();
                        SensorConv_UpdateConfig();
                        FlashStorage_Save();
                        CAN_BroadcastSaveToFlash();
                        ack.status = 0;
                        break;
                    case PARAM_ID_SAVE_TO_FLASH:
                        FlashStorage_Save();
                        CAN_BroadcastSaveToFlash();
                        ack.status = 0;
                        break;
                    default:
                        ack.status = 1; /* 1: 参数ID不支持 */
                        break;
                }
                Protocol_SendParamAck(&ack);
            }
            break;

        case CMD_PARAM_READ:
            if (length >= 1) {
                const Cmd_ParamRead_Payload_t *p = (const Cmd_ParamRead_Payload_t *)payload;
                Ack_Param_Payload_t ack;
                ack.param_id = p->param_id;
                ack.status   = 0; /* 0: 成功 */

                switch (p->param_id) {
                    case PARAM_ID_TELEMETRY_PERIOD:
                        ack.param_val = g_telemetry_period_ms;
                        break;
                    case PARAM_ID_TELEMETRY_MODE:
                        ack.param_val = g_telemetry_mode;
                        break;
                    case PARAM_ID_COMM_TIMEOUT_LIMIT:
                        ack.param_val = g_comm_timeout_limit_ms;
                        break;
                    case PARAM_ID_TIMEOUT_POLICY:
                        ack.param_val = g_comm_timeout_policy;
                        break;
                    case PARAM_ID_STRAIN_FAULT_POLICY:
                        ack.param_val = g_strain_fault_policy;
                        break;
                    case PARAM_ID_FAULT_OVERRIDE_MASK:
                        ack.param_val = g_fault_override_mask;
                        break;
                    case PARAM_ID_BEND_LIMIT_MIN:
                        ack.param_val = g_joint_min_limit_0_01deg[0];
                        break;
                    case PARAM_ID_BEND_LIMIT_MAX:
                        ack.param_val = g_joint_max_limit_0_01deg[0];
                        break;
                    case PARAM_ID_WAVE_LIMIT_MIN:
                        ack.param_val = g_joint_min_limit_0_01deg[3];
                        break;
                    case PARAM_ID_WAVE_LIMIT_MAX:
                        ack.param_val = g_joint_max_limit_0_01deg[3];
                        break;
                    case PARAM_ID_BEND_MAX_VEL:
                        ack.param_val = g_bend_max_velocity;
                        break;
                    case PARAM_ID_WAVE_PID_KP:
                        ack.param_val = g_wave_pid_kp;
                        break;
                    case PARAM_ID_FORCE_LIMIT_ALL:
                        ack.param_val = (int32_t)(g_joint_force_cfg[0].max_force_N * 1000.0f + 0.5f);
                        break;
                    case PARAM_ID_FORCE_KP_ALL:
                        ack.param_val = (int32_t)(g_joint_force_cfg[0].stiffness_Kp * 100.0f + 0.5f);
                        break;
                    case PARAM_ID_FORCE_SENS_ALL:
                        ack.param_val = (int32_t)(g_joint_force_cfg[0].sensitivity_N * 1000.0f + 0.5f);
                        break;
                    case PARAM_ID_FORCE_DAMP_ALL:
                        ack.param_val = (int32_t)(g_joint_force_cfg[0].adm_damp_B * 10000.0f + 0.5f);
                        break;
                    case PARAM_ID_FORCE_MASS_ALL:
                        ack.param_val = (int32_t)(g_joint_force_cfg[0].adm_mass_M * 1000000.0f + 0.5f);
                        break;
                    case PARAM_ID_ADM_ENABLE:
                        ack.param_val = g_joint_force_cfg[0].adm_enable;
                        break;
                    case PARAM_ID_ADM_MAX_OFFSET:
                        ack.param_val = (int32_t)(g_adm_max_offset_deg * 100.0f + 0.5f);
                        break;
                    case PARAM_ID_STRAIN_ZERO_OFFSET:
                        ack.param_val = (g_BendNodes[0].Strain1ZeroOffset > 0) ? g_BendNodes[0].Strain1ZeroOffset : 2048;
                        break;
                    case PARAM_ID_STRAIN_SCALE:
                        ack.param_val = g_strain_scale_factor;
                        break;
                    case PARAM_ID_STRAIN_CALIB_J1_S1:
                    case PARAM_ID_STRAIN_CALIB_J1_S2:
                    case PARAM_ID_STRAIN_CALIB_J2_S1:
                    case PARAM_ID_STRAIN_CALIB_J2_S2:
                    case PARAM_ID_STRAIN_CALIB_J3_S1:
                    case PARAM_ID_STRAIN_CALIB_J3_S2: {
                        uint8_t ch  = p->param_id - PARAM_ID_STRAIN_CALIB_J1_S1;
                        uint8_t idx = ch / 2;
                        uint16_t z  = ((ch & 1) == 0) ? g_BendNodes[idx].Strain1ZeroOffset : g_BendNodes[idx].Strain2ZeroOffset;
                        uint16_t d  = ((ch & 1) == 0) ? g_BendNodes[idx].Strain1Dac        : g_BendNodes[idx].Strain2Dac;
                        if (z == 0) z = 2048;
                        if (d == 0) d = 2048;
                        ack.param_val = (int32_t)(((uint32_t)d << 16) | (uint32_t)z);
                        break;
                    }
                    case PARAM_ID_HALL_ZERO_J1:
                    case PARAM_ID_HALL_ZERO_J2:
                    case PARAM_ID_HALL_ZERO_J3:
                    case PARAM_ID_HALL_ZERO_J4:
                    case PARAM_ID_HALL_ZERO_J5: {
                        uint8_t j_idx = p->param_id - PARAM_ID_HALL_ZERO_J1;
                        if (j_idx < 5) {
                            if (!g_node_version_table[j_idx + 1].valid) {
                                CAN_SendVersionQuery(j_idx + 1);
                            }
                            ack.param_val = g_hall_zero_offset[j_idx];
                        }
                        break;
                    }
                    case PARAM_ID_FILTER_ALPHA_WAVE:
                        ack.param_val = g_filter_alpha_wave;
                        break;
                    case PARAM_ID_FILTER_ALPHA_KTH:
                        ack.param_val = g_filter_alpha_kth;
                        break;
                    case PARAM_ID_FILTER_ALPHA_TEMP:
                        ack.param_val = g_filter_alpha_temp;
                        break;
                    case PARAM_ID_FILTER_EKF_Q:
                        ack.param_val = g_filter_ekf_q;
                        break;
                    case PARAM_ID_FILTER_EKF_R:
                        ack.param_val = g_filter_ekf_r;
                        break;
                    default:
                        ack.param_val = 0;
                        ack.status    = 1; /* 1: 参数ID不支持 */
                        break;
                }
                Protocol_SendParamAck(&ack);
            }
            break;

        case CMD_VERSION_QUERY: {
            uint8_t target_node = (length >= 1) ? payload[0] : 0U;
            Protocol_SendVersionInfo(target_node);
            break;
        }

        case CMD_OTA_START:
        case CMD_OTA_DATA:
        case CMD_OTA_VERIFY:
        case CMD_OTA_REBOOT:
            /* 异步推入 FreeRTOS 任务执行擦写或 CAN FD 转发，绝不阻塞 USB 中断 */
            Ota_MasterEnqueueUsbCmd(cmd, payload, length);
            break;

        default:
            /* 未知指令格式 -> 0x0604 ERR_FRAME_PARSE_ERR */
            FaultError_ReportError(ERR_FRAME_PARSE_ERR, 0U, 1U);
            break;
    }
}

/* ============================================================
 * 解析器
 * ============================================================ */
void Protocol_ParseByte(uint8_t data)
{
    switch (rx_state) {
        case STATE_WAIT_HEADER_1:
            if (data == (PROTOCOL_HEADER_VALUE & 0xFF)) {
                rx_buffer[0] = data;
                rx_state = STATE_WAIT_HEADER_2;
            }
            break;

        case STATE_WAIT_HEADER_2:
            if (data == ((PROTOCOL_HEADER_VALUE >> 8) & 0xFF)) {
                rx_buffer[1] = data;
                rx_state = STATE_WAIT_LENGTH;
            } else {
                rx_state = STATE_WAIT_HEADER_1;
                /* 重新判断当前字节是否是帧头第一字节 */
                if (data == (PROTOCOL_HEADER_VALUE & 0xFF)) {
                    rx_buffer[0] = data;
                    rx_state = STATE_WAIT_HEADER_2;
                }
            }
            break;

        case STATE_WAIT_LENGTH:
            rx_expected_length = data;
            rx_buffer[2] = data;
            rx_state = STATE_WAIT_COMMAND;
            break;

        case STATE_WAIT_COMMAND:
            rx_command = data;
            rx_buffer[3] = data;
            rx_index = 0;
            rx_state = (rx_expected_length > 0) ? STATE_WAIT_PAYLOAD : STATE_WAIT_CRC_1;
            break;

        case STATE_WAIT_PAYLOAD:
            rx_buffer[4 + rx_index] = data;
            rx_index++;
            if (rx_index >= rx_expected_length) {
                rx_state = STATE_WAIT_CRC_1;
            }
            break;

        case STATE_WAIT_CRC_1:
            rx_crc = data;
            rx_buffer[4 + rx_expected_length] = data;
            rx_state = STATE_WAIT_CRC_2;
            break;

        case STATE_WAIT_CRC_2: {
            rx_crc |= (uint16_t)data << 8;
            rx_buffer[5 + rx_expected_length] = data;

            uint16_t calc_crc = CRC16_Modbus(rx_buffer, 4 + rx_expected_length);
            if (calc_crc == rx_crc) {
                /* BR-GL-068 (0x0202): 新正确报文覆盖 CRC 告警状态 */
                FaultError_AutoClearIfRecovered(ERR_CRC_CHECK_FAIL, FAULT_PACKET_CRC_ERR, 0U);
                Process_Command(rx_command, &rx_buffer[4], rx_expected_length);
            } else {
                /* 0x0603 ERR_CRC_CHECK_FAIL [WARN] & 0x0202 FAULT_PACKET_CRC_ERR [三级告警]:
                 * 报文 CRC 校验失败，丢弃报文并单次上报 */
                FaultError_ReportError(ERR_CRC_CHECK_FAIL, 0U, 1U);
                FaultError_ReportFault(FAULT_PACKET_CRC_ERR, 0U, 1U);
            }

            rx_state = STATE_WAIT_HEADER_1;
            break;
        }
    }
}

void Protocol_ParseBuffer(uint8_t *buf, uint16_t len)
{
    for (uint16_t i = 0; i < len; i++) {
        Protocol_ParseByte(buf[i]);
    }
}
