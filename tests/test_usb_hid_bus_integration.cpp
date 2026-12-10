/**
  ******************************************************************************
  * @file    test_usb_hid_bus_integration.cpp
  * @brief   new_low_3 上位机 USB CustomHID 总线集成测试（plat::usb_hid_bus + low3_usb_protocol）
  * @details 模拟 STM32 USBD_CUSTOM_HID_OutEvent_FS 中断喂入 64B 0x55AA 协议帧，
  *          验证回调派发、队列缓冲、64B 遥测回包发送与端点忙背压处理。
  ******************************************************************************
  */
#include <gtest/gtest.h>

#include <cstdint>
#include <cstring>

#include "low3_usb_protocol.h"
#include "plat/bus/usb_hid_bus.h"

namespace {

constexpr size_t kTestRxSlots = 9U;

struct FakeStm32UsbHid {
    bool endpoint_ready = true;
    uint32_t tx_packets = 0U;
    uint8_t last_tx_report[64]{};
    uint16_t last_tx_len = 0U;
};

bool fakeStm32SendReport(void *ctx, const uint8_t *report, uint16_t len) {
    auto *hw = static_cast<FakeStm32UsbHid *>(ctx);
    if (len > sizeof(hw->last_tx_report)) {
        return false;
    }
    hw->tx_packets++;
    hw->last_tx_len = len;
    std::memcpy(hw->last_tx_report, report, len);
    return true;
}

bool fakeStm32IsReady(void *ctx) {
    return static_cast<FakeStm32UsbHid *>(ctx)->endpoint_ready;
}

const UsbHidHwOps_t kFakeStm32UsbOps = {
    fakeStm32SendReport,
    fakeStm32IsReady,
};

struct ProtocolHandlerMock {
    UsbHidBus_t *bus = nullptr;
    uint32_t parsed_frames = 0U;
    uint8_t last_cmd = 0U;
    uint32_t last_rx_ts = 0U;
};

/* 模拟 protocol.c 中 Protocol_BindUsbBus 注册的接收回调 */
void onUsbHidReportRx(void *user_ctx, const uint8_t *report, uint16_t len, uint32_t ts_ms) {
    auto *mock = static_cast<ProtocolHandlerMock *>(user_ctx);
    if (len < 4U) {
        return;
    }
    /* 校验 0x55AA 帧头（小端：0xAA, 0x55） */
    if ((report[0] == 0xAAU) && (report[1] == 0x55U)) {
        mock->parsed_frames++;
        mock->last_cmd = report[3];
        mock->last_rx_ts = ts_ms;

        /* 模拟解析后通过 UsbHidBus 回传 64B 状态应答包 */
        uint8_t ack[64]{};
        ack[0] = 0xAAU;
        ack[1] = 0x55U;
        ack[2] = 0x04U;
        ack[3] = report[3];
        (void)UsbHidBus_Transmit(mock->bus, ack, sizeof(ack));
    }
}

TEST(Low3UsbHidIntegrationTest, Dispatches64ByteProtocolFrameAndRepliesViaBus) {
    FakeStm32UsbHid stm32_usb{};
    UsbHidBus_t bus{};
    uint8_t rx_storage[kTestRxSlots * 64U]{};
    UsbHidBus_SlotMeta_t rx_meta[kTestRxSlots]{};
    UsbHidBus_Config_t cfg{&kFakeStm32UsbOps, &stm32_usb, 64U, rx_storage, rx_meta, kTestRxSlots};
    ASSERT_EQ(UsbHidBus_Init(&bus, &cfg), STATUS_OK);
    ASSERT_EQ(UsbHidBus_Start(&bus), STATUS_OK);

    ProtocolHandlerMock proto{};
    proto.bus = &bus;
    UsbHidBus_BindRxNotify(&bus, onUsbHidReportRx, &proto);

    /* 构造 64 字节上位机控制帧 */
    uint8_t rx_frame[64]{};
    rx_frame[0] = 0xAAU;
    rx_frame[1] = 0x55U;
    rx_frame[2] = 0x10U;
    rx_frame[3] = static_cast<uint8_t>(LOW3_CMD_TARGET_CTRL);

    /* 模拟 USB OUT 中断到来 */
    UsbHidBus_OnRxReport_ISR(&bus, rx_frame, sizeof(rx_frame), 250U);

    EXPECT_EQ(proto.parsed_frames, 1U);
    EXPECT_EQ(proto.last_cmd, static_cast<uint8_t>(LOW3_CMD_TARGET_CTRL));
    EXPECT_EQ(proto.last_rx_ts, 250U);

    /* 验证 64B 应答包已通过 UsbHidBus 送到模拟 STM32 端点 */
    EXPECT_EQ(stm32_usb.tx_packets, 1U);
    EXPECT_EQ(stm32_usb.last_tx_len, 64U);
    EXPECT_EQ(stm32_usb.last_tx_report[0], 0xAAU);
    EXPECT_EQ(stm32_usb.last_tx_report[1], 0x55U);
    EXPECT_EQ(stm32_usb.last_tx_report[3], static_cast<uint8_t>(LOW3_CMD_TARGET_CTRL));

    /* 验证任务侧也可从环形队列 Receive 同一帧做异步记录/审计 */
    uint8_t popped[64]{};
    uint16_t popped_len = 0U;
    ASSERT_TRUE(UsbHidBus_Receive(&bus, popped, sizeof(popped), &popped_len, nullptr));
    EXPECT_EQ(popped_len, 64U);
    EXPECT_EQ(popped[3], static_cast<uint8_t>(LOW3_CMD_TARGET_CTRL));
}

TEST(Low3UsbHidIntegrationTest, HandlesEndpointBusyBackpressureCleanly) {
    FakeStm32UsbHid stm32_usb{};
    UsbHidBus_t bus{};
    uint8_t rx_storage[kTestRxSlots * 64U]{};
    UsbHidBus_SlotMeta_t rx_meta[kTestRxSlots]{};
    UsbHidBus_Config_t cfg{&kFakeStm32UsbOps, &stm32_usb, 64U, rx_storage, rx_meta, kTestRxSlots};
    ASSERT_EQ(UsbHidBus_Init(&bus, &cfg), STATUS_OK);
    ASSERT_EQ(UsbHidBus_Start(&bus), STATUS_OK);

    stm32_usb.endpoint_ready = false;
    uint8_t tx_frame[64]{0xAAU, 0x55U, 0x04U, static_cast<uint8_t>(LOW3_CMD_PARAM_READ)};
    EXPECT_EQ(UsbHidBus_Transmit(&bus, tx_frame, sizeof(tx_frame)), STATUS_ERR_BUSY);
    EXPECT_EQ(stm32_usb.tx_packets, 0U);

    stm32_usb.endpoint_ready = true;
    EXPECT_EQ(UsbHidBus_Transmit(&bus, tx_frame, sizeof(tx_frame)), STATUS_OK);
    EXPECT_EQ(stm32_usb.tx_packets, 1U);

    UsbHidBus_Stats_t stats{};
    UsbHidBus_GetStats(&bus, &stats);
    EXPECT_EQ(stats.tx_busy_rejected, 1U);
    EXPECT_EQ(stats.tx_reports_total, 1U);
}

}  // namespace
