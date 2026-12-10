#include <gtest/gtest.h>

#include <array>
#include <cstring>

#include "boot_ota.h"

namespace {

constexpr uint32_t kSectorSize = 2048U;
constexpr uint32_t kBaseAddr = 0x0801F000U;

struct FakeBootFlash {
    std::array<uint8_t, kSectorSize * 2U> mem{};
    FakeBootFlash() { mem.fill(0xFFU); }
};

StorageHwOps_t makeFakeBootFlashOps() {
    StorageHwOps_t ops{};
    ops.read = [](void *ctx, uint32_t addr, void *dst, uint32_t len) -> int {
        auto *f = static_cast<FakeBootFlash *>(ctx);
        if (addr < kBaseAddr || (addr - kBaseAddr) + len > f->mem.size()) {
            return -1;
        }
        std::memcpy(dst, &f->mem[addr - kBaseAddr], len);
        return 0;
    };
    ops.program8 = [](void *ctx, uint32_t addr, uint64_t value) -> int {
        auto *f = static_cast<FakeBootFlash *>(ctx);
        if (addr < kBaseAddr || (addr - kBaseAddr) + sizeof(uint64_t) > f->mem.size()) {
            return -1;
        }
        std::memcpy(&f->mem[addr - kBaseAddr], &value, sizeof(uint64_t));
        return 0;
    };
    ops.erase_block = [](void *ctx, uint32_t addr) -> int {
        auto *f = static_cast<FakeBootFlash *>(ctx);
        if (addr < kBaseAddr || (addr - kBaseAddr) + kSectorSize > f->mem.size()) {
            return -1;
        }
        std::memset(&f->mem[addr - kBaseAddr], 0xFF, kSectorSize);
        return 0;
    };
    return ops;
}

TEST(Low3BootOtaTest, RejectsNullParamsAndConfirmsBootRecord) {
    FakeBootFlash flash{};
    const StorageHwOps_t ops = makeFakeBootFlashOps();

    bool allow = false;
    EXPECT_EQ(Low3_BootOta_DecideBoot(nullptr, &flash, kBaseAddr, kSectorSize, &allow),
              STATUS_ERR_PARAM);
    EXPECT_EQ(Low3_BootOta_ConfirmApp(nullptr, &flash, kBaseAddr, kSectorSize),
              STATUS_ERR_PARAM);

    const BootRecord_Store_t store = BootRecord_MakeStore(&ops, &flash, kBaseAddr, kSectorSize);
    BootRecord_t init_rec{};
    init_rec.state = BOOT_RECORD_STATE_REQUESTED;
    init_rec.image_length = 4096U;
    ASSERT_TRUE(BootRecord_Write(&store, &init_rec));

    ASSERT_EQ(Low3_BootOta_DecideBoot(&ops, &flash, kBaseAddr, kSectorSize, &allow), STATUS_OK);
    EXPECT_TRUE(allow);
    ASSERT_EQ(Low3_BootOta_ConfirmApp(&ops, &flash, kBaseAddr, kSectorSize), STATUS_OK);
}

}  // namespace
