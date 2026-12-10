#include <gtest/gtest.h>

#include <array>
#include <cstring>

#include "board_config_store.h"

namespace {

constexpr uint32_t kBaseAddr = 0x0801F000U;
constexpr uint32_t kSectorSize = 2048U;

struct FakeFlash {
    std::array<uint8_t, kSectorSize * 2U> mem{};

    FakeFlash() { mem.fill(0xFFU); }
};

StorageHwOps_t makeFakeFlashOps() {
    StorageHwOps_t ops{};
    ops.read = [](void *ctx, uint32_t addr, void *dst, uint32_t len) -> int {
        auto *f = static_cast<FakeFlash *>(ctx);
        if (addr < kBaseAddr || (addr - kBaseAddr) + len > f->mem.size()) {
            return -1;
        }
        std::memcpy(dst, &f->mem[addr - kBaseAddr], len);
        return 0;
    };
    ops.program8 = [](void *ctx, uint32_t addr, uint64_t value) -> int {
        auto *f = static_cast<FakeFlash *>(ctx);
        if (addr < kBaseAddr || (addr - kBaseAddr) + sizeof(uint64_t) > f->mem.size()) {
            return -1;
        }
        std::memcpy(&f->mem[addr - kBaseAddr], &value, sizeof(uint64_t));
        return 0;
    };
    ops.erase_block = [](void *ctx, uint32_t addr) -> int {
        auto *f = static_cast<FakeFlash *>(ctx);
        if (addr < kBaseAddr || (addr - kBaseAddr) + kSectorSize > f->mem.size()) {
            return -1;
        }
        std::memset(&f->mem[addr - kBaseAddr], 0xFF, kSectorSize);
        return 0;
    };
    return ops;
}

TEST(Low3BoardConfigStoreTest, EmptyFlashFallsBackToDefaultThenPersistsTunedParams) {
    FakeFlash flash{};
    const StorageHwOps_t ops = makeFakeFlashOps();

    /* 1. 全新空板：自动回退到 BEND_2 出厂默认表 */
    Low3_JointBoardConfig_t cfg{};
    bool used_default = false;
    ASSERT_EQ(Low3_BoardConfig_Load(&ops, &flash, kBaseAddr, kSectorSize, LOW3_NODE_BEND_2, &cfg,
                                    &used_default),
              STATUS_OK);
    EXPECT_TRUE(used_default);
    EXPECT_EQ(cfg.node_id, LOW3_NODE_BEND_2);
    EXPECT_FLOAT_EQ(cfg.pos_min_deg, -100.0f);
    EXPECT_FLOAT_EQ(cfg.pos_max_deg, 30.0f);

    /* 2. 在线单独微调 BEND_2 参数并落盘 */
    cfg.pos_max_deg = 25.5f;
    cfg.motor_dir = -1;
    ASSERT_EQ(Low3_BoardConfig_Save(&ops, &flash, kBaseAddr, kSectorSize, &cfg), STATUS_OK);

    /* 3. 模拟重启重新加载：应读出刚才微调的参数，不再回退默认值 */
    Low3_JointBoardConfig_t reloaded{};
    used_default = true;
    ASSERT_EQ(Low3_BoardConfig_Load(&ops, &flash, kBaseAddr, kSectorSize, LOW3_NODE_BEND_1,
                                    &reloaded, &used_default),
              STATUS_OK);
    EXPECT_FALSE(used_default);
    EXPECT_EQ(reloaded.node_id, LOW3_NODE_BEND_2);
    EXPECT_FLOAT_EQ(reloaded.pos_max_deg, 25.5f);
    EXPECT_EQ(reloaded.motor_dir, -1);
}

}  // namespace
