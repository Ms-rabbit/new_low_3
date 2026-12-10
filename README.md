# low_3 三指五自由度灵巧手固件仓（Layer 3）

本仓库为 **Layer 3 板卡应用仓**，通过 Git Submodule 锁定 `firmware-sdk` 稳定 Tag，遵循团队三层单向依赖架构与《04_软件规范》。

## 目录结构

```text
low_3/
├─ app/               # [新架构] 业务装配：组件实例化、任务调度、SeqLock 快照
├─ bsp/               # [新架构] 板级 BSP：封装 STM32G4 HAL 为 SDK *_hw.h 操作表
├─ config/            # [新架构] 板号 / 引脚表 / ID1~5 统一参数配置表
├─ protocol/          # [新架构] 上位机 USB 与板间 CAN-FD 业务协议
├─ target/            # [新架构] Cortex-M4F 工具链、链接脚本、烧录配置
├─ modules/sdk/       # Layer 1+2 公共底座（firmware-sdk submodule，锁定 v0.1.0）
├─ low_master/        # [存量 Keil 工程，逐步迁入新架构] 主控板（STM32G474）
├─ low_finger_bend/   # [存量 Keil 工程，逐步迁入新架构] 弯曲指板 ID1~3（STM32G431）
├─ low_finger_wave/   # [存量 Keil 工程，逐步迁入新架构] 摆动指板 ID4~5（STM32G431）
├─ low_master_boot/   # 主控 Bootloader（逐步接入 plat::storage + sdk::boot_record）
├─ low_finger_boot/   # 指板 Bootloader（逐步接入 plat::storage + sdk::boot_record）
├─ common_ota/        # [过渡期] 原共用 OTA Flash 层，将被 sdk::boot_record 替换
├─ .clang-format      # 机器统一排版（Clang-Format 15+）
├─ .gitlab-ci.yml     # PC GitLab Runner 流水线配置
├─ .gitmodules        # SDK Submodule 指针
├─ CMakeLists.txt     # 顶层 CMake 构建入口
└─ CMakePresets.json  # host-mingw / arm-cortex-m4f 构建预设
```

## 快速构建

```powershell
# 克隆仓库（含 SDK 子模块）
git clone --recursive <repo-url>

# ARM Cortex-M4F 交叉编译校验
cmake --preset arm-cortex-m4f
cmake --build --preset arm-cortex-m4f
```
