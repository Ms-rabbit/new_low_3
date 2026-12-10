# new_low_3 三指五自由度灵巧手固件仓（Layer 3）

本仓库为 **Layer 3 板卡应用仓**（STM32G474 主控 + STM32G431 弯曲/侧摆节点），通过 Git Submodule 接入 `firmware-sdk`（`modules/sdk`，锁定 `v0.3.0`，含 `sdk::motion` PID / 五次 S 曲线 / 二阶导纳通用算法），采用 **纯 CMake + ARM GNU Toolchain + GoogleTest** 双目标同源构建工作流，一次产出 **Bootloader + Standalone（直烧调试）+ OTA App（自动打包 `.ota`）** 全部固件。

> **完整软件架构与全仓库逐文件使用说明**：请查阅 [docs/system_architecture.md](docs/system_architecture.md)（含三层架构图、数据流、每个目录/文件职责与 Flash 分区速查）。

---

## 1. 目录结构与关键文件指引

```text
new_low_3/
├── CMakeLists.txt                   # 顶层 CMake：Layer 3 静态库、PC GoogleTest 与交叉编译入口
├── CMakePresets.json                # 构建预设：host-mingw / arm-debug / arm-release
├── cmake/
│   └── firmware_targets.cmake       # 14 个 STM32G4 固件目标 + 自动 .bin/.hex/.ota 打包规则
├── app/                             # Layer 3 业务装配层与 MCU 入口（算法统一复用 sdk::motion）
│   ├── bend/                        # 弯曲指：bend_app.{hpp,cpp} + bend_app_bridge.{h,cpp} + main.c
│   ├── wave/                        # 侧摆指：wave_app.{hpp,cpp} + wave_app_bridge.{h,cpp} + main.c
│   └── master/                      # 主控板：master_app.{hpp,cpp} + master_app_bridge.{h,cpp} + admittance.c + app_freertos.c + main.c
├── bootloader/                      # Bootloader 固件入口（直接接入 sdk::boot_record）
│   ├── master_boot_main.c           # STM32G474 主控 Bootloader 入口（0x08000000, 32KB）
│   └── finger_boot_main.c           # STM32G431 手指板共用 Bootloader 入口（0x08000000, 16KB）
├── bsp/                             # STM32G4 HAL 板级外设驱动与纯 C11 硬件操作表契约（*_hw.h）
├── config/                          # 节点默认配置表与双扇区 Flash 持久化（board_config_store.{h,c}）
├── protocol/                        # 通信协议、OTA 共享契约（ota_shared.h）与统一错误码（low3_fault_codes.h）
├── modules/
│   └── sdk/                         # [submodule] firmware-sdk（GitHub: Ms-rabbit/firmware-sdk, v0.3.0，含 sdk::motion 通用算法）
├── target/
│   ├── arm-cortex-m4f.cmake         # ARM Cortex-M4F 交叉编译工具链文件
│   ├── ldscripts/                   # 6 份带 ASSERT 边界保护的链接脚本（boot / standalone / ota_app）
│   ├── openocd/                     # ST-Link / CMSIS-DAP OpenOCD 调试与烧录配置
│   └── flash_firmware.ps1           # 烧录辅助脚本
├── tests/                           # PC 宿主机 GoogleTest 单元测试（10 项用例）
├── thirdparty/                      # 裁剪后的 STM32G4 HAL / FreeRTOS / STM32 USB CustomHID / TinyEKF
├── tools/                           # pack_ota.py（64B 头 .ota 打包脚本）、check_redlines.py
└── docs/                            # 系统架构、CAN / USB 通信协议规范
```

---

## 2. 一键构建与测试

### 2.1 克隆仓库（含 SDK 子模块）

```powershell
git clone --recursive https://github.com/Ms-rabbit/new_low_3.git
```

### 2.2 PC 宿主机 GoogleTest 单元测试

```powershell
cmake --preset host-mingw
cmake --build --preset host-mingw
ctest --preset host-mingw --output-on-failure
```

### 2.3 ARM Cortex-M4F 固件交叉编译

```powershell
# 发布版（-O2）
cmake --preset arm-release
cmake --build --preset arm-release

# 调试版（-O0 -g3，用于 ST-Link / OpenOCD 断点调试）
cmake --preset arm-debug
cmake --build --preset arm-debug
```

产出位于 `build/<preset>/firmware/`（`.ota` 升级包位于 `build/<preset>/firmware/ota/`）：

| 类别 | 固件目标 | 芯片 / 起始地址 | 说明 |
| :--- | :--- | :--- | :--- |
| Bootloader | `master_boot` | G474 / `0x08000000` (32 KB) | 主控 Bootloader |
| Bootloader | `finger_boot` | G431 / `0x08000000` (16 KB) | Bend/Wave 共用 Bootloader |
| 主控 App | `low_master_standalone` / `low_master_ota_app` | G474 / `0x08000000` 或 `0x08008000` | 直烧调试 / OTA 升级包 |
| 弯曲指 App | `low_finger_bend_id{1,2,3}_standalone` / `_ota_app` | G431 / `0x08000000` 或 `0x08004000` | ID 1~3，直烧调试 / OTA 升级包 |
| 侧摆指 App | `low_finger_wave_id{4,5}_standalone` / `_ota_app` | G431 / `0x08000000` 或 `0x08004000` | ID 4~5，直烧调试 / OTA 升级包 |

---

## 3. Flash 分区规划（与 `target/ldscripts/` ASSERT 严格一致）

- **STM32G474RET6（Master, 512 KB）**
  - `0x08000000 ~ 0x08007FFF`（32 KB）：`master_boot`
  - `0x08008000 ~ 0x0803FFFF`（224 KB）：`low_master_ota_app`（Bank 1）
  - `0x08040000 ~ 0x08077FFF`（224 KB）：OTA Download / Backup（Bank 2）
  - `0x08078000 / 0x08079000`：双页 OTA Meta；`0x0807F800`：Page 255 系统配置页（严禁擦除）
- **STM32G431CBU6（Bend / Wave, 128 KB）**
  - `0x08000000 ~ 0x08003FFF`（16 KB, Page 0..7）：`finger_boot`
  - `0x08004000 ~ 0x0801E7FF`（106 KB, Page 8..60）：`low_finger_*_ota_app`
  - `0x0801E800`（Page 61）：OTA Meta；`0x0801F000`（Page 62）：节点配置；`0x0801F800`（Page 63）：霍尔零点标定
