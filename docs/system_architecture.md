# 三指五自由度灵巧手（`new_low_3`）软件架构与全文件使用说明

本文档面向研发、测试与外发对接人员，系统说明 **`new_low_3`** 固件仓的三层架构设计、数据控制流、构建烧录流程，以及仓库内**每一个目录与文件的具体职责和用法**。

---

## 1. 整体三层软件架构（严格遵循《04_软件规范》与《架构说明》）

本工程采用 **三层解耦 + 硬件依赖注入（DIP）** 架构，实现 **PC 宿主机单元测试** 与 **STM32G4 实板运行** 同一套核心源码：

```mermaid
flowchart TD
    subgraph L3["Layer 3：板卡应用仓（new_low_3）"]
        APP["app/{bend,wave,master}/<br/>业务装配类 + C/C++ 桥接层 + MCU 入口"]
        PROTO["protocol/<br/>USB CustomHID / FDCAN 协议栈 + OTA 网关 + 故障管理"]
        CFG["config/<br/>节点出厂默认表 + Flash Page 62 双扇区配置存储"]
        BOOT["bootloader/<br/>master_boot_main.c / finger_boot_main.c"]
        BSP["bsp/<br/>纯 C11 硬件契约 (*_hw.h) + 极薄 STM32G4 HAL 适配层"]
    end

    subgraph L2["Layer 2：公共外设与算法组件（modules/sdk @ v0.3.0）"]
        COMP["sdk::encoder (Kth7823) | sdk::motor (Tmc6460 / PwmMotor)<br/>sdk::strain (StrainBridge) | sdk::temperature (NtcSensor)<br/>sdk::periph (PwmFan / RgbLed) | sdk::motion (PID / 五次 S 曲线 / 二阶导纳)<br/>sdk::ota (BootRecord 双 Bank 仲裁)"]
    end

    subgraph L1["Layer 1：平台基础层（modules/sdk/platform）"]
        PLAT["plat::base (Status_t 错误码)<br/>plat::sync (SeqLock 无锁快照)<br/>plat::storage (StorageBlock 双页掉电存储)"]
    end

    subgraph HW["底层依赖（thirdparty + STM32G4 硬件）"]
        HAL["STM32G4 HAL / CMSIS / FreeRTOS / USB CustomHID"]
    end

    APP --> COMP
    PROTO --> APP
    CFG --> PLAT
    BOOT --> COMP
    APP -. "通过 *_hw.h 函数指针表注入" .-> BSP
    BSP --> HAL
    COMP --> PLAT
```

### 核心设计原则
1. **算法与通用驱动全量下沉至 `modules/sdk`**：PID、五次 S 曲线、二阶导纳、KTH7823 磁编、TMC6460 FOC、PWM 电机、双路应变片二分调零与卡尔曼滤波、NTC 三级热保护、风扇、RGB、双页存储、OTA 试运行仲裁全部位于公共 SDK，板卡仓零重复实现。
2. **极薄 BSP + 硬件契约隔离**：`bsp/{bend,wave,master}_hw.h` 为纯 C11 契约（零 `stm32*` 头文件）。实板由 `bsp_*_hw.c` 实现 STM32 外设原语；PC 端由 GoogleTest 注入 Fake 硬件，覆盖全部闭环逻辑。
3. **分布式闭环控制**：
   - **主控板（STM32G474，FreeRTOS）**：负责 USB CustomHID 上位机通信、3 路弯曲指 10ms 二阶导纳柔顺规划、全局故障监控、温控风扇/RGB 灯效及 OTA 网关。
   - **手指节点板（STM32G431，裸机前后台）**：弯曲指（ID 1~3）本地 1kHz 执行五次 S 曲线 + TMC6460 位置闭环；侧摆指（ID 4~5）本地 1kHz 执行 PID + PWM 电机位置闭环。
4. **单固件通刷与安全限位**：
   - 节点 CAN ID、方向与软限位（**弯曲 `-100° ~ 30°`**，**侧摆 `-5° ~ 90°`**）独立保存在 Flash Page 62，支持同一套固件通刷。
   - 全链路禁用动态堆分配（零 `malloc`/`new`）、禁用异常/RTTI（`-fno-exceptions -fno-rtti`）、关键输出强制 `isfinite()` 防 NaN 保护。

---

## 2. 系统控制与通信数据流

```mermaid
sequenceDiagram
    autonumber
    participant PC as PC 上位机 (C# / ROS)
    participant Master as 主控板 (STM32G474)
    participant Bend as 弯曲指节点 (ID 1~3, G431)
    participant Wave as 侧摆指节点 (ID 4~5, G431)

    Note over PC, Wave: 正常控制闭环
    PC->>Master: USB CustomHID (64B 帧：目标角度 / 模式 / 参数)
    Master->>Master: 10ms MotionPlanTask：二阶导纳解算 + 软限位保护
    Master->>Bend: FDCAN 下发目标角度 / 使能 / 标定指令
    Master->>Wave: FDCAN 下发目标角度 / PID / 标定指令
    loop 本地 1kHz 高速闭环
        Bend->>Bend: KTH7823 + NTC + 应变片 -> 五次 S 曲线 -> TMC6460
        Wave->>Wave: KTH7823 + NTC -> 位置 PID -> TIM15 PWM
    end
    Bend-->>Master: FDCAN 上报角度 / 双路应变力 / 温度 / 故障位
    Wave-->>Master: FDCAN 上报角度 / 温度 / 故障位
    Master->>Master: 传感器标定换算 + 故障汇总 + 风扇/RGB 更新
    Master-->>PC: USB CustomHID 回传 5 轴遥测快照与故障码
```

---

## 3. 全仓库文件清单与功能说明

### 3.1 `app/` —— Layer 3 业务装配层与 MCU 入口

| 目录 / 文件 | 职责与用途 | 使用方式 / 调用关系 |
| :--- | :--- | :--- |
| **`app/bend/`（弯曲指业务，STM32G431）** | | |
| `app/bend/bend_app.hpp` / `.cpp` | 弯曲指核心业务类 `BendFingerApp`：串联 KTH7823、NTC 热保护、五次 S 曲线与 TMC6460 速度输出（零 HAL 依赖） | 由 `bend_app_bridge.cpp` 装配，或由 `tests/test_bend_app.cpp` 独立单测 |
| `app/bend/bend_app_bridge.h` / `.cpp` | 弯曲指全 SDK 静态零堆桥接层（C11 接口）：统一装配 `Kth7823`、`NtcSensor`、`StrainBridge<2>`、`Tmc6460MotorDriver` 与 `BendFingerApp` | 供 `app/bend/main.c`、`protocol/bend/can_app.c` 与 `tests/test_bridges_e2e.cpp` 调用 |
| `app/bend/main.c` / `main.h` | 弯曲指固件主入口：重映射 VTOR（OTA 模式）、初始化外设、加载 Page 62 配置、绑定 `bsp_bend_hw` 并以 1kHz 驱动闭环 | 编译为 `low_finger_bend_id{1,2,3}_{standalone,ota_app}` |
| **`app/wave/`（侧摆指业务，STM32G431）** | | |
| `app/wave/wave_app.hpp` / `.cpp` | 侧摆指核心业务类 `WaveFingerApp`：串联 KTH7823、NTC 热保护、位置 PID 与 `PwmMotorDriver`（零 HAL 依赖） | 由 `wave_app_bridge.cpp` 装配，或由 `tests/test_wave_app.cpp` 独立单测 |
| `app/wave/wave_app_bridge.h` / `.cpp` | 侧摆指全 SDK 静态零堆桥接层（C11 接口）：统一装配 `Kth7823`、`PwmMotorDriver`、`NtcSensor`、`Sdk_PidController` 与 `WaveFingerApp` | 供 `app/wave/main.c`、`protocol/wave/can_app.c` 与 `tests/test_bridges_e2e.cpp` 调用 |
| `app/wave/main.c` / `main.h` | 侧摆指固件主入口：重映射 VTOR、初始化外设、加载 Page 62 配置、绑定 `bsp_wave_hw` 并以 1kHz 驱动闭环 | 编译为 `low_finger_wave_id{4,5}_{standalone,ota_app}` |
| **`app/master/`（主控板业务，STM32G474）** | | |
| `app/master/master_app.hpp` / `.cpp` | 主控核心业务类 `MasterApp`：装配 `PwmFan`、`RgbLed`、`SeqLock` 遥测快照与 3 路二阶导纳柔顺控制器（零 HAL 依赖） | 由 `master_app_bridge.cpp` 装配，或由 `tests/test_master_app.cpp` 独立单测 |
| `app/master/master_app_bridge.h` / `.cpp` | 主控全 SDK 静态零堆桥接层（C11 接口） | 供 `app_freertos.c`、`admittance.c` 与 `tests/test_bridges_e2e.cpp` 调用 |
| `app/master/admittance.h` / `.c` | 弯曲指端二阶导纳柔顺控制薄适配层（底层算法委托 `sdk/motion/admittance_controller.h`） | 由 `app_freertos.c` 的 10ms 规划任务周期调用 |
| `app/master/sensor_conversion.h` / `.c` | 本型号三指灵巧手专属的传感器标定换算（角度/力/温度）与动态滤波参数 | 属产品特性业务，由 `protocol/master/{can_app,protocol}.c` 调用 |
| `app/master/app_freertos.c` | FreeRTOS 多任务调度入口（USB 协议解析、10ms 运动规划与 CAN 路由、温控/RGB 监控、OTA 网关） | 由 `app/master/main.c` 调用 `MX_FREERTOS_Init()` 启动 |
| `app/master/main.c` / `main.h` | 主控板固件主入口：重映射 VTOR、初始化外设与 USB CustomHID、加载 Flash Page 255 配置并启动 FreeRTOS | 编译为 `low_master_{standalone,ota_app}` |
| `app/README.md` | `app/` 目录简要设计说明 | 开发者查阅 |

---

### 3.2 `bootloader/` —— 独立 Bootloader 固件入口

| 文件 | 职责与用途 | 使用方式 |
| :--- | :--- | :--- |
| `bootloader/master_boot_main.c` | STM32G474 主控 Bootloader（`0x08000000`，32KB）：直接调用 `sdk::boot_record` 与 `ota_flash` 完成试运行计数、超时回滚、Bank2→Bank1 搬运与跳转 App（`0x08008000`） | OTA 模式先烧录 `master_boot.bin`，再烧录/推送 `low_master_ota_app` |
| `bootloader/finger_boot_main.c` | STM32G431 手指板通用 Bootloader（`0x08000000`，16KB，Bend/Wave 共用）：检查 SRAM 魔数、通过 FDCAN 接收升级镜像并严格避让 Page 61/62/63，校验后跳转 App（`0x08004000`） | OTA 模式先烧录 `finger_boot.bin`，再烧录/推送各关节 `*_ota_app` |

---

### 3.3 `bsp/` —— 板级硬件抽象契约与极薄 STM32G4 外设适配

#### A. 纯 C11 硬件操作表契约（零芯片头文件依赖）
| 文件 | 职责与用途 |
| :--- | :--- |
| `bsp/bend_hw.h` | 定义弯曲指硬件操作表 `Bend_HwOps_t`（SPI1、应变片 ADC/DAC、温度 ADC、DRV_EN、零点 Flash、毫秒时基） |
| `bsp/wave_hw.h` | 定义侧摆指硬件操作表 `Wave_HwOps_t`（SPI1、PWM/方向输出、温度 ADC、零点 Flash、毫秒时基） |
| `bsp/master_hw.h` | 定义主控板硬件操作表 `Master_HwOps_t`（FDCAN、USB 上报、风扇 PWM、RGB GPIO、毫秒时基） |
| `bsp/README.md` | `bsp/` 目录分层边界说明 |

#### B. 自研板级硬件适配与存储文件
| 文件 | 职责与用途 |
| :--- | :--- |
| `bsp/common/ota_flash.h` / `.c` | STM32G4 公共 OTA Flash 底层驱动：IEEE 802.3 CRC32、页擦除、64-bit 双字编程、跨复位 SRAM 标志及 `sdk::boot_record` 存储适配 |
| `bsp/bend/Inc/bsp_bend_hw.h`、`Src/bsp_bend_hw.c` | 弯曲指极薄 STM32G431 硬件实现：SPI1 自动切换 CPOL/CPHA 服务 KTH7823 与 TMC6460、ADC1/ADC2 注入中断双路应变片乒乓采样 + DAC1 偏置、Page 63 零点读写 |
| `bsp/wave/Inc/bsp_wave_hw.h`、`Src/bsp_wave_hw.c` | 侧摆指极薄 STM32G431 硬件实现：SPI1 读磁编、TIM15 PWM/DIR 电机输出、ADC2 NTC 采样与 Page 63 零点读写 |
| `bsp/master/Inc/bsp_master_hw.h`、`Src/bsp_master_hw.c` | 主控极薄 STM32G474 硬件实现：TIM3 CH3 散热风扇 PWM 写入与 RGB 三色 GPIO 控制 |
| `bsp/master/Inc/flash_storage.h`、`Src/flash_storage.c` | 主控系统运行参数（软限位、导纳 M/B/K、滤波系数、保护阈值）在 Flash Page 255（`0x0807F800`）的掉电读写与 CRC 校验 |

#### C. CubeMX 自动生成的 STM32 外设初始化文件（不放业务逻辑）
- **`bsp/bend/{Inc,Src}/`**：`adc`, `dac`, `dma`, `fdcan`, `gpio`, `opamp`, `spi`, `tim`, `stm32g4xx_hal_conf.h`, `stm32g4xx_it`, `stm32g4xx_hal_msp.c`, `system_stm32g4xx.c`
- **`bsp/wave/{Inc,Src}/`**：`adc`, `dma`, `fdcan`, `gpio`, `spi`, `tim`, `stm32g4xx_hal_conf.h`, `stm32g4xx_it`, `stm32g4xx_hal_msp.c`, `system_stm32g4xx.c`
- **`bsp/master/{Inc,Src}/`**：`fdcan`, `gpio`, `tim`, `FreeRTOSConfig.h`, `stm32g4xx_hal_conf.h`, `stm32g4xx_it`, `stm32g4xx_hal_msp.c`, `stm32g4xx_hal_timebase_tim.c`, `system_stm32g4xx.c`，以及 `bsp/master/USB_Device/`（STM32 USB CustomHID 设备描述符与回调）

---

### 3.4 `config/` —— 节点出厂配置与 Flash Page 62 持久化

| 文件 | 职责与用途 |
| :--- | :--- |
| `config/board_config.h` | 节点配置结构体 `Low3_JointBoardConfig_t`、节点 ID 枚举（1~5）及出厂配置查询接口声明（纯数据结构头文件） |
| `config/board_config_store.h` / `.c` | 节点出厂默认表（弯曲 `-100°~30°`，侧摆 `-5°~90°`）与基于 `plat::storage` 的 Flash Page 62 掉电加载/保存逻辑（零 HAL 依赖，支持 PC 单测） |
| `config/bend_node_config.h` / `.c` | 弯曲指启动加载器：上电自动读取 Page 62（或回退默认表）填充全局只读指针 `g_bend_cfg` |
| `config/wave_node_config.h` / `.c` | 侧摆指启动加载器：上电自动读取 Page 62（或回退默认表）填充全局只读指针 `g_wave_cfg` |

---

### 3.5 `protocol/` —— 通信协议契约、收发实现、故障管理与 OTA 网关

| 文件 | 职责与用途 |
| :--- | :--- |
| `protocol/low3_can_protocol.h` | 板间 FDCAN 协议公共契约（帧 ID 规则、指令码、缩放系数，纯 C11，零 HAL） |
| `protocol/low3_usb_protocol.h` | 上位机 USB CustomHID 指令集与完整参数 ID 字典（纯 C11，零 HAL） |
| `protocol/low3_fault_codes.h` | 全局故障码与错误码统一字典（含 `Low3_ErrorCode_t` 与 OTA 错误码，纯 C11） |
| `protocol/ota_shared.h` | `.ota` 64 字节头部结构、Flash 分区地址表、SRAM 跳 Boot 魔数与 OTA 命令码 |
| `protocol/bend/can_app.h` / `.c` | 弯曲指 FDCAN 收发实现：解析主控目标/标定/OTA 命令，上报角度、双路应变力、温度与故障 |
| `protocol/wave/can_app.h` / `.c` | 侧摆指 FDCAN 收发实现：解析主控目标/PID/标定/OTA 命令，上报角度、温度与故障 |
| `protocol/master/can_app.h` / `.c` | 主控 FDCAN 路由管理：向 5 个手指节点下发控制帧、接收遥测并监测节点心跳 |
| `protocol/master/protocol.h` / `.c` | 主控 USB CustomHID 协议栈：64B 帧校验、ISR-Task 双缓冲解耦、参数读写、遥测组包 |
| `protocol/master/fault_error.h` / `.c` | 主控全局故障与错误码总控管理器（`g_FaultErrMgr`）：分级报警、锁存与清错 |
| `protocol/master/ota_master_gw.h` / `.c` | 主控 OTA 升级网关：USB 异步接收 `.ota`，支持主控 Bank2 自升级与手指板 CAN 透传升级 |
| `protocol/README.md` | `protocol/` 目录规范说明 |

---

### 3.6 `modules/sdk/` —— Layer 1/2 公共 SDK（Git Submodule：`Ms-rabbit/firmware-sdk @ v0.3.0`）

| SDK 目标 / 模块 | 职责与用途 |
| :--- | :--- |
| `plat::base` / `plat::sync` / `plat::storage` | 统一错误码 `Status_t`、无锁顺序锁 `SeqLock`、掉电双页安全存储 `StorageBlock` |
| `sdk::motion` | 通用运动控制纯 C11 算法库：位置/增量 PID（`pid_controller`）、五次多项式 S 曲线（`quintic_scurve`）、二阶导纳控制器（`admittance_controller`） |
| `sdk::encoder` / `sdk::motor` | KTH7823 磁编码器驱动、TMC6460 BLDC FOC 驱动、`PwmMotorDriver` 直流/无刷 PWM 驱动 |
| `sdk::strain` / `sdk::temperature` | `StrainBridge<N>`（应变片二分调零 + 1D 卡尔曼）、`NtcSensor`（NTC 查表 + 三级热保护） |
| `sdk::periph` / `sdk::ota` | `PwmFan`（温度闭环风扇）、`RgbLed`（系统状态灯）、`BootRecord`（双 Bank OTA 试运行与回滚状态机） |

---

### 3.7 构建、链接、测试、工具与文档目录

| 目录 / 文件 | 职责与用途 |
| :--- | :--- |
| `CMakeLists.txt` | 顶层 CMake 构建入口：配置 `modules/sdk`、Layer 3 静态库、PC GoogleTest 单测与 ARM 交叉编译 |
| `CMakePresets.json` | 预置 3 套一键构建配置：`host-mingw`（PC 单测）、`arm-debug`（`-O0 -g3` 调试）、`arm-release`（`-O2` 发布） |
| `cmake/firmware_targets.cmake` | 定义全部 **14 个 STM32G4 固件目标**（2 Bootloader + 6 Standalone + 6 OTA App）与自动 `.bin`/`.hex`/`.ota` 生成规则 |
| `target/arm-cortex-m4f.cmake` | ARM GNU Toolchain（`arm-none-eabi-gcc/g++`）交叉编译工具链定义 |
| `target/ldscripts/*.ld` | 6 份带 `ASSERT` 分区越界保护的链接脚本（`stm32g431` 与 `stm32g474` 各含 `boot` / `standalone` / `ota_app`） |
| `target/openocd/*.cfg` | ST-Link 与 CMSIS-DAP 的 OpenOCD 调试/烧录配置 |
| `target/flash_firmware.ps1` | PowerShell 一键烧录辅助脚本 |
| `tests/test_bend_app.cpp` | 弯曲指业务核心单测（S 曲线、防 NaN、热保护、限幅） |
| `tests/test_wave_app.cpp` | 侧摆指业务核心单测（PID 闭环、热保护切断、防 NaN） |
| `tests/test_master_app.cpp` | 主控业务核心单测（导纳求解、时间戳回绕、风扇/RGB、SeqLock） |
| `tests/test_bridges_e2e.cpp` | Bend / Wave / Master 三大业务桥接层注入 Fake 硬件的端到端集成测试 |
| `tests/test_board_config_store.cpp` | 节点出厂配置表、限位范围（弯曲 `-100~30` / 侧摆 `-5~90`）与 Flash 持久化单测 |
| `tools/pack_ota.py` | 自动为 `*_ota_app.bin` 添加 64 字节 OTA 头（魔数 `"OTAH"` + IEEE CRC32）生成 `.ota` 升级包 |
| `tools/check_redlines.py` | 架构红线静态扫描脚本（检查 Layer 隔离、禁止 HAL 泄漏等） |
| `thirdparty/` | 裁剪后的第三方依赖：STM32G4 HAL/CMSIS、FreeRTOS（仅保留 `heap_4.c`）、STM32 USB CustomHID、TinyEKF |
| `docs/can_communication_specification.md` | 板间 FDCAN 通信协议详细规范 |
| `docs/usb_communication_specification.md` | 上位机 USB CustomHID 通信协议详细规范 |

---

## 4. 日常开发与外发使用速查

### 4.1 克隆与更新代码
```powershell
git clone --recursive https://github.com/Ms-rabbit/new_low_3.git
```
> 若修改了 `modules/sdk` 中的公共组件，请先在 `modules/sdk` 内提交并推送到 `firmware-sdk` 仓库，再回到 `new_low_3` 提交子模块指针更新。

### 4.2 跑通 PC 单元测试（修改业务/配置后必跑）
```powershell
cmake --preset host-mingw
cmake --build --preset host-mingw
ctest --preset host-mingw --output-on-failure
```

### 4.3 编译全部 STM32 固件与 `.ota` 升级包
```powershell
cmake --preset arm-release
cmake --build --preset arm-release
```
- **直烧调试（无 Bootloader）**：烧录 `build/arm-release/firmware/*_standalone.bin` 到 `0x08000000`。
- **OTA 产线/现场模式**：
  1. 主控板：烧录 `master_boot.bin`（`0x08000000`）+ `low_master_ota_app.bin`（`0x08008000`），后续通过上位机推送 `ota/low_master_ota_app.ota`。
  2. 手指板：烧录 `finger_boot.bin`（`0x08000000`）+ 对应 `low_finger_*_ota_app.bin`（`0x08004000`），后续通过上位机经主控网关推送 `ota/low_finger_*_ota_app.ota`。

### 4.4 Flash 分区速查
| 芯片 | 区域 | 地址范围 | 大小 | 保护规则 |
| :--- | :--- | :--- | :--- | :--- |
| **STM32G474** (主控) | Bootloader | `0x08000000 ~ 0x08007FFF` | 32 KB | 禁止 App 擦写 |
| | Bank1 App | `0x08008000 ~ 0x0803FFFF` | 224 KB | 当前运行区 |
| | Bank2 OTA | `0x08040000 ~ 0x08077FFF` | 224 KB | 新版本下载/备份区 |
| | OTA Meta / 系统配置 | `0x08078000` / `0x0807F800` | 双页 / Page 255 | 严禁被固件覆盖 |
| **STM32G431** (手指) | Bootloader | `0x08000000 ~ 0x08003FFF` | 16 KB | Bend/Wave 共用 |
| | App 区 | `0x08004000 ~ 0x0801E7FF` | 106 KB | Page 8 ~ Page 60 |
| | OTA Meta / 节点配置 / 零点 | `0x0801E800` / `0x0801F000` / `0x0801F800` | Page 61 / 62 / 63 | 升级时严格保留 |
