# 仿生手底层控制系统架构与工作流程

这份文档通过图表的形式，展示了 PC (上位机)、主控板 (`low_master`) 以及两类手指节点板 (`low_finger_bend` 和 `low_finger_wave`) 之间是如何协同工作的。并补充了指节板的内部轮询架构以及“PID 下放”的新方案。

## 1. 硬件拓扑与通信架构

整个系统目前采用典型的 **“集中式计算 + 分布式驱动”** 的主从架构。PC 作为最高层下发目标指令，主控板作为核心网关和运动解算中心，手指节点板作为执行器和传感器末端。

```mermaid
graph LR
    %% 定义节点外观
    style PC fill:#2d3436,stroke:#0984e3,stroke-width:2px,color:#fff
    style Master fill:#0984e3,stroke:#74b9ff,stroke-width:2px,color:#fff
    style CAN_Bus fill:#b2bec3,stroke:#636e72,stroke-width:2px,stroke-dasharray: 5 5
    style Bend fill:#00b894,stroke:#55efc4,stroke-width:2px,color:#fff
    style Wave fill:#00b894,stroke:#55efc4,stroke-width:2px,color:#fff
    style Peripheral fill:#fdcb6e,stroke:#ffeaa7,stroke-width:2px,color:#333

    %% 节点定义
    PC["💻 PC (上位机)"]
    
    subgraph 主控端
        Master["🧠 主控板 (low_master) <br/> 运行 FreeRTOS"]
    end
    
    CAN_Bus(("🚗 FDCAN 总线"))
    
    subgraph 节点端
        Bend["🖐️ 弯曲关节板 (low_finger_bend) <br/> 裸机轮询"]
        Wave["👋 侧摆关节板 (low_finger_wave) <br/> 裸机轮询"]
    end
    
    Peripheral["⚙️ 气泵/风扇/RGB灯"]

    %% 连接关系
    PC <==>|"USB 虚拟串口 (CDC) <br/> 下发目标角度 / 上报实时状态"| Master
    Master <==>|"CAN 收发"| CAN_Bus
    CAN_Bus <==>|"PWM指令 / 传感器反馈"| Bend
    CAN_Bus <==>|"PWM指令 / 传感器反馈"| Wave
    Master -.->|"GPIO / PWM"| Peripheral
```

---

## 2. 系统控制与数据流图 (当前集中式控制)

在当前的架构中，主控板充当了 PID 控制器和数据路由器的角色，它将 PC 抽象的指令转化为对各个手指节点具体的电机驱动力。

```mermaid
sequenceDiagram
    autonumber
    participant PC as 💻 PC 上位机
    participant USB as 主控板 USB/Protocol
    participant PID as 主控板 MotionPlan
    participant CAN as 主控板 CAN Router
    participant Node as 手指节点 (Bend/Wave)

    %% 下发指令流程
    Note over PC, Node: 🔵 下发控制指令流程 (1000Hz)
    PC->>USB: 发送控制指令 (使能, 目标角度 target_p)
    USB->>PID: 解析并更新全局指令结构体 (cmd)
    
    %% 反馈与控制流程
    Note over PC, Node: 🟢 传感器反馈与闭环控制流程
    Node-->>CAN: 实时上报传感器数据 (角度、电流、应变)
    CAN-->>PID: 更新全局反馈状态 (g_sys_feedback)
    
    PID->>PID: 计算 PID (Target - Current -> PWM)
    PID->>Node: 下发电机控制指令 (PWM_Duty)
    Node->>Node: 驱动电机执行动作
    
    CAN-->>USB: 打包系统最新状态数据
    USB-->>PC: 实时回传 (当前角度、故障码)
    
    %% 故障处理流程
    Note over PC, Node: 🔴 故障保护机制
    Node-->>CAN: 若发生堵转或过流
    CAN->>CAN: 触发错误码 (err_code)，将系统状态置为 0xFF
    CAN-->>PID: 状态变为 0xFF，触发紧急停机
    PID->>Node: 下发失能指令 (Disable, PWM=0)
```

---

## 3. 主控板 (`low_master`) 内部任务架构 (FreeRTOS)

`low_master` 基于 FreeRTOS 运行，逻辑拆分为了几个并发执行的任务。任务之间通过全局变量进行信息共享。

```mermaid
graph TD
    classDef isr fill:#ff7675,stroke:#d63031,stroke-width:2px,color:#fff
    classDef task fill:#74b9ff,stroke:#0984e3,stroke-width:2px,color:#fff
    classDef data fill:#ffeaa7,stroke:#fdcb6e,stroke-width:2px,color:#333

    USB_ISR(("USB 接收中断")):::isr
    CAN_ISR(("CAN 接收中断")):::isr

    Global_Cmd[/"📝 全局指令 (cmd)"/]:::data
    Global_Fb[/"📊 全局反馈 (g_sys_feedback)"/]:::data

    subgraph FreeRTOS 调度器
        Task_Default["📦 StartDefaultTask<br/>处理 USB 协议"]:::task
        Task_Motion["⚙️ StartMotionPlanTask<br/>执行集中 PID 算法"]:::task
        Task_CAN["🚦 StartCANRouterTask<br/>处理传感器与安全检测"]:::task
        Task_Pump["💨 StartPumpControlTask<br/>气泵风扇控制"]:::task
        Task_RGB["💡 StartRGBTask<br/>灯效显示"]:::task
    end

    USB_ISR --> Task_Default
    Task_Default -->|写目标角度| Global_Cmd
    Task_Default -->|读反馈发PC| Global_Fb
    
    CAN_ISR --> Task_CAN
    Task_CAN -->|更新实际角度| Global_Fb
    
    Global_Cmd --> Task_Motion
    Global_Fb --> Task_Motion
    Task_Motion -->|发 PWM | CAN_ISR
```

---

## 4. 手指节点板 (Bend & Wave) 内部任务架构 (前后台轮询)

与主控板不同，`low_finger_bend` 和 `low_finger_wave` **没有运行 RTOS**。它们使用的是典型的 **前后台 (Super-Loop) 架构**。后台是各类硬件中断（ADC DMA完成中断、CAN接收中断），前台是利用 `HAL_GetTick()` 划分不同时间片的主循环。

```mermaid
graph TD
    classDef isr fill:#ff7675,stroke:#d63031,stroke-width:2px,color:#fff
    classDef task fill:#55efc4,stroke:#00b894,stroke-width:2px,color:#333
    classDef hardware fill:#dfe6e9,stroke:#b2bec3,stroke-width:2px,color:#333
    
    ADC_DMA(("ADC DMA 中断<br/>(温度/应变片)")):::isr
    CAN_Rx(("CAN 接收中断<br/>(PWM指令)")):::isr
    
    subgraph 前台主循环 while(1)
        Tick_1ms["⏱️ 1ms 时间片<br/>Strains_Process()<br/>hall_read_angle()<br/>Temperature_Update()"]:::task
        Tick_2ms["⏱️ 2ms 时间片<br/>更高频次传感器读取"]:::task
        Tick_10ms["⏱️ 10ms 时间片<br/>motor_check_timeout()"]:::task
    end
    
    Motor_Driver["🔌 电机驱动器 (PWM/DAC)"]:::hardware
    CAN_Tx["📡 CAN 报文发送"]:::hardware
    
    CAN_Rx -->|直接解析 Master 下发的 PWM| Motor_Driver
    ADC_DMA -->|数据搬运入内存| Tick_1ms
    
    Tick_1ms -->|将最新角度数据打包| CAN_Tx
    Tick_10ms -->|若发生堵转, 强制停机保护| Motor_Driver
```

**特点与隐患：**
由于所有逻辑都在 `while(1)` 里面跑，如果 1ms 任务里的逻辑执行时间过长（比如超过 1ms），就会导致时间片不准。好在目前的逻辑都比较轻量（大多是 ADC 读取计算）。

---

## 5. 方案升级：PID 下放至指节板 (分布式控制架构)

如果采用现在的“集中式 PID”，Master 必须高频次地（如 1000Hz）接收传感器数据、计算 PID 并下发 PWM。当手指数量变多时，会导致：
1. **CAN 总线拥堵**：极高的通信负载。
2. **控制延迟**：节点板采样 -> CAN传输 -> Master计算 -> CAN传输 -> 节点板执行，整个回路存在通信延迟，可能导致 PID 系统震荡，手势动作发抖。

**改进方案：采用真正的分布式控制（Distributed Control）。**
将 PID 算法实现在 `low_finger_bend` 和 `low_finger_wave` 的节点代码中。

```mermaid
sequenceDiagram
    autonumber
    participant PC as 💻 PC 上位机
    participant Master as 主控板 Master
    participant PID as 节点板内部 PID 算法
    participant Motor as 节点板 电机/ADC

    Note over PC, Motor: 🔵 高层指令下发 (慢速：~100Hz)
    PC->>Master: 设定手势 / 目标角度 (Target_Angle)
    Master->>PID: [CAN总线] 下发 目标角度指令
    
    Note over PID, Motor: ⚡ 节点板内部 高速闭环控制 (极速：1000Hz~5000Hz)
    loop 本地前后台轮询 (1ms时间片)
        Motor-->>PID: DMA 自动读取传感器 (当前角度, 电流)
        PID->>PID: 本地执行 PID 计算 <br/> (Target_Angle - Current_Angle) -> 增量输出
        PID->>Motor: 立即调整 PWM/DAC 输出，驱动电机
    end
    
    Note over PID, PC: 🟢 状态监控回传 (慢速：~100Hz)
    PID-->>Master: [CAN总线] 定期上报当前状态 (真实角度、故障码)
    Master-->>PC: 汇总后传回 PC 供界面显示
```

### PID 下放方案的优势：
1. **极高的控制带宽**：节点板内部采样和输出不需要经过任何总线，闭环周期可以做到 1ms 甚至 0.1ms，手指响应速度更快，控制更平滑。
2. **释放 CAN 总线带宽**：Master 只需要下达“你要转到30度”的宏观命令，而不需要每毫秒发送实时的 PWM 占空比。CAN 总线负载降低 90% 以上。
3. **更安全的局部保护**：如果由于某些原因 CAN 总线断线，节点板依然知道自己的目标角度，不仅不会失控乱转，还能自己执行软停止（Soft Stop）。
