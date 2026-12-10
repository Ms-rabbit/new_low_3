# bsp/ — 板级硬件适配层（Layer 3）

存放 STM32G474 / STM32G431 外设初始化与硬件操作表适配：
- 封装 CubeMX HAL（FDCAN / SPI / ADC / TIM / Flash / GPIO）为 `modules/sdk` 要求的 `*_hw.h` 操作表
- 所有 `BspXxx_Init()` 严格在启动 RTOS 调度器之前完成，禁止在任务循环或算法库中越权初始化硬件
