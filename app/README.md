# app/ — 业务装配层（Layer 3）

存放各板卡的业务装配代码：
- 静态实例化 `modules/sdk` 的驱动与控制器对象（严禁动态堆分配）
- 将 `bsp/` 的 `*_hw.h` 操作表注入 SDK 组件
- 组织 RTOS 任务/主循环及 `plat::sync`（`SeqLock` / `SnapshotSlot`）跨任务快照
