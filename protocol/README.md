# protocol/ — 业务通信协议层（Layer 3）

存放与上位机（USB HID/CDC）及主控-指板（CAN-FD）的业务协议解析与组包逻辑：
- 底层传输复用 `plat::can_bus` + `plat::comm`
- 业务协议绝不反向渗入 `modules/sdk`
