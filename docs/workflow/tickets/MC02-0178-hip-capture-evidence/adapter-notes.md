# MC02-0178：COM4 收到的四个字节能否用于标定？

不能。[三次 COM4 记录](field.md)里，只有第一次收到 `FE FC FC FE`，断电对照和启动监听均为 0 字节。仅凭这一次差异，无法确定四个字节的来源，也不能据此判断 CAN 总线上有没有报文。

达妙[经典 USB2CAN 帧格式表](https://github.com/dmBots/usb-2-can/blob/ca2f243742f634f4e0a43ae394948d0db05b0aea/communication-protocol/USB%20%E8%BD%ACCAN%20%E5%B8%A7%E6%A0%BC%E5%BC%8F.xlsx)第 58–80 行和 [SDK 接收代码](https://github.com/dmBots/motor-sdk/blob/0b2ede457bdbf0882e29ab9958ab8fda047b7f4a/Python%E4%BE%8B%E7%A8%8B/u2can/DM_CAN.py#L322-L342)规定，成功接收标准 8 字节数据帧时，串口返回 16 字节：`AA 11 08`、4 字节小端 CAN ID、8 字节数据、`55`。返回包的命令字 `00` 表示心跳，`EE` 表示通信错误。上述资料未给 `FE FC FC FE` 单独定义；它不构成完整返回包，无法读出电机 ID 或位置。

[软件教程第 5–7 页](https://github.com/dmBots/usb-2-can/blob/ca2f243742f634f4e0a43ae394948d0db05b0aea/USB转CAN软件使用教程.pdf)分别列出串口默认值 921600 8N1 和 CAN 默认速率 1000 kbit/s。前者与采集设置一致，后者未经实测。[手册第 37–38 页](https://github.com/dmBots/usb-2-can/blob/ca2f243742f634f4e0a43ae394948d0db05b0aea/DM调试工具用户手册.pdf)区分打开串口与选择 CAN 模式。帧格式表第 9–48 行列有握手、设速率和心跳，但未写明只接收前必须主动发送；[旧版 SDK 构造函数](https://github.com/dmBots/motor-sdk/blob/0b2ede457bdbf0882e29ab9958ab8fda047b7f4a/Python%E4%BE%8B%E7%A8%8B/u2can/DM_CAN.py#L101-L116)也未发这些命令。不能据此断定现场配置或固件行为，本次未发初始化或查询。

现场按用户确认的经典 USB2CAN 记录。上述资料未给出 `2E88:4603` 与具体型号的对应表，不能只凭这个 USB 标识确认型号，也不能套用 [USB2FDCAN 手册](https://github.com/dmBots/motor-debugging-tool/blob/931a40b1007adb59ac5fd9f94558e58f62fbf762/DM-USB2FDCAN%20上位机%20使用说明书V1.1%202026-12-01%20.pdf)的初始化流程。
