# MC02-0178：四髋只收 CAN 时，怎样判断反馈

[四台电机的读数](../../../../application/config/wheel_leg_robot/motor_readback.json)来自调试工具和用户确认：CAN1、1 Mbit/s、MIT，每台的 CAN ID 都等于自己的 Master ID（LF=1、RF=2、RB=3、LB=4）。LF 固件为 6.4.1.5，其余为 3.4.0.4。以下按 DM8009 系列资料核对，未连接电机，未确认具体子型号或线上报文。

## 无帧时能判断什么

电机已失能且总线上没有请求时，不能假定四髋会定时发送位置。达妙 [DMTool 说明书 V1.0，第 7、28 页](https://github.com/dmBots/motor-debugging-tool/blob/d1c2743447a771414236ed782634971adc1d98b8/DMTool上位机软件说明书.pdf)和 [DM-J8009-2EC 手册 V1.1，第 12–13 页](https://github.com/dmBots/DM-J8009-2EC/blob/17a970d5ac99b2baad24e577415b1df291c210c8/manual/DM-J8009-2EC%20Gear%20Motor%20User%20Manual%20V1.1%284%29.pdf)都写的是问询式反馈。无帧只说明没采到数据，不能据此判定失能、离线或位置为零。DMTool 的电机波特率栏由启动打印信息或读参数结果更新，不能替代线上的实测；在调试页面输入 CAN ID 还可能触发主动扫描。

- **自动上报**：[固件更新日志 3.1](https://github.com/dmBots/motor-firmware/blob/14a0e6ddd4d7ffb12cbf60a084e4ab4bad89a98d/版本说明/固件更新日志-3.1.docx)的 V41（一控四）第 3 节写明每 1 ms 上报，反馈格式也不同。不能套用到本车的 MIT 固件。
- **读状态**：同一日志的版本表及 V13 第 6 节、V15 更新说明显示，LF 的 6415 对应 64 系列 V15，按该版本说明沿用 V13 的主动查询。[V2 硬件说明开头及第 6 节](https://github.com/dmBots/motor-firmware/blob/14a0e6ddd4d7ffb12cbf60a084e4ab4bad89a98d/说明书/V2硬件固件版本使用说明.docx)把 DM8009 的这项功能列在 3x17 及以上版本，不能推定其余三台的 3404 也支持。即便只读状态，查询端仍要发帧。
- **使能、写零和软件零位**：[DMTool 第 24、29、31 页](https://github.com/dmBots/motor-debugging-tool/blob/d1c2743447a771414236ed782634971adc1d98b8/DMTool上位机软件说明书.pdf)分别说明编码器校准会转动电机、使能改变驱动状态、保存零点把当前位置设为电机零点。本次软件零位只记录参考姿态下的位置偏置，不做这些操作，也不补发查询。

## 哪些帧能用于标定

[DM-J8009-2EC 手册第 13–14 页](https://github.com/dmBots/DM-J8009-2EC/blob/17a970d5ac99b2baad24e577415b1df291c210c8/manual/DM-J8009-2EC%20Gear%20Motor%20User%20Manual%20V1.1%284%29.pdf)与[达妙 SDK 协议第 3 节](https://github.com/dmBots/dm-motor-sdk/blob/bbcb9036db18c7df93c8190a522a291b990261eb/docs/protocol.md#L68-L89)给出的反馈格式为 8 字节标准数据帧，仲裁 ID 是 Master ID。手册正文称编号取 CAN ID 低 8 位，但 D0 还要容纳状态。SDK 明确只取低 4 位，足以区分本车的 1–4 号电机。

| 数据字节 | 解释 |
| --- | --- |
| D0 | 高 4 位为状态：0 失能，1 使能，8–E 为故障（十六进制）。低 4 位为电机编号。未知状态不能当失能。 |
| D1、D2 | 位置 P，16 位，高字节在前。 |
| D3–D5 | D3 与 D4 高 4 位拼成速度 V，D4 低 4 位与 D5 拼成扭矩 T，各 12 位。 |
| D6、D7 | 依次为驱动 MOS 管和电机线圈的平均温度，单位 ℃。 |

[厂商解码函数](https://github.com/dmBots/dm-motor-sdk/blob/bbcb9036db18c7df93c8190a522a291b990261eb/src/driver/damiao_protocol.cpp#L184-L202)与[项目解码函数](../../../../modules/motor/DMmotor/dm_protocol.c)都按无符号整数解码，再换算到对应的正负量程。按四台的配置，位置为 `P × 25 / 65535 − 12.5` rad，速度和扭矩的映射范围分别为 ±45 rad/s、±54 N·m。量程不代表机械行程或安全输出限值。

按上述配置，MIT 控制帧与反馈帧同 ID、同长度；[V13 第 1、2 节](https://github.com/dmBots/motor-firmware/blob/14a0e6ddd4d7ffb12cbf60a084e4ab4bad89a98d/版本说明/固件更新日志-3.1.docx)所列参数回包也可能满足这两项，D0 甚至可能与失能反馈相同。标定前要排除其他设备发送的控制帧和参数回包。来源不清的报文只留作原始记录。

## 只收与 ACK

[工程的 RX_ONLY](../../../../application/config/wheel_leg_robot/hip_dm_config.c)限制应用发帧。正常接收的 CAN 控制器仍可应答 ACK；[Bosch M_CAN 3.3.1，第 61–62 页 §3.1.5–7](https://www.bosch-semiconductors.com/media/ip_modules/pdf_2/m_can/mcan_users_manual_v331.pdf#page=71)说明，总线监听模式不会向线上送出 ACK。若除发送方外只有静默监听者，发送方会遇到 [ACK 错误](https://www.bosch-semiconductors.com/media/ip_modules/pdf_2/m_can/mcan_users_manual_v331.pdf#page=28)，启用自动重发时可能重复发送同一帧。总线上有其他正常接收节点时，单凭 ACK [无法确定哪台设备收到了数据](https://kvaser.com/about-can/the-can-protocol/can-messages-13/)。

## 旧款串口接收包与查询预案

- 达妙旧版 Python SDK 的[分包函数](https://github.com/dmBots/motor-sdk/blob/main/Python%E4%BE%8B%E7%A8%8B/u2can/DM_CAN.py#L509-L525)用 16 字节、首尾 AA / 55；[接收解析](https://github.com/dmBots/motor-sdk/blob/main/Python%E4%BE%8B%E7%A8%8B/u2can/DM_CAN.py#L300-L319)从第 3–6 字节按小端取 CAN ID、第 7–14 字节取数据，编号从 0 算。程序仅将命令 0x11、格式字节 0x08 作为标准 8 字节数据候选。这里只用合成包验证分包规则，没有证明现场设备的型号、格式或速率。不能把 USB2CANFD、调试器串口、电机 UART 当成这种设备。
- 现场仅允许**准备方案，不得发送**。先确认设备型号、总线上其他发帧来源及适配器的电气模式。如将来确认静默观察没有可用帧，应先核实每台固件对独立状态查询的支持；当前不能把 LF 的版本结论推广到其余三台。现场另行确认前，保持不发查询。不要用使能、零力矩、读写寄存器或运行厂商运动示例来代替监听。
- [本次程序](../../../../tools/wheel_leg/hip_listen.py)没有 CAN 查询或控制的发送入口；离线回放只调用内存读取函数。接收器能检查格式和数值，不能排除所有同号同格式的其他流量，也不能据程序的零发送次数证明电气静默。
