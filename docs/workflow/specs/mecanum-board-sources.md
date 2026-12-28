# 大疆 C 板：核对接线、反馈和安装方向

[单板步兵规格](mecanum-infantry.md)按本车接线给电机编号。页码以 PDF 阅读器为准。以下为资料核对结果，未连接实车。

板级使用 [ST CMSIS Device F4 v2.6.12](https://github.com/STMicroelectronics/cmsis-device-f4/tree/8c79dcf2f1d866d139a5d66240083ae6194b6dd1) 中 F407 所需的三个头文件、启动汇编和系统时钟文件，保留[原始许可](../../../third_party/mecanum/STM32F4xx/LICENSE.md)。寄存器可查 [RM0090](https://www.st.com/resource/en/reference_manual/rm0090-stm32f407-advanced-armbased-32bit-mcus-stmicroelectronics.pdf)。加速度计读操作先收一个空字节；陀螺仪的数据就绪脉冲短于控制周期，分别由 PC4、PC5 记录，见[仓库内的 BMI088 手册](../../reference/devices/bmi088/bmi088-datasheet.pdf)第 38、45、48 页。

## 先认接口

[原理图第 3、5 页](https://rm-static.djicdn.com/tem/35228/RoboMaster%20开发板C型原理图&位号图.zip)标出 STM32F407IGH6TR 和 12 MHz 晶振。[大疆时钟例程](https://github.com/RoboMaster/Development-Board-C-Examples/blob/59d12b1adcd321dbf1f9e9166aef5eb95ab657bf/20.standard_robot/Src/main.c#L185-L208)用 HSE，PLL 的 M/N/P/Q 为 6/168/2/7，系统时钟 168 MHz，APB1 为 42 MHz，APB2 为 84 MHz。

| 接口 | 核对方法 | 依据 |
|---|---|---|
| CAN1 / CAN2 | CAN1：PD0 收、PD1 发，两针依次 L / H。CAN2：PB5 收、PB6 发，四针依次 5V / GND / H / L。均为 AF9。 | [C 板手册第 14、19–20 页](https://rm-static.djicdn.com/tem/35228/RoboMaster%20%20开发板%20C%20型用户手册.pdf#page=14)、[ST 复用表 9](https://www.st.com/resource/en/datasheet/stm32f407ig.pdf#page=64) |
| 总线速率 | 两路均为 1 Mbit/s。例程以 42 MHz ÷ 3 ÷ (1 + 10 + 3) 计算位速率，SJW 取 1 tq。 | [大疆 CAN 例程](https://github.com/RoboMaster/Development-Board-C-Examples/blob/59d12b1adcd321dbf1f9e9166aef5eb95ab657bf/20.standard_robot/Src/can.c#L35-L67) |
| 遥控 DBUS | USART3，PC11 收，AF7。C 板已反相。DT7/DR16 每帧 18 字节，标称 14 ms，100000 波特、8 数据位、偶校验、1 停止位。F4 配 9 位字长加偶校验才保留 8 位数据。 | [板上反相电路](https://rm-static.djicdn.com/tem/35228/RoboMaster%20%20开发板%20C%20型用户手册.pdf#page=15)、[遥控手册第 5–6 页](https://rm-static.djicdn.com/tem/09f88aafe7ae51516874829340553427.pdf#page=6)、[ST 数据位表](https://github.com/STMicroelectronics/stm32f4xx-hal-driver/blob/fc6e7d820491b7bd42758024cdf07902caf4a9f8/Src/stm32f4xx_hal_uart.c#L241-L252) |
| 外壳 UART2 / UART1 | **外壳 UART2** 是四针 USART1（PA9 发、PB7 收，AF7），针脚依次 RX / TX / GND / 5V；**外壳 UART1** 是三针 USART6（PG14 发、PG9 收，AF8），依次 GND / TX / RX。 | [C 板手册第 13、19 页](https://rm-static.djicdn.com/tem/35228/RoboMaster%20%20开发板%20C%20型用户手册.pdf#page=13) |
| 指示灯与按键 | PH10 蓝、PH11 绿、PH12 红，高电平亮。用户键 KEY 是 PA0，按下为低，别与复位键混用。 | [C 板手册第 8、11、19 页](https://rm-static.djicdn.com/tem/35228/RoboMaster%20%20开发板%20C%20型用户手册.pdf#page=8) |
| BMI088 | SPI1，AF5，PB3 时钟、PB4 MISO、PA7 MOSI。加速度计 / 陀螺仪的低有效片选为 PA4 / PB0，数据就绪为 PC4 / PC5。模式 3，时钟不超过 10 MHz；PF6 是加热控制。 | [C 板手册第 17、20 页](https://rm-static.djicdn.com/tem/35228/RoboMaster%20%20开发板%20C%20型用户手册.pdf#page=17)、[大疆 SPI 例程](https://github.com/RoboMaster/Development-Board-C-Examples/blob/59d12b1adcd321dbf1f9e9166aef5eb95ab657bf/20.standard_robot/Src/spi.c#L35-L45) |

## 抓包时先分总线，再看标识符

下表为标准数据帧，DLC 8。命令槽从字节 0 起算，每个有符号值占两字节，高字节在前。仅观察反馈时不需要发控制帧。

| 总线、设备 | 预期反馈 | 对应控制帧与槽位 |
|---|---|---|
| CAN1 四轮 M3508，右前 / 左前 / 左后 / 右后 | 0x201 / 0x202 / 0x203 / 0x204 | 0x200，依次占字节 0–1 / 2–3 / 4–5 / 6–7 |
| CAN1 Yaw GM6020，ID 1 | 0x205 | 电流模式 0x1FE，字节 0–1 |
| CAN2 Pitch GM6020，ID 2 | 0x206 | 电流模式 0x1FE，字节 2–3 |
| CAN2 两个 M3508 和拨盘 M2006，ID 1 / 4 / 7 | 0x201 / 0x204 / 0x207 | 只读。拨盘的 0x1FF 与 GM6020 电压命令同号，不发送。 |

[GM6020 手册 v1.4 第 6–8 页](https://rm-static.djicdn.com/tem/17348/RoboMaster%20GM6020直流无刷电机使用说明20231013.pdf#page=7)：电机固件须 ≥ 1.0.11.2，用 RoboMaster Assistant ≥ 2.7 打开电流环。ID 1–4 的电流指令为 0x1FE，±16384 对应 ±3 A；电压指令为 0x1FF，范围 ±25000。两种模式反馈均为 0x204 + ID，**仅凭反馈 ID 无法确认模式**。电流模式收到电压指令时，电机会亮橙色警告灯。

[C620 手册第 31–33 页](https://rm-static.djicdn.com/tem/17348/RoboMaster%20C620无刷电机调速器使用说明（中英日）V1.01.pdf#page=32)与 [C610 手册第 8–9 页](https://rm-static.djicdn.com/tem/RM%20C610无刷电机调速器使用说明%20发布版.pdf#page=8)：反馈 ID 均为 0x200 + 电调号。三类反馈的前四字节分别是机械角计数（0–8191）和转速（rpm）；`DATA[6]` 在 GM6020、C620 上是温度，在 C610 上无定义。

## USB 朝前时怎样判断轴向

板随 Pitch 转动。按[QDU-Robomaster 战队的坐标系规范](https://qdu-robomaster.github.io/coordinate-system-standard)，正面朝上时，传感器 +Y 朝 micro USB，+Z 向上。[大疆例程](https://github.com/RoboMaster/Development-Board-C-Examples/blob/59d12b1adcd321dbf1f9e9166aef5eb95ab657bf/20.standard_robot/application/INS_task.c#L43-L46)将传感器三轴按 `(+Y, −X, +Z)` 换算，未注明 USB 朝向。USB 朝前且本体系按前、左、上排列时，正面朝上的候选映射为 `(+Y, −X, +Z)`，翻面后为 `(+Y, +X, −Z)`，加速度与角速度用同一组轴。

只在电机无驱动时检查。[博世 BMI088 手册第 56 页](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmi088-ds001.pdf#page=56)给出静止时重力与读数的关系。水平静止时先看变换后 Z 是否接近 +1 g，再手动左转看 Z 角速度是否为正、抬头看 Y 角速度是否为负。只看重力不能确认水平两轴；方向不符时先检查安装和映射。
