# 麦轮步兵视觉口：大疆 C 板 micro USB

用**能传数据的 micro USB 线**把 C 板直接接到视觉主机。正常启动应用，不进 DFU。主机应枚举出 CDC-ACM 虚拟串口。外壳 **UART2** 仍是日志口（USART1，PA9 发、PB7 收），不要把视觉线接到这里。[C 板手册第 10、13、19 页](https://rm-static.djicdn.com/tem/35228/RoboMaster%20%20开发板%20C%20型用户手册.pdf#page=10) · [大疆 CDC 示例](https://github.com/RoboMaster/Development-Board-C-Examples/blob/59d12b1adcd321dbf1f9e9166aef5eb95ab657bf/20.standard_robot/Src/usb_device.c#L71-L84)

## 枚举失败时按顺序检查

| 检查项 | 应看到的配置 | 依据 |
|---|---|---|
| 引脚和时钟 | PA11 为 D−、PA12 为 D+，均用 AF10。使能 GPIOA 和 OTG_FS 时钟。12 MHz 外部晶振经 PLL 得到 USB 时钟 12 ÷ 6 × 168 ÷ 7 = 48 MHz。USB 全速为 12 Mbit/s。 | [引脚](https://github.com/RoboMaster/Development-Board-C-Examples/blob/59d12b1adcd321dbf1f9e9166aef5eb95ab657bf/20.standard_robot/Src/usbd_conf.c#L71-L94) · [时钟](https://github.com/RoboMaster/Development-Board-C-Examples/blob/59d12b1adcd321dbf1f9e9166aef5eb95ab657bf/20.standard_robot/standard_robot.ioc#L527-L555) |
| 角色与上拉 | 只做设备，使用 F407 内置全速 PHY。D+ 上拉由芯片控制，不另接上拉电阻。连接时软断开位 `DCTL.SDIS` 应为 0。 | [ST RM0090 第 1232–1235 页](https://www.st.com/resource/en/reference_manual/rm0090-stm32f407-advanced-armbased-32bit-mcus-stmicroelectronics.pdf#page=1232) · [第 1292 页](https://www.st.com/resource/en/reference_manual/rm0090-stm32f407-advanced-armbased-32bit-mcus-stmicroelectronics.pdf#page=1292) |
| 供电检测 | 该板 PA9 用作日志 TX，**不要把 USB 5 V 接到 PA9**。大疆示例关闭硬件 VBUS 检测。F407 上 `GCCFG.NOVBUSSENS=1` 使内核始终认为 VBUS 有效，不代表主机仍在线。 | [C 板引脚](https://rm-static.djicdn.com/tem/35228/RoboMaster%20%20开发板%20C%20型用户手册.pdf#page=19) · [大疆配置](https://github.com/RoboMaster/Development-Board-C-Examples/blob/59d12b1adcd321dbf1f9e9166aef5eb95ab657bf/20.standard_robot/Src/usbd_conf.c#L334-L343) · [ST 寄存器说明](https://www.st.com/resource/en/reference_manual/rm0090-stm32f407-advanced-armbased-32bit-mcus-stmicroelectronics.pdf#page=1278) |

**供电限制**： [ST AN4879 §2.6](https://www.st.com/resource/en/application_note/an4879-usb-hardware-and-pcb-guidelines-using-stm32-mcus-stmicroelectronics.pdf#page=11)允许纯 USB 供电设备省去 VBUS 检测，要求独立供电设备检测 VBUS。原板沿用关闭检测的做法时，车载供电下不能保证拔线立即触发卸载回调。应分别核对裸板枚举和车载供电下的断线、重连；软件超时不能代替电气合规验证。

## TinyUSB 0.21.0 接入核对

固定版本 [`dae3f9a3`](https://github.com/hathach/tinyusb/blob/dae3f9a366bfcddbf9dcf1b48d7500286a849539/LICENSE)。采用 MIT 许可，分发时保留版权声明、许可文本和[驱动文件中的原作者声明](https://github.com/hathach/tinyusb/blob/dae3f9a366bfcddbf9dcf1b48d7500286a849539/src/portable/synopsys/dwc2/dcd_dwc2.c#L1-L25)。

- **选端口。** `CFG_TUSB_MCU=OPT_MCU_STM32F4`，`CFG_TUSB_RHPORT0_MODE` 取 `OPT_MODE_DEVICE | OPT_MODE_FULL_SPEED`，`CFG_TUD_CDC=1`，`CFG_TUD_VBUS_DETECT_HW=0`。DWC2 驱动据此关闭 F407 的 VBUS 检测；不要照搬会重配 PA9 的通用示例。见 [F4 端口表](https://github.com/hathach/tinyusb/blob/dae3f9a366bfcddbf9dcf1b48d7500286a849539/src/portable/synopsys/dwc2/dwc2_stm32.h#L144-L170)、[检测位](https://github.com/hathach/tinyusb/blob/dae3f9a366bfcddbf9dcf1b48d7500286a849539/src/portable/synopsys/dwc2/dwc2_stm32.h#L329-L346)、[示例 PA9 配置](https://github.com/hathach/tinyusb/blob/dae3f9a366bfcddbf9dcf1b48d7500286a849539/hw/bsp/stm32f4/family.c#L166-L193)。
- **分开处理中断与收发。** 裸机用 `CFG_TUSB_OS=OPT_OS_NONE`，提供毫秒时基。OTG_FS 中断交给设备栈，主循环调用 `tud_task_ext(0, false)` 处理事件，不等主机打开端口。见 [TinyUSB 时基与中断](https://github.com/hathach/tinyusb/blob/dae3f9a366bfcddbf9dcf1b48d7500286a849539/src/tusb.c#L52-L162)、[设备事件循环](https://github.com/hathach/tinyusb/blob/dae3f9a366bfcddbf9dcf1b48d7500286a849539/src/device/usbd.c#L688-L729)。
- **能打开端口却没数据时，先查主机状态。** CDC 默认 115200、8N1 是线路参数，不改变 USB 速率。`tud_cdc_connected()` 还检查 DTR；主机没置 DTR，不等于端点不可用。用 `tud_cdc_ready()` 检查收发端点；短帧写入后调用 `tud_cdc_write_flush()`。接收按字节流处理。见 [CDC 状态](https://github.com/hathach/tinyusb/blob/dae3f9a366bfcddbf9dcf1b48d7500286a849539/src/class/cdc/cdc_device.c#L134-L149)、[线路参数](https://github.com/hathach/tinyusb/blob/dae3f9a366bfcddbf9dcf1b48d7500286a849539/src/class/cdc/cdc_device.c#L243-L254)、[发送缓冲](https://github.com/hathach/tinyusb/blob/dae3f9a366bfcddbf9dcf1b48d7500286a849539/src/tusb.c#L401-L442)。
- **拔线后检查旧指令是否失效。** 主机暂停、USB 复位和物理拔线不是同一个事件。不能用“已枚举”代替有效帧时限；恢复后要等新数据。见 [VBUS 与卸载回调](https://github.com/hathach/tinyusb/blob/dae3f9a366bfcddbf9dcf1b48d7500286a849539/src/device/usbd.h#L36-L53)、[事件分派](https://github.com/hathach/tinyusb/blob/dae3f9a366bfcddbf9dcf1b48d7500286a849539/src/device/usbd.c#L712-L799)。

以上只核对传输层资料，未连接实车。
