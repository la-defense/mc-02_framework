# C 板依赖

这两个目录只服务本车。厂商文件按 Git 原始字节保存，改动板型配置去 [board/tusb_config.h](../../vehicle/mecanum_robot/board/tusb_config.h)，不要改第三方文件。

| 目录 | 版本 | 取用范围 |
|---|---|---|
| [STM32F4xx](STM32F4xx/LICENSE.md) | [ST CMSIS Device F4 v2.6.12](https://github.com/STMicroelectronics/cmsis-device-f4/tree/8c79dcf2f1d866d139a5d66240083ae6194b6dd1) | F407 启动汇编、系统时钟、设备头及许可证。内核头复用框架里的 CMSIS Include，不链接 H7 HAL。 |
| [tinyusb](tinyusb/LICENSE) | [TinyUSB 0.21.0](https://github.com/hathach/tinyusb/tree/dae3f9a366bfcddbf9dcf1b48d7500286a849539) | 设备栈、CDC、FIFO、无系统适配和 STM32 DWC2 全速控制器。保留 MIT 许可。 |

在本目录执行 `sha256sum -c SHA256SUMS`，应有 33 项通过。数据来自 [C 板资料](../../docs/workflow/specs/mecanum-board-sources.md)和 [USB 资料](../../docs/workflow/specs/mecanum-vision-sources.md)。不依赖本机其他工程的包含路径。
