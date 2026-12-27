# USB复制传输与生命周期

本目录提供单CDC传输。公开入口为[usb_transport.h](usb_transport.h)，不暴露ST或HAL类型。业务先调用USBTransportInit注册长期回调，既有defaultTask调用USBTransportProcess管理启动／恢复，唯一接收任务调用USBTransportProcessRx解析数据。仅普通任务可以提交或推进；中断只通过内部入口登记。

接收固定8项，每项最多128字节；每轮最多处理4项。队列保存实际长度、原接收毫秒值、连续性编号和连接代号。端点存储可在中断返回后复用；业务回调中的数据地址只在回调期间有效。超长整块拒绝，丢块不继续拼接旧SP候选。

发送成功时复制到内部唯一在途数组，调用方随后可以改写原存储。忙时拒绝，不增加等待项；状态上行由下一周期重新组装最新内容。达到100ms未完成就失败，确认停止前保留数组；完成通知在普通任务中仅执行一次，接收者仍需自行确认业务是否处理。

USB复位、反初始化、暂停或断开会撤销旧连接。最多3次自动重建，连续60秒双方通信正常后补满额度；仅重新枚举不清次数。额度耗尽后等待主机重新配置；停止无法确认则保持隔离，等待系统重新初始化。详细规则及证据见[MC02-0062](../../../docs/workflow/tickets/MC02-0062.md)和[学习笔记16](../../../docs/学习笔记/16-USB-CDC虚拟串口通信.md)。

## 生成后如何保证 USB 不提前启动

当前 MC-02 使用单 CDC、内置全速 PHY，关闭 USB DMA 和 VBUS 检测。请按[固定版本的生成步骤](../../platform/mc02/regeneration/README.md)操作。原始模板不认识本工程的启动顺序，不能直接替换仓库里的源文件。

| 入口 | 约束 |
|---|---|
| [usb_device.c](../../platform/mc02/cubemx/USB_DEVICE/App/usb_device.c) | `MX_USB_DEVICE_Init` 只做空回调兜底，不直接启动 USB 库。 |
| [scheduler.c](../../platform/mc02/startup/scheduler.c) | 业务注册在前；默认任务调用 `USBTransportProcess` 启动和维护传输，不从控制任务或中断重建。 |
| [usbd_cdc_if.c](../../platform/mc02/cubemx/USB_DEVICE/App/usbd_cdc_if.c) | 按实际长度入队，报告重新武装的结果、配置、反初始化和真实发送完成。 |
| [usbd_conf.c](../../platform/mc02/cubemx/USB_DEVICE/Target/usbd_conf.c) | 时钟或 HAL 初始化失败时报告失败；保留复位、挂起、恢复、断连、FIFO 清理和 IRQ 接入。 |
| [源码清单](../../build/mc02_firmware_sources.cmake) | 登记传输核心和 H723 后端，观测标记对应实际参与编译的模块。 |

固定输入下由工具应用经核对的差异并校验输出，不需要手动补代码。若升级模板或改变引脚，先在独立副本审查变化，不能直接改预期哈希让检查通过。生成及链接检查不代表已在实板验证枚举、收发或故障恢复。
