# 板级边界

- 应用和可复用组件从 [api](api/) 取得逻辑端口、时钟、同步和调度接口。不把 HAL 类型传到车上配置。
- [MC-02](mc02/) 的 [接线绑定](mc02/bsp/bindings/) 负责查找句柄；[适配器](mc02/bsp/adapters/) 调用板级实现。
- [启动层](mc02/startup/) 维护早期保护、任务创建和链接前需要的系统文件。[再生成规则](mc02/regeneration/) 限定外设工程的输入与输出。
- [大疆 C 板](rm-c/) 只提供目标编译档，未配置实车固件。
- [FreeRTOS](rtos/freertos/) 只实现内核相关部分。周期计算和监视策略分别在 [任务层](../runtime/tasks/) 和 [监视层](../runtime/monitoring/)。
- 旧的板级说明已[按原用途保留](../../docs/history/application/bsp.md)，不作为当前接线或启动依据。

`bsp_log_sources.def` 的编号和旧路径是已发布日志字典的一部分，按历史固件解码，不是现行源码清单。
