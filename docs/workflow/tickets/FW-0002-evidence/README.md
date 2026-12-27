# FW-0002：不依靠面板提供诊断

台架原来的面板任务同时负责绘图、按键、人工标定和采样。删掉整个任务会让 CPU、栈及 CAN 的观测一起消失，所以先分出 `runtime_stats`。普通台架的 `stats` 用原来的低优先级和 1024 字栈。统计失败只报降级，缺了采样不能冒充新记录。两个哨兵产品预设原本不启用面板，不增加周期任务。

## 哪些行为不能改变

- 不再有板载显示、专用字体、按键事件、显示自测和运行中人工重标定入口。旧的启用参数会明确报错。主机测试仍可直接验证 BMI088 的底层标定服务。开机标定、参数检查、无效标定时的安全限制、裁判客户端 UI 均不由面板开关决定。
- 保留模块位 11、健康及观测记录的旧位置、任务诊断资源 6、日志事件编号。`0x1E09` 不再发送。读旧 ELF 仍按 `lcd_stats_layout` 解析，新 ELF 使用 `runtime_stats_layout`；不能解析的 ELF 不猜地址。
- 没有因删除面板改变供电、释放 PB10/PB11 或恢复 I²C2。保留 VIN 的 ADC 通道顺序、SPI2 的 IMU 失败处理以及 SPI1/SPI2 之间的资源隔离。

## 回归核对

主线在 Ubuntu 22.04 执行 `python3 tools/workflow/verify.py --host --parallel 3`：改前 Debug、Release 各 944 项，改后各 930 项，均通过。比对 `ctest --show-only=json-v1` 的名称而非只看总数。现有台架 Debug、RelWithDebInfo ELF 的新旧字段选择实测分别为 29 和 32 个 RTOS 字段；性能读取均保留 23 个字段。两条哨兵按各自真实预设通过编译和产物校验，`mc02-selected-sources.txt` 与各自原版相同。无实机、时序或传感器精度结论。

新增四项：`production_feature_startup_adc_only`（不为显示启动 SPI1）、`production_spi_init_failure_isolation`（注入两个控制器的时钟与引脚失败）、`production_task_creation_aux-stats`（统计降级）、`production_runtime_stats_publication`（任务换序、回绕、后端半次失败、栈及 CAN 日志）。

只退出以下 18 个面板场景；原 SPI 失败隔离和 ADC 选择已有独立用例。各分支最终结果另见 FW-0006。

- `production_feature_startup_lcd_diag`
- `production_lcd_boundaries`
- `production_lcd_deadline-stop`
- `production_lcd_diagnostic_failure_releases_ui`
- `production_lcd_invalid`
- `production_lcd_invalid_sample_cancels_key`
- `production_lcd_numbers`
- `production_lcd_referee_group_freshness`
- `production_lcd_rising_edge_timing`
- `production_lcd_select_clock_boundary`
- `production_lcd_send-failure`
- `production_lcd_timeout-context`
- `production_lcd_ui-cache-recovery`
- `production_lcd_ui-last-send-failure`
- `production_lcd_ui-status`
- `production_task_creation_aux-lcd`
- `production_task_creation_core-lcd`
- `production_task_creation_disabled-lcd`

旧说明留在[历史资料](../../../history/retired-lcd/README.md)。历史任务和验收记录不重编号，不把取消的面板功能改成“通过实测”。状态只在 [TODO](../../../../.Doc/TODO.md) 维护。
