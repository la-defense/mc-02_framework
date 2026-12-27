# MC-02 · STM32H723VG

- 只改车辆接线、启用模块或标定参数：先去 [车型配置](../../../vehicle/README.md)，不要重新生成底层工程。
- 改上电顺序和任务：读 [实际入口](startup/board_entry.c) 和 [默认任务](startup/scheduler.c)。
  [生成区 main.c](cubemx/Core/Src/main.c) 保留时钟和时基回调，不是本工程的 `main()` 定义。
- 改板级绑定：[句柄与资源](bsp/bindings/)、[外设适配](bsp/adapters/)、[平台接口](../api/)。
- 改外设生成输入：从 [重新生成规则](regeneration/README.md) 开始。只允许脚本将缺失的已审核输出恢复到 [cubemx](cubemx/)。
- 查构建：[处理器档](target.json)、[编译和链接](firmware.cmake)、[参数页边界](bsp/flash/bsp_flash.md)、[调试配置](debug/)。

同一板型不能代替产品选择。只有已配置的分支可以用根目录的固件工程；主线和两条步兵线不提供固件兜底。
