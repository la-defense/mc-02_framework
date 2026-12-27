# 应用开发入口

先读[本线产品声明](../vehicle/product.json)。`configured` 为 `false` 时，下面的文件可供开发或测试，不是已启用的整车入口。

| 要改什么 | 从哪里看 |
|---|---|
| 初始化、任务与模式选择 | [整车组织](robot.c) 按本次配置注册业务；运行层负责[调度前预检](../framework/runtime/startup/pre_scheduler.c)和[任务创建](../framework/runtime/tasks/robot_task_create.c)。 |
| 改本车命令 | [视觉整车命令](cmd/vehicle/commissioning_integrated_cmd.c)和[整车／导航命令](cmd/vehicle/commissioning_vehicle_cmd.c)是两个选择。以[本分支首页](../README.md)和实际预设为准。 |
| 输入转换、独立联测 | [常规命令](cmd/robot_cmd.c)、[人工输入换算](cmd/robot_manual_motion.c)、[联测入口](cmd/commissioning/)。不要把单机构联测或 `RobotCMDTask` 当作所有产品的主入口。 |
| 机构与反馈 | [底盘](chassis/chassis.c)、[云台](gimbal/gimbal.c)、[发射](shoot/shoot.c)。机构源码存在不代表固件选中了它，也不表示可以上电。 |
| 跨任务消息与诊断 | [消息布局](topics/robot_messages.h)、[话题注册](topics/robot_topics.c)、[双板桥接](topics/robot_can_bridge.c)、[诊断](diagnostics/)。改消息布局时同步检查编解码和双板兼容性。 |
| 接线、标定与模块选择 | [车型目录](../vehicle/README.md) 提供数据，[框架校验](../framework/runtime/config/vehicle_validation.c)负责拒绝不支持的编号、无效参数和不合法的人工映射。 |

旧的[应用层写作指引](../docs/history/application/APP层应用编写指引.md)与[上游说明](../docs/history/application/application.md)保留作历史参考。开发前按[五线职责](../docs/workflow/specs/branch-layout.md)选择提交位置。
