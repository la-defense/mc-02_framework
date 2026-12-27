# 车型数据

[product.json](product.json) 是本分支唯一产品声明。`product` 表示车型，`role` 表示这块板负责的任务，`board` 表示硬件。`board: null` 不推断板型。只有 `configured: true` 且绑定交付预设，才允许构建产品。

| 要核实的量 | 实际来源 |
|---|---|
| 模块选择、确认状态 | [sentinel_build.cmake](sentinel_robot/sentinel_build.cmake) |
| 车型编号、电机与机构参数 | [sentinel_config.c](sentinel_robot/sentinel_config.c) 与[设备编号](sentinel_robot/sentinel_config.h) |
| 底盘尺寸、限值与人工映射 | [sentinel_chassis_config.c](sentinel_robot/sentinel_chassis_config.c) |
| 限制输入和标定 | [联测云台速率及死区](sentinel_robot/gimbal_input.c)、[通用命令的编码器与输入比例](sentinel_robot/vehicle_input_limits.h) |
| IMU 安装 | [安装修正和上行轴](sentinel_robot/imu_mount.c)，不代替开机标定。 |
| 只读识别 | [电机清单](sentinel_robot/sentinel_motor_ids.h)，只读登记不构成运行许可。 |

缺少配置时停止构建，不回退到主机夹具。改变机械参数前先核实实车记录。验证用 `python3 tools/workflow/verify_product.py`，不能用普通台架矩阵代替。
