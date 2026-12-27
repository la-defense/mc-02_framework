# 车型数据

[product.json](product.json) 是本分支唯一产品声明。`product` 表示车型，`role` 表示这块板负责的任务，`board` 表示硬件。`board: null` 不推断板型。只有 `configured: true` 且绑定交付预设，才允许构建产品。

[轮腿资料](wheel_leg_robot/README.md)是步兵底盘的只读记录和离线输入，不是完整产品配置。板型尚未确认。

主机测试显式使用隔离的历史样本，不从目录是否存在猜产品。根工程保持未配置。
