# 车型数据

[product.json](product.json) 是本分支唯一产品声明。`product` 表示车型，`role` 表示这块板负责的任务，`board` 表示硬件。`board: null` 不推断板型。只有 `configured: true` 且绑定交付预设，才允许构建产品。

本分支的活动产品是 [mecanum_robot](mecanum_robot/README.md)，使用单块大疆 C 板同时处理两条 CAN。根目录预设只构建 F407，不能套用 MC-02 H723 的启动脚本或烧录任务。

主机回放直接编译本车源码。历史哨兵用例单独使用 `tests/fixtures/sentinel_robot`，不向本车提供数据。
