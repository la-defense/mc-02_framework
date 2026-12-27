# 框架维护入口

业务逻辑在[应用](../application/README.md)，产品声明、数据和安装修正在[车型](../vehicle/README.md)。一个改动归哪条分支，取决于它解决的问题，不由所在目录决定。

| 需要改什么 | 首先看哪里 | 不能做什么 |
|---|---|---|
| 公共类型、角色、资源 | [契约](contracts/)和[逻辑资源](platform/api/platform_resources.h) | 把具体控制器句柄塞进车型数据 |
| 通用算法、设备协议 | [组件](modules/README.md)和[基础工具](common/) | 让通用对象依赖板级后端或主机替身 |
| 车型数据校验、功能组合 | [配置校验](runtime/config/vehicle_validation.c)、[组合](runtime/composition/) | 按分支名猜车型，或从私有配置目录选默认产品 |
| 启动、周期、故障恢复 | [启动](runtime/startup/)、[任务](runtime/tasks/)、[监测](runtime/monitoring/)、[恢复](runtime/recovery/) | 用应用功能开关代替安全保护 |
| 外设、内核和资源绑定 | [板级接口与两种板型](platform/README.md) | 把手写启动或业务逻辑放回 CubeMX 生成区 |
| 编译、选源、链接 | [产品检查](build/mc02_product.cmake)、[源码清单](build/mc02_firmware_sources.cmake)、[隔离目标](build/mc02_targets.cmake) | 用目录扫描自动编入新增源码 |

## 怎样跟一次调用

以板间通信为例：从[应用话题桥](../application/topics/robot_can_bridge.c)到[链路](modules/communication/can/can_topic_link.c)，
再经[公共 CAN 接口](platform/api/platform_can.h)进入板级后端。要换芯片，不改协议里的消息编号。
[双板检查](../tests/portable/README.md)验证前两层和接口调用，不会连入 H723 的驱动。

这里的分层不是把所有源文件改成同一个目标。任务和启动协调仍会调用公开的应用入口，消息契约仍用到应用的消息和几何类型。
明确进入通用清单的实现必须通过头依赖检查。实车镜像另有平台、系统库和应用组合，最终以命令清单和链接产物为准。
