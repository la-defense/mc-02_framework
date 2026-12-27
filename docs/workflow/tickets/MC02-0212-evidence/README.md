# MC02-0212：哨兵综合视觉版，两种非零模式都只跟踪

预设 `commission-integrated-vision-rel`，生成配置标识 `integrated_trk`。这份固件编入遥控底盘、USB/SP、三轴云台、滑模控制器和 DJI、达妙电机驱动。没有摩擦轮和拨弹驱动，右上档也不再请求发射。独立的人工整车预设不变。详见[协议约定](../../specs/commissioning-integrated-vision.md)、[开关表](../../specs/integrated-vehicle-remote.md)和[学习笔记](../../../学习笔记/33-受限整车联测与统一人工来源.md)。

**本票只在本机编译和验证。** 后续 [MC02-0213](../MC02-0213-evidence/README.md) 已烧录本版并独立核对启动身份。[MC02-0208](../MC02-0208-evidence/README.md) 写入的 MC02-0207 收到 `mode=2` 仍会请求发射。文件名、帧长和 CRC 都不能区分新旧语义。请核对[清单](../../../../firmware/latest/manifest.json)和实际板上 Build ID，不要向旧板或身份不明的主控发送 2。

## 角速度和角加速度接在哪里

MC02-0207 收到了四个导数，但[命令任务](../../../../application/cmd/vehicle/commissioning_integrated_cmd.c)按模式筛选，只有 1 能把导数交给云台。MC02-0212 保留原模式编号和计数，选中 1、2 后走同一个运动分支。两种编号互换不重置轨迹；若提交前收帧已变，本拍撤销，下一拍重新取完整帧。

- [转换](../../../../application/vision/vision_control.c)检查六个有限值、目标行程和原始接收时间，统一换算角度单位。`mode=0`、失联和命令过期交回有效遥控档，不保留旧导数。
- [云台任务](../../../../application/gimbal/gimbal.c)取出同帧参考。小 yaw 使用扣除大轴世界角速度后的速度，大 yaw 仍负责追中。pitch 的角、速度和加速度沿用同一方向约定。[滑模函数](../../../../framework/modules/control/gimbal_smc.c)用参考速度形成速度误差，限幅后的加速度进入等效控制项。本次未调增益、配平、力矩或行程。
- 导数最多保留 20 ms，合法角度最多保留 50 ms。切源首拍、越界回程不使用外部导数；仍在角度限速中的轴不使用终点导数。另一轴独立判断。快速大幅跳变仍可能有一段只跟踪规划角，不能据此认定丢帧。
- [构建](../../../../framework/build/mc02_firmware_sources.cmake)移除机构驱动，[控制策略](../../../../framework/runtime/safety/robot_control_policy.c)只认底盘和云台。测试分别在选择和最终提交时注入异常机构许可，两次均撤销运动。

## 实际驱动接口的主机对照

[命令侧](../../../../tests/host/application/commissioning/commissioning_integrated_cmd_test.c)从解码后的内存样本起步，用[测试管道](../../../../tests/host/application/vision/check_tracking_chain.cmake)把发布的云台话题字段交给[订阅侧](../../../../tests/host/application/gimbal/gimbal_three_axis_test.c)。生产命令和云台任务参与计算，消息中心、反馈和电机用替身。每组目标角、实测角和基座转速固定为零，控制器从同样的初始状态起步。下表为第二拍驱动参考，两列单位不同。

| 本组唯一非零字段（IMU 正方向） | 模式 1：小 yaw / pitch | 模式 2：小 yaw / pitch |
| --- | ---: | ---: |
| 无 | 0 / 1.200 | 0 / 1.200 |
| `yaw_vel` | 36 / 1.200 | 36 / 1.200 |
| `yaw_acc` | 10 / 1.200 | 10 / 1.200 |
| `pitch_vel` | 0 / 1.176 | 0 / 1.176 |
| `pitch_acc` | 0 / 1.180 | 0 / 1.180 |

四个字段各自改变了对应轴的参考。固定反馈的测试没有测量实际力矩、机械运动、时延或上偏，不能用表中差值估算实车性能提升。没有启动上位机、串口、DAPLink 或 OpenOCD，本次对照不生成串口控制帧。只读采集工具对模式 2 的停止检查保持原样。

## 镜像与回归

| 项目 | 核对结果 |
| --- | --- |
| ELF Build ID | `8ef2914abbd8030f48dee4defb581536cc1d5836` |
| BIN | 304,560 字节，SHA-256 `e09065518a2102ce0922b30554ace20057ac870c9f5468ad886b387b4a5f2a18` |
| ELF | 3,721,188 字节，SHA-256 `24a4bd80aa9c968b8764c222c8fa6882fe49b4e475b9c0b8ef37170248b3b7ef` |
| 内存 | Flash 304,560 / 786,432 B；主 RAM 124,912 / 131,072 B，静态剩余 6,160 B，不代表运行时栈余量；参数区未占用 |
| 装载 | ELF 加载字节逐一等于 BIN。HEX 在 Build ID 和代码段之间省略 16 字节对齐空隙；仅将该空隙补零后与 BIN 一致 |
| 目标机代码 | 从交付 ELF 核对 15 对直接调用，包括整车周期、命令发布、云台订阅、滑模计算以及 DJI、达妙参考写入。未链接试算器、发射机构驱动或旧视觉发射入口 |

构建使用 WSL Ubuntu 22.04、ARM GCC 10.3.1、CMake 3.22.1 和 Ninja 1.10.1。构建辅助脚本缺少 `tool_config`，改用仓库原生 CMake 预设。源码和固件的对应关系由[交付清单](../../../../firmware/latest/manifest.json)保存；[核验数据](verification.json)包含模式对照、摘要和调用关系。

1. 原版 11 项基线通过；加入新断言后，旧策略、许可管理和模式 2 跟踪三项按预期失败。新代码 14 项聚焦回归和 14 项 ASan/UBSan 检查均通过。
2. 首轮完整主机测试发现源码选择检查无法解析跨行的条件宏。改用现有构建宏后，`verify.py --host` 的 Debug、Release 各通过 951 项。其中包括 81 种档位切换、两种非零模式交替、20/21/50/51 ms、无效导数、单轴限速和上限回程。
3. ARM 跟踪镜像通过 `check_firmware_profile.py`。对照原 MC02-0207 ELF，检查器正确拒绝旧机构符号。`verify.py --firmware` 验证两份裸板预设隔离及六个未确认正式配置的构建拒绝。未更改正式配置的确认门槛。
4. `verify.py --fast` 通过。工具共 303 项，299 项通过、4 项跳过。用发布编译参数另加 `-fstack-usage` 复编 8 个源文件，命令任务自身栈帧 1,088 B；这个值不含被调用函数和中断，不能当成整条任务的最大栈深。

原始日志在本机 `build/MC02-0212-tracking/`，没有提交到 Git。复查旧版本请从提交 `63f90e34` 的 `firmware/latest/` 取出匹配的 ELF、BIN 和清单到独立目录，勿与新文件混用。复制或回退本机文件不会改变主控版本。
