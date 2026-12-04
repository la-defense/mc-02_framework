# MC02-0168 验证依据

交付独立USB/SP只读诊断固件。上位机ROI冻结为e67c4d28ced2387d9db215ea675f19cf4fec67bd，源码未改。本任务撤回未完成的执行器接管修改，原整车基线50946cfb不变。初次软件交付阶段未连接、复位、烧录或写入机器人；后续板上结果及USB空闲回包修正见[MC02-0169证据](../MC02-0169-evidence/README.md)。

## 软件检查

| 检查 | 结果 | 原始记录 |
| --- | --- | --- |
| WSL Debug完整回归 | 939/939 | build/MC02-0168/debug-2.log |
| WSL Release完整回归 | 939/939 | build/MC02-0168/release-2.log |
| ARM protocol-observer-rel构建 | 通过 | build/MC02-0168/arm-0.log |
| bench_safe源码、符号和接收派发检查 | 通过，无执行器控制入口 | build/MC02-0168/profile-0.log |
| robot与UART禁止组合 | 均由CMake拒绝 | build/MC02-0168/reject-robot.log、reject-uart.log |
| ELF符号离线解析 | Build ID及诊断记录地址可解析，无探针访问 | build/MC02-0168/elf-observer-addresses.json |
| 原样上位机Linux伪终端检查 | 65帧，CRC通过，无mode2，退出末帧mode0 | build/MC02-0168/upstream-pty/report.json |
| TODO与文档链接 | 通过，缺失链接0 | verify.py --fast的todo／docs阶段 |
| 工具集合 | 221项中216通过、4跳过、1导入错误 | verify.py --fast的tools阶段 |

工具集合的导入错误来自既有test_referee_interaction_sim缺少独立仓库包referee_sim_app；未修改该依赖或将此项标为通过。新增只读回读与中立帧工具的5项离线测试均通过。初轮主机回归发现新测试目标漏配统一格式检查，已补齐并重新完成上述两种完整回归。

测试覆盖：0／1／2模式仅记录；六个浮点字段逐项NaN、无穷大和诊断超范围；原始50／51ms边界；uint32回绕；坏CRC不续期；分包首字节时间；USB重连清有效数据；历史保留；只读回读奇偶序号与版本拒绝。生产USB测试直接运行usb_transport、master_process和SP解析器。伪终端中原样gimbal_test发出的帧也被加入生产解析回归，其mode1下yaw=1rad，其余字段0；不代表实际机械运动通过。

## 产物身份与资源

产物：Basic_Framework_MC02_protocol_observer_bench_safe.elf／bin／hex。

- GNU Build ID：fc921b61978a8710c3b089b09b9493467f2070e8。
- ELF SHA256：a34a3554d8e46f760f7f26af681ad085379cc5eb9edc81cba9167e2b8dd2208b。
- FLASH：247944 B／768 KiB；主RAM：117872 B／128 KiB；DTCM：14720 B／128 KiB；D2：23 KiB／32 KiB。
- 诊断记录vision_protocol_observer：112字节，magic=0x4F425331，schema_version=1。
- 构建技能脚本缺少tool_config，改用仓库原生CMake预设；没有安装依赖或修改上位机。

## 复现入口

```text
cmake --preset protocol-observer-rel
cmake --build --preset protocol-observer-rel -j4
python3 tools/workflow/check_firmware_profile.py build/wsl/protocol-observer-rel/Basic_Framework_MC02_protocol_observer_bench_safe.elf --profile bench_safe --role single --ui-disabled --build-dir build/wsl/protocol-observer-rel --nm arm-none-eabi-nm
python3 tests/tools/test_protocol_observer_read.py
```

主机配置使用tests/host，分别以Debug和Release构建并运行ctest。所有原始输出存于build/MC02-0168；任务范围见[规格](../../specs/restar-roi-usb-observer.md)，教学说明见[第38篇](../../../学习笔记/38-USB协议观察与执行器隔离.md)。

下一次板上验收使用本诊断固件、独立USB虚拟串口和只读探针。先验证发送中立帧时接收计数增加，再停止发送等待至少50ms，核对fresh=0、sample全零且last_frame保留。实际串口号、连接状态、烧录及硬件收发均未在本轮确认。

本记录中的fc921b61是首次软件交付映像。当前板上已换为MC02-0169修正版ad10dbed，避免无人打开串口时耗尽USB恢复；最新产物和板上结果按MC02-0169证据使用。
