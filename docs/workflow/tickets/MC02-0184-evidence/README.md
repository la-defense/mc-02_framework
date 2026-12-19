# MC02-0184 | 哨兵综合视觉恢复 200 Hz 自动状态上行

关联[综合视觉规格](../../specs/commissioning-integrated-vision.md)。2026-12-19，本机完成修改；新候选尚未烧录。

## 问题

`standard_mpc` 的 `io::Gimbal gimbal(config_path)` 在构造时等待第一个状态帧（`queue_.pop()`），而 `sentry` 的 `commissioning/integrated_vision` 在 [RobotTask](../../../../application/robot.c) 中把 `VisionSend()` 限制为 `vision_status.online && vision_status.has_valid_frame && vision_status.rx_count != 0`。`has_valid_frame` 和 `rx_count` 只有收到合法 PC 帧后才会成立，所以两端都在等对方先发第一包。

## 改动

- [application/robot.c](../../../../application/robot.c) 删除 `VisionGetStatus()` 和 `online`、`has_valid_frame`、`rx_count` 门控，只保留 `RobotBuildModuleStarted(ROBOT_MODULE_VISION)` 保护；两个 commissioning 视觉配置共用的 5 ms `RobotTask` 每拍调用 `VisionSend()`，名义 200 Hz。
- 不改 43 字节 SP 状态帧、CRC、`VisionUpdateTx()` 内容、视觉控制的 50 ms 期限、角度范围、接管或安全规则。`MC02_BENCH_PROTOCOL_OBSERVER` 的收帧门控仍在观察器构建中保留。
- 新增 [vision_auto_send_test.c](../../../../tests/host/vision_auto_send_test.c)：非观察器 SP 组合在 `rx_count=0`、无有效帧时仍能提交 43 字节 CRC 正确的状态帧。新增 [源代码约束回归](../../../../tests/tools/test_vision_uplink_policy.py)：拒绝改回 `VisionGetStatus`/`online`/`has_valid_frame`/`rx_count` 门控，并检查诊断周期仍为 5 ms。
- 更新综合视觉和仅云台视觉规格、`docs/学习笔记/38-USB协议观察与执行器隔离.md` 与索引。旧门控原为防无人读取 USB IN 超时而设；删门后 100 ms 发送超时与三次 USB 重建上限未变，这一取舍需现场复核。

## 验证

- WSL Ubuntu-22.04：`python3 tools/workflow/verify.py --host --build-root /home/mc02/build/mc02-0184 --parallel 4` 通过，Debug、Release 各 **947/947**，退出 0，用时 296.6 s。CTest 日志 `build/MC02-0184-auto-uplink/host-debug-ctest.log` SHA-256 `4b8839967ec9272d5f0563c5b88c74f7fe2257319d4b0b5e0f7a75b869c43ce5`，`host-release-ctest.log` SHA-256 `11c100caebc9f8ad5b5166af445082d2204e62eb4baa87ea96ccd7a3e3a1fc16`。
- `python3 tools/workflow/verify.py --fast --build-root /home/mc02/build/mc02-0184 --parallel 4`：TODO 通过；文档 245 个、链接 2860 条，缺失 0、提醒 17；工具测试 248 项，4 项跳过，`OK (skipped=4)`，退出 0。新增的 [视觉上行策略测试](../../../../tests/tools/test_vision_uplink_policy.py) 在删除门控前失败、删除后通过；新增的 `production_vision_auto_send_before_rx` 在 Debug／Release 各有 1 个用例通过。日志 `build/MC02-0184-auto-uplink/verify-fast.log` SHA-256 `2593fdb0b5fc1628366737c981c9dfebf08d4fb59fb1c83941555a231bef468b`。
- 综合视觉 ARM 构建：`cmake --preset commission-integrated-vision-rel -B /home/mc02/build/mc02-0184/arm -DCMAKE_EXPORT_COMPILE_COMMANDS=ON`、`cmake --build ... --parallel 4` 和 `check_firmware_profile.py --profile commissioning --commissioning-target integrated_vision --role single --vision-transport usb --ui-disabled ...` 均退出 0；profile 输出 `PASS: commissioning/single linked profile, receive consumers, and selected sources`。日志 `build/MC02-0184-auto-uplink/verify-arm.log` SHA-256 `80f8c60cdd34e448b32b3cb3f72ddf354a94dd22715b09de31656ddc87043bc0`。
- 新候选 ELF：3,736,588 字节，SHA-256 `fb8410f52f2c852871da42b934a88a2cc4aca61e94284e458a6b633f8a778198`，Build ID `60460fd1c97ba643d1fd5c569abbe36f6d21e951`；BIN：304,872 字节，SHA-256 `62cab92aed8fc85ebf16d5362b8d77375c0f92fdff15dbbb37dee579c9f83e26`。加载结束（不含）`0x0804A6E8`，RAM 仍为 124,784/131,072 字节（95.20%），未验证任务栈余量。

## 清单与产物

`firmware/latest/manifest.json` 顶层对应源码 `a5d200673ed42841762c7f1ff9ce727de9877579` 的新候选：`flashed=false`，Build ID `60460fd1c97ba643d1fd5c569abbe36f6d21e951`；`last_flash` 仍保留 MC02-0182 已烧录的 `54724881…`。提交后增量重建无工作，ELF 经 `objcopy` 得到的 BIN 与归档件相同；`check_product_layout.py` 通过。

## 未做

本轮不烧录。未在上位机进程、真实 USB CDC 或实车上验证 200 Hz 状态帧的到达率、`standard_mpc` 的首帧解锁或 USB 超时/恢复计数；这些仍待现场确认。
