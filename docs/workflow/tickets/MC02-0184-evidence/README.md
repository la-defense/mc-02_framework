# MC02-0184 | 哨兵综合视觉恢复 200 Hz 自动状态上行

关联[综合视觉规格](../../specs/commissioning-integrated-vision.md)。2026-12-19，本机完成修改并烧录、校验、复位；烧录后读到：在没有上位机读取 CDC 的情况下，自动上行 4 次提交后 USB 超时并进入 exhausted，因此 200 Hz 自动上行的现场验收仍未通过。

## 问题

`standard_mpc` 的 `io::Gimbal gimbal(config_path)` 在构造时等待第一个状态帧（`queue_.pop()`），而 `sentry` 的 `commissioning/integrated_vision` 在 [RobotTask](../../../../application/robot.c) 中把 `VisionSend()` 限制为 `vision_status.online && vision_status.has_valid_frame && vision_status.rx_count != 0`。`has_valid_frame` 和 `rx_count` 只有收到合法 PC 帧后才会成立，所以两端都在等对方先发第一包。

## 改动

- [application/robot.c](../../../../application/robot.c) 删除 `VisionGetStatus()` 和 `online`、`has_valid_frame`、`rx_count` 门控，只保留 `RobotBuildModuleStarted(ROBOT_MODULE_VISION)` 保护；两个 commissioning 视觉配置共用的 5 ms `RobotTask` 每拍调用 `VisionSend()`，名义 200 Hz。
- 不改 43 字节 SP 状态帧、CRC、`VisionUpdateTx()` 内容、视觉控制的 50 ms 期限、角度范围、接管或安全规则。`MC02_BENCH_PROTOCOL_OBSERVER` 的收帧门控仍在观察器构建中保留。
- 新增 [vision_auto_send_test.c](../../../../tests/host/application/vision/vision_auto_send_test.c)：非观察器 SP 组合在 `rx_count=0`、无有效帧时仍能提交 43 字节 CRC 正确的状态帧。新增 [源代码约束回归](../../../../tests/contracts/test_vision_uplink_policy.py)：拒绝改回 `VisionGetStatus`/`online`/`has_valid_frame`/`rx_count` 门控，并检查诊断周期仍为 5 ms。
- 更新综合视觉和仅云台视觉规格、`docs/学习笔记/38-USB协议观察与执行器隔离.md` 与索引。旧门控原为防无人读取 USB IN 超时而设；删门后 100 ms 发送超时与三次 USB 重建上限未变，这一取舍需现场复核。

## 验证

- WSL Ubuntu-22.04：`python3 tools/workflow/verify.py --host --build-root /home/mc02/build/mc02-0184 --parallel 4` 通过，Debug、Release 各 **947/947**，退出 0，用时 296.6 s。CTest 日志 `build/MC02-0184-auto-uplink/host-debug-ctest.log` SHA-256 `4b8839967ec9272d5f0563c5b88c74f7fe2257319d4b0b5e0f7a75b869c43ce5`，`host-release-ctest.log` SHA-256 `11c100caebc9f8ad5b5166af445082d2204e62eb4baa87ea96ccd7a3e3a1fc16`。
- `python3 tools/workflow/verify.py --fast --build-root /home/mc02/build/mc02-0184 --parallel 4`：TODO 通过；文档 245 个、链接 2860 条，缺失 0、提醒 17；工具测试 248 项，4 项跳过，`OK (skipped=4)`，退出 0。新增的 [视觉上行策略测试](../../../../tests/contracts/test_vision_uplink_policy.py) 在删除门控前失败、删除后通过；新增的 `production_vision_auto_send_before_rx` 在 Debug／Release 各有 1 个用例通过。日志 `build/MC02-0184-auto-uplink/verify-fast.log` SHA-256 `2593fdb0b5fc1628366737c981c9dfebf08d4fb59fb1c83941555a231bef468b`。
- 综合视觉 ARM 构建：`cmake --preset commission-integrated-vision-rel -B /home/mc02/build/mc02-0184/arm -DCMAKE_EXPORT_COMPILE_COMMANDS=ON`、`cmake --build ... --parallel 4` 和 `check_firmware_profile.py --profile commissioning --commissioning-target integrated_vision --role single --vision-transport usb --ui-disabled ...` 均退出 0；profile 输出 `PASS: commissioning/single linked profile, receive consumers, and selected sources`。日志 `build/MC02-0184-auto-uplink/verify-arm.log` SHA-256 `80f8c60cdd34e448b32b3cb3f72ddf354a94dd22715b09de31656ddc87043bc0`。
- 新候选 ELF：3,736,588 字节，SHA-256 `fb8410f52f2c852871da42b934a88a2cc4aca61e94284e458a6b633f8a778198`，Build ID `60460fd1c97ba643d1fd5c569abbe36f6d21e951`；BIN：304,872 字节，SHA-256 `62cab92aed8fc85ebf16d5362b8d77375c0f92fdff15dbbb37dee579c9f83e26`。加载结束（不含）`0x0804A6E8`，RAM 仍为 124,784/131,072 字节（95.20%），未验证任务栈余量。

## 上板烧录与复位只读

操作者确认四轮离地、主电源限流、发射机构物理断电、遥控档位和云台卸力。烧录前只读预检匹配旧 Build ID `54724881e46f68275ffc63474a8a4a453b309d26`，3 个样本 tick 126753→128208，state=1、ready=1、enable_requested=1，但 `functions=0`、`pitch_enabled=0`、`torque=0`、`fault_flags=0`、`vision_rx_count=0`。预检读到的开关为左2／右2（双下），与最初文字确认的左下／右中不同；经用户确认按当前双下安全状态继续。

2026-12-19 12:32:34.456～12:32:44.454 UTC，Horco CMSIS-DAP v2、100 kHz SWD，一次 `program {…/build/MC02-0184-flash/candidate.elf} verify reset exit` 退出 0，用时 9.998 s。日志包含 `Programming Finished`、`Verified OK`、`Resetting Target`；额外擦除 `0x0804a700..0x0805ffff`，低于参数区 `0x080C0000`。烧录日志 SHA-256 `5f7cc7005db94bc4c2314417aade82f4a37d275d9570247f1bc7380a9d2404ce`。

复位后 3 个只读样本匹配新 Build ID `60460fd1c97ba643d1fd5c569abbe36f6d21e951`，tick 13232→14683，state=3、ready=0、enable_requested=0、`functions=0`、`pitch_enabled=0`、`torque=0`、`init_failed=0`、`fault_flags=0`、`imu_valid=1`、`calib_valid=1`、`task_healthy=1`、`iwdg_reset_flag=0`、`estop_latched=0`、`vision_rx_count=0`，各输出参考为零。`vision_limits` 读回 `pitch_min_deg=-25.0`、`pitch_max_deg=35.0`，配平、限幅和滑模参数同上一版。`after-state.json` SHA-256 `28614656dc2fe2ab188de8e99992940f23d666272047ebe1257f38b5a71fc644`。

随后在**没有打开上位机串口读取**的情况下读到：`vision_rx_count=0`，tick 32826→34320 的三个样本中 `vision_tx_count` 始终为 4，`vision_tx_drop_count` 从 6513 增至 6808（约 200 次/秒），CRC 错误为 0；USB 状态为 `exhausted`，`usb_accepted=4`、`usb_completed=0`、`usb_timeouts=4`、`usb_restart_attempts=3`。也就是说，新的自动调用路径已在 5 ms 周期触发，但主机没有读取时旧有的 100 ms 发送超时和三次重建上限又被打满，后续提交全部被拒。**200 Hz 自动上行的成功到达率尚未验证。**

下一步须先让上位机打开并持续读串口，再进行 USB 重新枚举（拔插/复位）后观察 `vision_tx_count` 与 `usb_completed` 是否随 5 ms 周期增长；不能把当前证据写成自动上行已通过。相关文件：`after-uplink.json`（SHA-256 `2171891a3ec747ec37e47088c27a973e9f147e06a331cc3d73d939e7b9f8d233`）、`after-usb-state.json`（SHA-256 `2219256869ac355a1599dec747fcd80b6ddb35bf9efdd3f009f0b318e8dfc090`）、`approved-command.json`、`program-result.json` 均在 `build/MC02-0184-flash/`。

## 清单与产物

`firmware/latest/manifest.json` 顶层对应源码 `a5d200673ed42841762c7f1ff9ce727de9877579`：`flashed=true`，Build ID `60460fd1c97ba643d1fd5c569abbe36f6d21e951`；`last_flash` 记录本次 MC02-0184 烧录及复位读数，并注明自动上行在无人读取时进入 USB exhausted。提交后增量重建无工作，ELF 经 `objcopy` 得到的 BIN 与归档件相同；`check_product_layout.py` 通过。

## 未做

200 Hz 状态帧的实际到达率、`standard_mpc` 的首帧解锁或 USB 超时/恢复计数仍待现场确认；当前已观察到无人读取时 USB 进入 `exhausted`。这个 USB 超时边界由[后续 MC02-0185](../MC02-0185-evidence/README.md)暂时取消发送超时和自动重建来跟进。未发送视觉或发射命令，未使能电机，未验证视觉闭环、机械端点、温升或任务栈余量。
