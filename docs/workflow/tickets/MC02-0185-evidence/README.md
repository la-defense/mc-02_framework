# MC02-0185 | USB 发送等待主机读取：暂时取消超时与自动重建

关联[综合视觉规格](../../specs/commissioning-integrated-vision.md)、[仅云台视觉规格](../../specs/commissioning-vision-gimbal.md)、[USB 观察器规格](../../specs/restar-roi-usb-observer.md)。2026-12-19 本机完成修改并已烧录、校验、复位；无主机读取时等待行为在板上得到确认（1 次提交后保持 105 s 以上，timeout 与重启均为 0），但复位后 Windows 没出现 ST VCP 端口，主机读取后的完成还未验证。

## 触发

MC02-0184 烧录后的复位只读显示：没有上位机读 CDC 时，自动上行只成功提交 4 次，随后 4 次 100 ms 发送超时、3 次 USB 重建并进入 `exhausted`；之后约 200 次/秒的 `VisionSend()` 全部被拒。详见[MC02-0184 证据](../MC02-0184-evidence/README.md)。

## 改动

- [usb_transport.c](../../../../framework/runtime/usb/usb_transport.c)：移除 `USB_TX_TIMEOUT_MS` 的时间判定和它触发的 `recover_requested`／`recovery_cycle`／`restart_attempts` 自动停止、启动流程；`USBTransportOnTxComplete()` 仅在连接代号仍匹配时按真实完成结算，不再按提交时间判超时。`USBTransportProcess()` 只在初始 `STARTING` 时调用一次 `USBPortStart()`。
- 删除已无用途的 60 秒稳定计时和 `USBTransportReportValidCommand()` 钩子（[master_process.c](../../../../application/vision/master_process.c) 两处调用同步移除）。`USBTransportState_t` 的原字段位置保留给诊断解码，`timeouts`、`restart_attempts` 等不再增长。
- 保留 USB 栈上报的真实链路事件：`USBTransportOnLink()` 仍使旧 generation 失效、清接收队列、取消在途发送；真实 reset、disconnect、configured、suspend/resume 后按现有回调恢复连接状态。
- [usb_transport.h](../../../../framework/runtime/usb/usb_transport.h) 删除超时、三次重建和 60 秒额度常量并更新说明；[vehicle_health_port_stm32.c](../../../../framework/platform/mc02/bsp/adapters/vehicle_health_port_stm32.c) 不再宣称存在自动重启额度（`usb_restart_quota_known=0`）。
- [usb_transport_test.c](../../../../tests/host/integration/usb/usb_transport_test.c) 将旧 timeout／exhaustion／retry／stable 窗口用例改成 `wait-for-reader`、`late-completion`、`submit-error`、`link-reconnect`、`time-wrap` 等场景：超过原 100 ms 及更久仍不得停止或改 generation；延迟完成能按 `USB_TX_COMPLETE` 结算并允许下一帧。 [usb_backend_test.c](../../../../tests/host/integration/usb/usb_backend_test.c) 增加 `waiting` 场景，验证 HAL 未被停用后仍等真实完成；[vision_v2_link_test.c](../../../../tests/host/integration/usb/vision_v2_link_test.c) 删除已删除钩子的断言。
- 删除了专门验证旧“三次自动恢复”的 `production_usb_diagnostic_finite_recovery` host 目标和 `usb_diagnostic_test` 构建。`MC02_BENCH_USB_DIAGNOSTICS` 的固件诊断依赖旧恢复状态，本轮未改其源码，不能再作为有限恢复验证入口。
- 更新一份规格与学习笔记：3 处当前规格把“100 ms 超时与三次重建仍保留”改为 MC02-0185 暂时取消；[16-USB-CDC虚拟串口通信.md](../../../学习笔记/16-USB-CDC虚拟串口通信.md) 的历史额度章节加当前状态说明，[38-USB协议观察与执行器隔离.md](../../../学习笔记/38-USB协议观察与执行器隔离.md) 和[索引](../../../学习笔记/README.md) 补上本次观察。

## 验证

- WSL Ubuntu-22.04：`python3 tools/workflow/verify.py --host --build-root /home/mc02/build/mc02-0185 --parallel 4` 通过，Debug、Release 各 **939/939**，退出 0，用时 309.7 s。用例从 947 净减到 939：删去 13 个依赖旧 timeout／rebuild／diagnostic 的场景，新增 5 个 transport／backend 场景（`wait-for-reader`、`submit-error`、`link-reconnect`、`time-wrap` 和 backend 的 `waiting`），沿用名称的 `late-completion` 改为断言 60 秒后完成仍成功。CTest 日志：`build/MC02-0185-auto-wait/host-debug-summary.txt`、`host-release-summary.txt`；完整日志 SHA-256 `7e9fd16bd8e95485dd856870b00572317b4d35e2d166167a3abbb3feb885e611`（Debug）、`c3a5645addc924d3782716147d3ed7120e2e7578b0b37214f2642ce9b59659e8`（Release）。
- `python3 tools/workflow/verify.py --fast --build-root /home/mc02/build/mc02-0185 --parallel 4`：TODO 通过；文档 246 个、链接 2882 条，缺失 0、提醒 17；工具测试 248 项，4 项跳过，`OK (skipped=4)`，退出 0。日志 `build/MC02-0185-auto-wait/verify-fast.log` SHA-256 `a5e11f17687ada7eeaa07c73953846a9b1eac1286a246c720831399ef70004a8`（重跑覆盖旧日志）。
- 综合视觉 ARM 构建、`check_firmware_profile.py --profile commissioning --commissioning-target integrated_vision --role single --vision-transport usb --ui-disabled ...` 均退出 0，输出 `PASS: commissioning/single linked profile, receive consumers, and selected sources`。日志 `build/MC02-0185-auto-wait/verify-arm.log` SHA-256 `8d2d964737f39fe8156b19a7d00264128f286fed4ca3535dfc1580734232f90e`。
- 新候选 ELF：3,729,944 字节，SHA-256 `2e5186116df81b694dba2a8892ffd95c399589915fa9c537dbff70944fe23021`，Build ID `9a8013f5854a91241d637d03303d1c06f3d857c9`；BIN：303,784 字节，SHA-256 `29e7ce63d17e0e539a54f5239510e3f00c317046339918bd2f1fc119b158bae9`。加载结束（不含）`0x0804A2A8`，RAM 124,752/131,072 字节（95.18%），未验证任务栈余量。

## 上板烧录与复位观察

操作者确认四轮离地、主电源限流、发射机构物理断电、遥控档位和云台卸力。烧录前只读预检匹配旧 Build ID `60460fd1c97ba643d1fd5c569abbe36f6d21e951`，tick 1618488→1619950，state=1、ready=1、enable_requested=1，但 `functions=0`、`pitch_enabled=0`、`torque=0`、`fault_flags=0`、`vision_rx_count=0`。预检遥控仍为左2／右2（双下），与文字确认的左下／右中不同；经用户确认按当前双下安全状态继续。

2026-12-19 13:07:04.593～13:07:14.607 UTC，Horco CMSIS-DAP v2、100 kHz SWD，一次 `program {…/build/MC02-0185-flash/candidate.elf} verify reset exit` 退出 0，用时 10.014 s。日志包含 `Programming Finished`、`Verified OK`、`Resetting Target`；额外擦除 `0x0804a2c0..0x0805ffff`，低于参数区 `0x080C0000`。烧录日志 SHA-256 `5f51c4e85fb3c38f48bf1546ef184cb7eea5d88833585e8a6a029833c1ffa60b`。

复位后 3 个只读样本匹配新 Build ID `9a8013f5854a91241d637d03303d1c06f3d857c9`，tick 7662→9142，state=3、ready=0、enable_requested=0、`functions=0`、`pitch_enabled=0`、`torque=0`、`fault_flags=0`、`imu_valid=1`、`vision_rx_count=0`，各输出参考为零。`vision_limits` 读回 `pitch_min_deg=-25.0`、`pitch_max_deg=35.0`。`after-state.json` SHA-256 `014fbded06aed4cb48be7b00293f9744c24fed22834e7387228fb83dcede7acc`。

**取消超时后的等待行为已在板上确认。** 没有打开上位机读取，复位后读到的 USB 状态为 `ready`：`usb_accepted=1`、`usb_completed=0`、`usb_timeouts=0`、`usb_restart_attempts=0`、`usb_exhausted=0`、`usb_tx_buffer_held=1`，首帧 `usb_last_tx_submitted_ms=1481`，`usb_last_tx_result=0`。tick 104274→105735 时 `vision_tx_count=1` 保持不变，`vision_tx_drop_count` 从 20799 增到 21090（约 200 次/秒的 `USB_BUSY`），CRC 错误为 0。也就是说，首帧原地等待约 104 s，USB 没被停开、generation 没有因时间被改写，没有产生 timeout/restart。`after-uplink.json` SHA-256 `14493b87a132df83723db10db1dd7b95616145335b702f03dc0193bbf6f29ae2`，`after-usb-state.json` SHA-256 `79c6bc4d3b5a2773c6dac9617e84d1d19b67e42cff6bbfa812073f6129a0f479`。

但复位后 Windows 的端口枚举没有出现 ST VCP：`Get-PortNames` 只有 CMSIS-DAP 的 COM9，`Get-PnpDevice -PresentOnly` 没有 VID_0483／PID_5740 设备，`usbipd list` 也没列出（旧的 COM14 只是 phantom），一次 `pnputil /scan-devices` 后仍未出现。因此本轮没能打开 COM 端读取那第一帧，也无法确认 `usb_completed` 增长或之后是否持续 200 Hz；需重新插拔 USB／重新枚举后再测。

## 清单与产物

`firmware/latest/manifest.json` 顶层对应当前候选：源码 `dd5b00b90ca40e1fdda02fc93263186e001e9fd5`、Build ID `9a8013f5854a91241d637d03303d1c06f3d857c9`、`flashed=true`；`last_flash` 记录 2026-12-19 的 MC02-0185 烧录和上述等待观察，并指向 `build/MC02-0185-flash`。归档 ELF 经 `objcopy` 得到的 BIN 与归档件相同；`check_product_layout.py` 通过。

## 边界

取消后，已接受但未完成的发送会一直持有单个发送数组；主机不读时后续 `USBTransportSubmit()` 返回 `USB_BUSY`，不会超时、停止或重启 USB。主机后来读取时同一帧可完成；若始终不读，只能靠主机重新枚举、重新插拔或复位恢复。链路真实 reset／disconnect 仍由 USB 回调使旧连接失效。50 ms 视觉目标期限、来源接管、失能和许可规则未改。
