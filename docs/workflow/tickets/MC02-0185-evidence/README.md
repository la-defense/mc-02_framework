# MC02-0185 | USB 发送等待主机读取：暂时取消超时与自动重建

关联[综合视觉规格](../../specs/commissioning-integrated-vision.md)、[仅云台视觉规格](../../specs/commissioning-vision-gimbal.md)、[USB 观察器规格](../../specs/restar-roi-usb-observer.md)。2026-12-19 本机完成修改；新候选尚未烧录。

## 触发

MC02-0184 烧录后的复位只读显示：没有上位机读 CDC 时，自动上行只成功提交 4 次，随后 4 次 100 ms 发送超时、3 次 USB 重建并进入 `exhausted`；之后约 200 次/秒的 `VisionSend()` 全部被拒。详见[MC02-0184 证据](../MC02-0184-evidence/README.md)。

## 改动

- [usb_transport.c](../../../../bsp/usb/usb_transport.c)：移除 `USB_TX_TIMEOUT_MS` 的时间判定和它触发的 `recover_requested`／`recovery_cycle`／`restart_attempts` 自动停止、启动流程；`USBTransportOnTxComplete()` 仅在连接代号仍匹配时按真实完成结算，不再按提交时间判超时。`USBTransportProcess()` 只在初始 `STARTING` 时调用一次 `USBPortStart()`。
- 删除已无用途的 60 秒稳定计时和 `USBTransportReportValidCommand()` 钩子（[master_process.c](../../../../modules/master_machine/master_process.c) 两处调用同步移除）。`USBTransportState_t` 的原字段位置保留给诊断解码，`timeouts`、`restart_attempts` 等不再增长。
- 保留 USB 栈上报的真实链路事件：`USBTransportOnLink()` 仍使旧 generation 失效、清接收队列、取消在途发送；真实 reset、disconnect、configured、suspend/resume 后按现有回调恢复连接状态。
- [usb_transport.h](../../../../bsp/usb/usb_transport.h) 删除超时、三次重建和 60 秒额度常量并更新说明；[vehicle_health_port_stm32.c](../../../../application/vehicle_health_port_stm32.c) 不再宣称存在自动重启额度（`usb_restart_quota_known=0`）。
- [usb_transport_test.c](../../../../tests/host/usb_transport_test.c) 将旧 timeout／exhaustion／retry／stable 窗口用例改成 `wait-for-reader`、`late-completion`、`submit-error`、`link-reconnect`、`time-wrap` 等场景：超过原 100 ms 及更久仍不得停止或改 generation；延迟完成能按 `USB_TX_COMPLETE` 结算并允许下一帧。 [usb_backend_test.c](../../../../tests/host/usb_backend_test.c) 增加 `waiting` 场景，验证 HAL 未被停用后仍等真实完成；[vision_v2_link_test.c](../../../../tests/host/vision_v2_link_test.c) 删除已删除钩子的断言。
- 删除了专门验证旧“三次自动恢复”的 `production_usb_diagnostic_finite_recovery` host 目标和 `usb_diagnostic_test` 构建。`MC02_BENCH_USB_DIAGNOSTICS` 的固件诊断依赖旧恢复状态，本轮未改其源码，不能再作为有限恢复验证入口。
- 更新一份规格与学习笔记：3 处当前规格把“100 ms 超时与三次重建仍保留”改为 MC02-0185 暂时取消；[16-USB-CDC虚拟串口通信.md](../../../学习笔记/16-USB-CDC虚拟串口通信.md) 的历史额度章节加当前状态说明，[38-USB协议观察与执行器隔离.md](../../../学习笔记/38-USB协议观察与执行器隔离.md) 和[索引](../../../学习笔记/README.md) 补上本次观察。

## 验证

- WSL Ubuntu-22.04：`python3 tools/workflow/verify.py --host --build-root /home/mc02/build/mc02-0185 --parallel 4` 通过，Debug、Release 各 **939/939**，退出 0，用时 309.7 s。用例从 947 净减到 939：删去 13 个依赖旧 timeout／rebuild／diagnostic 的场景，新增 5 个 transport／backend 场景（`wait-for-reader`、`submit-error`、`link-reconnect`、`time-wrap` 和 backend 的 `waiting`），沿用名称的 `late-completion` 改为断言 60 秒后完成仍成功。CTest 日志：`build/MC02-0185-auto-wait/host-debug-summary.txt`、`host-release-summary.txt`；完整日志 SHA-256 `7e9fd16bd8e95485dd856870b00572317b4d35e2d166167a3abbb3feb885e611`（Debug）、`c3a5645addc924d3782716147d3ed7120e2e7578b0b37214f2642ce9b59659e8`（Release）。
- `python3 tools/workflow/verify.py --fast --build-root /home/mc02/build/mc02-0185 --parallel 4`：TODO 通过；文档 246 个、链接 2882 条，缺失 0、提醒 17；工具测试 248 项，4 项跳过，`OK (skipped=4)`，退出 0。日志 `build/MC02-0185-auto-wait/verify-fast.log` SHA-256 `a5e11f17687ada7eeaa07c73953846a9b1eac1286a246c720831399ef70004a8`（重跑覆盖旧日志）。
- 综合视觉 ARM 构建、`check_firmware_profile.py --profile commissioning --commissioning-target integrated_vision --role single --vision-transport usb --ui-disabled ...` 均退出 0，输出 `PASS: commissioning/single linked profile, receive consumers, and selected sources`。日志 `build/MC02-0185-auto-wait/verify-arm.log` SHA-256 `8d2d964737f39fe8156b19a7d00264128f286fed4ca3535dfc1580734232f90e`。
- 新候选 ELF：3,729,944 字节，SHA-256 `2e5186116df81b694dba2a8892ffd95c399589915fa9c537dbff70944fe23021`，Build ID `9a8013f5854a91241d637d03303d1c06f3d857c9`；BIN：303,784 字节，SHA-256 `29e7ce63d17e0e539a54f5239510e3f00c317046339918bd2f1fc119b158bae9`。加载结束（不含）`0x0804A2A8`，RAM 124,752/131,072 字节（95.18%），未验证任务栈余量。

## 清单与产物

`firmware/latest/manifest.json` 顶层对应当前候选：源码 `dd5b00b90ca40e1fdda02fc93263186e001e9fd5`、Build ID `9a8013f5854a91241d637d03303d1c06f3d857c9`、`flashed=false`；`last_flash` 仍保留已烧录的 MC02-0184 `60460fd1…`。归档 ELF 经 `objcopy` 得到的 BIN 与归档件相同；`check_product_layout.py` 通过。

## 边界

取消后，已接受但未完成的发送会一直持有单个发送数组；主机不读时后续 `USBTransportSubmit()` 返回 `USB_BUSY`，不会超时、停止或重启 USB。主机后来读取时同一帧可完成；若始终不读，只能靠主机重新枚举、重新插拔或复位恢复。链路真实 reset／disconnect 仍由 USB 回调使旧连接失效。50 ms 视觉目标期限、来源接管、失能和许可规则未改。
