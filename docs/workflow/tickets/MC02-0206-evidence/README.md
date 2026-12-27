# MC02-0206｜只跟踪副本的 120 秒窗口

2026-12-20 · VIS25-0206 · [待办清单](../../../../.Doc/TODO.md) · [第 33 篇学习笔记](../../../学习笔记/33-受限整车联测与统一人工来源.md) · [校验记录](verification.json)

**只跟踪程序已编译，空闲替身实跑 120.004252 秒。没有启动实车闭环。** 硬件版和空闲替身共用入口文件。本轮只运行了替身，它不链接真实相机、串口和规划库。以下计时来自这台电脑，不能当作 MCU 的跟随数据。

## 为什么没有接入 DAPLink

Windows 设备列表里有 `Horco CMSIS-DAP v2`，状态 OK。这只能证明系统枚举到探针。按[现场手册](../../../development/哨兵实车上车调试.md)先用 [previous_idle](../../../../tools/sentry_vision/sentry_pitch_capture.py) 检查本机已有的三份记录。两份是双下 READY、无许可的 `standby_ok`，另一份在 pitch 下垂时中止。符合严格前置条件的记录为 0，检查期间连接次数为 0。

双下约 1 秒后取得 READY，仍可保持软件卸力。延长上位机时间并不能满足连续 120 秒 SAFE、未准备的要求。没有修改采集器、固件或许可条件，没有开探针、相机或控制串口。没有请现场上电或移动目标。[上一次待命记录](../MC02-0205-evidence/README.md)不能和这次空闲测试配成一条曲线。

## 哪一份程序改了

视觉仓库 `restar-25-roi`，父提交 `e67c4d28ced2387d9db215ea675f19cf4fec67bd`。下面的相对路径从 `research/projects/autoaim-perf-20261218/reproduce/` 起算。

- `track_only_0203/duration.patch` 只改头文件、用法提示和秒数解析。原来 120 秒返回 2，`20s` 却会读成 20。新副本接受 3～120 的整秒，非法参数在打开日志之前拒绝。`safe_standard_mpc_once.cpp` 保留 20 秒上限。
- `track_only_0203/CMakeLists.txt` 核对原始输入，在构建目录生成 `tracking_entry.cpp` 并校验 SHA-256。改动测试副本中的一处注释后，配置按预期拒绝。日志初始化到退出部分与原入口逐字一致，状态时限 150 ms、图像时限 250 ms，首次等待 1,500 ms。未改原有发送限制、配置文件或其他运行入口。本机配置仍为 `pitch_offset=-10`、`yaw_offset=0`，没有在实车进程上验证加载结果。
- 新的 Linux x86-64 程序仍名为 `track_only_mpc_0203`，Build ID 为 `7b22614ece99b984d4c6e625d65e46576bf40624`。本机另存于 `build/MC02-0206-observation/candidate/host/`，没有替换旧版。链接图里两个发送接口均来自固定的 `tracking_gimbal.cpp`，没有测试替身。与旧版一样，TinyMPC 的 `admm.cpp:40` 有一条 Eigen 弃用提醒。程序只做了静态检查，未运行。

## 三类离线结果

| 输入 | 实际观察 | 不能说明什么 |
| --- | --- | --- |
| 参数和内存测试 | 默认构建和带 MC-02 解析器的构建，各 3 组测试、每组重复 3 次。5 个合法参数、12 个非法参数均符合预期。带解析器的每轮有 298/298 包匹配，其中释放 295、跟踪 3、其他 0。 | 不能当成真实串口的收发数。 |
| 空闲替身，120 秒 | `idle-only-120.csv` 有 21 列、11,757 行数据，含开始、11,755 条周期记录和一次结束。所有周期记录的原因为 `mode_not_auto`。周期和结束行的请求全为 0。日志间隔 P50 / P95 / P99 为 10.148 / 10.504 / 11.210 ms，最长 20.291 ms。进程用时 120.036803 秒。 | 没有目标，不是视觉识别频率或跟随延迟。 |
| 临时替身模拟读阻塞、读错误 | 窗口设为 3 秒，让空帧读取等 4.2 秒。发送线程在 3.005376 秒记下释放，进程到 4.235681 秒才退出。注入读取异常后，末行也请求释放，进程返回 4。 | 计时结束不保证所有设备调用立即返回，更不能证明机构停转。 |

## 复核和恢复

MC-02 的 `python3 tools/workflow/verify.py --no-wsl --fast` 通过：工具测试 290 项，286 项通过、4 项跳过。TODO 格式检查通过；269 份文档有 3,402 条链接，缺失 0，提醒 17。没有编译或更新主控固件。

原始日志在本机 `build/MC02-0206-observation/`。同名 JSON 保存命令、开始结束时间、退出码与原始输出哈希。`pre-120`、`pre-malformed` 和 `red-real-parser` 是改前结果；`link-verified` 记录实际链接身份；`unit-check-default` 和 `cross-memory-test` 是两种构建的 CTest 输出。`idle-120-run` 为长测，`delayed-and-failed-read` 为独立的临时故障测试。`dap-offline-admission` 为前置检查结果。

只复跑离线测试时，见视觉仓库 `track_only_0203/README.md`。与硬件隔离的默认构建使用 `BUILD_TRACKING_ENTRY=OFF`；`ctest --repeat until-fail:3` 运行短测。额外长测仅接受带专用标记的 `idle_duration_test`，并拒绝覆盖已有日志。完整编译命令在 `link-config.json` 和 `link-only.json`，不在测试中调用硬件程序。

`backup/upper/` 和 `backup/host/` 保留原件。`vision-logic.patch` 包含副本与测试，`vision-complete.patch` 另含研究台账；二者选其一，均已在额外副本上正向应用并反向恢复。`delivery.patch` 仅涉及 MC-02 文档和验证记录。恢复前应核对当前散列与交付版本，避免覆盖后续改动。
