# MC02-0211｜独立 SP 滑模试算版

2026-12-21 · [构建标识与文件散列](verification.json) · [上位机原日志分析](../MC02-0210-evidence/README.md) · [学习笔记](../../../学习笔记/33-受限整车联测与统一人工来源.md)

**新含义只属于 `smc-observer-rel`。** 该版只接收 29 字节 SP 数据，在内存中模拟 yaw 和 pitch 两个轴，不回传 SP 状态，不驱动云台、底盘或发射机构。它不能用于实车跟随。若上位机要先收到姿态才开始工作，该版不会满足这个条件。没有连接设备、烧录、修改上位机或覆盖 [原综合版](../../../../firmware/latest/manifest.json)。

| 下行模式 | 这份诊断版 | 原综合版 MC02-0207 |
| --- | --- | --- |
| 0 | 清除试算起点，保留累计统计 | 释放视觉请求 |
| 1 | 速度和加速度都参与，结果计入第一组 | 只跟踪，在满足条件时使用同帧导数 |
| 2 | 同样试算，结果计入第二组，无发射含义 | **仍请求发射**，不采用帧内导数 |

协议没有增加版本字节，不能靠帧长判断语义。当前产物 Build ID 为 `572746c05eec11228e79ce377acefee82586adf9`，上次烧录记录中的 Build ID 为 `61be44e0e984c983f2d4ba06cb41178b671d5753`。**不要向原综合版发送模式 2 做诊断。**

## 接收和计算

[原观察器](../../../../application/diagnostics/vision/vision_protocol_observer.c)保留 112 字节格式。[视觉接口](../../../../application/vision/master_process.c)收到样本只更新接收统计和观察记录，普通命令缓存保持全零。裸板任务调用 `VisionSend()` 时，在临界区内核对 USB 连接、CRC 计数和时刻，复制完整记录，退出临界区再[试算](../../../../application/diagnostics/vision/vision_smc_observer.c)。该分支不向 USB 提交数据。

每组只比较同一连接、同一模式下相邻的两帧。有效期从接收时刻算，重复轮询不能续期。计算时距接收不能超过 20 ms，相邻帧的时间差必须在 1～20 ms。这个条件比原接收观察器的 50 ms 更严格，不代表实车在 20 ms 间隔处就丢包。跳过记录、切换模式、两帧落在同一毫秒、断线、收到无效帧、CRC 错误计数变化或超时，都要丢弃旧起点。下一份合格样本先记作起点。若一次轮询前收到了多帧，这里不尝试补算中间的历史。

两轴都直接用 SP 的 rad、rad/s 和 rad/s² 数值。上帧角度作为静止的虚拟反馈，反馈速度为零。每对样本都重新初始化，只用[原滑模函数](../../../../framework/modules/control/gimbal_smc.c)与[主机测试算例](../../../../tests/host/application/gimbal/gimbal_smc_test.c)的参数。三次计算共用同一份初始状态和本帧角度：

1. 明确传入零速度、零加速度，得到 A。若传空指针，函数会从角度差分估速，基准会混入速度项。
2. 加入同帧速度，得到 B。记下 B 与 A 的绝对差。
3. 保留速度，再加入同帧加速度，得到 C。记下 C 与 B 的绝对差。

[统计结构](../../../../application/diagnostics/vision/vision_smc_observer.h) `vision_smc_observer` 占 92 字节，标识为 `0x534D4331`。先后读到同一个偶数 `sequence` 才能视为一次完整更新。`starts` 是起点数，`failed` 是两轴中至少一轴计算失败的对数。`mode1` 和 `mode2` 分开记成功对数、各项改变结果的次数和绝对差总和。它不保存带方向的输出；不能据此判断抬头、低头或实测力矩。

## 用同一份日志回放

只取上位机打印的 TX 字段，不生成模式 2 字节流。假设每条 TX 恰好到达一次，时刻等于打印时刻，派发耗时为零。7,414 条非零记录分 8 段，段内 7,406 对相邻记录中 1,290 对间隔大于 20 ms，其中 3 对大于 50 ms。扣除这 1,290 次间断和 8 个段首，共有 1,298 帧只记起点，6,116 对试算成功，0 对失败。真实 USB 接收时刻、每次轮询看到多少条记录均未知。

| 轴 | 加入速度后变化的对数 | 速度绝对差总和 | 再加入加速度后变化的对数 | 加速度绝对差总和 | 总和之比（加速度 / 速度） |
| --- | ---: | ---: | ---: | ---: | ---: |
| pitch | 6,115 | 205,732.48 | 6,115 | 87.90 | 0.04273% |
| yaw | 6,111 | 635,884.25 | 6,111 | 224.21 | 0.03526% |

即使只改变浮点数末位，也计为一次变化。两项改变结果的次数很接近，幅度却相差很大。比值取决于这份日志、试算参数、加入顺序和限幅，不是实车跟随改善率。这里没有使用真实反馈、配平或电机模型，也没有执行双 yaw 分配。7,413 对 TX/RX 的角度图用的是另一种配对，不能拿来当这 6,116 对试算的机械响应。

## 复核命令与结果

WSL Ubuntu 22.04，ARM GCC 10.3.1。从仓库根目录运行（`B` 是本次专用构建目录）：

```bash
B=/home/mc02/build/MC02-0210-log-audit
python3 tools/workflow/verify.py --no-wsl --fast --build-root "$B/verify" --parallel 5
python3 tools/workflow/verify.py --no-wsl --host --build-root "$B/verify" --parallel 5
python3 tools/workflow/verify.py --no-wsl --firmware --presets smc-observer-rel,bench-rel --build-root "$B/final-verify" --parallel 5
```

- 新增[行为测试](../../../../tests/host/application/vision/vision_smc_observer_test.c)先检查原观察版是否符合只收不发的要求，再检查空试算能否记录变化。两次 CTest 均按预期返回 8。新预设登记前工具报未知预设，登记后专项 10/10 通过。开发中一次条件编译多写了结束行，修正后重跑通过。
- 主机 Debug、Release 各 949/949。模拟 USB 只注入原模式 1 样本；模式 2 从已解码字段进入观察器。两种模式在相同的 2 ms 算例下，yaw 两个差值均为 36 和 10，pitch 均为 72 和 20。覆盖 20/21 ms、计时回绕、重连、跨模式、释放、跳帧、无效数和重复轮询。
- ASan、UBSan 和浮点除零检查通过。只在测试副本中分别让模式 2 忽略 `yaw_vel`、`yaw_acc`、`pitch_vel`、`pitch_acc`，四次测试均以退出码 1 检出漏项。未对已交付代码做这四处替换。
- 两个 ARM 预设都通过构建和[配置检查](../../../../tools/workflow/check_firmware_profile.py)。6 个未确认的正式配置按预期拒绝；另测 11 种不兼容组合，全部在 CMake 配置阶段返回 1，没有生成构建文件。
- 交付 ELF 的调用关系为 `RobotTask → VisionSend → VisionSmcObserverStep`。读到的两块观察记录大小与声明一致；未链接云台、底盘或发射任务，也没有遥控接管和主动提交 SP 数据的函数。通用的 `MotorControlTask` 名称仍在，未选择任何电机驱动。两路 24 V 和一路 5 V 开关的启动阶段均为关闭。这里验证的是编译结果，没有量电平。
- [原协议观察版](../../../../application/diagnostics/vision/vision_protocol_observer.h)重新构建后直接比较 BIN 有差异。逐字节检查只差 `.note.gnu.build-id` 里的 20 字节。另按 MC02-0207 的编译选项对比修改前后的 `master_process.c`，预处理结果都是 90,837 字节，SHA-256 一致。原综合版的已存 ELF 和 BIN 散列也未变；未重新烧录或做动态验证。
- 快速检查：302 项工具测试中跳过 4 项，其余通过，文档缺失链接 0。旧资料的 17 条链接提醒和 MC02-0186 的篇幅提醒保留。

本机 `build/MC02-0211-smc-observer/` 保存该版 ELF、BIN、HEX、map、生成配置和源码清单。BIN 长 224,212 字节，按相同基址展开 ELF 和 HEX（16 字节空隙按零填充）后均与 BIN 一致。原始执行记录留在 `build/MC02-0210-log-audit/`，包含命令、退出码、原输出及散列。
