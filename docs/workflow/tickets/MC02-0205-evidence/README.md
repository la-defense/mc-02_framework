# MC02-0205｜双下软件卸力检查与本机偏置读回

2026-12-20 · [待办清单](../../../../.Doc/TODO.md) · [逐项核对](verification.json) · [第 33 篇学习笔记](../../../学习笔记/33-受限整车联测与统一人工来源.md) · [现场检查说明](../../../development/哨兵实车上车调试.md)

**上一次双下记录通过了软件卸力检查。** 120.38 秒共 6,020 行，全部是 READY，机构许可全部为零。这里复核的是 [MC02-0204 的记录](../MC02-0204-evidence/README.md)，没有新采集、烧录或控制指令。执行器断电时无法测电机跟随。没有同一时段的视觉目标和有效力矩，不能判断上偏是否改善。

## 为什么原来报“缺少近期同版完整失能记录”

[双下开关逻辑](../../../../application/cmd/vehicle/integrated_rc_mode.c)收到约 1 秒连续的新帧后，保留 READY 资格，仍不选运动或发射。[命令任务](../../../../application/cmd/vehicle/commissioning_integrated_cmd.c)在首次准备时发出使能请求，各机构许可单独计算。[记录程序](../../../../application/robot.c)把这个请求记为 `SP_ENABLE`。因此 `enabled=1` 可以和 `functions=0` 同时成立。

原先 `previous_idle` 用同一条消息报告记录类型不符、版本不同或记录过期。用上次文件复现时，拒绝的记录是 `standby_ok`，严格检查却要求 `idle_ok`。新工具会明确说明双下已准备，未满足全程 SAFE。正常双下达到 READY 后，等待更久也不会变成未准备。

[采集器](../../../../tools/sentry_vision/sentry_pitch_capture.py)新增 `--unloaded`，允许双下从 SAFE 进入 READY 一次，也接受从首行就已准备的情况。若取得资格后又丢失、档位变化、出现许可、更新参考、收到输入或姿态超出 ±8°，检查失败。它和 `--standby` 都不能代替 `--idle`；`--passive-after` 在打开探针之前仍核对原来的严格记录，首秒要求不变。已保存的记录不会被改写。

## 三份实录和一个模拟用例

只读旧文件，不连接硬件：

```text
python tools/sentry_pitch_capture.py --check-unloaded build/sentry-pitch/20261220T130402-243947Z
```

| 输入 | 结果 |
| --- | --- |
| 上次 MC02-0203 固件的待命记录 | `standby_ok`，软件卸力通过，严格 SAFE 不通过。第 1 行已是 READY，无视觉收帧、目标发布或力矩更新。样本 SHA-256 与原记录一致，实录的 Build ID 和 ELF 哈希与[本机清单](../../../../firmware/latest/manifest.json)一致。 |
| 较早的 `20261220T102657-812663Z` | 另一版固件的 6,012 行独立通过待命复核。没有合并两段。 |
| 下垂中止的 `20261220T120308-490056Z` | 返回 1，仍因 pitch 离开水平附近而失败。 |
| 主机模拟，非实测 | 用真实 `IntegratedRcModeStep` 处理 20 ms 一次的双下输入，其余字段和探针由测试替身提供。虚拟时间 120 秒，前 50 行 SAFE，1,000 ms 起 5,951 行 READY。返回 `unloaded_ok`，严格前置拒绝。 |

[回归测试](../../../../tests/tools/sentry_vision/test_sentry_pitch_capture.py)覆盖单行异常、三类许可、非零力矩、故障、遥控切档、混用检查、摘要篡改和缩写误选探针。Windows 和 WSL 分别运行 `python -m unittest discover -s tests/tools -p "test_sentry_pitch*.py" -v`，同一组 42 项均通过。WSL 直接编译运行[开关单元测试](../../../../tests/host/application/commissioning/integrated_rc_mode_test.c)，退出 0；产品清单检查通过。未改固件源代码和产物。

在 WSL 运行 `python3 tools/workflow/verify.py --no-wsl --fast --build-root /home/mc02/build/mc02-0205-unload/verify --parallel 4`，TODO 和文档检查通过。268 份文档共 3,391 条链接，无缺失，17 条提醒。工具测试共 290 项，286 项通过、4 项跳过。不能把跳过项计为通过。

## 本机配置 VIS25-0205

相邻工作区 `restar-25-roi` 基线为 `e67c4d28ced2387d9db215ea675f19cf4fec67bd`。只改 `configs/sentry.yaml` 第 76、77 行：`yaw_offset` 从 −2° 改到 0°，`pitch_offset` 从 5.7° 改到 −10°。用工程的 `tools/yaml.hpp` 分别读取原件、副本和最终文件。首次按键名去重检查发现原件有两条同值的 `min_confidence: 0.8`（第 12、60 行）。改用逐行核对，73 条中另 71 条均未变化。保留原有 C++ 工作区改动，未提交视觉仓库。

偏置只在本机文件上核对，未确认运行中加载的配置。只跟踪候选入口的时长范围仍为 3～20 秒，不能把它和 DAPLink 的 120 秒观察窗口当成同一时长。本轮证据等级为 `offline-reproduced`，没有新的运动跟随波形。

## 复核与恢复

本机 `build/MC02-0205-unload/` 保存原文件散列、命令参数、原始输出和退出码。`original-safe` 为修正前的失败，`real-file-strict-check` 为同一输入的新提示，`recording-detail` 按原始记录逐项统计；`vis-parser-build`、`vis-live-file-parse` 和 `vis-live-file-rows` 分别记录解析器构建、实读和逐行比较。

原配置在 `backup/upper/configs/sentry.yaml`。仅恢复偏置时，先确认当前哈希仍与本次交付一致，再用该备份替换对应文件。`vision-config.patch` 只含两行变更；`vision-local.patch` 另含本机研究记录。两份补丁分别在独立副本正向应用和撤销，恢复后读回 5.7°、−2°。MC-02 的 `delivery.patch` 只含工具、测试和文档，在独立副本核对后可反向应用。文件恢复不改变主控。
