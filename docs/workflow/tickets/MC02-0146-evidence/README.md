# MC02-0146 验证记录

本记录只描述本机配置与构建检查；任务状态以 [TODO](../../../../.Doc/TODO.md) 为准。没有连接硬件，没有烧录，也没有让任何执行器动作。

## 构建入口

新增的 `commission-chassis-debug` 预设按预期把两项确认列全后拒绝配置：

```sh
cmake --preset commission-chassis-debug -B build/wsl/rejected-commission-chassis-debug
```

```text
CMake Error at cmake/mc02_configure_vehicle.cmake:34 (message):
  Commissioning chassis requires confirmation in
  application/config/sentinel_robot/sentinel_build.cmake (APP-10 /
  MC02-0144):
    MC02_VEHICLE_COMMISSIONING_CHASSIS_CONFIRMED: wheel geometry, motor
IDs/directions, reduction, output limits and independent power
    MC02_VEHICLE_MANUAL_INPUT_CONFIRMED: manual mapping, input age,
command timing and speed slew limits
```

配置阶段停在车型声明，没有进入源码清单一节，也没有生成任何 ELF。这条预设不进入 `tools/workflow/presets.py` 的官方清单，因此不改变 CI 矩阵和 `verify.py --firmware` 的默认预设。

## 固件构建

`python3 tools/workflow/verify.py --firmware --presets bench-debug,rcdiag-debug,commission-observe-rcdiag-debug --parallel 1` 通过，用时 487.5 秒。三份固件均通过源码清单、编译数据库、Ninja 链接输入和 ELF 隔离检查。

| 预设 | 产物 | text | data | bss |
|---|---|---|---|---|
| `bench-debug` | `Basic_Framework_MC02_bench_safe.elf` | 257088 | 900 | 153080 |
| `rcdiag-debug` | `Basic_Framework_MC02_rcdiag_bench_safe.elf` | 260952 | 900 | 153592 |
| `commission-observe-rcdiag-debug` | `Basic_Framework_MC02_commissioning_observe_rcdiag.elf` | 237364 | 896 | 148280 |

观察固件仍按之前记录的边界：不启用底盘、云台、发射、命令和电机控制，三路受控电源保持关闭。本次没有新增运动目标的可构建产物。

## 本机检查

`python3 tools/workflow/verify.py --fast` 通过：TODO 契约 0.1 秒，文档链接 0.8 秒（191 个文档、2533 条链接，缺失 0），工具回归 194 项通过（4 项跳过），用时 24.5 秒。

## 前置条件与未覆盖范围

- `tools/referee_sim/` 是独立仓库，按 `.gitignore` 不随本仓库提供。全新克隆里缺少它时，`tests/tools/test_referee_interaction_sim.py` 会因导入失败而让工具回归失败；本轮把本机已有副本复制进工作副本，未改仓库内容。这是工作区准备步骤，不是本项代码改动。
- 本轮没有运行 `--host`，也没有做任何板上操作。手册中的 G0–G4 需要现场执行后才能补证据；本轮只验证"未确认参数时构建被拒绝"和"观察固件可构建"。
- 手册里的停止时延、任务周期、变化率、几何和总线拓扑全部保持待测。本文与手册都不把这些数字当成已知值。
