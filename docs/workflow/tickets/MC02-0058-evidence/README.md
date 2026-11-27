# MC02-0058 验证记录

本记录只描述本机主机回归与隔离编译；任务状态以 [TODO](../../../../.Doc/TODO.md) 为准。没有连接电机、没有 CAN 报文、没有云台运动。

## 主机回归

`python3 tools/workflow/verify.py --host` 通过，用时 133.0 秒。WSL 主机 Debug 与 Release 各登记 892 项测试，本轮全部通过。

新增 `tests/host/gimbal_three_axis_test.c` 的五个场景全部通过：

| 场景 | 覆盖 |
|---|---|
| 无参数 | 三台登记顺序与 `tx_id`、`output_role`、反馈来源、pitch 钳位、非有限目标停止、停止与过期分支 |
| 1 | 第二台（小 yaw）申请失败，撤销已登记的大 yaw |
| 2 | 第三台（pitch）申请失败，撤销大 yaw 与小 yaw |
| 3 | pitch 上下限相等，登记前拒绝，一台电机也不申请 |
| 4 | 小 yaw 偏置非有限，登记前拒绝 |

`tests/host/gimbal_mode_test.c` 的两轴模式与单板代际回归继续通过；其中"未接入构型被拒绝"改用 `DUAL_GIMBAL`。

## 工具回归

`python3 tools/workflow/verify.py --fast` 通过：TODO 契约、文档链接（193 个文档、2538 条链接、缺失 0）以及 194 项工具测试（4 项跳过）。`tests/tools/test_vehicle_selection.py` 新增一条断言：三轴业务已实现但实物限位未确认时，生产核心检查仍拒绝。

## 隔离 ARM 编译

用 `bench-debug` 编译数据库里的 Cortex-M7 选项单独编译 `application/gimbal/gimbal.c`，两种变体都通过（`-Werror` 生效）：

| 变体 | 结果 | text | bss |
|---|---|---|---|
| 两轴路径 | 通过 | 1670 B | 58 B |
| 单板路径（`-DONE_BOARD=1`） | 通过 | 1710 B | 58 B |

这是单文件目标编译，不包含完整固件链接。生产与受限云台目标都因确认项未满足而拒绝配置，因此本轮没有可烧录的云台固件。

## 构建门禁

`python3 tools/workflow/check_production_rejection.py` 通过：`robot-single-*`、`robot-chassis-*`、`robot-gimbal-*` 六种生产预设仍因核心配置未确认而拒绝。

`commissioning gimbal|both` 仍被拒绝，信息为：

```text
Commissioning gimbal still needs the gimbal command path and on-vehicle limits:
MC02-0058 second slice / MC02_VEHICLE_GIMBAL_LIMITS_CONFIRMED
```

## 未覆盖范围

- 真实转向、机械限位、小 yaw 零位、PID 常量和 CAN 时序全部未验证。
- 两轴构型的限位迁移没有做，`SINGLE_GIMBAL` 行为保持不变。
- 云台反馈话题没有增加小 yaw 字段，板载显示摘要仍只有两轴。
- 自旋协调、扫描状态机、重力补偿前馈都不在本切片。
