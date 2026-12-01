# DM 红绿灯快闪的触发链（2026-12-01）

用户观察：静态保持正常，小幅快速晃动云台容易触发红绿灯快闪、反复失能和使能。本轮定位触发链，未修改控制代码或烧录固件；任务状态只在 [TODO](../../../../.Doc/TODO.md) 维护。

## 运行身份和采样方式

- 工作树：`build/can-isolation-fix/`，源码提交 `2923b6f3`。
- ELF：`build/wsl/commission-gimbal-debug/Basic_Framework_MC02_commissioning_gimbal.elf`。
- 板上与 ELF Build ID：`852f839c22e5253aff3d4c252279abba7ccf870a`；每次运行态读取前核对身份。
- Windows DAPLink／OpenOCD，SWD 100 kHz；单一读取进程，不发送控制命令，动作由用户执行。
- 原始脚本、JSONL、汇总及日志：本工作树内 `build/dm-enable-flap-20261201/`。

初期在用户确认失能后用 GDB 观察安全代次的写入调用栈，确认反馈汇总提交能够撤销许可。停核会人为制造 CAN 间断和姿态预测超限，这些调用栈不用于判断自然运行时的首个故障。随后恢复运行，并在保持失能时执行一次 `reset run` 清除停核对滤波状态的影响；以下两组现场复测均不停核。

## 复现结果

首次运行 `python build/dm-enable-flap-20261201/capture-enable.py --duration 12 --output build/dm-enable-flap-20261201/enable-baseline.jsonl`：45 个样本的人工使能请求全为 1，DM 命令序号从 103 增至 141，安全代次从 105 增至 143，检测到 8 次相邻采样间的命令序号变化，窗口内读到的故障字均为零。脚本把持续使能期间命令序号继续变化报告为失败，避免只检查程序是否仍在运行。命令序号的增量包含低速采样漏过的中间命令，不能当作已经逐条观察到 38 次物理动作。

重启后的 `static-repro.jsonl` 是静态往返请求及随后用户复核晃动的混合窗口，不能整段作为静态验收。共 249 个样本、58 个使能样本，持续使能期间检测到 19 次相邻采样间的命令序号变化。两台 yaw 的反馈间断代次全程为 0，CAN 隔离位全程为 0；同时出现 IMU 故障位 `2`、姿态有效位变化和 `KF_PREDICTION_LIMIT=-12`。用户明确反馈静态保持不会快闪，快速晃动能够触发。

为区分执行器控制和姿态输入，随后请用户保持失能，仅手扶云台做小幅快速晃动，再扶稳。`imu-shake.jsonl` 共 270 个样本，读到 3 个姿态无效样本和 4 个预测超限原因，预测年龄最大记录为 57 ms；EKF 方向差距指标与阈值之比最高约 9.35。用户确认完成晃动并扶稳。失能时也能复现姿态拒绝及超限，说明无需 DM 正在出力即可触发上游失效。

这些都是运行中的顺序读取，连同 EKF 内部块读取也不保证原子一致。同一行可能同时包含不同毫秒的有效位、原因及数值；不能按行内字段反推精确先后、截止边界或真实失能次数。低速 SWD 数据也不足以直接回放 1 kHz 的完整惯性输入。

原始数据 SHA-256：

| 文件 | SHA-256 |
|---|---|
| `enable-baseline.jsonl` | `21bb0bd89eca73e148d9eaffae7b443f629cb20a0feb6a6b5791ac1d2427bb07` |
| `static-repro.jsonl` | `23f4d3154e7052c823bfdcf00afc6578814ec42236e6a329d8988136bfe37511` |
| `imu-shake.jsonl` | `15d15636bcdb597a88315866fdebd6f6bb92f2914e8ddda69f58f877d0fcd155` |

## 代码中的对应路径

1. [QuaternionEKF.c](../../../../modules/algorithm/QuaternionEKF.c) 的方向差距指标超过阈值、且已收敛时，返回 `KF_CORRECTION_REJECTED`，该轮不接受加速度校正。
2. [ins_task.c](../../../../modules/imu/ins_task.c) 配置的预测期限为 20 ms、预测方差比为 2。[kalman_filter.c](../../../../modules/algorithm/kalman_filter.c) 中任一预测许可条件不满足，返回 `KF_PREDICTION_LIMIT`；本轮尚未逐次区分最先触发的是年龄还是方差条件。
3. INS 收到无效结果后撤销控制姿态并调用 `RobotSafetySetImuValid(0u)`；云台反馈话题或安全许可随之失效。
4. [commissioning_gimbal_cmd.c](../../../../application/cmd/commissioning_gimbal_cmd.c) 撤销命令；[gimbal.c](../../../../application/gimbal/gimbal.c) 的停止路径调用 `DMMotorDisable()`，实际提交协议退出。
5. 新的合格测量恢复姿态有效性。人工使能请求仍保留时，后续新遥控帧满足安全管理的来源恢复条件，云台再次调用 `DMMotorEnable()`。这条路径没有要求姿态连续健康一段时间才重新进入电调使能模式。

因此，已确认的触发链是姿态测量拒绝、预测超限、云台许可撤销和快速恢复共同造成模式切换。当前证据不支持通过提高 DM 力矩上限或重发使能命令解决；也不能据此断定 IMU 硬件损坏、每次晃动都应保持闭环，或全部闪断都只由这一项导致。

## 验证和后续修复范围

构建既有 `attitude_filter_test`，运行 `production_attitude_backends_quality_prediction_and_isolation`，1/1 通过。该测试经生产姿态接口验证预测到期失效、下一份合格测量即可恢复有效，与现场恢复行为一致；它验证现有规则，没有证明闪灯已修复。

修复应同时保留失效后立即撤销输出，并为重新使能增加明确的恢复条件，覆盖短暂有效／无效交替，避免单份合格测量就恢复电调模式。连续健康等待时间或人工重新使能方式仍需确定并验证。另需记录足够快的原始惯性数据，评估正常云台运动下的测量拒绝和预测期限；本轮未放宽保护、未修改 PID，未验收修复后的动作。

`verify.py --fast` 通过 TODO、文档链接及工具回归，工具回归跳过 4 项；`git diff --check` 通过。交付前只读确认主控 563453 ms 时遥控在线、使能请求为 0、SAFE、故障字为 0，DM `running=0`、`protocol_enabled=0`、参考为零，最近退出命令已接受。随后关闭本轮只读服务释放探针；没有执行新的使能操作。
