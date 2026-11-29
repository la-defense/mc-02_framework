# MC02-0154：受限云台 pitch 不响应遥控

任务状态以 [TODO](../../../../.Doc/TODO.md) 为准。用户在 2026-11-30 确认：供电已有限流模块，发射机构物理断电；随后已将遥控双开关拨上失能，DM 电调绿灯常亮。电机动作由用户在现场执行。

## 现象与定位

接手时板上身份与原 ELF 匹配，Build ID 为 `f977fe34f630e1ebe71d02c09584879572b5af10`。启动完成、遥控在线、故障字为零，云台处于 READY。运行态 SWD 采样没有停核、复位或写内存。

两次样本的系统时刻为 352980 和 354151 ms，DM 最后反馈均为 12795 ms。应用 pitch 目标为 −25°，IMU 换算的物理 pitch 约 −38.1°，闭环输出为 6.0，DM 参考为 −6.0。发送暂存区是 `7f ff 7f f0 00 00 03 33`，但暂存区有数据不代表报文已经发送。DM 的位置、速度、力矩及温度都沿用旧反馈。

用户失能后，DM 参考变为零，反馈时刻重新连续更新到 451219 和 452399 ms。这把问题缩小到使能后新增的周期帧竞争，不能据此认定电调故障。

受限云台的通信发送周期为 2 ms。小 yaw 的 DJI 周期帧和 DM 周期帧共用 CAN2，二者也各为 2 ms；旧平台入口每拍每条总线只推进一帧。队列按优先级及到期时间选择，DJI 帧保留 4 ms，DM 帧保留 10 ms。DJI 每拍都有较早到期的新帧，DM 帧持续被新目标替换，无法轮到硬件发送。

## 修改与回归

- 仅在 `MC02_PROFILE_COMMISSIONING_GIMBAL` 下，平台发送入口每拍推进两次。每次仍走 `CANProcessTxChecked`，逐帧检查剩余预算，没有绕过期限检查或放宽任务预算。
- pitch 在输出力矩前额外检查 DM 最近反馈。未收到反馈或超过配置的 20 ms 时，清除 pitch 闭环状态并交付零力矩；保留协议轮询，以便取得新反馈。IMU 和两路 yaw 有效不能替代 DM 反馈。
- 重复调用 pitch 使能接口时保持 PID 和首帧标记，仅在使能状态变化时重新初始化闭环，避免应用每拍报告使能就反复清除控制状态。
- DM 报文测试改用协议量程的固定比例输入，继续比较独立的黄金字节，避免把旧量程对应的绝对输入写死。没有修改电调量程或 PID 参数。

`dm_gimbal_dispatch_test shared-bus` 链接真实 DM、CAN 队列与平台派发入口，模拟小 yaw 和 DM 每 2 ms 同时提交。修改前在 `dm_sent >= 19 && yaw_sent >= 19` 处失败；修改后两路发送断言通过。额外用例只允许第一帧预算，确认第二帧没有交给 HAL。

`gimbal_three_axis_test` 让 IMU 与 yaw 保持新鲜，只把 DM 反馈年龄改成 21 ms。修改前在 `dm_pitch_ref == 0` 处失败；修改后零力矩及新反馈恢复后的闭环检查通过。

最终 `python tools/workflow/verify.py --host` 通过：WSL Debug、Release 各 898/898。`--fast` 中的 TODO、文档链接及工具回归通过。另用 HEAD 的云台实现叠加本次两处保护、链接当前三轴测试，检查通过；本次提交不需要纳入前任的调试插桩及参数修改。

## 固件与硬件边界

受限云台预设 `commission-gimbal-debug` 已用 WSL 构建，ELF 角色检查通过。验证入口目前不识别该预设，因此该目标用 `cmake --build --preset commission-gimbal-debug` 单独构建。带 `--build-dir` 的完整清单检查会要求 `VISION_USE_VCP`，而该预设实际关闭视觉模块；本次不能把 ELF 角色检查称为完整源码清单检查。

默认 `--firmware` 批次在 `rcdiag-debug` 配置时被车型检查拒绝：`Chassis and motor selection must match the current vehicle declaration`。本次没有修改车型构建声明，未为通过检查而放宽它；默认批次不能记为全部通过。

烧录前备份首次连接报 `CMSIS-DAP command mismatch / CMD_INFO failed`，未开始备份或烧录。按手册停止自动重试，用户重插 DAPLink 后才重新进行 100 kHz 分块备份。原始记录放在 `build/pitch-session-20261130/`，软件回归日志放在 `build/pitch-host-20261130.log`。

| 项目 | 实测结果 |
|---|---|
| 烧前整片 Flash 1 MiB SHA-256 | `45b2bab0c29144242e80c9351e8bada8f1de466c57b1d0e03ec397fae6ea3bb1` |
| 烧前参数区 256 KiB SHA-256 | `413f4da1afa9483a6bf156cb7124f05276927eb843ce5d040c85725257120de4` |
| 新 ELF SHA-256 | `6fb0beb71b8fe0e712274f38bfe8579486d700313a2e00d41f8deb6b64b5c4d2` |
| 新 ELF Build ID | `d9458dc8d5b67f37511f6a7a2e9dd0b3978d19af` |
| 100 kHz 烧录与校验 | `Programming Finished`、`Verified OK`、`Resetting Target` |
| 擦除范围 | 镜像止于 `0x08043dac`，额外擦除止于 `0x0805ffff`，未触及 `0x080c0000` 参数区 |
| 烧后参数区 | 完整回读 262144 字节，与烧前逐字节一致，SHA-256 不变 |
| 烧后启动 | `init_stage=5`、`init_failed=0`、`init_failure_count=0`；运行态身份匹配新 ELF |
| 烧后遥控与许可 | 遥控在线，`enable_requested=0`、`safety_state=3`（SAFE）、`fault_flags=0`、`iwdg_reset_flag=0` |

启动样本时刻 146124→147161 ms，遥控样本 147471→148549 ms，均报告 running。复测前请求用户现场使能，先核对 DM 反馈持续更新，再进行左摇杆上下点动。本次原始只读数据及参数回读均在 `build/`；本文保留能复核结论的身份、散列和读数。

第一轮提交时尚未完成现场动作。接手时已有 16 个文件的未提交修改，第一轮保留它们，没有把这些调试代码和参数视为已完成验收。

## 使能瞬间抖动与手推方向诊断（MC02-0155）

用户使能后反馈：只有 pitch 在使能瞬间剧烈抖动，大小 yaw 没有同样现象。已要求立即失能，用户确认停止；只读复核 `enable_requested=0`、SAFE、故障字零。任务仍未通过现场验收。

第一轮采样窗口覆盖了动作：DM 反馈恢复到 198465、199165、199861 ms，位置、速度及力矩都发生变化，说明周期发送不再持续阻塞。角度及力矩不是同一时刻原子读取，不能据此计算控制延迟或频响。

随后保持失能，由用户扶稳云台手推抬头并放回，取得 240 个样本。IMU pitch 原始角在 2.91°～38.83° 变化；物理 pitch 定义为原始角取反，与 DM 位置的相关性为 0.999746，位置变化斜率约为 1.038 rad/rad。IMU 原始角的差分与 gyro X 的拟合系数为 0.997，Y／Z 分量接近零。手推数据支持继续用 X 轴角速度，且 DM 正位置对应物理抬头。

接手时的未提交代码把 `DMMotorSetRef(dm_pitch_motor, torque)` 改成了 `-torque`，与上述机械方向相反。IMU 的 `pitch_sign=-1` 已把测量换成物理抬头为正，不应再反转电机力矩。新的三轴回归要求低于目标时 DM 参考为正、高于目标时为负；修改前在正力矩断言处失败。上一轮只检查力矩有限及限幅，没有覆盖这条方向关系。

修复去掉额外取反，力矩上限及速度环 MaxOut 从接手时未提交的 6.0 回到原提交的 2.0，PID 增益不变。使能前需由现场人员把 pitch 扶到软件范围内，避免初始物理角约 −38° 被目标钳到 −25°，形成约 13° 的位置误差。本次没有把较小上限当作已验证的稳定参数。

方向修改后的 WSL Debug／Release 各 898/898，受限云台构建通过。新 ELF 的 SHA-256 为 `f5fde86cb684486dbe3db082bd6907c47505a3345615c2308abda88a209aac4e`，Build ID 为 `a9b18c62945bceda9a560bd3a59eef92eed572e1`。

第二次烧录前，曾尝试用 ELF 与首轮原始备份组成中间版本备份。首份候选的填充与目标不一致，未通过校验；随后停核 `verify_image` 路径出现意外复位、等待 halted 超时及 Cortex-M CRC 算法错误。当时停止该路径，没有用候选文件作为已验证备份，也没有继续烧录。只读 `targets` 确认核心 halted，随后用户按手册把主供电与探针 USB 一起断开约 5 秒再接回。

首次烧录前实际读取的 1 MiB 原始备份与完整参数备份仍保留；中间版本 ELF 另存为 `build/pitch-session-20261130/before-sign-fix.elf`。后续继续使用原始备份作为回退依据，不再对中间版本执行整片 CRC 算法。

冷上电后，100 kHz 烧录方向修正版，日志再次包含 `Programming Finished`、`Verified OK`、`Resetting Target`。镜像止于 `0x08043d9c`，额外擦除止于 `0x0805ffff`，未触及参数区。现场保持失能，稳定性不能据此判为通过。
