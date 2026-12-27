# 云台模式与输入

[本分支实际入口](../../README.md) · [应用导航](../README.md)。下文描述模块用法，是否启用看本次构建选择。

## 初始化

`GimbalInit()` 按车型配置登记云台电机和云台命令／反馈话题，并取得 INS 姿态数据对象。它在 RTOS 启动前由整车初始化调用；成功后才由 `RobotTask()` 周期调用 `GimbalTask()`。电机初始化会先设为停止，注册本身不会使能电机。

两种构型：

| 构型 | 登记顺序 | 反馈来源 | 额外要求 |
|---|---|---|---|
| `SINGLE_GIMBAL` | 大 yaw、pitch | 两轴均用外部 IMU | 无 |
| `MINI_GIMBAL` | 大 yaw、小 yaw、pitch | 大 yaw 与 pitch 用外部 IMU，小 yaw 用自身编码器 | pitch 上下限可用、小 yaw 偏置为有限值 |

三轴构型在限位缺失时不登记任何电机：`pitch_min_angle` 必须小于 `pitch_max_angle`，两者都要有限且落在 ±90° 内，`mini_yaw_offset` 也要有限。任一台电机或话题登记失败时按相反顺序撤销已取得的实例，无法撤销时通过 `GimbalInitRollbackFailed()` 上报整车。

`DUAL_GIMBAL` 和其他未接入构型直接返回失败。

## 模式行为

云台命令话题最多保留 50 ms。`GimbalTask()` 每轮读取一份新命令；读取为空、过期或失败时会清掉本地命令，随后按 `GIMBAL_ZERO_FORCE` 处理。

| 模式／条件 | 电机动作 | 参考值 | 反馈来源 |
|---|---|---|---|
| `GIMBAL_ZERO_FORCE` | 请求停止当前构型的每台电机，并把参考清零 | 0 | 不用于本轮控制 |
| `GIMBAL_GYRO_MODE` | 使能各轴；设置角度环和速度环 | 大 yaw 用命令值；pitch 越界先钳位；小 yaw 保持配置的偏置角 | 大 yaw 与 pitch 用外部 IMU |
| `GIMBAL_FREE_MODE` | 与 `GIMBAL_GYRO_MODE` 相同 | 同上 | 同上 |
| 未知模式 | 与停止分支相同 | 0 | 不用于本轮控制 |
| 命令读取失败或超过 50 ms | 本地命令清零，因此进入停止分支 | 0 | 不用于本轮控制 |
| 命令中的 yaw 或 pitch 非有限 | 按停止分支处理 | 0 | 不用于本轮控制 |

pitch 的钳位只在三轴构型生效：低于下限送到下限，高于上限送到上限。两轴构型保持原样，限位迁移留给后续切片。命令值非有限时不做钳位，直接停止整组电机。

当前 `FREE` 还没有独立的底盘跟随逻辑。不要依据模式名称推断它会读取电机编码器；生产分支的大 yaw 与 pitch 都选用外部 IMU。反馈回调将 yaw 总角度、pitch 角度、Z 轴陀螺仪速度和 X 轴陀螺仪速度分别作为弧度、弧度每秒数据提供，反馈来源允许 5 ms。

三轴构型单板运行时，三台电机的参考都带上命令里的安全代际；任一轴被拒绝就整组停止，不执行部分目标。

`DJIMotorStop()` 设置软件停止标志；电机控制任务据此把对应发送槽清零。`GimbalTask()` 返回不表示 CAN 报文已发送，也不能证明电机机械运动已经停止。

## 反馈与显示

云台反馈话题保持原字段：度制姿态加 yaw 电机单圈角度。三轴构型不向该话题增加小 yaw 字段，避免改动上下位机协议；小 yaw 的状态暂只经日志和后续健康快照暴露。板载显示仍暂停，`Gimbal_GetMotorSummary()` 只返回大 yaw 与 pitch。

## 验证边界

状态转换回归直接调用生产 `GimbalTask()`，检查电机接口调用、反馈来源、度到弧度换算、三轴登记与回滚、pitch 钳位和非有限目标。它不连接电机，也不验证实际转向、CAN 发送或机械运动。三轴回归见 `tests/host/application/gimbal/gimbal_three_axis_test.c`，模式与单板代际回归见 `tests/host/application/gimbal/gimbal_mode_test.c`。详见 [APP-09 记录](../../docs/workflow/tickets/APP-09.md)、[MC02-0058](../../.Doc/TODO.md) 和 [学习笔记 23](../../docs/学习笔记/23-Ozone辅助PID调参.md#云台模式的实际行为app-09)。
