# 32-达妙力矩电机与云台 pitch 闭环

云台 pitch 轴换成了达妙 DM4310。它和 GM6020 的控制方式不一样：仓库里的 DM 驱动只支持直接力矩模式，注册后保持失能，必须显式使能，再每周期给力矩；位置和速度环不在驱动里。因此 pitch 的外环只能用 IMU 的 pitch 角和角速度在应用层闭环，不能照搬 DJI 的 `DJIMotorSetRef` 角度参考。

这带来三个直接后果：

1. **反馈来源不同。** DJI 云台用电机编码器做角度环，DM 只回报协议位置/速度/力矩，且力矩量纲没有标定。pitch 的角度必须来自 IMU；DM 的反馈只用于诊断和方向核对。
2. **使能顺序不同。** DM 注册成功不等于能转：先 `DMMotorControlInit()` 创建任务，再 `DMMotorEnable`，使能被 CAN 接受后才给力矩；停止时 `DMMotorStop` 清参考，任务仍会周期发零力矩以保留反馈。
3. **安全边界不同。** IMU 过期、目标非法、DM 离线时，应用层必须直接把力矩清零并停止，不能沿用上一帧输出。第一帧反馈只建立计时基准，不输出力矩，避免用错误的 dt 积分。

本轮先把 pitch 闭环做成独立模块 `gimbal_pitch.c`：角度环输出角速度参考，速度环输出协议力矩，带目标上下限、输出限幅、重力前馈参数和样本过期停止。主机测试覆盖目标钳位、输出方向、限幅和过期停止。它还没有接进 `gimbal.c` 和受限云台构建；下一步要在确认 DM 的 CAN ID、Master ID、MIT 模式和机械限位后接入。

后续已经接进三轴路径：大 yaw、小 yaw 继续用 DJI 角度环，pitch 走 `gimbal_pitch.c` 的 DM 闭环，两轴构型保留原来的 DJI pitch 路径。车型配置把 pitch 改成 CAN2、`tx_id=0x01`、`rx_id=0x11`、`OPEN_LOOP`，构建驱动列表加入 `dm`，DM 源码进入可移植框架清单。台架上用达妙助手把 CAN ID 设为 `0x01`、Master ID 设为 `0x11`，模式选 MIT。受限云台命令入口还没接，所以现在还不能只靠手柄单独点动云台。

方向不能靠猜。IMU 的 pitch 正负取决于安装朝向，同一份代码换一个安装面就会反；所以配置里加了 `pitch_sign` 和 `directions_confirmed`，现场手推抬头读出符号、填进去并确认后，pitch 闭环才允许出力。物理限位按实测改成抬头 10°、低头 25°，配置里的上下限也用物理抬头为正表示。达妙“正力矩抬头”同样要用小力矩复核，不能只信铭牌。

## 相关材料

- [云台应用](../../application/gimbal/gimbal.c)
- [pitch 闭环模块](../../application/gimbal/gimbal_pitch.c)
- [DM 驱动](../../modules/motor/DMmotor/dmmotor.c)
- [MC02-0058 记录](../workflow/tickets/MC02-0058.md)
