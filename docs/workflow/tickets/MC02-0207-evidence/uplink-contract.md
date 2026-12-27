# MC02-0207｜SP 上行字段核对

本次约定：综合版上行 `mode=1` 表示**当前处于联动档，底盘和云台许可有效，可以接收视觉请求**，不代表已经接管。下位机保留滤波器输出的 IMU 四元数，由另一台上位机按修正后的配置处理安装方向。下表记录改动前的行为。MC02-0207 已按用户确认，把综合版上行速度改成标量角的瞬时变化率，详见[现行规格](../../specs/commissioning-integrated-vision.md)。

## 43 字节里有什么

偏移从 0 起。核对依据是 [MCU 发送结构](../../../../framework/modules/communication/vision/vision_protocol.h)第 31–51 行、[姿态填充](../../../../framework/modules/imu/ins_task.c)第 712–741 行和上位机 `io/gimbal/gimbal.hpp:18–32`、`tracking_gimbal.cpp:268–307`。

| 字节 | 字段 | 改动前的来源与含义 |
| --- | --- | --- |
| 0–1 | `head` | 固定字符 `SP`。 |
| 2 | `mode` | 上位机将 0、1、2、3 分别读作 `IDLE`、`AUTO_AIM`、`SMALL_BUFF`、`BIG_BUFF`。综合版只上报 0 或 1。 |
| 3–18 | `q[4]` | 四个 float，顺序 w、x、y、z，描述 IMU 机体系到导航系的旋转。 |
| 19–22、27–30 | `yaw`、`pitch` | 单圈偏航角、俯仰角，单位 rad。沿用 IMU 正方向：左转 yaw 增大，抬头 pitch 减小。 |
| 23–26、31–34 | `yaw_vel`、`pitch_vel` | 机体系角速度的 Z、X 分量，单位 rad/s，不乘电机方向。 |
| 35–38、39–40 | `bullet_speed`、`bullet_count` | 弹速 float、累计发数 uint16。沿用 [30.0 m/s](../../../../application/vision/master_process.h) 和 0，均为占位值。 |
| 41–42 | `crc16` | [组帧函数](../../../../application/vision/master_process.c)第 1029–1041 行对前 41 字节计算 `CRC16_SP_REFEREE`。 |

`tracking_entry.cpp:185` 把弹速交给 `tasks/auto_aim/planner/planner.cpp:27–32`。该规划器把超出 10～25 m/s 的值在函数内替换为 22 m/s，上行帧仍是 30 m/s。

## 为什么要区分“可接管”和“已接管”

旧综合版在 [INS 任务](../../../../framework/modules/imu/ins_task.c)第 731–741 行直接使用 [RobotSafetyIsReady](../../../../framework/runtime/safety/robot_safety.c) 的结果。后者第 884–894 行只要求控制有效、状态为 READY 且至少一项功能获准。[九档表](../../../../application/cmd/vehicle/integrated_rc_mode.c)第 21–34 行允许双下已准备但无输出；仅底盘、仅手动云台也可能有许可。这些状态都不代表视觉可以接管。

只跟踪程序启动时要求收到未超时的 `IDLE` 状态，随后才在 `AUTO_AIM` 下处理图像（`tracking_entry.cpp:149–155、231–256`）。`safe_standard_mpc_guard.hpp:85–115` 在进入该模式时记录标量角度作为起点，再等待新图像。若上行 1 要等到[仲裁代码](../../../../application/cmd/vehicle/commissioning_integrated_cmd.c)第 204–207、249–255 行的 `vision_selected` 成立，双方都会等对方先发第一帧。真正接管仍须检查姿态、下行指令是否合法，以及切换后是否收到新帧。`VisionGetSnapshot` 返回的 `status.mode` 是**最近下行帧**的模式，不能用它核对上行偏移 2 的字节（[源码](../../../../application/vision/master_process.c)第 1068–1081 行）。

## 姿态与速度不能按字段名互换

[解算公式](../../../../framework/modules/algorithm/QuaternionEKF.c)第 213–220 行把绕 X 的角记作 Pitch；方向见[哨兵配置](../../../../vehicle/sentinel_robot/sentinel_config.c)第 439–440 行。[既有测试](../../../../tests/host/framework/devices/ins_filter_test.c)第 232–246 行给三轴不同输入，断言上行速度取 Z、X，采样失败时归零。**体轴角速度是瞬时旋转在随动坐标轴上的分量，欧拉角速度是姿态角对时间的导数。** 复合转动时两者一般不相等，不能把这个测试当作欧拉角导数一致性的证据。

`tracking_gimbal.cpp:123–158、268–307` 把四元数放入插值队列，独立保存标量。`tracking_entry.cpp:241–247` 把插值姿态交给 `tasks/auto_aim/solver.cpp:31–35、48–51`，后者计算 `Gᵀ R(q) G`，其中 `G = R_gimbal2imubody`。这个运算不会改写标量字段。用户提供的 `sentry (1).yaml:99` 与 [MC02-0189 修正矩阵](../MC02-0189-evidence/README.md)一致，本机 `configs/sentry.yaml:106` 却是单位阵。两份配置不能混作同一套测试条件，也不能在下位机再做一次安装变换。

## 证据边界

[RobotTask](../../../../application/robot.c)第 787–790 行名义上每 5 ms 提交一次状态。帧内无采样时间、序号或应答标识。[发送计数](../../../../application/vision/master_process.c)第 1043–1051 行统计 USB 接受提交，不代表上位机已读到。旧 [INS 任务](../../../../framework/modules/imu/ins_task.c)第 567–573、724–745 行有提前返回或仅撤销控制快照的路径，未必同步刷新发送缓存。即使 CRC 正确，主机接收时间也不能证明 IMU 样本是新的。

此页只记录改动前的源码核对，未接设备。候选版的软件验证另见[交付记录](README.md)。下位机行号取自 `2ad9c74e` 的综合视觉预设。上位机路径相对相邻的 `restar-25-roi` 工作树（`e67c4d28`，有本地改动），只跟踪入口及串口实现取自本仓库 `build/MC02-0206-observation/candidate/host/`。两份源码、守卫和本机配置的 SHA-256 与 [MC02-0206 留档](../MC02-0206-evidence/verification.json)相符。另核对了 `gimbal.hpp`、`solver.cpp`、`sentry (1).yaml`，散列前 12 位依次为 `55527bfdf595`、`23104589d458`、`13db2d201e91`。本机文件不能证明另一台机器实际加载的版本。
