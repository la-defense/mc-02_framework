# MC02-0207｜哨兵跟踪的目标导数与 SP 状态上行

**交付范围：单板 `commission-integrated-vision-rel` 离线候选，未烧录。** [综合视觉规格](../../specs/commissioning-integrated-vision.md)列出 43 字节上行的逐字段定义、下行导数的使用条件和限幅。[学习笔记第 33 篇](../../../学习笔记/33-受限整车联测与统一人工来源.md)解释算法与方向。[验证数据](verification.json)保存文件散列及量化结果，[改动前核对](uplink-contract.md)记录上位机与旧固件原先的约定。任务状态只在 [TODO](../../../../.Doc/TODO.md) 维护。

## 原因与修改

旧版在 [SP 入口](../../../../application/vision/vision_control.c)已校验六个浮点量并换成度制。[命令任务](../../../../application/cmd/vehicle/commissioning_integrated_cmd.c)发布云台话题时却只填角度，没有填入四个导数。这样，原本平滑的角速度只能从阶梯状的目标角重新估计。上行还有两个不同的问题：任一功能获准就可能报告 1；姿态复合转动时，直接取陀螺 Z、X 分量不等于两项标量角的变化率。

- **下行**：只在真正选中 `mode=1` 时使用同帧导数。接管首拍、目标仍被限速的轴、越界回程和超过 20 ms 的导数都不走新路径。角度仍按 50 ms 期限和原来的选源规则处理。没有下行源时间戳，不做延迟外推。没有改变发射逻辑、遥控档位或 `mode=2` 的角度控制。
- **控制**：[滑模面](../../../../framework/modules/control/gimbal_smc.c)用限幅、滤波后的目标速度减实测速度，替代目标角差分。加速度经过限幅，先乘 0.10，再与其余控制项一起乘驱动比例。这个系数还没有做实机辨识。[大 yaw](../../../../application/gimbal/gimbal.c)继续追中，小 yaw 补剩余角速度，不重复施加总偏航前馈。pitch 保持配平 1.2、驱动比例 0.2、总力矩参考上限 3.6。
- **上行**：同一份 IMU 快照提供原始四元数、单圈角和三轴陀螺；安装变换留给另一台上位机。`mode=1` 表示允许接管，不是已执行的回执。弹速和发数仍是 30 m/s 和 0。姿态无效、超过 5 ms 或接近欧拉角奇异点时跳过本次发送。这里的时效从 MCU 采样算到组帧，无法证明主机何时读到。

## 回归与数值核对

| 验证 | 结果 |
|---|---|
| 原版与新增断言 | 基线 5/5。新增[命令断言](../../../../tests/host/application/commissioning/commissioning_integrated_cmd_test.c)在旧版未读到 `0.2 rad/s` 对应的 yaw 速度；[执行端断言](../../../../tests/host/application/gimbal/gimbal_three_axis_test.c)在接入前得不到 1.16 的 pitch 参考。两次 CTest 均返回 8。新增滑模和同帧上行接口前，两个测试目标因缺少类型或字段而编译失败。接入后全部通过。 |
| 上行状态 | 覆盖第一帧前、双下、仅手动云台、仅底盘、联动、撤销许可、代际变化、旧样本、奇异点、跨圈及 143 种合成姿态的 `q` 与 `−q`。默认 QuaternionEKF 和另编的 Fusion 标量约定均通过。 |
| 协议与时效 | [内存 USB 替身](../../../../tests/host/application/vision/vision_auto_send_test.c)比对独立给出的 29/43 字节样例和 CRC。实际命令和云台函数核对单位、符号、分轴限速、零速、20/21 ms、时钟回绕、切源、无效输入及输出限幅。 |
| 主机与运行时检查 | GCC 11.4.0，Debug、Release 各 947/947。ASan 和 UBSan 联合检查相关用例 11/11。 |
| ARM 构建 | 5 个裸板预设和 3 个调试预设都通过链接与配置检查，另有 6 个未完成配置的正式预设按预期拒绝。`identdiag-debug` 在未改动的 `motor_ident.c:87` 报初始化器缺括号警告；三个调试版无编译警告。 |

对上行角速度还做了一次独立数值核对。用固定种子 207 生成 8,192 组单位四元数和三轴体角速度，加 4 组跨圈及 2 组奇异姿态。将四元数分别向前、向后旋转 1 μs，按 [QuaternionEKF 标量定义](../../../../framework/modules/algorithm/QuaternionEKF.c)求角并对跨圈差值取最短弧，除以 2 μs。主机 Release 的生产上行函数跳过了预期的 45 组近奇异姿态。其余 8,153 组与中心差分对照，yaw、pitch 最大绝对误差分别小于 1.34×10⁻⁵ 和 1.23×10⁻⁵ rad/s，均低于预设的 4×10⁻⁵ rad/s。这只检验运动学换算，不含 IMU 噪声和估计漂移。

首次 `--fast` 检查中，[旧上行测试](../../../../tests/contracts/test_vision_uplink_policy.py)数的是 `VisionSend()` 子串，把综合版的 `CommissioningIntegratedVisionSend()` 和另一个预设的 `VisionSend()` 一起计数，误判为发送两次。现在分别检查两个互斥分支，并检查实际组帧函数没有等待接收帧。两项专项测试通过。另外只在内存中分别注入重复发送、漏发、错误入口和等待收帧等 7 个改动，检查均能检出。主机生产函数测试另行核验首个下行帧到达前的上报行为。

修正后 `--fast` 通过。源码阶段核对 271 份文档、3,454 条链接，没有缺失。17 条提醒和 MC02-0186 原条目过长提示均与本次改动无关。工具测试共 290 项，286 项通过，4 项跳过。单独核实了跳过原因：缺少绘图依赖 1 项、旧版崩溃记录 1 项、专用诊断 ELF 2 项。日志中的端口示例和板上身份不符提示来自工具测试的替身，不是一次实机访问。

### 理想匀速反馈下，阶梯角引起多少多余校正？

[匀速对照](../../../../tests/host/application/gimbal/gimbal_three_axis_test.c)每 2 ms 调用云台任务，给出理想的 ±5°/s 实测反馈，两组输入只有速度来源不同，目标加速度为零。每段 1.2 s，舍去前 200 ms，计算剩下 500 拍的 `RMS(力矩参考 − 1.2)`。正、反向在下表精度下结果相同。

| 目标更新间隔 | 只用角度估速 | 同帧速度 |
|---:|---:|---:|
| 2 ms | 0.00000060 | 0.00000000 |
| 10 ms | 0.04738530 | 0.00000000 |
| 20 ms | 0.08483898 | 0.00000000 |

这里比较的是**协议力矩参考的额外分量**，不是实测力矩或跟踪角误差。对照已经假定电机理想跟随，不能用它证明实车上偏、抖动或下放滞后消失。此前实车异常仍按 MC02-0186 跟踪。

## 构建、复核与恢复

本次[交付目录](../../../../firmware/latest/README.md)包含 [ELF](../../../../firmware/latest/Basic_Framework_MC02_commissioning_integrated_vision.elf)、[BIN](../../../../firmware/latest/Basic_Framework_MC02_commissioning_integrated_vision.bin) 和[清单](../../../../firmware/latest/manifest.json)。源码提交 `8f3e3a3a98e7378488d8e1d9334087d9838c0d49`。BIN 的 SHA-256 为 `dba62bc7b1d8cee14abc059657c8446da9c88234d3a45f5557da7192ebf07af6`。清单中的 `last_flash` 仍对应 MC02-0203。

基线为 `sentry` 的 `c6efcb7e`。旧版对应[上次烧录记录](../MC02-0204-evidence/README.md)，不代表本轮读取过主控。使用 WSL Ubuntu 22.04、CMake 3.22.1、Arm GCC 10.3.1。`build/MC02-0207-sp-trajectory/` 中的同名 JSON 与日志分别保存实际命令、开始时间、耗时、退出码、散列和原始输出。主机和裸板构建用基线归档加本轮源码副本，交付版直接在仓库根目录构建。主要入口如下：

```sh
B=/home/mc02/build/MC02-0207-sp-trajectory
python3 tools/workflow/verify.py --no-wsl --fast --build-root "$B/verify" --parallel 5
python3 tools/workflow/verify.py --no-wsl --host --build-root "$B/verify" --parallel 5
python3 tools/workflow/verify.py --no-wsl --firmware --build-root "$B/verify" --parallel 5
d="$B/release/commission-integrated-vision-rel"
cmake --preset commission-integrated-vision-rel -B "$d" -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
cmake --build "$d" --parallel 5
python3 tools/workflow/check_firmware_profile.py --profile commissioning --commissioning-target integrated_vision --role single --vision-transport usb --ui-disabled --build-dir "$d" --nm arm-none-eabi-nm "$d/Basic_Framework_MC02_commissioning_integrated_vision.elf"
```

本机通用构建助手缺少 `tool_config`；仓库 `verify.py --firmware` 也不接受调试预设名。因此三个调试版使用 CMake 原生预设和仓库的 `check_firmware_profile.py`，不把参数试跑失败算成固件失败。另两个调试预设为 `commission-integrated-rel`、`commission-vision-gimbal-rel`。一次命令查询因 `head` 提前关闭管道返回 141，改用完整输出核对。

- Build ID：`61be44e0e984c983f2d4ba06cb41178b671d5753`。ELF 的两个可加载段、分别从 HEX 和 ELF 导出的二进制与 BIN 逐字节一致。BIN 308,608 字节，加载范围为 `[0x08000000, 0x0804B580)`，参数区从 `0x080C0000` 起。
- RAM 125,008 / 131,072 字节，余 6,064 字节。编译器 `-fstack-usage` 给出的单函数栈帧中，命令任务由 1,056 增至 1,104 字节，双 yaw 参考计算由 368 增至 448 字节。这不是完整调用链或运行时栈水位。
- 未连接探针、相机、串口或主控，没有启动视觉、移动机构、刷写固件或更改板载参数。旧文件可从基线提交或本机 `source-original.tar` 在独立目录恢复。恢复本机文件不会更改主控。

### 用提交重新构建

在原目录用 `cmake --build "$d" --clean-first --parallel 5` 重新构建，ELF、BIN、HEX 三个文件与首次产物逐字节一致。另将基线和本次提交变动的 27 个文件从 Git 归档解到新目录，独立构建也通过配置检查，但首次 BIN 比交付版小 16 字节。检查字符串发现 FreeRTOS 的 5 个文件名带有不同的绝对路径。在对照构建中用 `-fmacro-prefix-map` 把路径映射回原目录后，两个 BIN 只剩 GNU Build ID 的 20 个字节不同。该对照没有替换交付版。复核设备身份应使用交付清单的散列，不能只看提交号或文件大小。
