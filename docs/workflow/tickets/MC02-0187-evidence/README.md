# MC02-0187 | 将哨兵上报的 pitch_vel 改为 IMU X 轴

2026-12-19。按用户要求，只有[有效姿态的速度取数](../../../../framework/modules/imu/ins_task.c)从 `INS.Gyro[Y]` 改为 `INS.Gyro[X]`。沿用 IMU 符号和 rad/s，偏航速度仍来自 Z 轴。控制环、下行解析、发射逻辑、USB 时序和参数均未改。此次校正上行字段，不把[视觉接入后往返](../MC02-0186-evidence/README.md)判为已修复。

## 新旧固件对照

| 项目 | MC02-0185 原版 | MC02-0187 本次烧录 |
|---|---|---|
| Build ID | `9a8013f5854a91241d637d03303d1c06f3d857c9` | `7f6aeba0f6d555a24ad9e6f6d44106a593d6fc17` |
| ELF SHA-256 | `2e5186116df81b694dba2a8892ffd95c399589915fa9c537dbff70944fe23021` | `687fe83c6caa22c8ec839c85ecd9d815bf129af1659852e071a73072192028e0` |
| BIN SHA-256 | `29e7ce63d17e0e539a54f5239510e3f00c317046339918bd2f1fc119b158bae9` | `6804f77fa5102af1020f2cbe28a25f0ab48b5d0e36d4cca4fa946057f6d959b1` |
| 有效姿态上行 `pitch_vel` | Y 轴，结构内偏移 84 字节 | X 轴，偏移 80 字节 |

两个 BIN 都是 303784 字节。排除 20 字节的 GNU Build ID 后，只有一个字节不同。用 `arm-none-eabi-objdump -d --disassemble=INS_Task` 核对，变化来自上行调用前读取陀螺仪数据的指令，偏移从 84 改成 80。两个 map 的 SHA-256 都为 `b57bd1b2610e73df2a5a6ad9e6f7651908f9d88e456aa7a0a5f79519e9578bb6`。

## 离线验证

1. [测试](../../../../tests/host/framework/devices/ins_filter_test.c)通过生产 `INS_Task`，只替换传感器输入和状态发送出口。原有两个姿态后端的有效性测试都通过；加上三轴不同值的检查后，原代码两项都在 X 轴检查处失败，CTest 退出 8。只改取轴行，两项通过。依次检查了 X 轴负值、正值，Z 轴不变，以及采样无效时两路速度清零。
2. Ubuntu 22.04 WSL，构建目录 `r=/home/mc02/build/mc02-0187`。运行 `cmake --preset commission-integrated-vision-rel -B "$r/arm" -DCMAKE_EXPORT_COMPILE_COMMANDS=ON`、`cmake --build "$r/arm" --parallel 4`，再执行 `python3 tools/workflow/check_firmware_profile.py --profile commissioning --commissioning-target integrated_vision --role single --vision-transport usb --ui-disabled --build-dir "$r/arm" --nm arm-none-eabi-nm "$r/arm/Basic_Framework_MC02_commissioning_integrated_vision.elf"`，全部退出 0。RAM 用量仍为 124752 / 131072 字节，未测任务栈余量。
3. 逐个检查 ELF 中有文件内容的加载段，与 BIN 以及独立 `objcopy -O binary` 输出一致。Flash 内容结束于 `0x0804A2A8`（不含），按 128 KiB 扇区计算预计擦除到 `0x08060000`（不含），早于参数区 `0x080C0000`。
4. WSL 运行 `python3 tools/workflow/verify.py --no-wsl --host --build-root "$r" --parallel 4`，Debug 和 Release 各 939/939 通过。运行 `python3 tools/workflow/check_product_layout.py --root .` 和 `python3 tools/workflow/verify.py --no-wsl --fast --build-root "$r" --parallel 4`，布局、TODO、链接和工具检查通过；链接缺失 0、既有提醒 17；工具 248 项中 244 通过、4 跳过。

## 本机备份

原始命令、输出、返回码和校验表保存在 `build/MC02-0187-pitch-vel-x/`。构建前把上版 ELF、BIN、map、清单和最近的完整参数副本保存到 `backup/`，逐文件比对 SHA-256。用户确认上次烧录后未标定或写参，沿用 262144 字节的 `parameters-before.bin`，SHA-256 为 `413f4da1afa9483a6bf156cb7124f05276927eb843ce5d040c85725257120de4`。这是本机旧应用和参数的副本，不是整片 Flash 回读。

## 烧录前为什么停过一次

2026-12-19 13:56:02 UTC，DAPLink 读到旧版身份，`tick_ms=2927505`、`vision_rx_count=3470`、`state=5`、`fault_flags=0x08`。遥控左下／右中，输出参考为零。`0x08` 是 [ROBOT_FAULT_CAN_BUSOFF](../../../../framework/runtime/safety/robot_safety.h)，不指明哪条总线，也不能仅凭它认定接线有问题。读数成功，预检脚本因故障位退出 1，随即关闭只读会话，没有烧录或复位。

用户说明当时只有 USB 供电，整车未上电，随后确认已在整车断电的情况下单独重新给主控上电。遥控保持失能，发射机构断电，两台上位机停发。新会话仍用旧版 ELF 校验身份，保留所有预检项，另核对[核心 CAN 故障记录](../../../../framework/runtime/can/robot_can_runtime.c)。连续 3 次 `core_can_buses=3`、`fault_can_buses=0`，总事件计数和各总线事件计数都为 0。首次故障的具体原因未确认，未写 RAM 清故障。

## 烧录和复位后核验

源码提交 `e882b499a318aadd2041e0f0104e541f0280a868`。提交后重新构建，ELF、BIN、map 与提交前的文件逐字节一致。14:01:37.922～14:01:49.248 UTC，使用 Horco CMSIS-DAP v2、100 kHz SWD，默认 `target/stm32h7x.cfg`。仅对候选 ELF 执行一次 `program {…} verify reset exit`，OpenOCD 退出 0，日志包含 `Programming Finished`、`Verified OK` 和 `Resetting Target`。末段补齐 24 字节，额外擦除 `0x0804a2c0..0x0805ffff`，未触及参数区。没有整片擦除或重读参数。

| 只读检查（400 kHz） | 烧录前，USB 独立启动 | 烧录后 |
|---|---|---|
| 匹配的 Build ID | 上表 MC02-0185 | 上表 MC02-0187 |
| `tick_ms` | 56303、56952、57618 | 6889、7516、8134 |
| 遥控接收计数 | 3994 → 4088 | 465 → 554 |
| 左／右开关、`state`、`fault_flags` | 2／3、3、0 | 2／3、3、0 |
| IMU 有效、任务正常 | 1、1 | 1、1 |
| 使能请求、功能许可、视觉接收计数 | 全为 0 | 全为 0 |
| pitch 使能、力矩、三轴输出、发射参考 | 全为 0 | 全为 0 |

前后读到的配平都是 1.2，`drive_gain=0.2`、总力矩上限 3.6，手动软件限位 −35°～+25°，视觉原始 IMU 坐标范围 −25°～+35°。复位后 3 个样本均为 `vision_tx_count=1`，Windows 识别到主控 COM14，探针服务已关闭。没有打开串口、发送控制帧或使能机构。枚举和计数不能证明另一台上位机收到正确的速度，也不能证明整车供电时 CAN 正常或抖动消失。

[当前固件清单](../../../../firmware/latest/manifest.json)保存版本和文件校验值。本机目录 `build/MC02-0187-pitch-vel-x/` 中的关键原始记录如下：

| 文件 | SHA-256 |
|---|---|
| `pre-state.json`（首次停止） | `66d642eb1a82ccb5eba57c344a2493c9144c1eae7a4332c33c521a59e9d7618f` |
| `usb-only/pre-state.json`（独立启动） | `d1451b535a00436353a7ced01aa776fd230453b68b13ba0e432b14b710452250` |
| `program-openocd.log` | `52e15ca907d8815850ef3d3ca7874f0fec69fd0c4b1aa9af04e68d039d37e05a` |
| `post-state.json` | `a7a15666fae8bc4f1b565693238b4b695b4bd3252be1cfc9d989089c38cb9e54` |
| `pnp-after.log` | `49c4c80a7015d8330c194234ea5032e1f1c430990b6ddd1183ee04ef97d1c627` |

如需回退，旧应用见 `backup/previous.elf` 和 `backup/previous.bin`，也可从 `aac5dd9f` 的 `firmware/latest/` 取出。核对上表旧版散列后，按[上车手册 G0](../../../development/哨兵实车上车调试.md)重新检查现场和参数备份。回退 Git 文件不会改变板上程序。
