# MC02-0187 | 将哨兵上报的 pitch_vel 改为 IMU X 轴

2026-12-19。按用户要求，只有[有效姿态的速度取数](../../../../modules/imu/ins_task.c)从 `INS.Gyro[Y]` 改为 `INS.Gyro[X]`。沿用 IMU 符号和 rad/s，偏航速度仍来自 Z 轴。控制环、下行解析、发射逻辑、USB 时序和参数均未改。此次校正上行字段，不把[视觉接入后往返](../MC02-0186-evidence/README.md)判为已修复。

## 旧版与候选的区别

| 项目 | MC02-0185 原版 | MC02-0187 候选 |
|---|---|---|
| Build ID | `9a8013f5854a91241d637d03303d1c06f3d857c9` | `7f6aeba0f6d555a24ad9e6f6d44106a593d6fc17` |
| ELF SHA-256 | `2e5186116df81b694dba2a8892ffd95c399589915fa9c537dbff70944fe23021` | `687fe83c6caa22c8ec839c85ecd9d815bf129af1659852e071a73072192028e0` |
| BIN SHA-256 | `29e7ce63d17e0e539a54f5239510e3f00c317046339918bd2f1fc119b158bae9` | `6804f77fa5102af1020f2cbe28a25f0ab48b5d0e36d4cca4fa946057f6d959b1` |
| 有效姿态上行 `pitch_vel` | Y 轴，结构内偏移 84 字节 | X 轴，偏移 80 字节 |

两个 BIN 都是 303784 字节。排除 20 字节的 GNU Build ID 后，只有一个字节不同。用 `arm-none-eabi-objdump -d --disassemble=INS_Task` 核对，变化来自上行调用前读取陀螺仪数据的指令，偏移从 84 改成 80。两个 map 的 SHA-256 都为 `b57bd1b2610e73df2a5a6ad9e6f7651908f9d88e456aa7a0a5f79519e9578bb6`。

## 离线验证

1. [测试](../../../../tests/host/ins_filter_test.c)通过生产 `INS_Task`，只替换传感器输入和状态发送出口。原有两个姿态后端的有效性测试都通过；加上三轴不同值的检查后，原代码两项都在 X 轴检查处失败，CTest 退出 8。只改取轴行，两项通过。依次检查了 X 轴负值、正值，Z 轴不变，以及采样无效时两路速度清零。
2. Ubuntu 22.04 WSL，构建目录 `r=/home/mc02/build/mc02-0187`。运行 `cmake --preset commission-integrated-vision-rel -B "$r/arm" -DCMAKE_EXPORT_COMPILE_COMMANDS=ON`、`cmake --build "$r/arm" --parallel 4`，再执行 `python3 tools/workflow/check_firmware_profile.py --profile commissioning --commissioning-target integrated_vision --role single --vision-transport usb --ui-disabled --build-dir "$r/arm" --nm arm-none-eabi-nm "$r/arm/Basic_Framework_MC02_commissioning_integrated_vision.elf"`，全部退出 0。RAM 用量仍为 124752 / 131072 字节，未测任务栈余量。
3. 逐个检查 ELF 中有文件内容的加载段，与 BIN 以及独立 `objcopy -O binary` 输出一致。Flash 内容结束于 `0x0804A2A8`（不含），按 128 KiB 扇区计算预计擦除到 `0x08060000`（不含），早于参数区 `0x080C0000`。
4. WSL 运行 `python3 tools/workflow/verify.py --no-wsl --host --build-root "$r" --parallel 4`，Debug 和 Release 各 939/939 通过。运行 `python3 tools/workflow/check_product_layout.py --root .` 和 `python3 tools/workflow/verify.py --no-wsl --fast --build-root "$r" --parallel 4`，布局、TODO、链接和工具检查通过；链接缺失 0、既有提醒 17；工具 248 项中 244 通过、4 跳过。

## 本机备份

原始命令、输出、返回码和校验表保存在 `build/MC02-0187-pitch-vel-x/`。构建前把上版 ELF、BIN、map、清单和最近的完整参数副本保存到 `backup/`，逐文件比对 SHA-256。用户确认上次烧录后未标定或写参，沿用 262144 字节的 `parameters-before.bin`，SHA-256 为 `413f4da1afa9483a6bf156cb7124f05276927eb843ce5d040c85725257120de4`。这是本机旧应用和参数的副本，不是整片 Flash 回读。
