# SV-0003｜视觉 B 版裸板烧录与启动核对

2026-12-29，现场确认只给目标 MC-02 裸板供电，执行器与发射机构物理隔离，无弹、上位机停发、无人同时调车。本次只写入 [SV-0002](../SV-0002-evidence/README.md) 的 **B 版**，未重编译。B 不含发射驱动，IMU 加热关闭。未烧录 A，未发送控制帧，未做运动或发射试验。

| 核对项 | 原板 MC02-0226 | 写入后 B |
|---|---|---|
| Build ID | `6df76d5bddb4ada18418e7d0ab5d6c62480374bc` | `506d7c4d5bf521f9ad5cb1732362358f438ed336` |
| 各自 ELF 中的 48 字节身份地址 | `0x2400A27C` | `0x2400A254` |
| 主控时钟，ms | 922013、922842、923668 | 13372、14174、14968 |
| 遥控接收计数 | 65551、65609、65669 | 938、994、1051 |

写入前后各采三次，遥控保持双下。六次均为 READY、`enable_requested=1`。IMU 有效、任务健康，故障位、功能许可、运动档、视觉收帧、三轴控制器输出、Pitch 力矩参考和发射请求均为 0。READY 不等于允许运动。没有电机实测力矩或跟踪精度数据。

## 操作与核对

1. 首次 SWD 连接识别到 Cortex-M7，初始化后未取得明确的运行状态。命令退出码为 1，未读取镜像，未擦写、停核或复位。现场重新确认隔离并授权后另开会话。第二次记录到 `initial=unknown`，等待 850 ms 并查询后为 `running`，结束时仍为 `running`。
2. 只读核对芯片、Flash 中的 Build ID 和 RAM 身份，按 64 KiB 分 16 块读出 1 MiB。前 309648 字节逐字节匹配原版 BIN，末 256 KiB 与原参数备份一致。另复制原 ELF，用 `arm-none-eabi-objcopy -O binary copy.elf image.bin` 导出的应用字节也一致。旧版含发射功能，不作为禁发射对照版。
3. 本次在识别前就安排了整片读取。旧版匹配后，只有参数基线待核实，本可只读最后四块。后续按[上车手册 G0](../../../development/哨兵实车上车调试.md)先判断备份范围，不默认整片读取。见[第 33 篇笔记](../../../学习笔记/33-受限整车联测与统一人工来源.md)。
4. 写入前再次核对同一芯片、原版身份和输出。CMSIS-DAP、SWD、`target/stm32h7x.cfg`，保留停核时冻结看门狗的设置，复位初始化后仍用 100 kHz。对已核验的 B 原始 ELF 仅执行一次 `program … verify reset exit`，退出码为 0，依次出现 `Programming Finished`、`Verified OK` 和 `Resetting Target`。
5. B 的 308292 字节加载到 `[0x08000000, 0x0804B444)`。日志记录补齐 28 字节，额外擦除 `0x0804B460..0x0805FFFF`，未到参数区起点 `0x080C0000`。本次未在写入后回读参数区。新只读会话核对同一芯片，三次采样前后两份完整身份均与 B 一致，关闭时内核运行。

离线复核：交付包 1203 个文件的散列一致，B 的 ELF、BIN 和 HEX 加载内容一致。两份读回身份通过 `check_identity.py --expect B` 核对。产品声明检查和 `python3 tools/workflow/verify.py --fast` 通过，工具测试共 338 项，其中 5 项跳过。

## 本机原始记录

目录 `build/sv-hold/preflight-20261229/`。各次会话的 `request.json`、`openocd.log`、`result.json` 分别记录实参、输出和退出码。首次中止见 `01-chip/`。只复核文件时，在交付包目录运行 `python3 -B check_identity.py --before <读回目录>/identity-before.bin --after <读回目录>/identity-after.bin --expect B`，读回目录为 `04-readback/`。

B 的源码提交为 `9ce34d49f6c791fac60470b645c3c0008533dd81`，不是文档提交号。原始交付包和仓库历史归档没有改写。本次记录不能代替以后对当前板上身份的确认。

| 文件 | SHA-256 |
|---|---|
| `local/previous.elf` | `c8f551411481abce0da842ca18d5f30942e4852fc56a191cfd3802785fd70677` |
| `local/previous.map` | `f86163f80fed565e01fdbd5519071820618523400450eb68d4da51a9e7279c56` |
| `02-original/flash-before.bin` | `73ed8bdbdcec7b240d7508228fa30331081452a89b2d57f38a542906b879c435` |
| `02-original/parameters-before.bin` | `413f4da1afa9483a6bf156cb7124f05276927eb843ce5d040c85725257120de4` |
| `local/B.elf` | `4879e3397a862b140e3ecce8b8216a83110fb4b80add5a8722865d32810079f7` |
| `03-write/openocd.log` | `62488802af4a99b221f63e97932cbae599db807a6659d0bc248702e8479c2c91` |
| `04-readback/openocd.log` | `e7f0b0de34fe0d11bea0bb02e691c3cb3068b5ea35e5b967a4133f075af9c0cd` |
| `receipt.json` | `62646207ca4b697b52d34df1ed6686a4d28aa65abcc7ea32456d3ef0a926b858` |
