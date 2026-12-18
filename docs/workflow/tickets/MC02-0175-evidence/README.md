# MC02-0175 仅云台视觉联调证据

范围见[规格](../../specs/commissioning-vision-gimbal.md)，任务状态以[TODO](../../../../.Doc/TODO.md)为准。本页供记录实际执行的命令、产物、退出码和未覆盖范围；下列关口在取得原始结果前不视为通过。

## 已有前置事实

- [MC02-0174 现场记录](../../tickets/MC02-0174-evidence/README.md#闭环联调的固件阻塞)确认：板上的 `commissioning/integrated` 没有视觉命令入口。失能 DAP 基线和只读相机采集不构成视觉闭环验证。
- 上位机研究目录 `restar-25-roi/research/projects/autoaim-perf-20261218/reproduce/safe_standard_mpc_once.cpp` 的限时禁火候选只下发 `mode=0/1`，仍须由 MCU 独立限制来源、时间和输出。该文件不在本仓库，执行记录归 MC02-0174。
- 该安全候选现调用 `Gimbal(config, true, 1500ms)`：串口打开后先发禁火 `mode=0`，未收到有效首帧时每 50 ms 重发，1.5 秒到期退出。已核对上位机源码；未以实体串口验证。

## 待填验证记录

| 关口 | 应保存的原始记录与结论 |
|---|---|
| 本机源码基线 | Git SHA、工作树差异、独立预设、ELF/BIN/map 的 SHA-256；标明构建前后版本。 |
| 主机与构建 | `verify.py --fast/--host/--firmware` 实际命令、退出码和失败项；SP、许可、断链与旧命令回归结果。 |
| 模块隔离 | 选中源码清单和 ELF 符号检查：存在 USB/SP/视觉/云台入口，不存在底盘与发射动作入口；三轴滑模和 pitch `drive_gain=0.2`、−25°～+10°、力矩上限 2.0、`gravity_offset=0` 取值核对。 |
| 烧录前 | 板上 Build ID、旧 ELF/map、完整有效的本机参数备份及其 SHA-256；新映像地址和擦除范围。旧版或参数不匹配时按上车手册重新读取。 |
| 烧录后失能 | OpenOCD 写入校验与板上身份；遥控失能、云台许可和电机输出为零，参数区未被本次写入的证据。 |
| CDC/SP | Windows/WSL 实际 VID:PID、BUSID、串口节点；首个 43 字节状态帧的 CRC、模式、姿态；USB `ready`、发送超时和恢复次数。 |
| 静止与低速 | 同次主机命令日志、DAP 角度/许可时间记录、图与摘要；目标颜色、是否始终在视野、是否固定或低速移动、现场失能与卸力结果。 |

`build/` 只保留原始日志和二进制产物。本页填入结果时须标明本轮实际执行者、命令、输入文件、退出状态、原始输出路径与 SHA-256；不能用预设名称或串口枚举代替板上功能验证。

## 文档草稿检查

在代码仍由另一任务并行编写时，执行 `python tools/workflow/verify.py --fast`，整条命令退出 1。TODO 契约检查通过；文档检查覆盖 230 个文件、2693 条链接，缺失 0，另有 8 条既有仓库外链接提醒。工具测试运行 221 项、跳过 4 项，其中 `test_referee_interaction_sim` 因本机缺少独立包 `referee_sim_app` 无法导入，故 `--fast` 不能记为通过。这次检查不代表新视觉命令代码、ARM 固件或板上联动已验收。

## 2026-12-19：一次烧录与失能通信预检

用户确认遥控左下／右中、云台卸力、四轮离地、供电限流、发射机构物理断电，并要求只烧录可完成自瞄闭环的专用版；本阶段结束后暂停，不进行运动测试。烧录前发现左下／右中虽输出零力矩，但原实现没有撤销准备状态，已改为入档时调用 `RobotSafetyRequestDisable()`；任务保护性停止也撤销准备状态。主机用真实 `remote_safety.c` 验证：停止后直接回运动档，即使收到新 `mode=1` 仍不动；重新双下保持一秒、切运动档并收到新帧后才可运动。

| 操作与输入 | 实际输出、退出状态和原始记录 |
|---|---|
| `python tools/workflow/verify.py --host --parallel 4`，最终源码 | Debug、Release 各 942/942 通过，退出 0；原始输出 `build/MC02-0175-vision-link/verify-host-safety-final2.log`，SHA-256 `90221F96A4724319D59C64B722E18A9CCCD3F010C608DFDB10A82FC700597F8D`。此前一次并发构建混入旧 Release 对象而失败，强制重编后完整重跑通过；不能把那次失败写成通过。 |
| `python tools/workflow/verify.py --firmware --parallel 4`；最终安全修复后另执行 `cmake --build --preset commission-vision-gimbal-rel --parallel 4` 和 `check_firmware_profile.py` | 默认五个裸板预设检查退出 0；日志 `build/MC02-0175-vision-link/verify-firmware.log`，SHA-256 `385F361FA947F72627FF604907D06564AC22751109A755173F3804EE032C0708`。最终专用 ARM 增量构建和独立 profile 检查分别退出 0、PASS；日志 `vision-gimbal-rel-safety-final2-build.log`／`vision-gimbal-rel-safety-final2-profile.log`，SHA-256 分别为 `3B1ADD1175D2F7AB6A4B20E520863BF3D50EEDF1FB269ABFB58F9DCF63D95876`／`DB28AC2122A29DDD6833DFBF067AB1D24E65903F842DB3EB9530CA54D665FE14`。默认预设整批在最后两处停止手势改动前运行；最后的专用映像来自修复后构建。 |
| 新映像，基于源码基线 `252648be` 的本次工作树；`arm-none-eabi-readelf -lW`／`-n`，ELF profile 检查 | `build/MC02-0175-vision-link/flash/candidate.elf` 3,522,008 B、SHA-256 `F37F12C09A4505B3960199888D5A596303E44FC5A8A40881B7205A099536A5F7`，Build ID `03954a8f9fae777dfeaa251abb99320e868af040`；同目录 `candidate.bin` SHA-256 `0744AF0D6BD63DB5A00573E555100D237A1A331517635BB1B13F318ABBCEBCEA`，`candidate.map` SHA-256 `90E1F12FE5BEE3E76FCDF1E0BCD25730FB2D49B80279EC3BC3ADF9C188836EB3`。ELF profile 检查确认 USB/SP/视觉/云台入口与仅云台模块清单，未链接底盘、发射动作入口。最后一个 flash LOAD 的末地址为 `0x080438D8`，低于参数区起点 `0x080C0000`。 |
| 烧录前只读 OpenOCD + `python build/MC02-0175-vision-link/read_idle_state.py`，旧 ELF | 板上 Build ID `dacc48b65a180cf8f3c49426af3b96b193f114f1`，`functions=motion=shooter=pitch_enabled=0`，pitch 力矩 0。`usb-cdc/idle-final-preflash.json` SHA-256 `9F92D0204D9E0C2B8EC321F93AE3EEC59BA09619354337C0DD7F8A9EA7211DF6`。本机旧 `previous.elf`／`previous.map`／`parameters-before.bin`（262,144 B）SHA-256 分别为 `3D5B7E993AA2F972D110CCEC0B5DF5676F50E0EA49C31FAD37998EFC829ABAE2`／`FAAD91677C5C7D20C74E1512929A5ADD4A927AB897B594965C81D9FEA6CA7A14`／`413F4DA1AFA9483A6BF156CB7124F05276927EB843CE5D040C85725257120DE4`，位于 `build/MC02-0174-autoaim-performance/live-closed-loop/backup/`。用户确认备份后未写板载参数，因此未重复回读。 |
| `openocd -f interface/cmsis-dap.cfg -f target/stm32h7x.cfg -c 'transport select swd; adapter speed 100; program {…/candidate.elf} verify reset exit'`，只执行一次 | 退出 0；`Programming Finished`、`Verified OK`、`Resetting Target`。OpenOCD 报额外擦除范围 `0x080438E0..0x0805FFFF`，仍低于参数区。完整命令 `flash/program-command.txt`、原始输出 `flash/program-verify-reset.log`（SHA-256 `9621AEB1F78332CD67350ECFD93CA8FBFF41541D6D98F770F48BF614EAF5673D`）、退出码 `flash/program-exit.txt`。本阶段**未对参数区再次回读**；“擦除范围未触及”不等于逐字节复核。 |
| 重启后 `usbipd list`、Windows 串口枚举；只读 DAP 匹配新 ELF 采集 2 秒 | `3-4 0483:5740 STMicroelectronics Virtual COM Port (COM14)` 为 `Shared`，DAP 仍为 COM9，相机 2-13 仍在 WSL；`usb-cdc/usb-inventory-postflash.txt` SHA-256 `85073C9BA22C83BCB1153FED3178843488A285397FFB0856307B42B9DDDBB575`。`usb-cdc/postflash-idle-2s.jsonl` 17 行、退出 0、SHA-256 `E9936197CA50D56D6FC9066289F1CC362DA26AC3D1D199A915D18238CDFC9B86`；板上 Build ID 与新 ELF 一致，`command_mode=aim_valid=pitch_enabled=pitch_torque=0`。此时 `robot_state=6`（ESTOP 锁存），不是 READY；复动前须由现场人员按手势恢复，不能把串口枚举当作可运动状态。 |
| `python tools/protocol_observer_serial.py --port COM14 --count 10`，固定禁火 `mode=0`；随后只读 DAP 2 秒 | 串口命令退出 0：`sent=10, mode=0, valid_status=98, crc_errors=0`；`usb-cdc/neutral-com14.log` SHA-256 `1708713E22D77F1980EFC8BCEB012DD8650FD23E3E8A262533DE338326F05AE4`。后续 DAP 的 RX 计数为 10、TX 为 98、TX drop 为 0，状态仍为 ESTOP、`command_mode=aim_valid=pitch_enabled=pitch_torque=0`；`usb-cdc/post-neutral-idle-2s.jsonl` 17 行、退出 0、SHA-256 `ACDBD4D5F13A68856945D38BD0D4B3DEFF40D634E91B5EAC96038C9874309A2F`。该测试验证禁火握手，未验证 `mode=1` 闭环。 |

只读失能波形见 `build/MC02-0175-vision-link/usb-cdc/post-neutral-idle.png`（SHA-256 `1BECDE876099D1EEDB1E1EAE9B58DCF31B65CA3F7B756639D8F9BC59A90B34BB`）。17 个样本中三轴滑模输出、pitch 使能和力矩均为 0；SWD 各字段分次读取，不能当作同一控制拍。探针和串口测试进程均已关闭。按用户要求，本阶段后暂停；静止目标、低速目标、上位机 `mode=1` 命令、DAP 实际角度的同次闭环采集及性能图均**未执行**，留在 MC02-0174。

交付前重跑 `python tools/workflow/verify.py --fast`：TODO 和文档链接检查通过；工具测试 225 项、跳过 4 项，只有既有的 `test_referee_interaction_sim` 因本机缺少独立包 `referee_sim_app` 导入失败，整条命令退出 1。原始日志 `build/MC02-0175-vision-link/verify-fast-final.log` SHA-256 `54502EFC31878E16D387ECAF57F207AE592BD06F265BBB9167E8AB7718A9B38D`；不把该检查记为通过。
