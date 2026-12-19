# MC02-0180：遥控 pitch 上抬受阻

操作者确认：没有上位机命令，持续上推时云台在水平附近停住。任务状态见 [TODO](../../../../.Doc/TODO.md)。原始记录在本机 `build/MC02-0180-pitch/`。

## 修复前的实车记录

旧 ELF 对应 Build ID `8e5e529f978a56ce160a397d059efe19c19d455d`。第一次读取发现开关为 2/2，停止并请操作者核对；第二次 OpenOCD 报核状态 unknown，停止并保留日志。操作者确认现场不变后再读，前后身份一致、开关 2/3、功能许可和 pitch 输出为零、视觉接收计数为零。期间没有复位、停核或写 RAM。

![旧综合版上抬时的角度和力矩参考](pitch-before.png)

冻结记录 `board-trace.jsonl`（SHA-256 `7ae00dda45b9b4a76e6d93a41baac37a45db0aa9244f1b741e3e63ae498b0689`）覆盖启动后 462916～463298 ms。目标从 −9.18° 升至 +10°，最后 42 点不再增加；反馈从 −29.95° 到 −17.21°。192 点里有 156 点力矩参考达到 2.0，且每拍都等于滑模项。读数时主控已运行约 1396 秒，这段历史波形不能证明最后一次操作的停角，也不能排除机械干涉。

## 用同一输入比较配置

使用 `SentinelConfigInit()`、综合命令任务和 `GimbalPitchUpdate()`，模拟无视觉帧、反馈固定水平、角速度为零、左摇杆上推 330/660，2 ms 一拍，共 500 拍。表中力矩为驱动标度的控制参考，不是实测负载力矩。各组编译参数、输出和退出码见 `comparison.json`。

| 配置 | 水平保持 | 末拍目标 | 末拍力矩 |
| --- | ---: | ---: | ---: |
| 旧综合版 | 0 | +10° | 0.8908 |
| 只把上限提到 3.6 | 0 | +10° | 0.8908 |
| 只恢复配平 1.8 | 1.8 | +10° | 2.0000 |
| 只恢复遥控行程 | 0 | +25° | 2.0000 |
| 恢复配平和上限 | 1.8 | +10° | 2.6908 |
| 恢复配平、上限和行程 | 1.8 | +25° | 3.6000 |

初版综合配置把遥控也限制在 −25°～+10°，并且没有旧整车版的配平。即使力矩上限调高，固定水平时的计算值仍低于原配平量。按操作者选择恢复 MC02-0173 的 −35°～+25°、配平 1.8、总上限 3.6。滑模增益仍为 0.2，备用 PID、两条 yaw 轴和发射逻辑不变。视觉目标单独限在物理角 −25°～+10°，不能从范围外的姿态发起接管；配平和总上限仍由两种来源共用。

## 软件验证

在 WSL Ubuntu-22.04 仓库根目录执行，`b=/home/mc02/build/mc02-0180`，`d=$b/arm`。

- 修复前 `production_sentry_manual_pitch` 在上推力矩断言失败。仅放开机械行程时，视觉 +11° 越界用例也按预期失败。修复后两项和原整车命令测试通过，另覆盖反向离开限位、反馈超时撤力、低头越界和回到范围后丢弃旧帧。
- `python3 tools/workflow/verify.py --no-wsl --host --build-root "$b" --parallel 6`：首轮发现新增车型源文件缺少格式检查选项。补入统一检查后，Debug、Release 各 946/946，退出 0；两次独立执行 `commissioning_integrated_vision_cmd_test pitch` 均输出 1.8000、25.000、3.6000。
- `python3 tools/workflow/verify.py --no-wsl --firmware --presets bench-debug --build-root "$b" --parallel 5`：裸板构建及配置隔离检查通过。该产物不用于本次烧录。
- 综合预设未列入统一脚本的清单。实际构建使用 `cmake --preset commission-integrated-vision-rel -B "$d" -DCMAKE_EXPORT_COMPILE_COMMANDS=ON`、`cmake --build "$d" --parallel 4` 和 `python3 tools/workflow/check_firmware_profile.py --profile commissioning --commissioning-target integrated_vision --role single --vision-transport usb --ui-disabled --build-dir "$d" --nm arm-none-eabi-nm "$d/Basic_Framework_MC02_commissioning_integrated_vision.elf"`，均退出 0。RAM 124784/131072 B（95.20%），不代表任务栈余量已验收。

- `python3 tools/workflow/verify.py --no-wsl --fast --build-root "$b" --parallel 4`：TODO 和文档链接检查通过，工具测试共 246 项，其中 4 项跳过，退出 0。

## 映像与恢复

新 Build ID `a41ba1100ba8fb947567931f882c02039640fba8`，ELF SHA-256 `60312f30de26dbce39d7d031fdab95654cde8003a61adc61300dacdb16a7c86c`。两个有数据的 LOAD 段与 BIN 逐字节一致，结束地址（不含）为 `0x0804A738`，预计擦除止于 `0x0805FFFF`，参数区始于 `0x080C0000`。

操作者确认上次烧录后没有写参，沿用 MC02-0178 的 256 KiB 参数备份。旧 ELF、map 和参数已复制到本机 `backup/` 子目录，哈希见 `backup/index.json`。需要回退时，先按[上车手册](../../../development/哨兵实车上车调试.md)重新确认现场、身份和参数状态，再用 `backup/previous.elf`（SHA-256 `2e0bac130a467108d7454f490df371fd89209665a7a634680b4772d22dd949c4`）恢复应用，校验并复核旧 Build ID 和失能状态。不要随应用回退覆盖参数。

## 烧录和失能启动

源码提交 `b9adfbbcc9e5bf1c141798fbc73886fe03015f29`。提交后增量构建没有需要重编的对象，ELF 和 BIN 哈希不变。烧录前后均用 `python tools/workflow/check_product_layout.py --root .` 核对[产物清单](../../../../firmware/latest/manifest.json)，退出 0。

操作者确认左下／右中、电机卸力、四轮离地、限流、发射机构物理断电、无上位机命令。烧录前按旧 ELF 解析地址，连续三次核对板上身份和 38 个字段。旧版仍保留 READY 资格，但开关为 2/3，底盘与发射请求、功能许可、两条 yaw 输出、pitch 力矩和发射参考均为 0。详见 `preflash-idle.json`。

2026-12-19 07:12:54 UTC，关闭只读会话后，用 Horco CMSIS-DAP v2（序列号 507211307360）在 100 kHz 下执行一次 `program {…/build/MC02-0180-pitch/candidate.elf} verify reset exit`。OpenOCD 耗时 10.68 秒，依次报告 `Programming Finished`、`Verified OK`、`Resetting Target`，退出 0。对齐填充 8 字节，额外擦除 `0x0804A740..0x0805FFFF`，未触及参数区。本次没有回读参数区，不作逐字节一致声明。完整命令、输出和退出码见 `program-command.json`、`program-openocd.log`、`program-exit.txt`。

复位后换用新 ELF 解析地址，通过 `tools/openocd_running_inspection.cfg` 只读检查。三个样本都匹配新 Build ID，`uwTick` 从 8984 推进到 9921 ms，遥控有效帧从 615 增至 682。开关 2/3、SAFE、READY=0、故障 0、IMU 有效、许可与输出参考均为 0。板上读到滑模启用、增益 0.2、行程 −35°～+25°、配平 1.8、力矩上限 3.6。详见 `postflash-idle.json`。只读会话已关闭，COM14 仍可见。

没有发送视觉命令或驱动机构。操作者还需复测低幅抬升能否越过水平、反向下放及失能卸力。没有修复后的运动波形。
