# MC02-0178 哨兵综合候选烧录与失能启动记录

任务状态以 [TODO](../../../../.Doc/TODO.md) 为准。本次按用户要求烧录 `sentry` 已归档的最新综合候选，只检查失能启动，不运行自瞄、底盘、云台或发射动作。

## 输入与现场条件

- 操作前分支为 `sentry`，HEAD 为 `0eeb1da7245a56f0e0915963866446b4850bb2a9`，与 GitHub `sentry` 一致，工作区原本干净。与固件源码提交 `edba5d4594b388c92d4c11e3fc90aab18b4444b0` 比较，`Core/application/bsp/modules/USB_DEVICE/Drivers/Middlewares` 与构建预设没有运行代码差异；本次直接使用已归档产物，没有重新构建。
- 用户本轮确认：遥控左下／右中、电机已卸力、四轮离地、主电源限流、发射机构物理断电、上位机停止发令。
- 目标产物为 `firmware/latest/Basic_Framework_MC02_commissioning_integrated_vision.elf`，预设 `commission-integrated-vision-rel`。ELF 为 3,736,892 B、SHA-256 `2e0bac130a467108d7454f490df371fd89209665a7a634680b4772d22dd949c4`，Build ID 为 `8e5e529f978a56ce160a397d059efe19c19d455d`。清单与磁盘文件检查通过。
- 本机 OpenOCD 为 xPack `0.12.0+dev-02228-ge5888bda3-dirty`，探针为 Horco CMSIS-DAP v2（`faed:4870`，序列号 `507211307360`），SWD 识别 Cortex-M7 和 STM32H72x/73x。

## 旧版本、本机备份和写入范围

原始文件统一放在 `build/MC02-0178-flash-20261219-152603/`。烧前只读会话使用 `tools/openocd_running_inspection.cfg`，以旧 ELF 离线解析地址，再用 `probe_snapshot_live.resolve_observation_identity()` 和 `read_verified_snapshot()` 核对板上身份。两个样本的旧 Build ID 均为 `03954a8f9fae777dfeaa251abb99320e868af040`，`enable_requested=aim_valid=pitch_enabled=0`，pitch 力矩为 0，遥控开关为 2／3。旧样本有 `fault_flags=2`（IMU_INVALID），没有据此绕过安全检查或执行运动。

本机 `backup/` 保存下列文件，复制后重新计算 SHA-256：

| 文件 | 大小 | SHA-256 |
|---|---:|---|
| `previous.elf` | 3,522,008 B | `f37f12c09a4505b3960199888d5a596303e44fc5a8a40881b7205a099536a5f7` |
| `previous.map` | 1,736,208 B | `90e1f12fe5bee3e76fcdf1e0bcd25730fb2d49b80279ec3bc3adf9c188836eb3` |
| `parameters-before.bin` | 262,144 B | `413f4da1afa9483a6bf156cb7124f05276927eb843ce5d040c85725257120de4` |

旧 ELF/map 来自 MC02-0175 的独立烧录归档；参数文件沿用 MC02-0174 的完整本机备份，用户此前已确认其后未写板载参数，分支整理也未操作硬件。这是本机文件归档，不是本次整片 Flash 回读。新 ELF 的 Flash LOAD 止于 `0x0804A6B8`，按 128 KiB 扇区扩展后的预计擦除区间为 `0x08000000..0x0805FFFF`，低于参数区起点 `0x080C0000`。

## 实际写入

关闭本次只读 OpenOCD 后，复用已安装 `flash-openocd` 技能的 `build_flash_command()` 组装接口和目标配置，由有 180 秒时限的 `subprocess.run` 执行一次。时限用于保留完整原始输出，不改变 OpenOCD 的写入或校验行为。核心命令为：

```text
openocd -f interface/cmsis-dap.cfg -f target/stm32h7x.cfg
  -c "bindto 127.0.0.1; gdb port disabled; telnet port disabled; tcl port disabled;
      transport select swd; adapter speed 100;
      program {D:/RoboMasterRelated/OpenSourseProject/developing/build/MC02-0178-flash-20261219-152603/candidate.elf} verify reset exit"
```

执行开始于 `2026-12-19T06:29:25Z`，耗时 10.777 秒，退出 0，输出包含 `Programming Finished`、`Verified OK`、`Resetting Target`。额外擦除区间为 `0x0804A6C0..0x0805FFFF`，符合预检查；没有整片擦除或参数写入命令。本次不重复读取参数区，不能将“擦除未触及参数区”写成“参数逐字节复核通过”。完整 argv、退出码、输出分别在 `program-command.json`、`program-exit.txt`、`program-openocd.log`；结构化摘要为 `program-result.json`。

## 复位后只读结果

复位后重新启动只读配置，不停核、不写 RAM、不再次复位。读取前先以新 ELF 匹配板上 Build ID；三个样本全部匹配 `8e5e529f978a56ce160a397d059efe19c19d455d`，`uwTick` 从 78576 推进到 80023 ms。

| 项目 | 三个样本均观察到 |
|---|---|
| 启动与状态 | `init_failed=0`，`safety_state=3`（SAFE），`fault_flags=0` |
| 核心输入 | 遥控在线，左下／右中；`imu_valid=calib_valid=task_healthy=1` |
| 准备与功能 | `enable_requested=ready=functions=motion=shooter=0` |
| 视觉 | `vision_selected=aim_valid=vision_mode=0`，RX/TX/TX drop 均为 0 |
| 云台与发射参考 | 大 yaw、小 yaw、pitch 滑模输出，pitch 力矩，双摩擦轮及拨弹参考均为 0；pitch 与摩擦轮使能诊断为 0 |
| USB 枚举 | Windows 可见主控 VCP `COM14`，DAP 为 `COM9`；没有打开业务串口或发包 |

这些业务字段分次读取，不是同一控制拍记录，也不是电流、机械卸力或长期稳定性测量。烧前 IMU_INVALID 在烧后样本中不再出现，只说明该时段 IMU 有效，不能证明该故障根因已定位。未发送 `mode=0/1/2`，未复核本版串口握手、运动跟随、失联制动、空仓送料或带弹行为。MC02-0176 的现场联动验收保持未完成。

两次只读 OpenOCD 均在本次读数结束后关闭，只终止本次登记的 PID；没有遗留探针会话，也没有为清除故障追加复位。

## 日志校验与恢复

| 原始记录 | SHA-256 |
|---|---|
| `preflash-idle.json` | `cee75d6a4e276088fe905badb086a15ffddfab90a1a7cc50e7b7835e23c96a23` |
| `program-openocd.log` | `28abe577f2a60c523cc9b6af12fd533b6b372c75a494c4c100ae4eaac067ed44` |
| `postflash-idle.json` | `22eae0d78e821afdae4c2ca04423def6485328bab7168d7def60e694ae4f1690` |

应用回退使用本轮 `backup/previous.elf`，先核对其 SHA 和现场失能条件，再按相同接口、100 kHz 及 `program … verify reset exit` 路径写回；参数区不随应用回退重写。若参数基线后来变化，或需要恢复参数，先按[上车手册](../../../development/哨兵实车上车调试.md)重新确认，不能盲写旧参数。本轮没有执行回退，以保留已烧录的综合候选。

## 交付检查

本次只改交付状态与证据，不改 ELF/BIN、运行源码或硬件参数。`python tools/workflow/check_product_layout.py --root .` 退出 0；`verify.py --fast --parallel 4` 在 WSL 退出 0，TODO 通过，文档 238 个、链接 2749 条、缺失 0，工具测试 246 项、跳过 4 项。原始输出 `verify-fast.log` 的 SHA-256 为 `011b340f8fb518713081b51b77e601e9b099fcaf7063b46f6652996cc22a4a53`。测试日志中的模拟串口及拒绝身份信息来自主机桩件，不是额外的实体串口操作。

运行代码未变，本轮不重复编译或重跑主机 C 测试；历史主机与 ARM 结果仍属于构建证据，本次新增的硬件结论仅为上述写入、校验、复位和失能读数。教学说明同步更新第 29 篇，MC02-0176 仍保留现场验收范围。
