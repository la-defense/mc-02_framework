# MC02-0172：双裸板 CAN 证据

任务状态只在 [.Doc/TODO.md](../../../../.Doc/TODO.md) 维护。实施范围见[规格](../../specs/dual-board-can-bringup.md)，代码使用方法见[工具说明](../../../../tools/dual_can_bench/README.md)，教学解释见[学习笔记](../../../学习笔记/双平台CAN裸板联调.md)。

## 输入、探针和备份

原目录 `D:\RoboMasterRelated\OpenSourseProject\developing` 的 HEAD 为 `3db4db586c62144f2c918c56d2a82924474e5cd8`。隔离工作树为 `C:\Users\Administrator\.codex\worktrees\dual-can-bringup\developing`，分支 `feat/dual-board-can-bringup`。输入的 15 个修改文件逐字节导入，并以 `c6e3d10e` 保存基线；[输入清单](input-manifest.json)、[原始差异](input-working-tree.patch) 和[原目录复查](original-tree-preserved.json) 留在本目录。

先用通用 Cortex-M 配置读取 CPUID/DBGMCU，再绑定目标系列，未用 H723 配置探测 C 板：

| 板 | 探针序号 | CPUID | DBGMCU ID | 实测 Flash |
|---|---|---|---|---|
| DJI C / F407 | 507211307360 | 410fc241 | 10076413 | 1024 KiB |
| MC-02 / H723 | 5626382032 | 411fc272 | 10016483 | 1024 KiB |

UID、完整 Flash 双次独立读取及 SHA256 见[备份清单](backup-manifest.json)。两次读取字节相同。备份时没有发出 halt、reset、erase 或 program。未取得原固件符号，未验证其原有应用功能；只完成无侵入身份读取与原 Flash 保留。

最终回读两板完整 1 MiB Flash：[结果](flash-preservation.json) 确认新 BIN 对应区字节相同，`0x08020000` 之后的 896 KiB 以及末尾 256 KiB 与原始备份逐字节相同。H723 参数 A/B 位于末尾 256 KiB；F407 旧参数布局未知，因此保留完整 Flash，不把某个尾区臆定为其全部参数。

原始 BIN、独立复读 BIN、烧录后回读 BIN、恢复脚本及日志交付在本次输出包 `outputs/dual-can`。恢复脚本已在额外文件副本上运行并校验哈希，没有把原固件重新烧回板上；最终通信固件保留供检查。选项字节、OTP 和外部存储未备份或改写，完整硬件恢复演练尚未进行。

## 构建与隔离

独立入口为 `bench/dual_can`。两端共用 `dual_can_bench.c` 的固定容量队列和派发，以及现有 wire、CRC、TimeMapping。最终 v3 还使用生产话题桥与真实消息中心的入站发布及订阅读回。板级实现只含时钟、指定 CAN 和诊断；MC-02 PC13/14/15 在初始化时保持低，不链接电机、发射或受控电源开启函数。

经典 CAN 为 1 Mbit/s：H723 CAN2 PB5/PB6，CAN 时钟 120 MHz，`3 × (1+29+10)`；F407 CAN1 PD0/PD1，CAN 时钟 42 MHz，`3 × (1+10+3)`。F407 HSE 使用 12 MHz。FD/BRS 关闭，标准 ID 为 MC-02 `0x5a0`、C 板 `0x5a1`。

两端 ELF 及板上身份见[最终固件清单](firmware-v3-identity.json)。两个 OpenOCD 配置分别固定探针序号、VID/PID、接口及实际 UID；GDB/Tcl/Telnet 端口分别为 H723 `3333/6666/4444`、F407 `3343/6667/4445`。程序校验使用 `program ... verify reset exit`，原始输出均出现 `** Verified OK **`。未执行 mass erase 或解锁读保护。

常用命令：

```sh
cmake -S bench/dual_can -B build/dual-can/h723 -G Ninja -DBENCH_BOARD=mc02-h723
cmake --build build/dual-can/h723 -j8
cmake -S bench/dual_can -B build/dual-can/f407 -G Ninja -DBENCH_BOARD=dji-c-f407
cmake --build build/dual-can/f407 -j8
python3 tools/workflow/verify.py --host --build-root build/dual-can/regression
python3 tools/workflow/verify.py --firmware --presets bench-debug --build-root build/dual-can/regression
python3 tools/workflow/verify.py --fast
```

WSL Debug/Release 各 902/902 项通过；新增双端核心及真实话题桥测试均在两种构建执行。ASan/UBSan 的双端核心测试通过。原框架 `bench-debug` ARM 构建及 profile 隔离检查通过；双板独立 ARM 目标分别构建通过。这些构建不表示整车已获得 F407 支持。

`--fast` 首次失败于工作树缺少被忽略的独立 `tools/referee_sim` 包。随后从原目录复制未改动的 `referee_sim_app` 到工作树被忽略目录，原独立仓库 HEAD 为 `ad20deeb576d262c37b37dcc615883093a318363`；重跑通过。随后新增统计停更和订阅读取失败检查，最终快速检查 202 项、跳过 4 项，通过。没有通过改测试为跳过来隐藏依赖失败。

## 连续通信与故障

v2 独立连续段为 605.892 秒、513 个一致读数，见[统计](endurance-v2-summary.json)。两端正常段的 raw 缺号/乱序、分片错误、CRC、过期、软件发送错误、硬件 FIFO 丢失、bus-off、同步拒绝均无新增。首尾计数允许两板 100 ms 发布点和在途帧造成的小差异；序号缺失另行累计。

最终 v3 的生产话题桥连续段为 **605.721 秒、550 个一致读数**，见[统计](endurance-v3-summary.json)与[起止读数](endurance-v3-endpoints.json)。C 板本段 raw 发送/接收为 60580/60577，MC-02 为 60570/60573；两板发布点不同，边界差均在约定范围内。生产桥实际发布 C 板 30288 条、MC-02 60573 条；每个采样点的订阅者均读到有效话题，序号与已接收话题相同。正常段各错误计数无新增，启动编号不变，统计持续推进。正常观察采用低频运行态读取，未停核、复位或打断点；故障阶段不混入正常段。

结束时[两板运行态](final-board-state.json)为在线、话题可读、模拟许可均为 0。MC-02 GPIOC MODER 的 PC13/14/15 均为输出模式，ODR 对应位均为 0；这是寄存器证据，不代替外部电压测量。自建的两个 OpenOCD 服务随后关闭，内核继续运行。

板上故障记录见[检查结果](fault-checks.json)及[脚本结论](faults-summary.json)：

- 两端分别停发：两端 `online=0`、`permission=0`、`bridge_valid=0`；恢复后话题可读，但许可保持 0。新的非零使能编号可以再次取得模拟许可。
- 两个方向各注入旧来源时刻、原包重复、逆序分片、坏 CRC、缺中间分片：接收端相应拒绝计数增加，后续正常话题恢复。
- 两端分别 `reset run`：启动编号变化，另一端识别新启动段；旧许可撤销，重新同步后不自动使能。
- 两端分别 halt 一秒再 resume：对端许可撤销，恢复后两端许可仍为 0。停核造成的积压、错误和计数只归故障阶段。

用户现场确认“已断开并恢复”，见[确认记录](physical-human-confirmation.json)。[物理断线统计](physical-disconnect-statistics.json)捕获离线样本跨度 5.561 秒；[观察结论](physical-disconnect-summary.json)显示两端许可撤销，接回后同步、话题订阅恢复，未改变使能编号时许可仍为 0。软件停发没有冒充物理断线。

## 联调中处理的失败

1. 初版关闭自动重发，真实收帧已有，但分片大量被拒。改为启用重发、单帧在途及 50 ms 超时取消后，正常分片恢复；仲裁失败未重试是与这些观察一致的解释，未用独立 CAN 分析仪逐帧确认。
2. `build-cmake` 助手缺少 `tool_config`；使用实际 WSL CMake/Ninja 完成构建。
3. 烧录助手在报告成功后因缺少 `args.no_save_profile` 异常退出。没有采用该提示作为证据；改用固定配置直接调用 OpenOCD，保留完整程序/校验输出和退出码。
4. 首次完整 Flash 回读超过 RPC 默认 5 秒等待。命令在设备服务侧继续完成；增加该次回读等待到 120 秒后分别用 35.9/26.0 秒完成两板读取。此操作发生在最终正常段之前。

## 能证明和不能证明的范围

已验证的都是无执行器裸板上的诊断消息与模拟许可，未接 DT7/DR16、DM8009、M3508 或其他电机。没有通过电机控制、平衡、功率、机械支撑或实车急停验收。未测示波器波形、全网电机负载和端到端微秒延迟；本次物理断线未产生 bus-off，因此硬件 bus-off 恢复分支未被单独故障覆盖。单板重启测试使用软件热复位，未做单板断电冷启动；`.noinit` 启动编号不保证冷启动唯一，接入控制前应补上可靠会话重建和冷启动重连测试。

当前发送端由测试核心生成诊断消息，入站使用生产话题桥；完整生产 CAN 优先级调度、RTOS 注册、发送桥和 `can_time_sync` 服务仍需按平台接口继续移植。后续按已有物理参数推进六电机和控制模型，但电机模式、限值及实际机构参数复核前，不开放运动配置。
