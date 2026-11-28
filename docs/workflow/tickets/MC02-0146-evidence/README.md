# MC02-0146 验证记录

本记录前半部分是本机配置与构建检查，末尾一节是 2026-11-27 首次实车 G1 采集。任务状态以 [TODO](../../../../.Doc/TODO.md) 为准。全程没有让任何执行器动作。

## 构建入口

新增的 `commission-chassis-debug` 预设按预期把两项确认列全后拒绝配置：

```sh
cmake --preset commission-chassis-debug -B build/wsl/rejected-commission-chassis-debug
```

```text
CMake Error at cmake/mc02_configure_vehicle.cmake:34 (message):
  Commissioning chassis requires confirmation in
  application/config/sentinel_robot/sentinel_build.cmake (APP-10 /
  MC02-0144):
    MC02_VEHICLE_COMMISSIONING_CHASSIS_CONFIRMED: wheel geometry, motor
IDs/directions, reduction, output limits and independent power
    MC02_VEHICLE_MANUAL_INPUT_CONFIRMED: manual mapping, input age,
command timing and speed slew limits
```

配置阶段停在车型声明，没有进入源码清单一节，也没有生成任何 ELF。这条预设不进入 `tools/workflow/presets.py` 的官方清单，因此不改变 CI 矩阵和 `verify.py --firmware` 的默认预设。

## 固件构建

`python3 tools/workflow/verify.py --firmware --presets bench-debug,rcdiag-debug,commission-observe-rcdiag-debug --parallel 1` 通过，用时 487.5 秒。三份固件均通过源码清单、编译数据库、Ninja 链接输入和 ELF 隔离检查。

| 预设 | 产物 | text | data | bss |
|---|---|---|---|---|
| `bench-debug` | `Basic_Framework_MC02_bench_safe.elf` | 257088 | 900 | 153080 |
| `rcdiag-debug` | `Basic_Framework_MC02_rcdiag_bench_safe.elf` | 260952 | 900 | 153592 |
| `commission-observe-rcdiag-debug` | `Basic_Framework_MC02_commissioning_observe_rcdiag.elf` | 237364 | 896 | 148280 |

观察固件仍按之前记录的边界：不启用底盘、云台、发射、命令和电机控制，三路受控电源保持关闭。本次没有新增运动目标的可构建产物。

## 本机检查

`python3 tools/workflow/verify.py --fast` 通过：TODO 契约 0.1 秒，文档链接 0.8 秒（191 个文档、2533 条链接，缺失 0），工具回归 194 项通过（4 项跳过），用时 24.5 秒。

## 前置条件与未覆盖范围

- `tools/referee_sim/` 是独立仓库，按 `.gitignore` 不随本仓库提供。全新克隆里缺少它时，`tests/tools/test_referee_interaction_sim.py` 会因导入失败而让工具回归失败；本轮把本机已有副本复制进工作副本，未改仓库内容。这是工作区准备步骤，不是本项代码改动。
- 本机构建部分没有运行 `--host`；实车部分见下一节。
- 手册里的停止时延、任务周期、变化率、几何和总线拓扑全部保持待测。本文与手册都不把这些数字当成已知值。

## 2026-11-28 首次架空运动（G3）

### 构建与烧录

| 项目 | 结果 |
|---|---|
| 构建入口 | 待填 |
| ELF SHA-256 | 待填 |
| Build ID | 待填 |
| 加载范围 | 待填 |
| 烧录 | 待填 |

### 冷上电后状态

| 项目 | 结果 |
|---|---|
| `--init` | 待填 |
| `safety_state`、`fault_flags` | 待填 |
| 遥控在线、急停锁存 | 待填 |
| 摇杆原始值与配置符号 | 待填 |

### 首次运动与撤销

| 动作 | 观察 | 结论 |
|---|---|---|
| 使能手势 | 待填 | 待填 |
| 前进／左移／自转方向 | 待填 | 待填 |
| 双开关失能 | 待填 | 待填 |
| 拨轮急停 | 待填 | 待填 |
| 遥控断电 | 待填 | 待填 |

### 未覆盖与下一步

待填。

## 2026-11-27 首次实车 G1

### 现场条件

主供电已接且限流，四轮架空，发射机构物理断电；没有 USB-CAN 分析仪，USART10 也没有接串口适配器。探针是 Horco CMSIS-DAP v2（VID:PID `0xfaed:0x4870`，序列号 `507211307360`，FW Horco v0.2），SWD，DPIDR `0x6ba02477`；芯片 IDCODE `0x10016483`，即 STM32H723，1 MiB 单区 Flash。

### 链路特性（本轮实测）

- 单字读取（`mdw`）在 400 kHz 正常；批量读取（`dump_image`、`flash read_bank`）在 400 kHz 反复失败，报 `Failed to read memory`，失败位置在 `0x080002a4`、`0x0800028c`、`0x080002dc` 附近。降到 100 kHz 后按 64 KiB 分块读取全部成功，速率约 2.5 KiB/s。
- 只读配置清空了 examine-end，调试器不会冻结看门狗；halt 约 25 秒后日志出现 `external reset detected`。改用默认 `target/stm32h7x.cfg`（带 DBGMCU 冻结）后 halt 10 秒仍保持 halted。结论：备份与烧录的 halt 不能用只读配置。
- `--imu` 观察档案在这份固件上不可用：加热模块没有编译，缺少 `imu_heater_duty_diag` 符号。IMU 有效性改用 `--rc` 的 `fault_flags` 判断，加热关闭改用固定寄存器读取确认。
- 观察记录里的 profile 字段对 commissioning 构建仍显示 `bench_safe`，因为 `bsp_observation` 只区分 robot 与非 robot。判断固件身份要用产物名、Build ID 和构建路径，不能只看这个字段。
- `tools/workflow/archive_firmware.py` 不接受 commissioning 预设，报"构建身份中的 profile 或 board role 无效"。观察固件本轮直接用 ELF 路径与 SHA-256 记录，没有归档包。

### 烧录前状态

板上原有镜像不是本仓库当前三个可构建固件中的任何一个：三个候选 ELF 的身份核对都报 `target has no initialized observation identity`。向量表首字为 `0x24020000`，复位向量 `0x0802c5c5`。

固定寄存器读数（目标 running，未停核）：

| 地址 | 含义 | 读数 | 判断 |
|---|---|---|---|
| `0x5C001000` | DBGMCU IDCODE | `0x10016483` | STM32H723 |
| `0x40000400` | TIM3_CR1 | `0x00000080` | CEN=0，定时器未计数 |
| `0x40000440` | TIM3_CCR4 | `0x00000000` | 加热比较值为 0 |
| `0x58020414` | GPIOB_ODR | `0x00001C00` | bit1=0，PB1 低 |
| `0x58020814` | GPIOC_ODR | `0x00000029` | bit13/14/15=0，三路受控电源关 |

加热与三路电源在备份前已经关闭，满足继续 halt 的条件。

### 备份与烧录

| 项目 | 结果 |
|---|---|
| 整片 Flash 1 MiB | SHA-256 `584D77C628050F0FD2B63336B3631F8E9F14149FBC46FD24548CD83B29931FA2` |
| 参数区 256 KiB | SHA-256 `413F4DA1AFA9483A6BF156CB7124F05276927EB843CE5D040C85725257120DE4`，与整片切片逐字节一致 |
| 参数区历史比对 | 与既有票据多次记录的参数区散列相同，说明该区域自上次记录后未改动 |
| 烧录产物 | `Basic_Framework_MC02_commissioning_observe_rcdiag.elf`，SHA-256 `e21d9afa6a9a7549294c2a38f51f6c4374bddf26592aa9575df20d03bcfebaee`，Build ID `76da507dac9f7b4f8c81acc6e26b5e707244cc6b` |
| 加载范围 | 程序止于 `0x0803A2C4`，额外擦除到 `0x0803FFFF`，未触及 `0x080C0000` |
| 烧录日志 | 100 kHz 下 `Programming Finished`、`Verified OK`、`Resetting Target` |
| 烧后参数区 | 回读 262144 字节，SHA-256 与烧前相同 |

读取速度受限，整片备份与参数回读都用 100 kHz 分块完成；这两个过程目标始终 running，没有 halt。

### G1 判据

| 判据 | 结果 |
|---|---|
| 探针识别、目标全程 running | 通过 |
| 身份与 ELF 匹配 | 通过，commissioning observe / single，Build ID 与 ELF 一致 |
| 启动诊断 | `init_failed=0`、`init_failure_count=0`、`init_stage=5` |
| 加热关闭 | 通过：TIM3_CR1=0、CCR4=0、PB1 低 |
| 三路受控电源关闭 | 通过：GPIOC_ODR bit13/14/15 全为 0 |
| 60 秒稳定 | 通过：`uwTick` 由 196164 增至 256505（+60341 ms），`iwdg_reset_flag=0`，两次状态一致 |
| IMU 有效性 | 间接通过：`fault_flags` 没有 IMU_INVALID 位；直接读取受加热符号缺失限制 |
| 遥控在线／离线 | 未测，本轮无法开关遥控 |

### 遗留与未覆盖

- `fault_flags=0x101`，即 RC_OFFLINE 与 RESET_LOCKOUT 同时置位，`safety_state=5`（FAULT）。RESET_LOCKOUT 是永久故障，需要冷上电（POR）才清除；本轮 halt 期间至少发生过一次看门狗复位，但锁定是否由本轮形成无法从现有记录区分。
- 未覆盖：G2 电机识别（没有 CAN 监听手段）、G3/G4 任何运动、云台与发射。
- 下一步：G2 需要只读电机识别入口，已登记为 MC02-0147；进入运动关卡前先冷上电清 RESET_LOCKOUT，再按实测参数填配置。
