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
| 构建入口 | `commission-chassis-debug`（`MC02_VEHICLE_COMMISSIONING_CHASSIS_CONFIRMED` 与 `MC02_VEHICLE_MANUAL_INPUT_CONFIRMED` 临时置真） |
| ELF SHA-256 | 首版 `d82a512c8acd9a96c0cff38b8cb04af231e55097c57a9385a0efc81c5459e015`；加发送门控后 `143b6028afb70a5bc127cda28f2e9b06a98d7d040354d643b1bbb35cd16fd8e7` |
| Build ID | 首版 `aaba08cdc8ed595c79a90e82c5365251f9eab415`；加门控后 `dac491803e01d827e958d29145a37860184c3ab5` |
| 加载范围 | text 287940 B → 288004 B（门控后） |
| 烧录 | 100 kHz `program verify reset exit`，两次都 `Programming Finished`／`Verified OK`；参数区首 16 字节仍与备份一致 |

### 冷上电后状态

| 项目 | 结果 |
|---|---|
| `--init` | 第一次上电无失败、stage 5；之后每次启动都失败在依赖模块，资源号 9 |
| `safety_state`、`fault_flags` | 第一次 `FAULT`（5）、`fault_flags=8`（CAN_BUSOFF）；后续 `SAFE`（3）、`fault_flags=128`（INIT_FAILURE） |
| 遥控在线、急停锁存 | 第一次在线、急停未锁存；后续 `accepted_frames=0`、`online=0`，遥控接收机没有帧 |
| 摇杆原始值与配置符号 | 未测，启动没到这一步 |

### CAN1 首帧问题（本次主要发现）

第一次启动后四台轮电机的驱动接收计数全为 0，`can_prof_rx_frames=0`；FDCAN1 `PSR=0x763`（ACK 错误、错误被动）、`ECR=0x00100080`（TEC=128、CEL=16）。同一套线束换回识别固件后六台电机全部在线（四轮 CAN1、两台 yaw CAN2），排除接线和电调故障。

根因：整机电源经过大疆电源管理模块，模块先给主控上电、初始化完成后才给电调上电。主控启动后立即按周期发 DJI 命令帧，此时电调还没上电、不会回 ACK，发送错误累计到错误被动；`bsp_can` 在故障时隔离总线并上报 `ROBOT_FAULT_CAN_BUSOFF`。清除故障要经过 CAN 恢复协调器，而车型配置里 `can_recovery.confirmed=0` 使恢复入口不启用，所以电调后来上电、反馈帧正常，故障也清不掉，只能重启。

修复：`dji_motor.c` 的发送循环增加"本组收到过反馈才发命令帧"的门控，并在 `lk_motor_bsp_can_test` 增加 `dji-feedback-gate` 用例；原来四个发送分组用例补投一帧反馈。宿主回归全绿。

### 真上电复位与当前卡点

调试复位和只拔电池都不算冷上电：探针 USB 一直给板子供电，复位记录留在 RAM 里，固件会以依赖失败拒绝启动。把电池和两路 USB 都断开再上电后，状态仍然没有恢复：`fault_flags` 从 `128`（INIT_FAILURE）变成 `384`（INIT_FAILURE | RESET_LOCKOUT），`iwdg_reset_flag=1`，`--init` 仍然失败在依赖模块、资源号 9，遥控帧计数仍是 0。

这说明本轮尚未取得一次干净的 POR：只要还有一路供电接着，NOLOAD AXI SRAM 里的复位记录就不会清；而 `iwdg_reset_flag=1` 也说明最近一次复位来自看门狗，不是上电。在拿到干净启动之前，REMOTE 模块失败（资源号 9）和遥控零帧的关系还分不清是因果还是同一个未复位状态的两个表现。

下次先做两件事：确认板子到底还有哪一路在供电（USB-C、虚拟串口、探针都算），拿到一次 `iwdg_reset_flag=0` 的启动；再用 bench 的遥控诊断固件单独验证接收机，把"硬件没帧"和"受限底盘固件里 UART5 未绑定"分开。

### 干净上电对照（2026-11-28 晚）

只插虚拟串口 USB、电池断开上电，得到一次真正的 POR：

| 项目 | 结果 |
|---|---|
| 恢复记录 | 两槽 CRC 都校验通过；新槽 `sequence=2`、`attempts=0`、`flags=0`、`last_cause=0` |
| `iwdg_reset_flag` | 0 |
| `--init` | 无失败，stage 5 |
| 遥控 | 在线，帧计数 2135→5919 |
| `rc_daemon_instance` / `rc_usart_instance` | 都非空 |
| `uart_ready` 位图 | `0x422`，含 USART1、UART5、USART10 |
| bsp_usart 已注册数 | 3 |

之后接上电池，记录出现一次 `attempts=1`、`last_cause=1`（CORE_TASK），并发生复位。复位后的启动失败在 REMOTE，同一时刻读到：

| 项目 | 结果 | 含义 |
|---|---|---|
| `rc_daemon_instance` / `rc_usart_instance` | 都是 0 | 注册没有完成 |
| `uart_ready` | 仍是 `0x422` | UART5 外设初始化成功 |
| `huart5` `gState`/`RxState` | `0x20`/`0x20` | 句柄就绪，接收没有武装 |
| bsp_usart 已注册数 | 2 | 失败后回滚到 2 |
| `daemon_count` | 1 | 只注册了一个 daemon |
| `xFreeBytesRemaining` / 最小值 | 0 / 0 | heap_4 尚未初始化，不能据此判断耗尽 |

`RemoteControlInit` 在 UART 注册失败时会先注销 daemon 并把两个指针清空，所以单看空指针分不出是哪一步；`uart_ready` 位和 `huart5` 状态只能说明外设已初始化。堆的那两个 0 也不是耗尽：heap_4 的 `xFreeBytesRemaining` 在第一次 `pvPortMalloc` 之前保持 0，而失败启动没有创建任务。后来用 newlib 堆核对：`__sbrk_heap_end=0x24012D0C`，`_end=0x24012770`，上限 `_estack-_Min_Stack_Size=0x2401B000`，只用了 1436 字节。

进一步核对时发现，后面几次"断电再上"并没有真正重启 MCU：恢复记录的 `sequence` 不变、`uwTick` 连续增长。因此只取得过一次干净的 POR。

之后再上电，记录变成 `attempts=7`、`flags=2`（LOCKOUT）、`last_cause=6`（WATCHDOG），说明中间连续发生了多次看门狗复位；而当前这次启动本身是健康的：`init_failed=0`、遥控在线、注册指针非空。也就是"启动能成，但复位记录已经锁死输出"。

一次全部断电后的干净上电（只接电池）给出了另一条线索：复位记录从 `attempts=7` 回到 0，说明 POR 成立；但随后又记录了 `last_cause=1`（CORE_TASK），`attempts` 涨到 2。`CORE_TASK` 来自任务监控：核心角色任务超过期限时先记录故障、再关断输出，随后看门狗复位，下一次启动就消耗一次恢复额度。反复上电把额度耗光的直接原因是任务期限违约，不是遥控或 CAN。

同一次上电里遥控帧计数为 0、急停因遥控离线锁存；电池和虚拟串口 USB 同时接着时遥控在线。接收机供电是否依赖 USB 5V 仍待万用表确认；非 robot profile 的三路受控电源恒为关，也没有开启能力。

### 插桩定位：UART5 接收 DMA 仍是 BUSY

在 `build/scratch-remote`（临时工作树，不入库）加了两组全局轨迹：`g_rc_init_trace[4]` 记录 `RemoteControlInit` 的阶段与两个注册指针，`g_usart_trace[8]` 记录 `USARTRegister` 的进入状态、队列需求和失败点；只在该工作树把两个确认标志临时置真后构建。

电池与 USB 同时接着，用只读配置 halt 900 ms 让 IWDG 复位；复位后的启动读到：

| 轨迹 | 值 | 含义 |
|---|---|---|
| `g_rc_init_trace[0]` | `5` | daemon 已注册，串口注册失败后回滚 |
| `g_rc_init_trace[1]` | `0x24012AF8` | daemon 实例地址 |
| `rc_daemon_instance` / `rc_usart_instance` | 0 / 0 | 回滚后清空 |
| bsp_usart `idx` / `usart_rxq_used` | 2 / `0x580` | 未登记 UART5，队列已退回 |
| `g_usart_trace[0]` | `2` | 进入注册时已有 2 个串口 |
| `g_usart_trace[1]` | `0x20` | `huart5.RxState` 为 READY |
| `g_usart_trace[2]` | `1` | `hdmarx->State` 进入时为 READY |
| `g_usart_trace[3]` | `0x90` | 本次接收队列需要 144 字节 |
| `g_usart_trace[4]` | `5` | 失败点是 `USARTStartRx` |
| `g_usart_trace[5]` | `0x20` | 失败时 UART 仍是 READY |
| `g_usart_trace[6]` | `2` | 失败时 DMA 句柄是 BUSY |
| `g_usart_trace[7]` | `0` | DMA 未记录错误码 |

失败点在 `USARTStartRx` 的 `HAL_UARTEx_ReceiveToIdle_DMA`：UART 句柄就绪，但 DMA 流处于 BUSY，接收启动不成功。也就是说，上一次运行的 UART5 接收 DMA 在这次复位后仍然占着流，新固件直接启动接收就撞上忙状态。这与现场规律一致：干净 POR 时 DMA 被复位，启动正常；电池在、由看门狗或调试复位进入的启动则可能留下忙流。

### 修复与验证

`bsp/usart.c` 的 `USARTStartRx` 在首次启动失败时先做一次 `HAL_UART_AbortReceive`，再重试一次；停止失败或重试仍失败才返回错误。改动只影响"启动接收"这一次尝试，不改变失败后由 `USARTRegister` 回滚的既有语义。

在带插桩的临时构建上验证（电池与 USB 同时接着）：

| 验证 | 结果 |
|---|---|
| 修复后首次启动 | `g_usart_trace[4]=6`（注册成功）、`g_usart_trace[5]=0x5A`（首次失败、停止后重试成功） |
| 注册指针 | `rc_daemon=0x24012AF8`、`rc_usart=0x24012C08`，均非空 |
| 连续 5 次 halt 触发的 IWDG 复位 | 每轮都读回 `trace[4]=6`、`trace[5]=0x5A`，两个指针每轮都非空 |

也就是说，之前每次看门狗复位后的启动失败，直接原因就是这条忙 DMA 流；加上有界停止与重试后，同一条件下不再失败。

验证结束后板上的状态是：`--init` 通过、遥控在线（541→619 帧）、`fault_flags=256`（仅 `RESET_LOCKOUT`）。锁存来自本轮反复触发看门狗复位累计的额度，需要一次真正的全断电才能清；清掉并解决核心任务期限违约（MC02-0150）之前不做使能。

### 核心任务违约定位：MOTOR 的执行预算

按 ELF 解析地址的采样脚本在一次 `reset run` 前后连续记录，12 个启动段里抓到第一个故障：

| 项目 | 读数 |
|---|---|
| 任务 | `MOTOR` |
| 原因 | `WORK_DEADLINE` |
| 任务监控期限 | 5 ms |
| 第一次有效进度 | 启动后 507 ms |
| begin / complete 计数 | 31 / 30 |
| 同时的 `fault_flags` | `0x40`（`TASK_TIMEOUT`） |

之后每次启动都在 begin 计到 31 或 51 时再次出现同样的逆变，`attempts` 从 3 涨到 13，最后置 `RESET_LOCKOUT`；锁存后输出被禁止，电机派发不再执行，反而不再报这个故障。

机制上，电机派发任务的周期、预算和 RTOS 刻度都是 1 ms。`CheckTaskCycleTiming` 在开始下一步前判断"已过去的刻度 + 已用工作刻度是否等于整周期"；只要唤醒落在下一刻度，`start_lag=1`、`work_ticks=0`，等式就成立并报 `WORK_DEADLINE`。这解释了为什么前 30～50 个周期都正常、故障却在某个刻度边界出现：问题不是持续超载，而是 1 ms 周期下的一次正常调度抖动。

可选修法：

1. 受限底盘把通信派发周期改为 2 ms（每秒 500 次），配置改动小，但边界仍然存在。
2. 把电机派发改成软期限，由 5 ms 的任务监控期限兜底；控制任务（CHASSIS/GIMBAL/SHOOTER）继续保持硬期限。语义变化较大，需要更新 `robot_task_cycle_test`。
3. 保持 1 ms，只在"开始下一步"的检查里容忍一个刻度的调度抖动；改动最小，但漏拍时仍可能触发。

在选定方向前不改期限配置，也不把堆或 UART 修复当作这条故障的解释。

### 2 ms 派发周期的验证

受限底盘的通信派发周期改为 2 ms，电机计算和发送同步改为 2 ms，硬期限保留。带插桩的同一套固件上：

| 场景 | 结果 |
|---|---|
| 电池已接、连续运行 116 秒 | 单次启动、无复位、`fault_flags=0`、无 `MOTOR` 违约 |
| `reset run` 后电调已上电 | 新启动段跑满 129 秒，无 `MOTOR` 违约，恢复记录未再增长 |

对照之前同一套采样：每次启动在 begin 计到 31 或 51 时出现 `MOTOR/WORK_DEADLINE`，随后看门狗复位。周期放宽一个刻度后，同样的上电顺序不再触发。

另外确认了一个现场操作细节：只断电池和 USB 并不一定让主控掉电，探针的 USB 供电仍可能维持 MCU 运行；恢复记录没有归零就是证据。要取得真 POR，需要把探针也断开几秒。这条与第 29 篇第十四节一致。

### G3 首次使能与方向尝试（2026-11-28 晚）

按"电池 → USB → 探针"全部断开的方式取得真 POR：恢复记录 `sequence=1`、`attempts=0`、`last_cause=0`，`iwdg_reset_flag=0`。随后按 USB → 探针 → 电池的顺序恢复，`--init` 无失败，遥控在线，`safety_state=SAFE`。电池接入后的 116 秒采样里没有复位、没有任务违约、`fault_flags=0`。

摇杆符号核对通过：右摇杆前推时 `rocker_r1` 为正，右推时 `rocker_r_` 为正，左摇杆左推时 `rocker_l_` 为负，与配置的 VX 正、VY 负、WZ 负一致。双开关拨下 1 秒后 `enable_requested=1`、`safety_state=READY`、`fault_flags=0`。

三个方向各做一次小幅度命令，同时按 `rx_id` 采样四轮速度（正号表示该轮输出轴正方向）：

| 命令 | 摇杆原始值 | 左前(4) | 右前(1) | 左后(3) | 右后(2) |
|---|---|---|---|---|---|
| 前进 | `rocker_r1=+81` | +1499 | +1402 | +1329 | +1347 |
| 左移 | `rocker_r_=-562` | −986 | +1429 | +1275 | −1221 |
| 自转 | `rocker_l_=-529` | −1370 | +1457 | −1268 | +1514 |

符号模式本身符合现在配置里的滚动方向：前进四轮同号，左移对角同号，自转两侧反号；整个过程状态保持 READY、`fault_flags=0`。但你在现场目测三个动作的**实际移动方向都不对**，并反馈"起步反应、转速和停车都偏慢"。

停车数据：从最后一个非零摇杆采样到四轮速度都小于 20 deg/s，三个方向分别约 2.0 秒、2.1 秒、3.1 秒；其中前约 1.5 秒速度仍接近命令值，之后才快速降到零。采样间隔约 120 毫秒，只能作为粗上限。

这一轮没有改代码或配置，也没有下结论。下一步需要逐轮目测：前进时每个轮子的接地面朝车头还是车尾运动。只有逐轮物理方向确认后，才能判断是四个轮子统一反了（滚动方向符号整体取反），还是个别轮子的安装方向记错（改对应轮的 `wheel_direction`）；仅看速度符号分不出这两种情况。

### 四轮编号重新分配（2026-11-28 晚）

用户在方向测试后重新确认了四轮的 CAN 编号：

| 轮位 | 新编号 | 旧编号 |
|---|---|---|
| 左前 | 1 | 4 |
| 右前 | 2 | 1 |
| 右后 | 3 | 2 |
| 左后 | 4 | 3 |

`sentinel_motor_ids.h` 与 `sentinel_config.c` 的 `wheel_motors` 已按新编号填写，安装方向当时仍沿用各轮手转实测（前两轮 NORMAL、后两轮 REVERSE），随后按下面的复测修正。本文之前各小节里的编号和 `rx_id` 是改动前的现场记录，保留原样；下一轮验证按新编号进行。

### 新编号后的方向复测（2026-11-28 晚）

新编号烧录后，四轮反馈 `0x201`～`0x204` 全部在线、计数持续增长，静止时速度为零。随后清急停、双开关拨下使能，只做前进小幅命令并逐轮贴胶带观察：

| 项目 | 结果 |
|---|---|
| 左前（ID 1） | 物理方向正确 |
| 左后（ID 4） | 物理方向正确 |
| 右前（ID 2） | 物理方向反向 |
| 右后（ID 3） | 物理方向反向 |

同一段采样的四轮速度仍为正（闭环跟上了命令），说明问题只在安装方向配置，不在速度反馈。据此把右前改为 `MOTOR_AXIS_DIRECTION_REVERSE`、右后改为 `MOTOR_AXIS_DIRECTION_NORMAL`，左侧两轮不变；改完需要再测三个方向确认。

### 平移轴转了 90°（2026-11-28 晚）

右前、右后方向互换并重新烧录后，用户复测反馈：右摇杆上推得到**左平移**，右摇杆左推得到**前进**，自转向左仍是逆时针、向右仍是顺时针。

也就是说，四个轮子的安装方向已经一致（前进时四个轮子都朝正确方向转），但车体坐标相对配置矩阵转了 90°：平移的两个轴互换，旋转轴不受影响。原因在滚动方向矩阵：它只保证"某个方向上的轮速组合"，符号自洽和单轮方向正确都发现不了整体转了 90°。

修法是把四个轮的驱动向量转置（交换 `drive_x` 与 `drive_y`），等效于交换左前与右后的向量：左前 `(−0.7071,+0.7071)`、右前 `(+0.7071,+0.7071)`、左后 `(−0.7071,−0.7071)`、右后 `(+0.7071,−0.7071)`。主机测试里的符号断言同步改到转置后的方向；下一步再复测前进、左移、自转三个动作。

### 旋转方向与几何矩阵的矛盾（2026-11-28 晚）

转置后复测：前进和左右横移都正确，但自转时左前和右后两个轮子的方向反了。采样的四轮速度（设备符号）在自转段是左前、右后同号，右前、左后同号且相反。

这不是再改一个符号能解决的。代码里每轮的三个投影分量是：

| 分量 | 表达式 |
|---|---|
| 前进 | `drive_x` |
| 左移 | `drive_y` |
| 自转 | `x_m * drive_y - y_m * drive_x` |

自转分量不是一个独立参数，而是由轮位和驱动向量算出来的。转置驱动向量修好了平移两列，却把左前、右后的自转分量翻了号；反过来保留原向量时自转正确、平移又转 90°。也就是说，当前这套"轮位 + 驱动向量"里至少有一处与实车不符，可能是：

- 实测时把"正前"和"正左"推反了，导致驱动向量的 x/y 整体错位；
- 轮距和轴距在配置里写反了（两个值只差约 18 mm，容易混）；
- 四个轮的 45° 辊子朝向不是按左右两对对称，需要逐轮记录辊子方向。

在重新测量并重建几何之前，不再给运动命令。下一轮需要现场量：左右轮接地点的横向距离（track）、前后轮接地点的纵向距离（wheelbase），以及每个轮子的辊子轴线朝向；然后用同一套测量重建轮位、驱动向量和主机符号断言，再复测三个动作。当前固件保留转置后的配置（前进、横移正确，自转未通过），板子已失能。

**本节结论已被下面的第二次编号更正作废**：当时用的编号（左前 1、右前 2、右后 3、左后 4）是错的，所有方向观测都建立在错误的轮位映射上，转置与右前/右后互换都不再成立。

### 编号第二次更正与方向/几何重建（2026-11-28 晚）

用户更正编号为：左前 3、右前 2、右后 1、左后 4。此前基于"左前 1"的所有方向结论作废，重新做手转测量（四轮架空、失能，让轮子顶部朝车头方向转）：

| 轮位 | CAN 编号 | 手转原始速度峰值 | 原始符号 |
|---|---|---|---|
| 左前 | 3 | +2082、+2791 | 正 |
| 右前 | 2 | −4922 | 负 |
| 右后 | 1 | −350、−3119 | 负 |
| 左后 | 4 | −3912（另有几段 −18～−42 的弱转动） | 负 |

按"输出正方向 = 物理前进"设置方向：左前 `NORMAL`、右前 `REVERSE`、右后 `REVERSE`、左后先按手转取 `REVERSE`。复测时只有左后反向，把左后改成 `NORMAL` 后，前进、左移、自转三个动作全部正确。

最终方向：左前 `NORMAL`、右前 `REVERSE`、右后 `REVERSE`、左后 `NORMAL`。驱动向量按"物理前进统一为输出正方向"重建：

| 轮位 | drive_x | drive_y |
|---|---|---|
| 左前 | +0.7071 | −0.7071 |
| 右前 | +0.7071 | +0.7071 |
| 左后 | +0.7071 | +0.7071 |
| 右后 | +0.7071 | −0.7071 |

最终复测的采样（设备原始速度，符号未换算方向）：前进段左前 +222、右前 −774、右后 −1133、左后 −1064；左移段左前 −1074、右前 −601、右后 +222、左后 −716；自转段左前 −479、右前 −1073、右后 −803、左后 +216。用户同时目测确认三个动作的实际移动方向都正确。

这一轮也说明：编号错位会让方向观测整体失真，先确认编号，再用手转定四个轮子的方向，最后用一次实际动作复测收敛，比逐次改单个符号可靠。

### 未覆盖与下一步（补充）

- 修 `USARTStartRx`：检测到流仍使能或 DMA BUSY 时先做有界停止（`HAL_DMA_Abort` 或清 EN）再重配、重试一次，失败才返回错误；补主机回归覆盖"进入时 DMA BUSY"。
- 连续做 5 次 halt 触发的看门狗复位，确认每次 UART5 都能注册；仍失败就查复位源是否真的复位了 DMA 时钟域。
- 用万用表确认接收机 5V 来自哪一路，以及三路受控电源里 5V 那路是否实际给接收机供电；如果确实如此，电源声明要改，不能靠插 USB 绕过。
- `xFreeBytesRemaining` 不再是待查项；MC02-0149 按本条证据改写。

### 未覆盖与下一步

- 确认 MCU 真正断电（指示灯灭）后再上电，取得第二次 POR，确认锁存清除。
- 查清接电池后那次 `CORE_TASK` 故障是哪一个任务、哪种期限违约；在读到 `monitor_items` 的故障项之前不改期限配置。
- 启动恢复后再做摇杆符号、使能、四轮方向与三项撤销。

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
