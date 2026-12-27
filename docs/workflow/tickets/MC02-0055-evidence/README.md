# MC02-0055 独立底盘任务本机验证

正式生成配置选用底盘时，由独立任务执行底盘周期入口。启动检查当前 RTOS 是否能精确表示车型周期和执行预算，以及周期能否以整毫秒交给任务监控。监控接受配置后，协调者再核对底盘设备成功启动并创建任务。底盘任务失去进度按核心故障处理，等待或完成时钟失败时先撤销四轮速度参考。

- 主机专项使用实际监控配置、任务创建和任务入口，覆盖周期／预算缺失或不可精确表示、期限短于周期、监控接受后复制配置、禁用时跳过、设备未就绪或缺失配置、创建失败、放行和等待／完成时钟故障。故障注入检查了撤销轮组参考与停止上报的调用顺序。
- WSL Debug／Release 各 821/821，通过 `verify.py --fast --host --firmware --presets bench-debug,rcdiag-debug --parallel 1`。底盘和现有常驻周期相关的 15 项 ASan／UBSan 专项通过。
- 使用隔离头文件编译四个 ARM 对象，反汇编确认新的底盘任务入口含 `ChassisTask` 调用，正式选择分支中的 `RobotTask` 没有此调用。此检查没有生成可烧录的正式固件。正常构建入口的六个正式预设仍因核心配置未确认而拒绝。
- 普通裸板、遥控诊断、独立 TIM5 自测和 `commissioning/observe` 通过 ARM 构建与 ELF 隔离检查。四版 FLASH 相对上轮分别增加 180、164、180、164 B，RAM 均增加 96 B。
- 哨兵车型留空独立任务的周期、执行预算、监控期限、首次工作宽限及栈字数。测试值局限在主机测试。底盘独立任务当前使用可精确表示的 RTOS 拍点，车型的亚毫秒唤醒接入、实际时延与总线测量分别跟踪。

代码见[监控](../../../../framework/runtime/tasks/robot_monitor_plan.c)、[创建](../../../../framework/runtime/tasks/robot_task_create.c)和[周期运行](../../../../framework/runtime/tasks/robot_task.c)。

## 电机计算与发送拍点

正式 DJI 配置在启动时分别检查和复制计算、发送周期。CAN、UART、USB 接收仍由同一个任务以现有 1 ms 间隔推进。两项周期须落在接收任务的轮询刻度上。计算周期上限来自现有电机 PID 的间隔限制，发送周期上限来自 DJI 软件队列的 4 ms 帧期限。哨兵的两个时间值均留空待确认。

计算和发送同时到期时，先将最新计算结果提交给队列，再推进发送。只运行最近到期的一拍，发送前继续复核原始反馈期限、安全代际与现有许可。背靠背计算仍由队列替换同一来源的旧目标，CAN 带宽计入沿用原先的 1 ms 保守周期。真实总线负载与端到端时限仍待测。见[电机阶段推进](../../../../framework/runtime/tasks/motor_task.c)和[启动预检](../../../../framework/runtime/tasks/robot_monitor_plan.c)。

- 主机电机配置测试覆盖独立拍点、同拍顺序、跨回绕、迟到、倒退时保留拍点且无访问，以及超出 PID、队列和轮询限制的配置。4 项阶段调度及 13 项单板 DJI 队列与安全回归通过 ASan／UBSan。
- 编译五个隔离 ARM 对象。反汇编确认正式 DJI 选择分支的启动入口调用周期预检，电机任务使用分开拍点的入口。对象检查未链接正式固件。
- `verify.py --fast --host --firmware --presets bench-debug,rcdiag-debug --parallel 1` 通过。WSL Debug／Release 各 821/821；普通裸板、遥控诊断、TIM5 自测和观察版通过 ARM 构建与 ELF 隔离。四版 FLASH 相对上轮分别增加 8、24、8、24 B，RAM 保持原值。六个正式预设仍因核心配置未确认而拒绝。

## 底盘的亚毫秒拍点

- 主机用生产预检验证 500 μs 周期和 250 μs 预算、RTOS 精度不足、TIM5 通道耗尽及失败时保留旧配置。500 μs 仍交给任务，存活监控显示 1 ms。实际任务入口联测检查放行后申请、周期状态地址不变、唤醒错误和超预算后的撤销与通道释放；替身寄存器检查只由通道持有者读取完成时刻。相关 18 项通过 ASan／UBSan。
- 隔离源码副本的 `commissioning/chassis` 通过 Cortex-M7 Debug 构建与 ELF／源码隔离。ELF 含独立底盘入口、TIM5 IRQ 和硬件完成检查。FLASH 为 306300 B、主 RAM 为 125904 B，较上次同配置分别增加 2964 B 和 376 B。独立禁热 TIM5 自测固件通过构建和 ELF 隔离，FLASH 为 260392 B、主 RAM 为 122608 B。
- `verify.py --fast --host --firmware --presets bench-debug,rcdiag-debug --parallel 2` 通过，WSL Debug 和 Release 各通过 832 项。普通裸板和遥控诊断固件通过构建与隔离，FLASH 分别为 257456 B 和 261000 B，较上次同配置均增加 68 B。六个生产预设仍因核心配置未确认而拒绝。
- 车型周期、预算和栈仍待确认。主机用例中的时间只用于分支验证。真实唤醒延迟、任务抖动、执行栈水位和车辆停止时延尚未测量，本轮无烧录或硬件连接。

## 周期任务直接报告计时故障

- 底盘时钟失败或超期时，先撤销轮组参考；若持有 TIM5 通道，先释放通道。独立电机任务的计时失败先撤销整车运行许可。随后任务报告故障，监控保留首次原因，核心任务进入已有的直接关断和看门狗路径。尚未上报的停顿仍由后台按期限发现。
- 12 项 ASan／UBSan 专项通过。底盘和电机入口联测校验清理先于上报；生产监控替身用例在毫秒期限尚未到达时验证直接关断、首次原因保留、完成次数不增加，以及已锁存时停止喂狗。也覆盖放行前和中断内的错误调用。
- 隔离的 `commissioning/chassis` 通过 ARM 构建与 ELF、源码隔离检查。反汇编确认 TIM5 通道释放位于故障报告之前，核心故障成功锁存后不再调用 RTOS 延时。FLASH 为 306524 B，较上次同配置增加 224 B，主 RAM 仍为 125904 B。无硬件连接，电调收到最后一帧的时刻和实际停止时延留待现场测量。
- `verify.py --fast --host --firmware --presets bench-debug,rcdiag-debug --parallel 2` 通过，WSL Debug／Release 各通过 833 项。普通禁热和遥控诊断固件通过构建及隔离检查，FLASH 分别为 257664 B 和 261208 B，均增加 208 B。六个生产预设仍按未确认的核心配置拒绝。

## 受限底盘人工命令的计时故障

- `StartROBOTTASK` 在受限底盘配置中使用原有 RTOS 拍点。等待失败或漏过整拍时先撤销人工运行许可，随后上报核心故障。本轮已经运行、完成时才确认时钟失败或超期时，同样先撤销许可，并停止提交完成进度。
- 生产任务入口与时钟替身联测覆盖等待失败、读取完成时间失败、整拍跳过和完成超期。跳拍用例验证未启动本轮工作，各用例均核对撤销先于上报。新增四项与既有裸板、底盘和电机任务用例合计 14 项通过 ASan／UBSan。
- Cortex-M7 Debug 的隔离 `commissioning/chassis` 通过构建与 ELF／源码隔离检查。FLASH 为 307324 B，比同配置基线多 48 B。主 RAM 仍为 126160 B。实际调度抖动、停止时延和轮组响应留待现场测量。
- `verify.py --fast --host --firmware --presets bench-debug,rcdiag-debug --parallel 2` 通过，WSL Debug／Release 各通过 838 项。普通裸板与遥控诊断的 Flash 和主 RAM 用量与基线一致。六种生产预设仍因核心配置未确认而按预期拒绝。

## 受限底盘命令到软件 CAN 发送的组合时限

- 启动检查累计合法输入可读取之后的各段名义等待和预算。最短人工来源期限约束整条路径，底盘话题期限单独约束发布后的时间。组合超限记录 `INIT_RESOURCE_TASK_CHASSIS_PIPELINE`。
- 主机检查恰好达到期限、超出 1 μs、键鼠期限不足、话题期限、协议期限、缺失预算和大整数累加。相关人工命令、底盘及电机的 11 项通过 ASan／UBSan。
- 隔离 `commissioning/chassis` 通过 Cortex-M7 Debug 构建、ELF 与源码检查。反汇编确认组合检查发生在反馈绑定前。FLASH 为 308124 B，较同配置基线增加 384 B，主 RAM 仍为 126160 B。到达软件发送服务的名义时限只用于筛除不合适的配置，实际接收排队、调度抖动、CAN 仲裁和物理停车仍待现场验证。
- `verify.py --fast --host --firmware --presets bench-debug,rcdiag-debug --parallel 2` 通过。WSL Debug／Release 各通过 839 项，普通禁热及遥控诊断通过构建和 ELF 隔离检查，两种固件的 Flash 和主 RAM 用量与上次一致。六种生产预设仍按预期拒绝。

## 独立控制任务与共享唤醒资源

- 使用 `053bacc` 作为内存对照。主机通过生产入口覆盖 RTOS／TIM5 联合分配、资源不足时指出具体任务、拒绝后保留先前配置、任务创建失败、跳拍和超预算。监控测试核对较大的有效任务编号仍可查找记录，以及拒绝超容量配置后旧表仍可用。相关 48 项通过 ASan／UBSan。
- `commissioning/chassis` 在隔离配置下通过 ARM Debug 构建、源码与 ELF 隔离检查，只包含底盘独立任务入口。Flash 为 309132 B，主 RAM 为 126032 B，比同配置基线分别多 464 B、少 352 B。测试参数只用于隔离构建。
- 隔离的正式单板、底盘板和云台板在关闭可选 LCD 后均完成 ARM Debug 链接。符号和重定位检查核对了各角色启用的独立任务，以及整车任务没有重复调用这些控制入口。默认单板即使在隔离副本中通过车型检查，链接仍超出 128 KiB 主 RAM 5104 B。基线超出 5264 B。
- `verify.py --fast --host --firmware --presets bench-debug,rcdiag-debug --parallel 2` 通过。WSL Debug 和 Release 各通过 849 项。普通禁热和遥控诊断通过 ARM 构建和 ELF 隔离检查，Flash 分别为 257760 B、261288 B，主 RAM 分别为 121720 B、122232 B。六种正式预设仍因车型核心配置未确认而按预期拒绝。
- 哨兵的实际周期、预算和栈容量仍待确认。本轮只做本机验证，未连接硬件。实际唤醒抖动、CAN 时序和停止表现仍待现场测量。

## 电机派发漏拍与硬期限完成边界

- 修改前，独立电机派发遇到漏拍仍运行，完成超预算也会上报进度。修改后，漏拍在开始工作前撤销运行许可，完成检查确认超期时撤销许可并保留上一轮进度。
- 恰好在截止点完成的硬期限任务仍按原相位等待下一拍。TIM5 用例模拟晚 250 μs 开始且工作 250 μs 的 500 μs 周期，断言没有额外等待一个 RTOS 刻度。普通诊断仍保留原先让出一个刻度的行为。19 项入口回归通过 ASan／UBSan。
- 隔离单板 SP、V2 和受限底盘通过 ARM Debug 构建、源码与 ELF 检查。Flash 分别为 333600 B、340384 B、309588 B，相比 `8194343` 各增加 16 B，主 RAM 均持平。板上调度抖动、运行预算和实车停止时延仍待实测。
- `verify.py --fast --host --firmware --presets bench-debug,rcdiag-debug --parallel 2` 通过，WSL Debug 与 Release 各通过 854 项。细化时间替身后重新构建并回归 Debug，仍通过 854 项。普通禁热和遥控诊断通过 ARM 构建与 ELF 检查。六种正式预设按未确认的核心条件拒绝构建。

## 正式固件常驻任务固定拍点与启动检查

- 修改前，正式配置的姿态、设备维护和整车任务未领取固定拍点就请求工作许可，三个入口回归未通过。修改后，三者在启动协调者放行后使用各自的固定 RTOS 拍点。通信派发也使用同一周期表，已配置的电机计算和发送周期仍分别推进。
- 正式配置在业务设备启动前检查常驻任务的周期和预算。主机用例覆盖 RTOS 刻度不能表示周期、失败定位到整车或姿态任务，以及禁用姿态后继续检查通信任务。32 项任务和预检回归通过 ASan／UBSan。
- 单板 SP 和 V2 的反汇编确认，`RobotInit` 先检查常驻任务周期，再初始化任务监控并推迟运行放行。
- 隔离单板 SP、V2 和受限底盘通过 ARM Debug 构建、源码与 ELF 检查。三者的 Flash 分别为 333800 B、340600 B、309588 B，相比 `95f6077` 分别增加 200 B、216 B、0 B，主 RAM 均持平。板上调度、耗时和周期确认仍待现场验证。
- `verify.py --fast --host --firmware --presets bench-debug,rcdiag-debug --parallel 2` 通过。WSL Debug 与 Release 各通过 858 项，普通禁热和遥控诊断通过 ARM 构建与 ELF 检查。六种正式预设按未确认的核心条件拒绝构建。

## 受限底盘相邻发布的名义间隔

- 修改前，命令任务的 5 ms 周期和 5 ms 执行预算可配上 9 ms 的变化率最大间隔，但相邻发布可能差 10 ms。主机回归先复现错误通过，再验证 9 ms 拒绝、10 ms 接受。话题检查另用 50000 μs 和 50001 μs 验证边界，同时保持输入至发送服务的期限用例。两项受限底盘联测通过 ASan／UBSan。[联测代码](../../../../tests/host/application/commissioning/commissioning_chassis_cmd_test.c)
- 隔离 `commissioning/chassis` 通过 Cortex-M7 Debug 构建、源码与 ELF 检查。反汇编确认组合时限检查先于反馈计划。与 `a060001` 的同配置相比，Flash 增加 96 B 至 310340 B，主 RAM 仍为 119952 B。实际调度抖动、反馈与 CAN 排队及实车停止表现仍待测量。
- `verify.py --fast --host --firmware --presets bench-debug,rcdiag-debug --parallel 1` 通过。WSL Debug／Release 各通过 859 项，普通禁热和遥控诊断通过 ARM 构建与 ELF 检查，Flash 与主 RAM 均与上一提交一致。六种正式预设继续因核心配置未确认而拒绝，实际受限底盘也仍报告轮组与人工参数未确认。未连接硬件。

## 电机发送前检查剩余时间

- 主机从实际电机任务入口复现发送服务先于预算超期报告。修改后，在接收和闭环计算结束后复核实际时刻。发送前恰好用尽预算或因迟醒恰好到达绝对截止点时，均先撤销许可，并跳过本轮发送及正常完成报告。正常发送后仍校验完成时间和监控进度。[任务入口回归](../../../../tests/host/framework/runtime/robot_task_cycle_test.c)
- 电机派发回归注入发送检查拒绝，验证 CAN 发送和桥接附加发送都不执行，已处理的接收仍保留。包含周期适配、派发和 TIM5 的 13 项通过 ASan／UBSan。[生产派发回归](../../../../tests/host/framework/motor/motor_profile_test.c)
- 隔离受限底盘、单板 SP 和 V2 通过 ARM Debug 构建、源码和 ELF 检查。相对 `1764f46`，三份 Flash 增加 144 B 至 311332 B、334584 B、341384 B。主 RAM 分别保持 119952 B、130064 B、130832 B。未连接硬件，实际 CAN 提交、停车与发送开销仍待测量。已提交到硬件的帧仍使用原有处理流程。
- `verify.py --fast --host --firmware --presets bench-debug,rcdiag-debug --parallel 1` 通过，WSL Debug／Release 各通过 866 项。普通禁热、遥控诊断及受限观察通过 ARM 构建与 ELF 检查。六种正式预设仍按核心配置未确认拒绝。

## 每次向 CAN HAL 提交前复查派发时限

- `production_can_tx_dispatch_deadline` 在真实软件队列中注入第一条总线接受后预算耗尽的场景。修复前 HAL 替身同时收到两条总线的帧。修复后第二条总线的帧留在等待队列，接受计数和原期限不变。电机任务入口另验证第二次检查拒绝，退出发送保护后才撤销许可并上报超期，不记录本轮完成。双板派发检查普通发送用完预算后跳过桥接提交。[CAN 队列回归](../../../../tests/host/framework/motor/lk_motor_bsp_can_test.c) · [任务入口回归](../../../../tests/host/framework/runtime/robot_task_cycle_test.c)
- 21 项相关用例通过 ASan／UBSan。隔离受限底盘、单板 SP／V2、双板底盘和双板云台通过 ARM Debug 构建、源码与 ELF 检查。相对 `669e057`，受限底盘和两种单板的 Flash 各增加 224 B，主 RAM 保持 119952 B、130096 B、130832 B。此次验证覆盖软件向 HAL 提交的边界。RTOS 刻度可见性、已经提交硬件的帧以及实车停车时延仍需现场测量。
- `verify.py --fast --host --firmware --presets bench-debug,rcdiag-debug,commission-observe-rcdiag-debug --parallel 2` 通过，WSL Debug 和 Release 各通过 871 项。三个诊断预设通过构建和 ELF 检查，六种正式预设因核心配置未确认而按预期拒绝。为新增任务回归补上 10 秒时限后，两项新用例均单独复跑通过。

## 获得监控许可后复查业务开始时限

- 四项生产入口回归在修复前均进入了本轮业务调用。修复后，正式底盘与受限人工命令在到达绝对截止点时停止，电机派发在执行预算用完时不启动任何业务，TIM5 底盘在计时失效时停止并释放比较通道。各失败场景均先撤销输出，再报告对应原因，完成计数没有推进。普通常驻任务保留原来的周期行为。[回归代码](../../../../tests/host/framework/runtime/robot_task_cycle_test.c)
- 31 项调度及任务入口用例通过 ASan／UBSan。隔离受限底盘、单板 SP／V2、双板底盘和双板云台通过 ARM Debug 构建、源码与 ELF 检查。相对 `d2fec64`，前三种 Flash 各增加 64 B，后两种各增加 48 B，主 RAM 均持平。本轮通过替身注入抢占后的计时结果，实车周期、板上抢占延迟和停车时延仍待测量。
- `verify.py --fast --host --firmware --presets bench-debug,rcdiag-debug,commission-observe-rcdiag-debug --parallel 2` 通过。WSL Debug 和 Release 各通过 875 项，三个诊断预设通过构建和 ELF 检查，六种正式预设因核心配置未确认而按预期拒绝。

## 接收处理后复查闭环计算时限

- 三种正式派发用例均复现旧实现的问题。模拟接收阶段耗尽预算后，程序仍进入闭环计算。修复后，仅计算到期或计算与发送同时到期时，任务都会在接收和离线事件处理结束后复核本轮时限。检查拒绝时保留已处理的接收数据，跳过生成候选帧和推进发送。派发返回后，任务撤销许可并上报故障。22 项相关用例通过 ASan／UBSan。[派发主机回归](../../../../tests/host/framework/motor/motor_profile_test.c) · [正式任务入口回归](../../../../tests/host/framework/runtime/robot_task_cycle_test.c)
- 隔离受限底盘、单板 SP／V2、双板底盘和双板云台通过 ARM Debug 构建、源码与 ELF 检查。相比 `7ba13a0`，双板底盘 Flash 增加 32 B，其余四份各增加 16 B，主 RAM 均持平。未测板上接收开销、调度时延和实车停车表现。
- `verify.py --fast --host --firmware --presets bench-debug,rcdiag-debug,commission-observe-rcdiag-debug --parallel 2` 通过。WSL Debug 和 Release 各通过 885 项，三个诊断预设通过 ARM 构建和 ELF 检查。正式预设因核心配置未确认而按预期拒绝。
