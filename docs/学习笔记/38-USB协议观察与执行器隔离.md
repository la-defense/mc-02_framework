# USB协议观察与执行器隔离

MC02-0168只验证上位机字节是否被正确接收，使用独立bench_safe固件。执行器控制、自动瞄准和发射均不接入。

## 为什么CRC正确还要检查字段

CRC回答的是传输前后的字节是否一致。发送方也可能把NaN、错误单位或不支持的模式编码进一份CRC正确的帧。生产流解析器先完成29字节SP组帧；[只读观察器](../../application/diagnostics/vision/vision_protocol_observer.c)随后检查模式、有限数、诊断范围和首字节接收时间。

yaw／pitch原样保存为rad，速度和加速度分别为rad/s、rad/s²。本轮不做角度到控制目标的转换。诊断范围只用于发现明显异常，不能替代机械限位与控制器参数。

## 有效数据和历史字段分开保存

sample只保存仍在50ms内的有效字段。超时或USB断链后它全零，fresh为0。last_frame用于故障追溯，即使超时或字段被拒绝也保留；它的mode不代表机器人当前模式。accepted_count、rejected_count和crc_error_count分别说明字段通过、字段拒绝与字节校验错误，不能用其中一个代替其他计数。

分包时使用第一块字节的原接收时间。后续块到达、周期查询或坏帧到达都不能给旧数据续期。uint32毫秒回绕用无符号减法计算，50ms边界有效，51ms失效。

## 如何避免探针把两次更新拼在一起

诊断结构写入前把sequence加一，奇数表示写入中；写完再加一恢复偶数。读取前、结构内和读取后的序号必须相同且为偶数。否则工具报告本次无效，不自动重试。

[只读工具](../../tools/diagnostics/protocol_observer_read.py)复用既有探针检查：GDB只离线解析ELF符号，在线通道只读本机OpenOCD批准的RAM地址，核对实际固件Build ID且确认核心运行。它不启动OpenOCD、不停核、不复位、不写RAM或烧录。停止串口发送并等待50ms后，有效数据会过期，但历史字段不再改写，便于稳定回读。

## 验证能说明什么

主机测试运行生产SP解析器、USB接收回调和观察器，覆盖坏CRC、NaN、分包、重连、期限与记录解码。ARM产物另检查编译源码和链接符号，排除云台、底盘和发射控制入口。

原样gimbal_test与Linux伪终端互通，只说明上位机实际发出的帧格式与本机解释一致；没有使用USB硬件、相机或执行器。板上USB与探针回读需要另行验证。具体检查和结果见[证据](../workflow/tickets/MC02-0168-evidence/README.md)，范围见[规格](../workflow/specs/restar-roi-usb-observer.md)。

## 板上连接失败时怎样解释记录

MC02-0169首轮连接先识别出Cortex-M7，之后SWD报cannot read IDR。最初能识别芯片，并不能证明后续内存读取有效；工具在核心状态unknown时停止，没有把它当作可读数据，也没有自动复位或继续烧录。保留日志、关闭本轮探针进程后，由用户要求重新连接，再以固件身份和原电机停止记录重新核对。DP通信失败的原因仍须实际证据，不直接归因于某段业务代码。

停止标记也要按源码枚举解释：本项目MOTOR_STOP=0，不能把字段名stop_flag误当成布尔值而预设1表示停止。板上结果和原始记录见[MC02-0169证据](../workflow/tickets/MC02-0169-evidence/README.md)。

## 串口尚未打开时为什么不能持续发包

MC02-0169初版上板后，USB在应用尚未打开COM14时提交状态。板上记录显示4次发送接受、0次完成、4次100ms发送超时，三次USB重建后进入exhausted；之后主机发出的10份中立帧全部计入rx_dropped，解析器没有收到字节。任务仍在运行、初始化无故障，所以不能仅凭串口已枚举就判断协议链路正常。

修正仅作用于协议观察版：VisionSend先更新原始50ms期限，fresh为0时直接返回，收到有效帧后才发送空闲状态。停止输入后也停止回包。这样主机先发中立帧再读状态，无人读取时不会从启动就反复申请IN发送；原100ms发送超时及三次恢复上限保持。生产USB回归同时检查首次接收前不发送、新鲜期可发送、超过期限停止发送。

该顺序适用于本诊断工具。会等待MCU首份姿态再发送命令的上位机构造器不能直接套用这一握手；本轮没有把该入口接入机器人，也没有启用跟踪或电机输出。

修正版实测在启动23.876秒仍保持USB ready、发送超时0、恢复次数0。随后COM14发送10帧中立数据，PC收到100个CRC正确的空闲回包；探针读取accepted_count从0到10，字段拒绝和CRC错误均为0。停止发送后sample全零，last_frame保留原29字节；USB派发10、丢弃0、发送完成100、超时0。只有协议字节和失能状态得到验证，没有执行器动作验收。

## 从只读协议观察走向仅云台视觉联调（MC02-0175）

MC02-0174 需要把上位机目标与实际云台角度放在同一次记录里。当前板上的整车调试固件虽然配置了 USB/SP，却没有编入 `VISION` 模块；整车命令只读取遥控目标。Windows 没有主控虚拟串口时，应先检查实际 ELF 的模块清单和 USB 启动分支，不能只重插数据线。即使补上 CDC，让主机看见 COM 口，也不代表视觉数据能到云台。专用 `commissioning/vision_gimbal` 的范围见[规格](../workflow/specs/commissioning-vision-gimbal.md)，验证结果单独写进[证据](../workflow/tickets/MC02-0175-evidence/README.md)。

协议观察版采用“主机先发中立帧，MCU 才回状态”，避免主机没有打开串口时，USB IN 发送等到 100 ms 超时。原 `Gimbal(config)` 构造函数先等 MCU 第一帧状态，直接套用观察版握手会让两边互等。仅云台联调的安全候选现调用 `Gimbal(config, true, 1500ms)`：打开串口后先发禁火 `mode=0`，在 1.5 秒内每 50 ms 重发，收到 CRC 正确的首帧就停止重发；原调用方式保持不变。这个改动已写入上位机源码，实体串口和 MCU 是否互通尚未验证。`mode=0` 只用于取得状态，不能使能电机。CDC 是否已枚举、上位机是否收到有效的 43 字节 SP 帧、MCU 是否解析有效的 29 字节目标，是三个分别检查的阶段。

## 视觉上行改为 200 Hz 自动发送（MC02-0184）

联调节点先暴露了一个首帧互锁：`standard_mpc` 在 `restar-25-roi/io/gimbal/gimbal.cpp` 构造 `io::Gimbal` 时打开串口并阻塞在 `queue_.pop()` 等第一份状态帧，默认构造参数不会先发 mode 0；而当时综合视觉固件在 [`RobotTask` 的视觉发送分支](../../application/robot.c) 里要求 `online && has_valid_frame && rx_count != 0` 才调用 `VisionSend()`。后三个条件都要求先收到合法 PC 帧，于是上位机等 MCU 的首帧，MCU 等上位机的首帧，双方都没有发出第一包。

MC02-0184 删除了这个收帧门控。视觉模块启动且 USB 已配置后，5 ms 的 `RobotTask` 每拍都调用 `VisionSend()`，名义 200 Hz；不再看 `online`、`has_valid_frame` 或 `rx_count`。SP 帧仍是原来的 43 字节和 CRC，视觉控制仍只接受新鲜合法的 mode 1/2 帧；自动上行只是把状态送出去，不授予云台或发射许可。`MC02_BENCH_PROTOCOL_OBSERVER` 专有的收帧门控保留在观察器构建中。

旧门控原是为了避免主机尚未读取 CDC 时反复提交 USB IN、耗尽 100 ms 超时后的三次重建机会。删门后 USB 传输的超时与恢复上限没有放宽。2026-12-19 烧录后的复位观察里，`vision_rx_count=0` 时 `vision_tx_count` 停在 4，随后 USB 出现 4 次 100 ms 超时、3 次重建并进入 exhausted，`vision_tx_drop_count` 仍以约 200 次/秒增长。自动调用确实按 5 ms 周期发生，但没有读串口的主机时仍过不了 USB 超时这一关；需先让上位机读取并重新枚举 USB（或复位）后再测。见[MC02-0184 证据](../workflow/tickets/MC02-0184-evidence/README.md)。

2026-12-19 的 MC02-0185 根据这次观察暂时取消 `USBTransport` 的 100 ms 发送超时和三次自动重建。已接受的发送在真实完成前保持占用发送数组，后续提交返回 `USB_BUSY`；主机稍后读取时，延迟的完成仍可结清并继续 200 Hz；真实 reset、disconnect、configured 等链路事件仍按原回调更新连接代号。代价是主机始终不读时不再自动恢复，只能重新枚举或复位；50 ms 视觉命令期限不变。见 [MC02-0185 证据](../workflow/tickets/MC02-0185-evidence/README.md)。

遥控器负责使能，视觉只提供云台目标。双下保持 1 秒是准备动作，左中／右中才选择视觉云台运动；切到左下／右中会立即停止并撤销使能请求，之后必须重新双下保持 1 秒才能复动。接收模式 1 仍须检查 CRC、原接收时间、USB 连接代号、六个有限数和换算后的角度范围，切入运动档后还要等新帧；模式 0、模式 2、失联或超时都不能继续沿用上次目标。普通控制代码会把模式 2 解释成带发射请求，因此专用固件既不编入发射动作，也不借用普通发射命令路径。许可只有云台一位：遥控新鲜且使能、视觉目标新鲜、IMU 与电机反馈有效时才允许跟踪；任一条件失效就清目标并卸力，不自动回退到旧人工角度。专用固件上行的 `mode=1` 只告诉上位机遥控与反馈已准备，电机许可仍可为零，不能用这一字节判断电机正在出力。

构建宏也会改变控制参数。此前烧录的 `commissioning/vision_gimbal` 采用三轴滑模 `drive_gain=0.2`，pitch 软件范围 −25°～+10°、力矩上限 2.0、`gravity_offset=0`；`commissioning/gimbal` 和原 `commissioning/integrated` 选用另一组 −35°～+25°、3.6、1.8 参数。新构建若只是复用后者的宏，可能选错范围和力矩上限。`gimbal_pitch.c` 中的 `drive_gain=0.2` 无整车宏条件；真正决定是否采用它的是配置里的 `smc_enabled`。验收要在源码分支、构建清单和实际 ELF 中分别核对，不能以文件里存在 `0.2` 这一行代替板上版本匹配。大 yaw 原整车版还有依赖底盘速度反馈的补偿路径，仅云台构建不能在没有底盘模块时调用它。

以上是设计与核对方法，不是这份专用固件已烧录或闭环性能已通过的记录。联调时由现场人员在失能状态放好红色目标并运行限时禁火上位机；代理提供命令、只读 DAP、记录数据和绘图，不直接驱动机器人。需要运动时仍由现场人员短时使能并随时失能。静止目标和低速移动目标要各自留同次命令、角度、目标位置与失能结果，才能画真实响应图。

## 整车版接入视觉时，为什么不能只打开虚拟串口（MC02-0176）

原人工整车版有底盘、三轴滑模云台和空仓发射，但没有 `VISION`。仅云台视觉版有 USB/SP 和云台，却没有底盘、发射。新的 [`commission-integrated-vision-rel`](../../CMakePresets.json) 从人工整车版另建 `integrated_vision` 目标，加入 `VISION`，并保留已测的三轴滑模和 pitch 0.2 保守参数。源码在 [`mc02_configure_vehicle.cmake`](../../framework/build/mc02_configure_vehicle.cmake) 选模块；[`freertos.c`](../../framework/platform/mc02/startup/scheduler.c) 初始化和推进 CDC；[`motor_task.c`](../../framework/runtime/tasks/motor_task.c) 从 USB 队列派发接收块。初次 ARM 构建虽然成功，ELF 检查却发现缺少 `USBTransportProcessRx`，说明“VCP 可枚举”与“SP 帧进入控制任务”之间还差一段任务路径；补上派发后才通过检查。

九档遥控仍是机构能否动作的第一层选择。双下 1 秒只准备，左下／右中失能；左中或左上原本允许云台的档位，才允许新鲜合法的 `mode=1/2` 接管云台。切档后必须收到新帧，模式 0、断链、50 ms 超时和越界目标都回到当前遥控档位。切源先清旧的云台积分目标和发射参考，再从 IMU 实测角度按每拍最大速度靠近视觉目标。底盘运动档仍由遥控选择，视觉帧不替代底盘摇杆。规则写在 [`commissioning_integrated_cmd.c`](../../application/cmd/vehicle/commissioning_integrated_cmd.c)，控制许可由 [`robot_control_policy.c`](../../framework/runtime/safety/robot_control_policy.c) 的调试模式 7 复核。

视觉模式 1 请求双轮 6000 rpm，拨弹保持停止；模式 2 继续转双轮，并等待轮速方向正确、误差在 5% 内连续 100 ms，才按空仓测试的 −6 rad/s 拨弹。[`commissioning_friction.c`](../../application/cmd/commissioning/commissioning_friction.c) 在最终提交前还检查无线输入、安全代际和视觉云台来源。模式 0 或断链会先清视觉发射，再按遥控当前档位选择人工发射；若右上仍在人工发射档，回退后它可能重新请求摩擦轮。这是“回遥控”的实际含义，不能误认为断链后无条件永久禁发射。双下、左下／右中仍始终禁止输出。

这个目标使用 `friction_test_only` 和 `loader_test_only`，正式 `fire_allowed` 保持 0。它是空仓综合调试候选，不含已验收的带弹热量、真实弹速与卡弹恢复。`robot-single-rel` 的机械配置拒绝条件也没有放宽。主机 Debug／Release 各 944 个测试通过，ARM ELF 和源码隔离检查通过，但 ARM 的 RAM 已用 95.20%，板上任务栈余量、USB 时序、三轴跟随及发射机构均未实测。原始结果与未做的关口见[证据](../workflow/tickets/MC02-0176-evidence/README.md)，完整行为见[规格](../workflow/specs/commissioning-integrated-vision.md)。
