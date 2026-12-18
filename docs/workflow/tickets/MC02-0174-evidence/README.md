# MC02-0174 自瞄性能分段测量

用户确认目前自瞄上位机是 `restar-25-roi` 的 `standard_mpc`，希望先测静止、再测低速移动目标，并用图定位限制。本轮先用本机现有录像建立离线计算基线；没有把离线耗时写成相机到云台的实测延迟。源码为视觉仓库 `ROI` 分支 `e67c4d28ced2387d9db215ea675f19cf4fec67bd`，未修改或提交视觉源码。固件仍是 pitch `drive_gain=0.2` 的整车联动调试版，本轮没有烧录、没有使能电机，也没有运行会向串口发送命令的 `standard_mpc`。

## 固定输入与命令

输入录像 `restar-25-roi/records/2026-12-14_23-08-32.avi` 与同名 `.txt` 有 104 帧、首尾采集时间差 5.152 s；SHA-256 分别为 `d11732c1333ca32875cf00eb0c3e8bf3e87b55cc8bb74b88c0b672c6a5dc782d`、`211133d1e4531a86fcc6c76bf44b562fc0c90f4945889809386962d8b49380a9`。`configs/sentry.yaml` SHA-256 为 `a0c994d19c16464df7a2f4da231a32343296e934410c97bef5f49e3742ecfe23`；选择 YOLOv5、CPU、`use_roi=false`，模型 `yolov5.xml`／`.bin` 的 SHA-256 分别为 `494544ab90b601aa9212d95e4c8cddda218a6e015d93b913aac0c96b837cb9d3a`、`aeae1db78494b631ddc1420a04714608b5dcf8bdf11f360ce503309757b1a7de`。WSL 为 x86-64、8 个逻辑 CPU、约 7.8 GiB 可用内存配置；本轮没有锁定 CPU 频率或负载。

在 WSL 用 Release 配置构建视觉仓库的 `auto_aim_test`，命令为 `cmake -S /mnt/d/RoboMasterRelated/OpenSourseProject/restar-25-roi -B /home/mc02/build/restar-autoaim-perf -G Ninja -DCMAKE_BUILD_TYPE=Release` 和 `cmake --build /home/mc02/build/restar-autoaim-perf --target auto_aim_test -j4`，均退出 0。每次从头运行 `QT_QPA_PLATFORM=offscreen /home/mc02/build/restar-autoaim-perf/auto_aim_test --config-path=configs/sentry.yaml records/2026-12-14_23-08-32`，共三轮，均退出 0、各有 104 行阶段耗时日志和 103 份本机 UDP 图表数据。读取日志后排除模型首次预热的第 0 帧。原始输出为工作树 `build/MC02-0174-autoaim-performance/replay-01/02/03.log` 和 `.jsonl`，构建日志同目录；没有访问相机或串口。离线测试中的 `shoot` 只是局部变量，不发送给硬件。

生产 `standard_mpc` 调用的是 `Planner`，而 `auto_aim_test` 调用 `Aimer`。为避免把后者的耗时误当作生产规划耗时，另用临时无设备对象的合成目标程序，在同一配置下连续规划三轮、每轮 300 次，均返回有效控制；原始结果为 `build/MC02-0174-autoaim-performance/planner-offline.csv`，SHA-256 `d5f544cb3f67003ce33cf9feb3e60144dd26c837f3b0663562410e745bb96f37a`。这一步只提供规划计算量级，不代表真实目标切换时的最坏耗时。

## 结果与限制

![离线回放逐帧性能图](offline-replay-performance.png)

[机器可读摘要](offline-replay-summary.json)保存了每轮 P50、P95、P99 和最大值；图的 SHA-256 为 `c7454322772fe0820aadce10eddfc475205a5420d330349929c411f40cd02306`。三轮 YOLOv5 全阶段 P50 为 9.6～10.9 ms，P95 为 14.74～20.12 ms，最慢一帧 35.5 ms；跟踪 P50 为 0.4 ms。合成目标的 MPC 规划 P50 为 0.183～0.185 ms、P95 为 0.206～0.346 ms。现有离线计算中，检测明显比跟踪和规划耗时更长；检测全阶段仍包括预处理、推理和后处理，尚未细分哪一段最慢。程序在回放末尾还调用 `cv::waitKey(30)`，所以这次整段回放的墙钟 FPS 不能用来推算生产吞吐率。

还有一个入口差异：`auto_aim_test` 默认构造 `YOLO(config_path)`，而 `standard_mpc` 使用 `YOLO(config_path, true)`，后者会画检测图。为核对差异，在临时副本中只把构造参数改为 `true`，不改视觉仓库源码、录像、模型或配置；同样三轮回放，均有 104 行日志。检测全阶段 P50 为 9.3～9.9 ms、P95 为 12.96～17.86 ms，未在这份录像上看到绘图使检测耗时增加。两组三轮先后运行、CPU 负载未固定，不能把较小数值解释成绘图反而更快；原始输出在 `build/MC02-0174-autoaim-performance/replay-debug-01/02/03.log`。

录像相邻原始时间戳的间隔 P50 为 42.16 ms、P95 为 64.68 ms、最大 338.65 ms，103 个间隔中有 27 个超过 50 ms。`Recorder` 默认限 30 fps、单槽队列满时直接丢弃，因此录像时间间隔不能证明相机自身只有约 20 fps；采集、写盘及生产主循环分别占多少，还未测量。图表数据 103 份中有 64 份含装甲，但录像没有逐帧真值，不能称作召回率或命中率。回放不经过真实相机传输、目标线程排队、串口、下位机和云台，不能判断端到端限制或运动目标追踪误差。

## 首次相机只读采集失败

已构建 `camera_test` 和 `camera_detect_test`，两者构建退出码为 0，均未由 Agent 启动。首次把 WSL/Bash 命令直接给到用户，用户在 Windows PowerShell 中执行时，`cd /mnt/d/...` 被解释为 Windows 路径而失败；当次没有启动相机。随后改用 `wsl.exe --cd ... --exec ...` 的 PowerShell 单行命令，经本机只读核对工作目录和程序文件存在，由用户在整车失能、发射物理断电时执行 12 秒相机只读测试。

`build/MC02-0174-autoaim-performance/camera-only.log` SHA-256 为 `784ef29808ec5e969ea7288cd396e4ae46a298e23a5fd73a0042656715e3a50f`，有 386 行、129 次 `MV_CC_EnumDevices failed: 0x80000006`，没有一行 FPS，程序已退出。仓库自带的 `MvErrorDefine.h` 把该错误码定义为 `MV_E_RESOURCE`（资源申请失败）；它本身不指明唯一原因。本机只读检查显示 Windows 识别 `USB3 Vision Camera`（VID:PID `2bdf:0001`）且状态 OK，`usbipd list` 中对应 BUSID `2-13` 为 `Shared` 而不是 `Attached`，WSL 当时没有 `/dev/bus/usb`。这些现象支持“相机没有交给 WSL”这一连接层判断；尚未取得可用于 FPS 的时间戳。按失败处理规则没有重复相机命令。

用户首次执行 `usbipd attach --wsl Ubuntu-22.04 --busid 2-13` 时，工具提示所选 WSL 发行版未运行；截图与随后只读复核都表明相机仍为 `Shared`，不是附加成功。已请用户保持一个 WSL 终端打开，在另一个管理员 PowerShell 再执行一次 `usbipd attach --wsl --busid 2-13`。这一步由用户操作，Agent 未附加设备或启动相机。

用户第二次在 Linux 提示符下输入 `usbipd`，因该程序安装在 Windows 而报 `command not found`；该次也未附加。随后用户保持 WSL 窗口打开，在新的管理员 PowerShell 执行上述命令；截图和 Agent 的只读 `usbipd list` 均显示 BUSID `2-13` 为 `Attached`，WSL 出现 `/dev/bus/usb/002/002`。用户再运行一次 12 秒相机只读命令，输出另存 `camera-attached.log`，SHA-256 `84b5f5447bbc5a2b6637fd65be434ff42c7a8a48b870736427538a141e803227`：392 行、131 次同一枚举错误、仍无 FPS。程序已退出，没有自动重试。

附加后的只读检查进一步显示 `/dev/bus/usb/002/002` 为 `root:root 664`，运行程序的 `mc02` 用户对它没有写权限；`HikRobot::reset_usb()` 的 `libusb_open_device_with_vid_pid()` 也连续失败。权限不足是可检验的原因，但不能仅凭这些数据排除 SDK／USBIPD 的其他兼容问题。已请用户在不改设备权限、工作目录为 `/tmp` 的条件下，仅以 root 运行一次相同的相机只读程序；若仍失败，就停下并保留日志。

root 对照 `camera-root-check.log` SHA-256 `cae2e8660f96547af540d291d772118a6ba073651f76f5333a5f271769a5b2ed`，共 170 行，`MV_CC_EnumDevices failed: 0x80000006` 57 次，FPS 为 0；libusb 复位成功 56 次。这表明 root 能打开 USB 设备，但 SDK 枚举仍失败，权限不足不是全部原因。已停止重复运行会复位 USB 的 `camera_test`。用户随后执行 `usbipd detach --busid 2-13`，工具提示设备已未附加；用户截图与 Agent 只读复核均显示 `2-13 Shared`，相机使用权已回到 Windows。真实相机帧率、静止／低速目标和闭环响应均未测到。

用户提醒同一台机器的 WSL 此前能采集。回查 12 月 14 日成功运行的 `restar-25-roi/MvSdkLog/USB3_00.log`，`standard_mpc` 确曾从相机取帧，SDK 传输层路径为 `/home/mc02/sdk-stage/mvs-2.1.2/MVS/lib/64/libMvUsb3vTL.so`；此次新构建的 `camera_test` 经 `ldd` 解析主库到仓库 `io/hikrobot/lib/amd64/libMvCameraControl.so`，而该目录只有这一份主库，没有 USB3 传输层库。两处主库 SHA-256 同为 `e10e0cc58fad398ef7459689468e103912b6bc29bcc945dfe76fcd9f6ff5f23a`。库路径差异是待检验解释，不能据此断言故障原因，更不能认为 WSL 从来无法使用该相机。

视觉研究目录的 `reproduce/sdk_enum_once.py` 固定加载完整 SDK 目录的主库，只调用一次 `MV_CC_EnumDevices(MV_USB_DEVICE)`，打印状态码和设备数，不打开、不采集、不复位相机。Agent 的 `python3 -m py_compile` 静态语法检查退出 0，没有替用户运行相机。用户重新附加 `2-13` 后手动运行：普通 `mc02` 用户返回 `0x80000006`、0 台；同一路径改为 root 后返回 `0x00000000`、1 台。Agent 随后只读核对 `usbipd list` 为 `Attached`、WSL `lsusb` 为 `2bdf:0001`，设备节点 `root:root 664`。这证明当前 WSL 可以枚举相机，普通用户权限确实阻止这次枚举；它不证明新构建程序仅靠改库路径就能取帧，也不证明 USB 传输稳定。

为避免 `camera_test` 失败时反复复位 USB，另在视觉研究目录写出 `reproduce/sdk_capture_once.cpp`，编译为 WSL 的 `/home/mc02/build/restar-autoaim-perf/sdk_capture_once`。该独立程序从完整 SDK 目录链接主库，只枚举、打开和取最多 3 秒／300 帧，不创建串口对象，也不调用 USB 复位；Agent 仅检查编译与 `ldd`，没有替用户运行硬件程序。用户以 root 运行后将输出保存在 `build/MC02-0174-autoaim-performance/camera-once.log`，SHA-256 为 `9858af0991b0cf8f78c227898af3d2ba511afff0d88a5cec779341015ed75e65`。日志显示枚举 1 台，创建、打开、开始、停止、关闭、销毁均返回 0；取帧 300，取帧错误 0。

![相机单次取帧间隔与帧号](camera-throughput.png)

[机器可读相机摘要](camera-summary.json)显示帧号从 0 到 299，连续无缺号；首末帧间隔 1.810298 s，观测率 165.17 fps，帧间隔 P50 6.074 ms、P95 6.821 ms、P99 7.311 ms、最大 14.485 ms。图的 SHA-256 为 `7529ee69897dacce96077d353fcb0134ad11f58f35c703573038833dcd959618`。这些数值来自短时、仅相机的原始帧流，未通过 YOLO、线程排队、串口或云台，且相机参数可能不是生产配置，不能把 165 fps 当作自瞄闭环速度。为进入下一关卡，另构建不含通信和执行器对象的 `live_detect_once`，按 `configs/sentry.yaml` 记录静止目标；运行结果见下节。

## 原静止标记的禁火识别采集：目标实际移动

用户在整车失能状态下运行 `live_detect_once configs/sentry.yaml static`，脚本未创建串口、CAN、规划或云台对象；相机与 YOLO 调试绘图配置按生产参数读取。用户事后明确告知目标当时在移动，故命令中的 `static` 只是误标记，不构成静止场景验收，也未量化实际移动速度。原始输出 `build/MC02-0174-autoaim-performance/camera-static.log` SHA-256 为 `691f310fbc018f538110df51af68dfc9c7b637c2b34001243f99063bf2cad411`，保留原样不改写。枚举、打开、开始、停止、关闭、销毁均返回 0；8 秒内处理 551 帧，图像取帧错误 2 次，未达到程序的 3 次中止阈值。首帧为模型预热，不计入检测分位数。

![目标实际移动时的识别与帧号图](live-static.png)

[机器可读摘要](live-static-summary.json)给出处理率 68.80 fps，YOLO 全阶段 P50 9.12 ms、P95 15.99 ms、P99 19.50 ms，最大 44.25 ms。相机帧号从 0 到 1199，程序处理时跳过 649 个帧号；取流端短时能达到约 150 fps，而这个单线程检测入口处理不到该速率。传输层原始日志中对应 `live_detect_once(2062)` 的记录已摘存 `build/MC02-0174-autoaim-performance/camera-static-sdk.log`，SHA-256 `0cc8fcb6a4b9cdf7cc787d486dd6b266581848e312316014bf9487118374fd21`。结束行显示 `ReceivedFrameCount[1201]`、`GetFrameCountSucceed[551]`、`AbnormalFrameCount[0]`，且多次提示因取帧调用之间阻塞而删除缓存节点；跳过的帧号主要是应用没有消费的帧，不等于 USB 链路丢帧。结束时另有一次不完整包记录，不能据此解释整段识别中断。程序未单独给出相机到处理的排队时延。551 个处理帧中 216 帧有装甲，不能因无逐帧真值就把其余 335 帧全部算为漏检。图中最高置信装甲中心明显变动，与目标实际移动的回报一致；相机或失能云台是否也在动仍未确认，不能评估追踪误差。更正后图的 SHA-256 为 `28a05d8d9bb87c4d62ef45af43fbd2d738c4b2f9ecb9e05b3e2022f3d596cd00`。真正静止及速度受控的低速场景均待采集。

用户又运行一次参数为 `static` 的复测，原始 `camera-static-fixed.log` SHA-256 `910230dfb88f1d9af67744f209d8fd5090ebb5f946b3ff20e2dfee34830a5688`。用户随后说明目标仍在采集中途进入视野或移动，因此这一轮也不能算静止场景。8 秒内处理 542 帧，YOLO 全阶段 P50 8.96 ms、P95 17.83 ms，取帧错误 0，542 帧中 140 帧有装甲；相机帧号从 0 到 1187，处理时跳过 646 个。SDK 同次进程日志摘存 `camera-static-fixed-sdk.log`，SHA-256 `188f0d0ee0fe0595f9e1d82f327fae42b040d5fcfc15289b1c794b2db7db3ca7`，停止行显示接收 1189 帧、交付 542 帧、异常帧 0。[复测摘要](live-static-fixed-summary.json)与下图均标明现场更正，不改原始命令或日志。图的 SHA-256 为 `38d550eb10e1f9f682ed7f9b0296b8ce4e6cc4e030655bd4c240cf9e2fe3403f`。

![复测目标仍有进场或移动](live-static-fixed.png)

为避免再把目标进场当成算法失检，另构建了只取一帧并保存图像的 `sdk_preview_once`。Agent 仅编译并检查库解析，没有运行相机；用户手动取得 `build/MC02-0174-autoaim-performance/camera-preview.png`，SHA-256 `d6f8783cb1e7043a315791ddab37df033c7b0415077a098840cc44740ffd92a9`。图为 1440×1080，灯条位于最下缘并被画面截断；灰度值低于 20 的像素约占 99.5%。这份预览没有显式重设曝光和增益，不能直接推出生产配置下的亮度问题，但足以说明此时目标位置不适合静止检出率测试。预览灯条呈蓝色，而当前 `sentry.yaml` 配置 `enemy_color: red`，`Tracker` 源码会过滤颜色不匹配的装甲；在进一步联动前需用红色目标或另建禁火诊断配置副本验证颜色，不能改变当前实车配置来掩盖。用户随后改为优先检验云台控制，静止、低速目标的自瞄性能测试暂停，见 MC02-0173 的云台联调记录。

## 已有录像的识别连续性

![装甲中心与失检段](offline-tracking-edge.png)

同一离线回放的 103 份图表数据中，依次有初始 19 帧无装甲、34 帧有装甲、9 帧无装甲、30 帧有装甲、末尾 11 帧无装甲。图的 SHA-256 为 `6fd9c241e31843018d8cbc0819c20f5ea807e6dbc4c021ad1eb28ac9b6521678`。第一次中间失检前，最后一次装甲中心 x 为画面宽度的 0.938；重新出现时 x 为 0.979。第二次失检前，最后一次装甲中心 y 为图像高度的 0.079。两次都发生在已观测目标靠近画面边缘之后，值得在后续有真值的视频里区分视场外、遮挡与检测失败；失检帧没有目标坐标，不能在图中补点或据此断定原因。录像未标注静止、低速类别，也没有目标真值，这不是用户所要求的两种现场场景验收。

静止与低速目标的真实跟踪及云台响应需要另设禁火、有限时长的分段记录。原版 `standard_mpc` 会按 `plan.fire` 发送模式 2，不能把它直接当作禁火诊断入口。当前最高证据仅为离线计算基线，不包含现场跟踪性能。

## 文档验证

执行 `python tools/workflow/verify.py --fast`：TODO 检查通过，文档链接检查为 0 缺失；工具单测运行 221 项（4 项跳过），仅 `test_referee_interaction_sim` 导入独立仓库的 `referee_sim_app` 失败，故整条命令退出 1。该依赖缺失与本次自瞄测量无关，但不能把 `--fast` 写成通过。

## 2026-12-18 再次启动联调：先查通信与目标

用户要求在本机运行自瞄程序，经串口控制云台，并由 DAPLink 读角绘图。现场确认四轮离地、主电源限流、发射机构物理断电、云台无干涉且可立即失能；本轮没有使能云台、发送串口控制帧或重新烧录。当前板上仍匹配 pitch 增益 0.2 版 Build ID `dacc48b65a180cf8f3c49426af3b96b193f114f1`。只读预检 `idle-state.json` 中 `integrated_functions_diag=0`、运动与发射许可为 0、`pitch_enabled=0`、力矩为 0。随后用 `tools/openocd_running_inspection.cfg` 采集 `live-closed-loop/idle-2s.jsonl`，SHA-256 `9fa5bab77877f6ee03a0b0cb9396fefb1d378ce4b8d21fab60682de55259f262`；20 行覆盖约 1.97 秒，执行器、发射许可及三轴滑模输出始终为 0。图为[失能 DAP 基线](dap-idle-preflight.png)，SHA-256 `4b3d3454121cc19506dce9f6e029e447b5b05c41c627b6773b225e9e619e6d34`。分字段 SWD 读取约每行 100 ms，20 行中 IMU 序号均在读取期间变化；角度只供低频趋势观察，不能计算控制拍相位或闭环误差。OpenOCD 已关闭。

相机 `2-13` 在 WSL 为 `Attached`。用户表示红色装甲已放好，代理随后只运行不连接串口、只取一帧的 `sdk_preview_once`：枚举、打开、取帧、停止和关闭均返回 0，原图 `live-closed-loop/camera-preflight.png` SHA-256 `0e6a1f71715e32e92517f99bce33a3bcd264cce1dd2db3255a3063f483c74ee8`。该预览工具原用 `Bayer*2BGR`，生产 `HikRobot::read` 用 `Bayer*2RGB`；预览呈蓝色不能证明实物或生产识别把红灯看成蓝灯。用户确认实物灯条为红色、采集时目标或相机有移动。研究工具现改为与生产一致的转换，重新取帧成功，但当时目标已不在新图中；`camera-production-colors.png` SHA-256 为 `68b8953b8d7d3ca16fa133759e7049c11b468dc16cbfe852c38af0147fed6c19`。没有据此改 `sentry.yaml` 敌方颜色。

代理还直接运行 8 秒的 `live_detect_once configs/sentry.yaml static`，该入口只有相机和 YOLO，没有串口、规划或电机对象，执行退出码 0，SDK 取帧错误 0。`static` 只是命令参数，用户后来明确目标或相机移动，不能作为静止检出率。原始 `live-closed-loop/detect-static.log` SHA-256 `cfa4dc1196059c5904e879becac9d8805d956de72b0ff2e41d42b50f191dd851`，处理 498 帧，20 帧报出红色装甲；这 20 帧集中在采集后 2.28～2.66 秒，识别中心 y 从 0.199 变到 0.858。首帧模型预热后，检测耗时中位 10.01 ms、P95 18.26 ms；没有逐帧目标真值，不能把 478 帧直接算作漏检。[本次只读识别图](live-preflight.png) SHA-256 为 `0b825a1736016a9dc2fd57f4f91df6d6aef05a35e200ec22888c94d511f0949b`。该图与 DAP 图来自不同时段，不能叠成相机到云台的响应曲线。

## 闭环联调的固件阻塞

当前 `commission-integrated-rel` 的 CMake 缓存选了 `MC02_VISION_TRANSPORT=usb`、SP 协议，但整车调试预设同时定义 `MC02_PROFILE_COMMISSIONING_CHASSIS`；`Core/Src/freertos.c` 因此跳过 `MX_USB_DEVICE_Init` 和 `USBTransportProcess`。更关键的是 `cmake/mc02_configure_vehicle.cmake` 对整车调试没有启用 `VISION` 模块，并移除命令对视觉的依赖；`CommissioningIntegratedCmdTask` 只使用遥控目标。匹配板上 ELF 的符号检查未找到 `MX_USB_DEVICE_Init`、`VisionInit` 或 `USBTransportProcess`，Windows 仅显示 DAPLink COM9，主控 COM14 只在 `usbipd` 历史记录里。因此重插 USB 或单独打开 CDC 都不能让现版接受自瞄目标。原版 `standard_mpc` 还会将 `plan.fire` 直接发送为 mode 2，`auto_fire` 配置不约束此入口，不能直接用于禁火联调。

尝试配置正式 `robot-single-rel` 的命令 `cmake --preset robot-single-rel` 退出 1，明确拒绝未确认的 APP-10 机械数据和 MC02-0058 三轴限位；原始输出 `live-closed-loop/robot-single-configure.log` SHA-256 `8c53139584e20498c4909f5bb39e030c52f12c287b0b66adacc79b01b1c8c114`。不应为测试而把未确认项改成已确认。视觉研究目录已构建限时、强制禁火的 `safe_standard_mpc_once` 候选，并准备只读 SWD 采样脚本，但**未连接串口或运行该候选**；当前缺少可接收视觉命令的板上固件，也未完成对串口失联的诊断入口验证，不能把候选称为已可上车。下一步按 MC02-0175 建立独立、仅云台的视觉诊断固件，完成禁火、遥控使能、视觉期限、反馈失效、限幅与停机回归，然后才恢复静止与低速闭环测试。本轮旧 ELF、map 和有效参数备份已复制到 `live-closed-loop/backup/`，没有用于烧录。

本次文档改动后的 `python tools/workflow/verify.py --fast`：TODO 和文档检查通过、链接缺失 0；工具测试 221 项（4 项跳过）中仍有 1 项因缺少独立依赖 `referee_sim_app` 而导入失败，命令退出 1。没有代码或固件的构建验收可以替代尚未发生的视觉闭环试验。

## 2026-12-19 固件前置关口完成后暂停

上述旧整车固件阻塞已由 [MC02-0175 专用固件](../MC02-0175-evidence/README.md)处理：新 ELF 一次烧录并经 OpenOCD verify，COM14 上十帧 `mode=0` 禁火握手收到 98 个 CRC 正确的状态包，DAP 匹配新 Build ID，失能时云台命令、pitch 使能及力矩保持 0。板上当前 `robot_state=6`，为 ESTOP 锁存，并非可运动状态；后续由现场人员按遥控手势恢复后仍要重新双下保持一秒准备。本轮没有下发 `mode=1`、没有使能云台，也没有采集同次上位机命令与实际角度。用户要求完成当前烧录和失能通信关口后暂停；真正静止目标、低速目标及闭环性能图仍待下一轮。
