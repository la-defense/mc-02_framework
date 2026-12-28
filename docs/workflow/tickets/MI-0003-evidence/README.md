# MI-0001～0003 · 麦轮步兵软件验证

此记录针对 [C 板单板产品](../../../../vehicle/mecanum_robot/README.md)，不是实车验收。复现命令从仓库根目录运行。**没有烧录、没有接入电机、没有打开系统串口或相机。**

## 输入和对照

- 通用框架 `main@0038ec9f815174eebc2f98c24b479033efffd29b`：原主线拒绝生成未配置的固件，主机 Debug / Release 各 933 项通过。独立的本地联调版 `cccdc7980ad6db1d8741a34add21e4e6b6778173`：原 21 项回放和两份镜像检查通过。只迁入其单板代码、测试与依赖，不带入旧轮腿分支历史。
- 遥控对照 `sentry-vision@97ef024fdc0fc44db3c03e7ff54d384ce9423828` 的 `integrated_rc_mode.c` 和 `commissioning_integrated_cmd.c`。保留本车双下标定、限幅、短时居中确认和拨轮急停。左下右中也允许跟踪，右上不附加发射。
- 上位机为本机 `restar-25-roi` 工作树，HEAD 本身**不能还原全部输入**。实际编译的 Gimbal、Solver、CRC、工具和配置见 [输入散列](vision-sources.txt)。只替代 serial 和 DWC2 硬件，不拷贝视觉工作树、模型或本机未提交的源码到固件仓库。
- Ubuntu 22.04.5、CMake 3.22.1、GCC 11.4、Arm GNU 10.3.1。另用 Windows Arm GNU 工具链编译并核对两版，不把两个工具链的 Build ID 混用。厂商源码在 [依赖清单](../../../../third_party/mecanum/README.md) 中逐文件核对。

## 复现与结果

| 检查 | 结果 |
|---|---|
| `python3 tools/workflow/verify.py --fast` | 工具用例 272 项，267 通过、5 跳过。缺图表扩展、历史 v3 记录、专用 ARM 诊断 ELF 两项和独立的 referee_sim。文档检查无缺失链接，旧的外部引用仍有提醒。 |
| `python3 tools/workflow/verify.py --host --parallel 5` | Debug 和 Release 各 967/967。包括本车 34 项，哨兵历史夹具与本车生产头文件分开检查。 |
| `python3 tools/workflow/verify.py --firmware --archive`、`python3 tools/workflow/verify_product.py` | 双预设；F407 向量、硬浮点 ABI、SP、OTG FS、CAN 出口、实际源码及 ELF/HEX/BIN 字节一致。观察版没有 `Transmit` 和 `InfantryFrames`。 |
| `python3 tests/portable/check_targets.py`、`python3 tools/workflow/regenerate_mc02.py --check-sdk` | 两块板、两种角色各 22 个通用对象；31 个生成文件及启动约束通过。 |
| 主机 ASan + UBSan | 本车 34/34。编译选项 `-fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer -fno-pie`，链接 `-no-pie`。 |
| [上位机互通命令](../../../../vehicle/mecanum_robot/README.md#离线互通) | 36/36。与本机 Gimbal + Solver 的中立握手和 DTR 两项各重复 8 次通过。 |
| `python3 vehicle/mecanum_robot/tests/arm_smoke.py firmware/latest/c-observe.elf firmware/latest/c-vision.elf` | Unicorn 2.1、pyelftools 执行两份 BIN 的复位入口、看门狗、GPIO、USB 核配置、串口、CAN 中断和控制路径。使用模拟寄存器，不验证实际电气时序。 |

## 观察到的差异

旧联调版以双上为标定入口，旧回放在新布局下失败。将标定手势和摇杆输入改为哨兵布局后，原有线序、保护和故障用例通过。新增回放覆盖九档、单独给双轴供电、跨 ±π、自动跟踪、人工接管和断线。最初框架检查还假设所有已配置产品都使用哨兵参数；现分别检查哨兵历史用例、本车的实际输入，维持格式检查和厂商文件隔离。

1. 内存 USB 主机走 TinyUSB 真实 EP0 和 CDC FIFO，未置 DTR 时用 SP 中立握手，模拟 320 ms 内取到 64 个状态。停止读取、挂起、复位和关闭 DTR 均撤销旧命令。日志里 `Serial opened` 来自原接口，编译依赖指向 [内存串口](../../../../vehicle/mecanum_robot/tests/restar/serial/serial.h)，没有访问对应设备。
2. 实际上位机线程识别 IDLE → 仅云台 AUTO_AIM → IDLE，29 字节跟踪请求生效，中立请求释放。对照合成姿态 yaw 0.2994 rad、SP pitch −0.0659612 rad，`q_for` 插值后交给 `Solver::set_R_gimbal2world`，矩阵元素最大绝对差约 1.89×10⁻⁹。这里只比较坐标变换，不是瞄准精度。
3. `dji_c_moving` 在 36 秒合成模型里让车体和云台分别转动，发送 3600 个目标。两轴最大角差分别约 0.03933、0.01569 rad。系数是测试输入，不是电机或整机测量值。
4. ARM 运行回放中，从解帧入口注入 SP 字节后，仅云台档只在两条总线的 0x1FE 指定槽出现指令；中立、超时、双下、故障和重新准备分别核对。实际 USB 枚举、相机标定、陀螺漂移、动力参数、CAN 接收与跟踪效果留给 [MI-0004](../../../../.Doc/TODO.md)。

## 归档与复现（MI-0003）

源码 `f49443d35156548c307eb0c83bbeb97bb1671ae0`。归档用 WSL 和清单中的 Arm GCC 10.3.1。两版各有三种文件，完整 SHA-256 见[校验表](../../../../firmware/latest/SHA256SUMS)。

| 预设 | ELF Build ID | BIN 字节 | 是否链接 CAN 发送 |
|---|---|---:|---|
| `c-observe` | `b7054ff70779974552810921873368f6c16f4f91` | 53032 | 否 |
| `c-vision` | `6f5b1376949762aede2dcdf891cbe56cb7bcd214` | 54184 | 是 |

从干净克隆重建，再按[恢复步骤](../../../学习笔记/39-麦轮步兵的两个偏航角与视觉接管.md)把源码检出到另一个目录，重新执行 `python3 tools/workflow/verify_product.py`。两次生成的 6 个文件逐一用 `cmp` 比较，均与交付文件相同。另从归档路径执行 SHA-256、ELF 和 ARM 模拟回放检查，全部通过。这里恢复的是源码和本次构建，不是板上原程序。
