# MC02-0212 哨兵综合视觉跟踪版

**已烧录，并已核对板上版本。** [BIN](Basic_Framework_MC02_commissioning_integrated_vision.bin) 和 [ELF](Basic_Framework_MC02_commissioning_integrated_vision.elf) 由 `sentry-vision` 的源码提交 `0a476cf7b948b2c684c2da52c4202d28d2092aed` 构建。预设 `commission-integrated-vision-rel`，生成配置标识 `integrated_trk`。本版包含实际云台和底盘驱动，不是 MC02-0211 的裸板试算固件。

[MC02-0213 写入记录](../../docs/workflow/tickets/MC02-0213-evidence/README.md)与[清单](manifest.json)内的 `build_id` 和 `last_flash.build_id` 一致。更早的 [MC02-0207](../../docs/workflow/tickets/MC02-0208-evidence/README.md) 收到 `mode=2` 仍会请求发射。两版文件同名，不能混用 ELF 解读内存。

| 下行 | 这一版的处理 |
| --- | --- |
| `mode=0`、失联或过期 | 撤销视觉目标和导数，按当前有效遥控档处理运动。 |
| `mode=1` 或 `mode=2` | 满足接管条件后，只跟踪。底盘继续由遥控选择。两种模式使用相同的云台控制路径。 |

本版不编入发射机构驱动，任何档位都不请求摩擦轮或拨弹。双下卸力；左下／右中只允许手动云台，不能用作停机。原人工整车预设不变。

- 小 yaw 和 pitch 的同帧角速度、角加速度参与滑模控制。大 yaw 保留追中。切源首拍、上端越界回程、单轴仍受角度斜率限制时，相应轴不使用终点导数。导数期限 20 ms，角度期限 50 ms，均从 MCU 收帧时起算。
- 上行 `mode=1` 表示允许视觉接管，不表示某条指令已执行。原 IMU 四元数按 w、x、y、z 回传，安装变换只在上位机做一次。上行速度是标量角的变化率；弹速、发数保留默认的 30 m/s 和 0。SP 下行 29 字节，上行 43 字节，板内云台话题 35 字节。
- 普通只读入口遇到模式 2 仍告警。[专用记录](../../docs/workflow/tickets/MC02-0214-evidence/README.md)只认本版 Build ID、ELF 散列和已核验的烧录清单。两次待命检查均未通过，尚无新版本的视觉跟随实测结果。见[核验记录](../../docs/workflow/tickets/MC02-0212-evidence/README.md)、[版别和许可](../../docs/workflow/specs/commissioning-integrated-vision.md)和[第 33 篇学习笔记](../../docs/学习笔记/33-受限整车联测与统一人工来源.md)。

## 版本对照

| 版本 | 源码提交 | ELF Build ID |
|---|---|---|
| **MC02-0212，MC02-0213 烧录并核对**。模式 1 和 2 同为只跟踪；无发射机构驱动 | `0a476cf7b948b2c684c2da52c4202d28d2092aed` | `8ef2914abbd8030f48dee4defb581536cc1d5836` |
| MC02-0207，MC02-0208 烧录，模式 2 仍会请求发射 | `8f3e3a3a98e7378488d8e1d9334087d9838c0d49` | `61be44e0e984c983f2d4ba06cb41178b671d5753` |
| MC02-0203，MC02-0204 烧录，跟踪撤销发射，退出不继承旧右上请求 | `2ad9c74edc8bd45fae8103fe2d219b32428fa174` | `3e21b045f09151c65c7657046a4d0e8c17e8af0f` |
| 更早烧录，离散视觉角不再估算目标加速度 | `e4d19eaace56da4394d7509a1f50b6ad59bf274d` | `2c232bde153051258f2afaa524c302f796dbbcb4` |
| 更早烧录，双下卸力、左下右中仅手动云台，SPR2 v3 | `38bfd2835c13071334d4e99470d05dcb7c5f9734` | `3a910842ead4c9868d8b6c77ce9d562f3c294e27` |
| 更早烧录，俯仰速度取 X 轴 | `e882b499a318aadd2041e0f0104e541f0280a868` | `7f6aeba0f6d555a24ad9e6f6d44106a593d6fc17` |
| 更早烧录，USB 发送等主机读取 | `dd5b00b90ca40e1fdda02fc93263186e001e9fd5` | `9a8013f5854a91241d637d03303d1c06f3d857c9` |
| 更早烧录，200 Hz 自动上行 | `a5d200673ed42841762c7f1ff9ce727de9877579` | `60460fd1c97ba643d1fd5c569abbe36f6d21e951` |
| 更早烧录，共享软件限位 | `98b6d252dd59732afa6c22057e5c3e15a9571653` | `54724881e46f68275ffc63474a8a4a453b309d26` |
| 更早烧录，配平 1.2 | `f1011cd00a3b1969dfaee05364059c60908c0c64` | `7245ec16799b46645c1c85cdb6d95a0909087d2b` |

更早的 [MC02-0202](../../docs/workflow/tickets/MC02-0202-evidence/README.md) 保留在 `06e8e6e2` 的同一目录。[MC02-0187](../../docs/workflow/tickets/MC02-0187-evidence/README.md) 的产物保留在提交 `46a95a38` 的同一目录。MC02-0185 的原始产物见提交 `aac5dd9f`；1.2 版产物可从提交 `f894e271` 的同一目录取出。

## 旧版本沿革与沿用的约束

- [MC02-0207](../../docs/workflow/tickets/MC02-0207-evidence/README.md) 在模式 1 跟踪时使用外部速度和加速度，模式 2 只给云台角度并会请求发射。旧版空仓测试规则不适用于 MC02-0212。

- [MC02-0203](../../docs/workflow/tickets/MC02-0203-evidence/README.md) 只在综合视觉版调整发射禁止和切源处理。跟踪不申请摩擦轮或拨弹，底盘仍按遥控档。视觉退出后，右上保持不动不能恢复手动请求。模式 2 的原有空仓检查不变。MC02-0203 当时没有修改 pitch 控制或上位机配置。下位机和只跟踪发送副本只在内存中交叉核对过，实车未接收控制帧。

- [MC02-0201](../../docs/workflow/tickets/MC02-0201-evidence/README.md) 只对当拍选中的视觉俯仰角省略二次差分，保留目标速度、反馈阻尼和输出限制。板内云台命令由 33 字节变为 34 字节，SP 线序和 SPR2 v3 不变。旧 ELF 不能用于解释新版 RAM。

- [MC02-0199](../../docs/workflow/tickets/MC02-0199-evidence/README.md) 修正九档表。双下当拍撤销运动；持续 1 秒可取得 READY 资格，仍没有机构许可。左下／右中仅供手动云台，拒绝视觉接管，不得用作停机。板内 SPR2 已升至 v3，旧版读数工具不能混用。
- [MC02-0193](../../docs/workflow/tickets/MC02-0193-evidence/README.md) 区分实际角度和请求角度。实际超过物理 +25° 时，符合其余条件且严格朝内的合法新目标才可回程；目标越界仍拒绝，实际低于 −35° 不接管。详情见[综合版规格](../../docs/workflow/specs/commissioning-integrated-vision.md)。
- MC02-0187 至 MC02-0203 的综合版使用 `pitch_vel = INS.Gyro[X]`。MC02-0207 的上行改为俯仰角变化率，云台控制器的实测 pitch 速度仍取 X 轴。比较物理角与上行角速度时，角度和速度都按车型换号。
- MC02-0185 暂时取消 `USBTransport` 的 100 ms 发送超时和三次自动重建：已接受但没有真实完成的帧保留发送数组，后续 `VisionSend()` 提交返回 `USB_BUSY`。主机读取后同一帧仍按 `USB_TX_COMPLETE` 结算。真实 reset、disconnect、configured 等 USB 链路事件仍使旧 generation 失效并按主机重新配置恢复连接；主机一直不读时只能重新枚举或复位。50 ms 视觉目标期限和其他安全条件不变。
- MC02-0185 烧录后，无上位机读取时的 USB 状态为 `ready`：`usb_accepted=1`、`usb_completed=0`、`usb_timeouts=0`、`usb_restart_attempts=0`、`usb_exhausted=0`、`usb_tx_buffer_held=1`；tick 104274→105735 时 `vision_tx_count=1` 不变，`vision_tx_drop_count` 仍以约 200 次/秒增长。当时复位后 Windows 未出现 ST VCP 端口，未能确认主机读取后的完成计数和持续上行；详见 [MC02-0185 记录](../../docs/workflow/tickets/MC02-0185-evidence/README.md)。
- MC02-0184 让视觉模块启动且 USB 配置后，每个 5 ms 的 `RobotTask` 自动调用 `VisionSend()`，不再等上位机先发帧。上一次 0184 烧录的无读取现场中，自动上行 4 次提交后触发 4 次 100 ms 超时、3 次重建并进入 USB exhausted，这是 0185 取消该机制的直接原因。见 [MC02-0184 记录](../../docs/workflow/tickets/MC02-0184-evidence/README.md)。
- 本版沿用 MC02-0182 的限位和配平：视觉 `VisionControlLimits_s` 与手动共用 `gimbal_offset` 的 pitch 软件限位 −35°～+25°（`pitch_sign=-1` 时 SP/IMU 原始 pitch 为 −25°～+35°），并共用 pitch 控制器的配平 1.2、正弦增益 0、总限幅 3.6、`drive_gain=0.2` 及其余 SMC 参数。详见 [MC02-0182 记录](../../docs/workflow/tickets/MC02-0182-evidence/README.md)。
- 1.8 与 1.2 的对比来自人工遥控，不代表本版的视觉闭环表现。跟踪固件能驱动底盘和云台，不能把“无发射驱动”理解为所有电机都已卸力。

## 构建与核对

在 WSL Ubuntu-22.04 的仓库根目录执行：

```sh
d=/home/mc02/build/MC02-0212-tracking/integrated
cmake --preset commission-integrated-vision-rel -B "$d" -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
cmake --build "$d" --parallel 4
python3 tools/workflow/check_firmware_profile.py --profile commissioning --commissioning-target integrated_vision --role single --vision-transport usb --ui-disabled --build-dir "$d" --nm arm-none-eabi-nm "$d/Basic_Framework_MC02_commissioning_integrated_vision.elf"
python3 tools/workflow/check_product_layout.py --root .
```

MC02-0212 通过主机 Debug、Release 各 951 项，14 项 AddressSanitizer / UndefinedBehaviorSanitizer 回归和 ARM 配置检查。源码提交后，在原构建目录清理输出并重新编译，ELF、BIN 和 HEX 与首次产物逐字节相同。BIN 加载范围为 `[0x08000000, 0x0804A5B0)`。主 RAM 静态占用 124,912 / 131,072 字节。未验证实物运动、跟随误差、上偏或任务栈余量。不同构建目录可能改变调试信息与 Build ID。

### 旧版构建记录

MC02-0207 主机测试 Debug 和 Release 各通过 947/947 项。原目录清理构建输出后重新构建，ELF、BIN 和 HEX 均与首次结果逐字节相同。BIN 共 308,608 字节，SHA-256 为 `dba62bc7b1d8cee14abc059657c8446da9c88234d3a45f5557da7192ebf07af6`，加载范围 `[0x08000000, 0x0804B580)`。RAM 使用 125,008 / 131,072 字节（95.37%）。未实测任务栈余量、机械跟随或上偏。不同目录的构建可能因 FreeRTOS 源文件路径、调试信息而改变镜像，详见[复核记录](../../docs/workflow/tickets/MC02-0207-evidence/README.md)。

## 本次烧录（MC02-0213，固件 MC02-0212）

2026-12-21，仅主控供电。首次只读预检在 DAP 初始化时失败，现场检查并重插后重新预检通过。OpenOCD 以 100 kHz 写入一次，校验通过并复位。独立读回三次均为本版 Build ID，遥控双下，功能许可、输出与故障为零。最后一条姿态约 −41.50°，不作为运动起点。参数区沿用经核对的本机备份，未重新回读。

## 历史烧录的范围（MC02-0208，固件 MC02-0207）

仅主控供电。现场确认未改参数，复用本机参数备份，不回读参数区。OpenOCD 在写入前报过一次 DAP 传输计数异常（预期 20，收到 11）。同一次进程随后完成写入、校验和复位，退出码 0。额外擦除到 `0x0805FFFF`，低于参数区起点 `0x080C0000`。没有重烧。现场核实连接后，三次只读检查均匹配 MC02-0207 的 Build ID。

双下记录持续 120.20 秒，共 6,011 行，板端每隔 20 ms 一行。全程无功能许可、无视觉收帧。首尾各 5 秒俯仰均值相差 +0.0030°。当时只测了卸力状态，没有可配对的控制目标和力矩。上位机的安装矩阵另用旧录像做了离线核对。

## 历史烧录的范围（MC02-0204，固件 MC02-0203）

当时只有主控供电，执行器和发射机构断电。现场检查并重启主控后，烧录前后各核对三次，均为双下、无功能许可、无输出、故障为零。DAPLink 记录 120.38 秒，共 6,020 行。未启动视觉控制程序，未发送控制帧。双下待命通过不代表运动跟随通过。

使用的 MC02-0203 原始 ELF 与 306,800 字节的 BIN 匹配，结束地址（不含）为 `0x0804AE70`。当时 Debug、Release 主机测试各 943/943，RAM 使用 124,944 / 131,072 字节。OpenOCD 以 100 kHz 写入，记录包含 `Programming Finished`、`Verified OK` 和 `Resetting Target`，退出码 0。末尾填充 16 字节，额外擦除 `0x0804AE80..0x0805FFFF`，未触及 `0x080C0000` 起的参数区。现场确认没有另刷、标定或写参，当时复用本机参数备份，没有重新读取参数区。回退本机 Git 文件不会改变主控。
