# 哨兵综合调试版

**2026-12-19 已烧录 MC02-0187，OpenOCD 校验并复位成功。** 上行 `pitch_vel` 改取 `INS.Gyro[X]`，保留 IMU 方向和 rad/s。控制参数不变。

主控单独由 USB 供电，整车未上电。复位后 3 次只读检查均匹配新 Build ID，`state=3`、`fault_flags=0`，所查运动许可和输出参考均为零。Windows 已识别 COM14。本次没有打开串口，未验证上位机实际收到的速度或闭环抖动。详见 [MC02-0187 记录](../../docs/workflow/tickets/MC02-0187-evidence/README.md)。

| 版本 | 源码提交 | ELF Build ID |
|---|---|---|
| 本次烧录，俯仰速度取 X 轴 | `e882b499a318aadd2041e0f0104e541f0280a868` | `7f6aeba0f6d555a24ad9e6f6d44106a593d6fc17` |
| 上次烧录，USB 发送等主机读取 | `dd5b00b90ca40e1fdda02fc93263186e001e9fd5` | `9a8013f5854a91241d637d03303d1c06f3d857c9` |
| 更早烧录，200 Hz 自动上行 | `a5d200673ed42841762c7f1ff9ce727de9877579` | `60460fd1c97ba643d1fd5c569abbe36f6d21e951` |
| 更早烧录，共享软件限位 | `98b6d252dd59732afa6c22057e5c3e15a9571653` | `54724881e46f68275ffc63474a8a4a453b309d26` |
| 更早烧录，配平 1.2 | `f1011cd00a3b1969dfaee05364059c60908c0c64` | `7245ec16799b46645c1c85cdb6d95a0909087d2b` |

[manifest.json](manifest.json) 顶层和 `artifacts` 对应当前 [ELF](Basic_Framework_MC02_commissioning_integrated_vision.elf) 与 [BIN](Basic_Framework_MC02_commissioning_integrated_vision.bin)。`last_flash` 记录本次 MC02-0187 烧录。上版 MC02-0185 的原始产物见提交 `aac5dd9f`；1.2 版产物可从提交 `f894e271` 的同一目录取出。

## 变化与范围

- MC02-0185 暂时取消 `USBTransport` 的 100 ms 发送超时和三次自动重建：已接受但没有真实完成的帧保留发送数组，后续 `VisionSend()` 提交返回 `USB_BUSY`。主机读取后同一帧仍按 `USB_TX_COMPLETE` 结算。真实 reset、disconnect、configured 等 USB 链路事件仍使旧 generation 失效并按主机重新配置恢复连接；主机一直不读时只能重新枚举或复位。50 ms 视觉目标期限和其他安全条件不变。
- MC02-0185 烧录后，无上位机读取时的 USB 状态为 `ready`：`usb_accepted=1`、`usb_completed=0`、`usb_timeouts=0`、`usb_restart_attempts=0`、`usb_exhausted=0`、`usb_tx_buffer_held=1`；tick 104274→105735 时 `vision_tx_count=1` 不变，`vision_tx_drop_count` 仍以约 200 次/秒增长。当时复位后 Windows 未出现 ST VCP 端口，未能确认主机读取后的完成计数和持续上行；详见 [MC02-0185 记录](../../docs/workflow/tickets/MC02-0185-evidence/README.md)。
- MC02-0184 让视觉模块启动且 USB 配置后，每个 5 ms 的 `RobotTask` 自动调用 `VisionSend()`，不再等上位机先发帧。上一次 0184 烧录的无读取现场中，自动上行 4 次提交后触发 4 次 100 ms 超时、3 次重建并进入 USB exhausted，这是 0185 取消该机制的直接原因。见 [MC02-0184 记录](../../docs/workflow/tickets/MC02-0184-evidence/README.md)。
- 本版沿用 MC02-0182 的限位和配平：视觉 `VisionControlLimits_s` 与手动共用 `gimbal_offset` 的 pitch 软件限位 −35°～+25°（`pitch_sign=-1` 时 SP/IMU 原始 pitch 为 −25°～+35°），并共用 `GimbalPitchUpdate()` 的配平 1.2、正弦增益 0、总限幅 3.6、`drive_gain=0.2` 及其余 SMC 参数。详见 [MC02-0182 记录](../../docs/workflow/tickets/MC02-0182-evidence/README.md)。
- 此前的 1.8 与 1.2 对比来自人工遥控，不是本版的视觉闭环数据；[综合版](../../docs/workflow/specs/commissioning-integrated-vision.md)含底盘、云台、摩擦轮与拨弹驱动路径，`fire_allowed=0` 不表示所有电机已断电。本版仅供空仓调试，不用于带弹验收。

## 构建与核对

在 WSL Ubuntu-22.04 的仓库根目录执行：

```sh
d=/home/mc02/build/mc02-0187/arm
cmake --preset commission-integrated-vision-rel -B "$d" -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
cmake --build "$d" --parallel 4
python3 tools/workflow/check_firmware_profile.py --profile commissioning --commissioning-target integrated_vision --role single --vision-transport usb --ui-disabled --build-dir "$d" --nm arm-none-eabi-nm "$d/Basic_Framework_MC02_commissioning_integrated_vision.elf"
python3 tools/workflow/check_product_layout.py --root .
```

Debug 和 Release 主机测试各 939/939。BIN 为 303784 字节，加载结束地址（不含）为 `0x0804A2A8`，参数区始于 `0x080C0000`。本次 `program ... verify reset exit` 在 100 kHz 下退出 0，日志包含 `Programming Finished`、`Verified OK`、`Resetting Target`；额外擦除 `0x0804a2c0..0x0805ffff`，低于参数区。RAM 使用 124752/131072 字节（95.18%），任务栈余量未实测。
