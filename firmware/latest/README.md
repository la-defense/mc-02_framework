# 哨兵综合调试版

**2026-12-19 已烧录 200 Hz 自动上行候选，OpenOCD 校验和复位通过。** 复位后 3 个只读样本匹配 Build ID `60460fd1c97ba643d1fd5c569abbe36f6d21e951`，state=3、功能许可和各输出为零。但随后没有上位机读取 CDC，自动上行 4 次提交后触发 4 次 100 ms 超时、3 次重建并进入 USB exhausted，200 Hz 自动上行尚未现场确认。

| 版本 | 源码提交 | ELF Build ID |
|---|---|---|
| 本次烧录，200 Hz 自动上行 | `a5d200673ed42841762c7f1ff9ce727de9877579` | `60460fd1c97ba643d1fd5c569abbe36f6d21e951` |
| 上次烧录，共享软件限位 | `98b6d252dd59732afa6c22057e5c3e15a9571653` | `54724881e46f68275ffc63474a8a4a453b309d26` |
| 更早烧录，配平 1.2 | `f1011cd00a3b1969dfaee05364059c60908c0c64` | `7245ec16799b46645c1c85cdb6d95a0909087d2b` |

[manifest.json](manifest.json) 顶层和 `artifacts` 对应当前 [ELF](Basic_Framework_MC02_commissioning_integrated_vision.elf) 与 [BIN](Basic_Framework_MC02_commissioning_integrated_vision.bin)。`last_flash` 记录本次 MC02-0184 的烧录；1.2 版产物可从提交 `f894e271` 的同一目录取出。

## 变化与范围

- MC02-0184 把综合视觉的 SP 状态上行改为自动发送：视觉模块启动且 USB 配置完成后，`RobotTask` 每个 5 ms 调用一次 `VisionSend()`，名义 200 Hz，不再要求先前收到 PC 帧、`has_valid_frame` 或在线。SP 帧仍为 43 字节，CRC 和视觉控制的 50 ms 期限、范围、接管、失能规则不变。观察器构建的收帧门控保留。
- 烧录复位后在没有上位机读串口时已复现旧有边界：`vision_rx_count=0`，`vision_tx_count=4` 后不再增长，`vision_tx_drop_count` 仍以约 200 次/秒增长，USB 4 次超时、3 次重建后为 exhausted。100 ms 发送超时和三次重建上限没有放宽。需先让上位机读取并重新枚举 USB（或复位）后再验证；详见 [MC02-0184 记录](../../docs/workflow/tickets/MC02-0184-evidence/README.md)。
- 当前候选仍包含 MC02-0182：视觉 `VisionControlLimits_s` 与手动共用 `gimbal_offset` 的 pitch 软件限位 −35°～+25°（`pitch_sign=-1` 时 SP/IMU 原始 pitch 为 −25°～+35°），并共用 `GimbalPitchUpdate()` 的配平 1.2、正弦增益 0、总限幅 3.6、`drive_gain=0.2` 及其余 SMC 参数。详见 [MC02-0182 记录](../../docs/workflow/tickets/MC02-0182-evidence/README.md)。
- 此前的 1.8 与 1.2 对比来自人工遥控，不是本候选的视觉闭环数据；[综合版](../../docs/workflow/specs/commissioning-integrated-vision.md)含底盘、云台、摩擦轮与拨弹驱动路径，`fire_allowed=0` 不表示所有电机已断电。本版仅供空仓调试，不用于带弹验收。

## 构建与核对

在 WSL Ubuntu-22.04 的仓库根目录执行：

```sh
d=/home/mc02/build/mc02-0184/arm
cmake --preset commission-integrated-vision-rel -B "$d" -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
cmake --build "$d" --parallel 4
python3 tools/workflow/check_firmware_profile.py --profile commissioning --commissioning-target integrated_vision --role single --vision-transport usb --ui-disabled --build-dir "$d" --nm arm-none-eabi-nm "$d/Basic_Framework_MC02_commissioning_integrated_vision.elf"
python3 tools/workflow/check_product_layout.py --root .
```

Debug 和 Release 主机测试各 947/947。BIN 为 304872 字节，加载结束地址（不含）为 `0x0804A6E8`，参数区始于 `0x080C0000`。本次 `program ... verify reset exit` 在 100 kHz 下退出 0，日志包含 `Programming Finished`、`Verified OK`、`Resetting Target`；额外擦除 `0x0804a700..0x0805ffff`，低于参数区。RAM 使用 124784/131072 字节（95.20%），任务栈余量未实测。
