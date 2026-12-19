# 哨兵综合调试版

**2026-12-19 已烧录综合视觉候选，OpenOCD 校验和复位通过。** 复位后 3 个失能只读样本匹配 Build ID `54724881e46f68275ffc63474a8a4a453b309d26`，状态 3，功能许可、视觉接收计数和各输出参考均为零。现场确认四轮离地、主电源限流、发射机构物理断电、遥控左下／右中且云台卸力；未发送视觉或发射命令。

| 版本 | 源码提交 | ELF Build ID |
|---|---|---|
| 本次烧录，共享软件限位 | `98b6d252dd59732afa6c22057e5c3e15a9571653` | `54724881e46f68275ffc63474a8a4a453b309d26` |
| 上次烧录，配平 1.2 | `f1011cd00a3b1969dfaee05364059c60908c0c64` | `7245ec16799b46645c1c85cdb6d95a0909087d2b` |

[manifest.json](manifest.json) 顶层和 `artifacts` 对应当前 [ELF](Basic_Framework_MC02_commissioning_integrated_vision.elf) 与 [BIN](Basic_Framework_MC02_commissioning_integrated_vision.bin)。`last_flash` 记录本次 MC02-0182 烧录。上次 1.2 版产物可从提交 `f894e271` 的同一目录取出。

## 变化与范围

- MC02-0182 让综合视觉的 `VisionControlLimits_s` 直接使用 `gimbal_offset` 的 pitch 软件限位：物理角 −35°～+25°，`pitch_sign=-1` 时 SP/IMU 原始 pitch 范围为 −25°～+35°。旧视觉专用的 −25°～+10° 范围已删除。烧录后只读确认 `vision_limits` 的输入范围为 −25°～+35°。
- 视觉与手动共用同一个 `GimbalPitchUpdate()`：配平 1.2、正弦增益 0、总限幅 3.6、`drive_gain=0.2` 及其余 SMC 参数沿用现行配置，不另设视觉参数表。
- 越界帧继续整帧拒绝并回退手动，不钳位；范围外姿态不能接管，回到范围内须收到新帧。烧录校验、预检与复位后读数见[MC02-0182 记录](../../docs/workflow/tickets/MC02-0182-evidence/README.md)。
- 此前的 1.8 与 1.2 对比来自人工遥控，不是本候选的视觉闭环数据；[综合版](../../docs/workflow/specs/commissioning-integrated-vision.md)含底盘、云台、摩擦轮与拨弹驱动路径，`fire_allowed=0` 不表示所有电机已断电。本版仅供空仓调试，不用于带弹验收。

## 构建与核对

在 WSL Ubuntu-22.04 的仓库根目录执行：

```sh
d=/home/mc02/build/mc02-0182/arm
cmake --preset commission-integrated-vision-rel -B "$d" -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
cmake --build "$d" --parallel 4
python3 tools/workflow/check_firmware_profile.py --profile commissioning --commissioning-target integrated_vision --role single --vision-transport usb --ui-disabled --build-dir "$d" --nm arm-none-eabi-nm "$d/Basic_Framework_MC02_commissioning_integrated_vision.elf"
python3 tools/workflow/check_product_layout.py --root .
```

Debug 和 Release 主机测试各 946/946。BIN 为 304904 字节，加载结束地址（不含）为 `0x0804A708`，参数区始于 `0x080C0000`。本次 `program ... verify reset exit` 在 100 kHz 下退出 0，日志包含 `Programming Finished`、`Verified OK`、`Resetting Target`；额外擦除 `0x0804a720..0x0805ffff`，低于参数区。RAM 使用 124784/131072 字节（95.20%），任务栈余量未实测。
