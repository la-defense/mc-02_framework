# 哨兵综合调试版

**2026-12-19 已烧录配平 1.2，校验、复位及板上 Build ID 核对通过。** 1.8 对应前三轮停留数据，1.2 对应后续人工遥控的 D 轮。分析时请使用与采集版本匹配的 ELF。

| 版本 | 源码提交 | ELF Build ID |
|---|---|---|
| 本次烧录，配平 1.2 | `f1011cd00a3b1969dfaee05364059c60908c0c64` | `7245ec16799b46645c1c85cdb6d95a0909087d2b` |
| 上次烧录，配平 1.8 | `b9adfbbcc9e5bf1c141798fbc73886fe03015f29` | `a41ba1100ba8fb947567931f882c02039640fba8` |

[manifest.json](manifest.json) 顶层和 `artifacts` 对应这里的 [ELF](Basic_Framework_MC02_commissioning_integrated_vision.elf) 与 [BIN](Basic_Framework_MC02_commissioning_integrated_vision.bin)。`last_flash` 记录本次 1.2 烧录。1.8 版可从 `9c82d8c7` 的同一目录取出。

## 变化与范围

- 根据[双向停稳数据](../../docs/workflow/tickets/MC02-0181-evidence/README.md)，只把综合版 pitch 常值配平从 1.8 调到 1.2。滑模增益 0.2、正弦增益 0、总力矩上限 3.6、遥控目标 −35°～+25°、视觉目标 −25°～+10° 均不变。手动和视觉共用这项配平。
- 主机回放 17 段固定角度时，输出比原版低 0.6，负向极限输出由 −1.8 变为 −2.4。[人工遥控实测](../../docs/workflow/tickets/MC02-0181-evidence/comparison.md)中，水平附近运动平均绝对角差从 6.51° 降至 2.80°。两轮输入不同。下放停稳仍平均偏高 4.99°，上抬一次偏低 3.85°。未验证机械端点、温升或视觉闭环。
- [综合版](../../docs/workflow/specs/commissioning-integrated-vision.md)含底盘、云台、摩擦轮与拨弹驱动路径。`fire_allowed=0` 不表示所有电机已断电。本版仅供空仓调试，不用于带弹验收。

## 构建与核对

在 WSL Ubuntu-22.04 的仓库根目录执行：

```sh
d=/home/mc02/build/mc02-0181/arm
cmake --preset commission-integrated-vision-rel -B "$d" -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
cmake --build "$d" --parallel 4
python3 tools/workflow/check_firmware_profile.py --profile commissioning --commissioning-target integrated_vision --role single --vision-transport usb --ui-disabled --build-dir "$d" --nm arm-none-eabi-nm "$d/Basic_Framework_MC02_commissioning_integrated_vision.elf"
python3 tools/workflow/check_product_layout.py --root .
```

Debug 和 Release 主机测试各 946/946。BIN 为 304952 字节，加载结束地址（不含）为 `0x0804A738`，参数区始于 `0x080C0000`。RAM 使用 124784/131072 字节（95.20%），任务栈余量未经实测。
