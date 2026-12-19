# MC02-0182 | 把 pitch 参数和软件限位接到综合视觉自瞄

范围见[整车视觉联动调试固件规格](../../specs/commissioning-integrated-vision.md)。2026-12-19，本机验证已完成，未烧录、未使能云台或发射机构。

## 改动

- 删除 `commissioning_gimbal_config.h` 中仅视觉使用的 `COMMISSIONING_VISION_PITCH_MIN_DEG=-25`、`MAX_DEG=10`，不再让 `CommissioningIntegratedCmdInit()` 把车型行程与它们取交集。
- `VisionControlLimits_s` 改用车型配置中已校验的 `gimbal_offset.pitch_min_angle` / `pitch_max_angle`，按 `pitch_sign` 换向并排序。`pitch_sign=-1` 时，物理角范围由 −25°～+10° 改为 −35°～+25°，SP/IMU 原始 pitch 范围由 −10°～+25° 改为 −25°～+35°。
- 视觉仍经 [GimbalPitchUpdate](../../../../application/gimbal/gimbal_pitch.c) 的同一个 pitch 控制器：配平 1.2、正弦增益 0、总力矩上限 3.6、滑模 `drive_gain=0.2` 和其它 SMC 参数沿用现行配置。没有新建视觉专用参数表，也没有改 SP 帧、时间期限、切源、失能或发射逻辑。
- 越界继续整帧拒绝并回退手动，不钳位；范围外姿态不能接管，回到范围内还要收到新帧。相关边界检查在[综合视觉命令回归](../../../../tests/host/commissioning_integrated_cmd_test.c)。

## 本机验证

- WSL Ubuntu-22.04，`python3 tools/workflow/verify.py --host --build-root /home/mc02/build/mc02-0182 --parallel 4`：Debug、Release 各 946/946，通过，退出 0；用时 301.1 s。原始日志 `build/MC02-0182-vision-limits/verify-host.log`，SHA-256 `ff5a7ad12e6e2cac01e9539cf34ad7b0d92de8b5aaba9e523a91c4d8233d04ee`。
- `python3 tools/workflow/verify.py --fast --build-root /home/mc02/build/mc02-0182 --parallel 4`：TODO 通过；文档 243 个、链接 2813 条，缺失 0、提醒 17；工具测试 246 项，4 项跳过，`OK (skipped=4)`，退出 0。原始日志 `build/MC02-0182-vision-limits/verify-fast.log`，SHA-256 `a3e3640bd039cb8085153f52a5fe9fffc1acbf480c002e6a0e614ef5cb7c7692`。
- 新回归检查物理 +11° 抬头、−26° 低头在旧视觉范围外、现可接管；物理 +25°、−35° 端点通过，越界 0.01° 拒绝并回手动；姿态在范围外不能作接管起点，回到范围后需新帧。测试从活动的 `SentinelConfigInit()` 读取参数并检查 1.2、0、3.6、−35°～+25°、SMC 启用；视觉 20° 目标经 `GimbalPitchUpdate()` 得到 1.2 常值配平和 3.6 总上限。
- `cmake --preset commission-integrated-vision-rel -B /home/mc02/build/mc02-0182/arm -DCMAKE_EXPORT_COMPILE_COMMANDS=ON`、`cmake --build /home/mc02/build/mc02-0182/arm --parallel 4` 和 `check_firmware_profile.py --profile commissioning --commissioning-target integrated_vision --role single --vision-transport usb --ui-disabled ...` 均退出 0；profile 输出为 `PASS: commissioning/single linked profile, receive consumers, and selected sources`。
- 新候选 ELF：3,737,124 字节，SHA-256 `38269aa506639de80046cdab91c2fd8bc98365b5eea9efb0cd79f4c19ce0c7fb`，Build ID `54724881e46f68275ffc63474a8a4a453b309d26`。BIN：304,904 字节，SHA-256 `d0d9050e1dd0162f73fa78e83268b1970970493cfa979c8e04a86b0b87e3d6f0`。FLASH 用量 304,904/786,432 B，RAM 124,784/131,072 B（95.20%）；未验证任务栈余量。

## 未做

本机只验证源码、主机测试和 ARM 构建身份。没有烧录或操作电机；视觉闭环、机械端点、温升、任务栈余量及整车验收仍待现场确认，不能由本记录宣称自瞄误差已改善。

## 清单与产物

`firmware/latest/manifest.json` 顶层是新候选：`source_commit` `98b6d252dd59732afa6c22057e5c3e15a9571653`，`flashed=false`，Build ID `54724881e46f68275ffc63474a8a4a453b309d26`；`last_flash` 仍保留 MC02-0181 已烧录的 1.2 版。新候选 ELF/BIN 与上述哈希一致；提交后增量重建无工作，`arm-none-eabi-objcopy` 从 ELF 生成的 BIN 与归档件逐字节一致。`check_product_layout.py` 在 Windows 和 WSL 都退出 0。

