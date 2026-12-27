# MC02-0182 | 把 pitch 参数和软件限位接到综合视觉自瞄

范围见[整车视觉联动调试固件规格](../../specs/commissioning-integrated-vision.md)。2026-12-19，本机验证完成后已烧录一次并通过 OpenOCD 校验、复位；复位后只用只读样本核对失能状态，未使能电机或发送视觉／发射命令。

## 改动

- 删除 `commissioning_gimbal_config.h` 中仅视觉使用的 `COMMISSIONING_VISION_PITCH_MIN_DEG=-25`、`MAX_DEG=10`，不再让 `CommissioningIntegratedCmdInit()` 把车型行程与它们取交集。
- `VisionControlLimits_s` 改用车型配置中已校验的 `gimbal_offset.pitch_min_angle` / `pitch_max_angle`，按 `pitch_sign` 换向并排序。`pitch_sign=-1` 时，物理角范围由 −25°～+10° 改为 −35°～+25°，SP/IMU 原始 pitch 范围由 −10°～+25° 改为 −25°～+35°。
- 视觉仍经 [GimbalPitchUpdate](../../../../application/gimbal/gimbal_pitch.c) 的同一个 pitch 控制器：配平 1.2、正弦增益 0、总力矩上限 3.6、滑模 `drive_gain=0.2` 和其它 SMC 参数沿用现行配置。没有新建视觉专用参数表，也没有改 SP 帧、时间期限、切源、失能或发射逻辑。
- 越界继续整帧拒绝并回退手动，不钳位；范围外姿态不能接管，回到范围内还要收到新帧。相关边界检查在[综合视觉命令回归](../../../../tests/host/application/commissioning/commissioning_integrated_cmd_test.c)。

## 本机验证

- WSL Ubuntu-22.04，`python3 tools/workflow/verify.py --host --build-root /home/mc02/build/mc02-0182 --parallel 4`：Debug、Release 各 946/946，通过，退出 0；用时 301.1 s。原始日志 `build/MC02-0182-vision-limits/verify-host.log`，SHA-256 `ff5a7ad12e6e2cac01e9539cf34ad7b0d92de8b5aaba9e523a91c4d8233d04ee`。
- `python3 tools/workflow/verify.py --fast --build-root /home/mc02/build/mc02-0182 --parallel 4`：TODO 通过；文档 243 个、链接 2813 条，缺失 0、提醒 17；工具测试 246 项，4 项跳过，`OK (skipped=4)`，退出 0。原始日志 `build/MC02-0182-vision-limits/verify-fast.log`，SHA-256 `a3e3640bd039cb8085153f52a5fe9fffc1acbf480c002e6a0e614ef5cb7c7692`。
- 新回归检查物理 +11° 抬头、−26° 低头在旧视觉范围外、现可接管；物理 +25°、−35° 端点通过，越界 0.01° 拒绝并回手动；姿态在范围外不能作接管起点，回到范围后需新帧。测试从活动的 `SentinelConfigInit()` 读取参数并检查 1.2、0、3.6、−35°～+25°、SMC 启用；视觉 20° 目标经 `GimbalPitchUpdate()` 得到 1.2 常值配平和 3.6 总上限。
- `cmake --preset commission-integrated-vision-rel -B /home/mc02/build/mc02-0182/arm -DCMAKE_EXPORT_COMPILE_COMMANDS=ON`、`cmake --build /home/mc02/build/mc02-0182/arm --parallel 4` 和 `check_firmware_profile.py --profile commissioning --commissioning-target integrated_vision --role single --vision-transport usb --ui-disabled ...` 均退出 0；profile 输出为 `PASS: commissioning/single linked profile, receive consumers, and selected sources`。
- 新候选 ELF：3,737,124 字节，SHA-256 `38269aa506639de80046cdab91c2fd8bc98365b5eea9efb0cd79f4c19ce0c7fb`，Build ID `54724881e46f68275ffc63474a8a4a453b309d26`。BIN：304,904 字节，SHA-256 `d0d9050e1dd0162f73fa78e83268b1970970493cfa979c8e04a86b0b87e3d6f0`。FLASH 用量 304,904/786,432 B，RAM 124,784/131,072 B（95.20%）；未验证任务栈余量。

## 上板

操作者确认现场状态：四轮离地、主电源限流、发射机构物理断电、遥控左下／右中（2／3）、云台卸力，没有上位机控制命令。当前接 Horco CMSIS-DAP v2（序列号 507211307360）。现场在烧录前再次确认保持上述状态。

### 预检、备份与地址范围

- 烧录前用旧 1.2 版 ELF 的只读快照核对 Build ID `7245ec16799b46645c1c85cdb6d95a0909087d2b`：3 个样本的 tick 为 3691561→3693051，状态 1，ready=1、enable_requested=1，但 `functions=0`、`pitch_enabled=0`、`torque=0`，`vision_rx_count=0`、`shooter=0`、`motion=0`，故障 0、`estop_latched=0`、`iwdg_reset_flag=0`，IMU／标定／任务健康均为 1。控制参数读回为 −35°～+25°、配平 1.2、总限幅 3.6、`drive_gain=0.2`、`smc=1`；实测姿态约 −39.93°（失能下垂）。`preflight-state.json` SHA-256 `a171ef28e939352fc8e8eef5a1ddf39f347aab3e08cd35bcb2aec86640723d91`。
- 预检曾遇到 OpenOCD 报 `mc02.cpu0 is unknown before the snapshot`（两次），以及本地 Python 字段转换错误；均关闭只读会话、保留日志，并由用户确认现场不变后重试。最终有效预检的三个样本全部通过后才开始烧录。失败记录在 `build/MC02-0182-flash/fail-01`、`fail-03` 等处。
- 烧录前备份在当前 `build/MC02-0182-flash/backup/`：旧 ELF `2a3f08c1…`、旧 BIN `8f8d9870…`、旧 map 及参数备份 `413f4da1afa9483a6bf156cb7124f05276927eb843ce5d040c85725257120de4`（262144 字节，沿用 MC02-0181 的完整备份；此后没有参数写入记录，按手册未重读参数区）。
- 新 ELF 的 Flash LOAD：`0x08000000 + 0x4a2fc`，另 `0x0804a2fc + 0x40c`，加载结束（不含）`0x0804a708`；按 128 KiB 扇区向上取整到 `0x08060000`，低于参数区起点 `0x080C0000`。没有使用整片擦除。详见 `erase-plan.json` 和 `candidate-readelf.txt`。

### 烧录结果

- 2026-12-19 09:14:44.095～09:14:54.277 UTC，100 kHz SWD、序列号 507211307360，一次执行 `program {…/build/MC02-0182-flash/candidate.elf} verify reset exit`，OpenOCD 退出 0，用时 10.182 s。日志包含 `Programming Finished`、`Verified OK`、`Resetting Target`；额外擦除 `0x0804a720..0x0805ffff`，未越过参数区。
- 烧录日志 `build/MC02-0182-flash/program-openocd.log` SHA-256 `cd3bb21729c9badaf2a9331bab4e7e3789c3b6d9997dd339163b59366b7ada60`；`program-result.json` SHA-256 `2bc3dfc9e78fbb77630219108db7d9a5dddf44069e2605019478490f024e3151`；`approved-command.json` SHA-256 `45593af2ad56c4b7c63c9ebfdf30f05dd9f63b447c78832fb7cecd6465f1c891`。

### 复位后的只读核对

- 新 ELF Build ID `54724881e46f68275ffc63474a8a4a453b309d26` 与 `firmware/latest/manifest.json` 的 `build_id` 一致。3 个只读样本 tick 为 8093、8840、9549；均为状态 3、ready=0、enable_requested=0、`functions=0`，`init_failed=0`、`fault_flags=0`、`imu_valid=1`、`calib_valid=1`、`task_healthy=1`、`iwdg_reset_flag=0`、`estop_latched=0`、`vision_rx_count=0`。
- 复位后所有输出参考为零：pitch／mini yaw／big yaw 滑模输出 0，pitch_enabled=0，`pitch_last_torque=0`，loader 参考、两摩擦轮、发射和运动许可均为 0。参数读回仍为 `min_deg=-35`、`max_deg=25`、`offset=1.2`、`limit=3.6`、`drive_gain=0.2`、`smc=1`。`after-state.json` SHA-256 `eeee28e391d87e7bc382d1c1b69375681aa816eb22d7194fcd3732f464a1dcfc`。
- 另从匹配的新 ELF 解析 `vision_limits` 地址并只读确认：`pitch_min_deg=-25.0`、`pitch_max_deg=35.0`（SP/IMU 角度方向，即物理 −35°～+25°）。`after-vision-limits.json` SHA-256 `8994ad3499a3c865d428c0bc90d9127bcc32b9b1404c2ff43ad59c18af56ef53`。

## 清单与产物

`firmware/latest/manifest.json` 顶层 `source_commit` 为 `98b6d252dd59732afa6c22057e5c3e15a9571653`，`flashed=true`；`last_flash` 记录本次 MC02-0182 烧录，`previous_build_id` 为 1.2 版的 `7245ec16…`。新候选 ELF/BIN 与上述哈希一致；提交后增量重建无工作，`arm-none-eabi-objcopy` 从 ELF 生成的 BIN 与归档件逐字节一致。`check_product_layout.py` 在 Windows 和 WSL 都退出 0。

## 未做

已烧录并通过复位后的失能只读检查，但未发送视觉目标、未使能电机或发射机构，也没有做运动测试。视觉闭环、机械端点、温升、发射、任务栈余量及整车验收仍待现场确认，不能由本记录宣称自瞄误差已改善。

