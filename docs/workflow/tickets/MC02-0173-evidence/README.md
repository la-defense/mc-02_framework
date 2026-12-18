# MC02-0173 pitch 一使能抖动诊断

用户在整车联动版上一使能就观察到 pitch 大幅上下抖动。现场由用户确认四轮离地、主电源限流、发射机构物理断电；所有运动均由用户操作遥控器，代理仅用 DAPLink 只读采集。使能前手动把失能下垂的 pitch 从约 −44° 托回约 +1.66°。采集后用户切回左下、右中；只读复核 `integrated_functions_diag=0`、`pitch_enabled=0`、`pitch_last_torque=0`，OpenOCD 已关闭。

## 已取得的现场波形

板上 Build ID `6240ac068fbc0bf83eb3550b869ce080bef04c83` 与 `commission-integrated-rel` 旧 ELF 匹配。`build/MC02-0173-pitch-oscillation/pitch-motion-01.jsonl` 用匹配 ELF 的 RAM 符号取了 30 秒、351 个样本，其中 pitch 使能段 2.85 秒、33 个样本；原始文件 SHA-256 为 `6f3db88f54b8da6188a1bca749c309b0b23dc8c81808ccb6ba585bf488b854c9`。绘图为同目录 `pitch-motion-01.png`，SHA-256 为 `bd370242c96566d788c34385427d5a07012d8cce53856d8f9fc18112fe15670c`。

使能段目标一直为 3.120°，物理 pitch 测量为 −0.793°～7.889°，峰峰值 8.682°；DM 最终力矩参考为 −0.666～3.138，滑模输出为 −2.562～1.388。用户确认“一使能就抖”。`pitch_last_torque − pitch_smc_state.output` 的平均值约 1.80，与配置的常值重力配平 1.8 相符；`gravity_gain` 仍为 0，未做角度相关标定。这些观测排除了摇杆目标往返作为本次使能段的直接原因，但不能仅凭低频读数认定增益、反馈时序或机械响应中的哪一项为根因。

SWD 分次读取约 11.6 Hz，IMU `sequence` 在单次多个字段读取期间均变化，因此图中角度、角速度和力矩并非同一控制拍，不能用图上精确相位调参。仓库原 `probe_snapshot_live.py --imu` 还要求这份整车 ELF 没有的 `imu_heater_duty_diag`，离线符号检查即失败；本次成功读数使用匹配 ELF 的限定 RAM 字段，没有换固件身份或发送电机命令。

## 控制拍内记录候选

`gimbal_pitch.c` 的整车调试编译条件下增加 192 行 DTCM 环形记录，每行保存本机时刻、IMU 样本时刻、目标、角度、原始及滤波角速度、滑模项、最终 DM 力矩。目标与角度差达到 2° 后再录 96 个控制拍并冻结；未达到阈值就失能也冻结已有记录，下一次使能不覆盖首段。它只写诊断 RAM，不更改闭环公式、重力配平、许可或输出上限。读取工具在 `build/MC02-0173-pitch-oscillation/read_pitch_trace.py`；它要求板上失能、Build ID 匹配、记录已冻结，并在读取前后复核状态。

主机新增 `commissioning_gimbal_pitch_trace` 测试，检查触发、后录、冻结与失能；最终 `python tools/workflow/verify.py --host` 得到 941/941。`commission-integrated-rel` ARM 构建通过，诊断环移入 DTCM 后占用为 DTCM 52.20%、普通 RAM 90.15%、Flash 37.20%；实际板上任务耗时尚未验证。`python tools/workflow/verify.py --fast` 的 TODO 和文档链接检查通过，工具测试仍因缺少已有的独立依赖 `tools/referee_sim/referee_sim_app` 而 221 项中有 1 项导入错误，与 MC02-0168 相同。构建通过没有被当成抖动修复；后续由用户短时复现并取得了控制拍内波形，见下节。

上次完整参数备份位于 `build/MC02-0171-flash-20261218/parameters-before.bin`；用户确认此后未执行标定、保存或写参操作。重建前已把当前板上匹配的旧 ELF 和 map 复制至 `build/MC02-0173-pitch-oscillation/backup/`，旧 ELF SHA-256 为 `e1ca231ca404c4cb46822a695de7c6b0e3a317850727d4d83224707a6ec28ed1`。参数备份也复制至该目录，副本与原件 SHA-256 都为 `413f4da1afa9483a6bf156cb7124f05276927eb843ce5d040c85725257120de4`。记录版 ELF SHA-256 为 `df3992760fdb673f5120d0311016ffae4997a4804f2084e2b557f4eb5bd26cd2`，Build ID 为 `5fa229dbf2de49ded09519058adb9b0a337732b7`。`readelf -l` 的 Flash 实际加载最高到 `0x080476c4`，按 128 KiB 擦除扇区扩大后仍低于 `0x08060000`，与参数区起点 `0x080C0000` 相隔三个扇区。烧录前核对了板上旧身份和失能，实际擦除范围见下节；旧参数区上次烧录后的完整回读曾中断，不能把那次回读写成已通过。

## 诊断版烧录与 2 ms 波形

烧录前只读确认旧 Build ID `6240ac068fbc0bf83eb3550b869ce080bef04c83`，`integrated_functions_diag=0`、`pitch_enabled=0`、力矩 0。使用 CMSIS-DAP、100 kHz SWD，按 `build/MC02-0173-pitch-oscillation/flash-command.txt` 中的 `program {ELF} verify reset exit` 烧录上述记录版，OpenOCD 退出码 0、`Verified OK`；额外擦除到 `0x0805ffff`，没有进入参数区。复位后只读得到新 Build ID `5fa229dbf2de49ded09519058adb9b0a337732b7`，执行器许可、pitch 使能和力矩均为 0。原始日志见同目录 `flash-trace.log`、`openocd-preflash.log`、`openocd-postflash.log`。

复位后失能下垂角约 −37.6°，由用户托回接近水平再短时使能。用户报告仍大幅抖动，切回失能后，读取工具在前后两次核对身份和零许可的条件下取回 `pitch-trace-01.jsonl`：192 行、每行间隔恰为 2 ms、覆盖 382 ms，SHA-256 `a5b4e0d8709fe247c323ada59dbdb8852f2dee1fe8c01c86217df86f9c45be1b`。触发原因为角度误差达到 2°，后录 96 拍完成；冻结后只读未更改板上记录。

这段目标为恒定 0.328°，IMU 角度 0.425°～2.717°，原始角速度 −0.687～0.647 rad/s。每拍 `now_ms − sample_ms = 0`；角度差分与原始角速度相关系数约 0.9999，说明记录中的符号和时间方向相符。`torque_raw − smc_output_raw` 逐拍约 1.8，没有缺失常值重力配平；这段最终力矩 −0.264～2.616，没有触到 ±3.6。滑模项 −2.064～0.816，多处变化率达到配置的 30 raw/s。图为同目录 `pitch-trace-01.png`。这 382 ms 不覆盖用户肉眼看到的整段最大摆幅；结合前一份 2.85 秒低频记录，可判定固定目标下确有往返，但不能由单段数据证明唯一根因。

下一份参数试验只把 pitch 的 `drive_gain` 从 1.0 降为 0.4，其余滑模、重力和限幅保持不变。选择降低原始输出比例，是为了减少已观察到的力矩往返。`python tools/workflow/verify.py --host` 再次 941/941 通过，ARM `commission-integrated-rel` 再次构建通过；候选 ELF 为 `build/MC02-0173-pitch-oscillation/pitch-gain-04-candidate.elf`，SHA-256 `518a9beb93c4029571aaed85f96fa828c6abdbffd6b2b54c379a60acb8bd4364`，Build ID `c12b91a1bde549bc05b0d38aa409d1e48e1f6536`。Flash 加载范围仍截止 `0x080476c4`，参数区无加载内容。它仍是待板测候选，不把本机编译或旧波形当作稳定性验收。
