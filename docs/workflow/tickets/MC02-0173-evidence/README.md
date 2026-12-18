# MC02-0173 pitch 一使能抖动诊断

用户在整车联动版上一使能就观察到 pitch 大幅上下抖动。现场由用户确认四轮离地、主电源限流、发射机构物理断电；所有运动均由用户操作遥控器，代理仅用 DAPLink 只读采集。使能前手动把失能下垂的 pitch 从约 −44° 托回约 +1.66°。采集后用户切回左下、右中；只读复核 `integrated_functions_diag=0`、`pitch_enabled=0`、`pitch_last_torque=0`，OpenOCD 已关闭。

## 已取得的现场波形

板上 Build ID `6240ac068fbc0bf83eb3550b869ce080bef04c83` 与 `commission-integrated-rel` 旧 ELF 匹配。`build/MC02-0173-pitch-oscillation/pitch-motion-01.jsonl` 用匹配 ELF 的 RAM 符号取了 30 秒、351 个样本，其中 pitch 使能段 2.85 秒、33 个样本；原始文件 SHA-256 为 `6f3db88f54b8da6188a1bca749c309b0b23dc8c81808ccb6ba585bf488b854c9`。绘图为同目录 `pitch-motion-01.png`，SHA-256 为 `bd370242c96566d788c34385427d5a07012d8cce53856d8f9fc18112fe15670c`。

使能段目标一直为 3.120°，物理 pitch 测量为 −0.793°～7.889°，峰峰值 8.682°；DM 最终力矩参考为 −0.666～3.138，滑模输出为 −2.562～1.388。用户确认“一使能就抖”。`pitch_last_torque − pitch_smc_state.output` 的平均值约 1.80，与配置的常值重力配平 1.8 相符；`gravity_gain` 仍为 0，未做角度相关标定。这些观测排除了摇杆目标往返作为本次使能段的直接原因，但不能仅凭低频读数认定增益、反馈时序或机械响应中的哪一项为根因。

SWD 分次读取约 11.6 Hz，IMU `sequence` 在单次多个字段读取期间均变化，因此图中角度、角速度和力矩并非同一控制拍，不能用图上精确相位调参。仓库原 `probe_snapshot_live.py --imu` 还要求这份整车 ELF 没有的 `imu_heater_duty_diag`，离线符号检查即失败；本次成功读数使用匹配 ELF 的限定 RAM 字段，没有换固件身份或发送电机命令。

## 控制拍内记录候选

`gimbal_pitch.c` 的整车调试编译条件下增加 192 行 DTCM 环形记录，每行保存本机时刻、IMU 样本时刻、目标、角度、原始及滤波角速度、滑模项、最终 DM 力矩。目标与角度差达到 2° 后再录 96 个控制拍并冻结；未达到阈值就失能也冻结已有记录，下一次使能不覆盖首段。它只写诊断 RAM，不更改闭环公式、重力配平、许可或输出上限。读取工具草稿在 `build/MC02-0173-pitch-oscillation/read_pitch_trace.py`；它要求板上失能、Build ID 匹配、记录已冻结，并在读取前后复核状态。

主机新增 `commissioning_gimbal_pitch_trace` 测试，检查触发、后录、冻结与失能；最终 `python tools/workflow/verify.py --host` 得到 941/941。`commission-integrated-rel` ARM 构建通过，诊断环移入 DTCM 后占用为 DTCM 52.20%、普通 RAM 90.15%、Flash 37.20%；实际板上任务耗时尚未验证。`python tools/workflow/verify.py --fast` 的 TODO 和文档链接检查通过，工具测试仍因缺少已有的独立依赖 `tools/referee_sim/referee_sim_app` 而 221 项中有 1 项导入错误，与 MC02-0168 相同。此处没有把构建通过写成抖动已经修复：记录固件尚需烧录并由用户短时复现，拿到控制拍内波形后才选择单变量调参。

上次完整参数备份位于 `build/MC02-0171-flash-20261218/parameters-before.bin`；用户确认此后未执行标定、保存或写参操作。重建前已把当前板上匹配的旧 ELF 和 map 复制至 `build/MC02-0173-pitch-oscillation/backup/`，旧 ELF SHA-256 为 `e1ca231ca404c4cb46822a695de7c6b0e3a317850727d4d83224707a6ec28ed1`。参数备份也复制至该目录，副本与原件 SHA-256 都为 `413f4da1afa9483a6bf156cb7124f05276927eb843ce5d040c85725257120de4`。候选 ELF SHA-256 为 `df3992760fdb673f5120d0311016ffae4997a4804f2084e2b557f4eb5bd26cd2`，Build ID 为 `5fa229dbf2de49ded09519058adb9b0a337732b7`。`readelf -l` 的 Flash 实际加载最高到 `0x080476c4`，按 128 KiB 擦除扇区扩大后仍低于 `0x08060000`，与参数区起点 `0x080C0000` 相隔三个扇区。烧录前仍需核对板上旧身份和失能，并在烧录日志检查实际擦除范围；旧参数区上次烧录后的完整回读曾中断，不能把那次回读写成已通过。
