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

## 降增益后出现移动时抖动

烧录前板上记录版 Build ID 匹配，执行器许可、pitch 使能和力矩均为 0。增益 0.4 版按 `build/MC02-0173-pitch-oscillation/flash-gain-04-command.txt` 烧录；OpenOCD 退出码 0、`Verified OK`，额外擦除只到 `0x0805ffff`。复位后读到 Build ID `c12b91a1bde549bc05b0d38aa409d1e48e1f6536`，三项失能值仍为 0。原始日志为 `flash-gain-04.log` 和 `openocd-gain-04.log`。

失能下垂到约 −40.7° 后，由用户托回并测试。用户反馈静止使能没有立即抖动，但随后操作 pitch 上下运动仍抖动；只读复核最终已失能、力矩 0。冻结记录 `pitch-gain-04-trace-01.jsonl` 为 192 个 2 ms 控制拍，SHA-256 `7917947c822a61e8ee9463a9059451549c183c9177d3d5bb17e0b550e82714d3`。这段目标固定 −0.300°，反馈 −0.322°～2.178°，记录在启动偏差达到 2° 后就冻结了，未覆盖用户后来移动目标的时间。因此只能支持“初次静止表现有改善”的现场描述，不能用此记录评判移动抖动。

为避免启动偏差再次抢先冻结，随后仅把诊断环改成持续覆盖、在失能时冻结最后 192 拍。控制增益仍为 0.4，重力配平和限幅不变。`python tools/workflow/verify.py --host` 为 941/941，ARM 构建通过；DTCM 52.20%、普通 RAM 90.15%、Flash 37.19%。`build/MC02-0173-pitch-oscillation/pitch-motion-trace-candidate.elf` 的 SHA-256 为 `b980ee97d3a14a78c209a2df36ac6a6e074eb7f82aba4459405a74bc6672765b`，Build ID `c0f058b4d5e2ba7eb969a60e75610743c70b5e4c`，Flash 加载仍在参数区之前。主机专测检查了启动误差不提前冻结、环满覆盖与失能保留；现场结果见下段。

该版烧录前只读确认旧 Build ID `c12b91a1bde549bc05b0d38aa409d1e48e1f6536`、执行器许可和力矩均为 0。`flash-motion-trace.log` 记录 OpenOCD 退出码 0、`Verified OK`，额外擦除到 `0x0805ffff`；复位后匹配 Build ID `c0f058b4d5e2ba7eb969a60e75610743c70b5e4c`，仍失能、零力矩。用户托回水平并小幅上下操作后反馈移动时仍抖，最终只读确认失能。`pitch-moving-trace-01.jsonl` SHA-256 为 `9646f33dec14a6f51ea096b88412dbe5185921ddec2060793fa3f8e4e46ace2a`，虽然有 192 个连续 2 ms 控制拍，但目标全程固定在 −1.369°；它取到的是停止移动后的尾段，仍不能用于定位移动抖动。

再次调整诊断触发而不改控制参数：滑模目标速度达到 0.02 rad/s 后记住首次移动时刻；目标速度降回阈值以下 50 ms，或移动已持续 1 秒，就冻结最近 192 拍。用户若更早失能仍冻结最后一段。`python tools/workflow/verify.py --host` 为 941/941，ARM 构建通过，DTCM 52.20%、普通 RAM 90.17%、Flash 37.21%；主机专测覆盖短移动结束和持续移动 1 秒两种自动冻结。`build/MC02-0173-pitch-oscillation/pitch-move-trigger-candidate.elf` 的 SHA-256 为 `41c99c4b2c85f197d47b18f3d3c0869e0a7bf24e74562d24fd55c7813a9334e9`，Build ID `2ed662892252afa7da585e37ca3acfec0a12c401`，Flash 加载仍在参数区之前。此触发避免依赖用户失能动作恰好落在 384 ms 窗口内，现场结果见下段。

该版烧录前只读确认旧身份 `c0f058b4d5e2ba7eb969a60e75610743c70b5e4c`、执行器许可和力矩为 0。`flash-move-trigger.log` 中 OpenOCD 退出码 0、`Verified OK`，额外擦除到 `0x0805ffff`；复位后只读匹配新 Build ID `2ed662892252afa7da585e37ca3acfec0a12c401`，执行器许可与力矩仍为 0。用户再次托平并低幅移动，仍观察到移动中抖动，随后失能。回读 `pitch-move-trigger-01.jsonl` 得 192 个连续 2 ms 控制拍，冻结原因为目标移动结束或持续 1 秒，SHA-256 `babef7f5f810ce9ecb7609cced52bd3e77f6d271ce701a4b2474cdf22140fba3`；图为同目录 `pitch-move-trigger-01.png`。

这段目标从 −19.459° 平滑上行到 1.095°，目标速度中位数 0.928 rad/s；实测角度 −17.480°～4.832°，角速度 −0.485～2.270 rad/s，最大绝对跟踪误差约 5.365°。每拍 IMU 样本年龄为 0 ms，角速度和角度差分相关系数约 0.9998。最终力矩 −0.017～3.600，其中 7 拍到达上限；滑模输出相邻 191 拍中 189 拍达到 30 raw/s 变化率上限。常值配平仍为 1.8；上限附近最终力矩减滑模项低于 1.8 是最终限幅所致，不能误判为配平丢失。此记录直接覆盖了用户报告的移动抖动，支持控制量长期受变化率限制的判断，但不单独证明唯一根因。

下一份单变量试验保留目标速度、变化率限制、重力项与最终力矩上限，仅把 pitch `drive_gain` 从 0.4 降至 0.1，以检查滑模请求是否不再几乎每拍追逐限速边界。`python tools/workflow/verify.py --host` 为 941/941，ARM `commission-integrated-rel` 构建通过；候选 `build/MC02-0173-pitch-oscillation/pitch-gain-01-candidate.elf` 的 SHA-256 为 `d797da176d943b5e980b1377e12a8709ab04740112d83122af0ce6999808e24b`，Build ID `510400db6932dadb08cef9dbfba9100a2b290750`，Flash 加载仍在参数区之前。现场是否可接受仍需用户低幅试验，不能以源码数值替代。

## 增益 0.1 的平稳与跟踪代价

烧录前只读确认 0.4 版身份、失能和零力矩。`flash-gain-01.log` 记录 OpenOCD 退出码 0、`Verified OK`，额外擦除到 `0x0805ffff`；复位后读到上段 Build ID，执行器、pitch 与发射许可均为 0。用户在失能档托回 pitch，短时点动后报告“运动过程中也没有抖动”，并已失能。`read_idle_state.py` 再次只读确认执行器许可、pitch 使能和力矩为 0，随后取得冻结记录 `pitch-gain-01-trace-01.jsonl`，SHA-256 `ee2989c9995a0e8fd419f094e03e073d571dae5e3a2401f1eb1c0af76afe03bd`；图为同目录 `pitch-gain-01-trace-01.png`，SHA-256 `6aec802c43810393ed79ed59e8a10b42ec5c47ecfdf959c4ea58ecf61ff9bd8c`。

记录有 192 个连续 2 ms 控制拍，覆盖 382 ms，冻结原因为目标运动结束。目标由 −9.492° 下降至 −32.149°，实测由 −5.292° 下降至 −14.839°；末端目标比实测低 17.310°。原始角速度为 −0.680～0.054 rad/s，滑模项为 −1.067～−0.384，最终力矩为 0.733～1.416，191 次相邻变化中只有 10 次接近 30 raw/s 上限，IMU 样本年龄均为 0 ms。这支持“该次未抖，但跟随明显落后”的判断。它与 0.4 版记录的目标方向和起点不同，不能把两段误差直接当作同条件下的增益曲线；也不能凭短时点动宣布整车 pitch 已验收。

下一份仅将 `drive_gain` 从 0.1 提到 0.2，其他滑模与重力参数不变。`python tools/workflow/verify.py --host` 为 941/941，ARM `commission-integrated-rel` 构建通过；`pitch-gain-02-candidate.elf` SHA-256 为 `3d5b7e993aa2f972d110ccec0b5df5676f50e0ea49c31fad37998efc829abae2`，Build ID `dacc48b65a180cf8f3c49426af3b96b193f114f1`，Flash 加载到 `0x080476f4` 以下，参数区起点仍为 `0x080c0000`。烧录前只读确认 0.1 版 Build ID、全部执行器许可和力矩为 0；`flash-gain-02.log` 记录 OpenOCD 退出码 0、`Verified OK`，额外擦除到 `0x0805ffff`。复位后只读匹配新 Build ID，执行器、pitch、发射许可和力矩仍为 0。用户的 0.2 版低幅运动结果见下段。

用户随后在失能档托回 pitch，短时低幅移动后报告“有抖动且有点跟不上”，并确认已失能；补充确认两者都在可接受范围内，选择保留 0.2 版。只读复核 Build ID 与前段一致，执行器许可、pitch 使能和力矩均为 0；读取 `pitch-gain-02-trace-01.jsonl` 得 192 个连续 2 ms 控制拍，SHA-256 `e9fb52fba9a97c8197d20ddb7de834beb96765beb315ca193b4b151dc5540c38`，图为同目录 `pitch-gain-02-trace-01.png`，SHA-256 `2ac089366ce1cd789a27caa3cbc042fa94c5eca4e4df765d2bdbbb1d94029fdf`。

记录覆盖目标从 +19.248° 下降至 −1.921° 的 382 ms，IMU 角度由 +19.558° 降至 +5.350°，末端落后约 7.271°。滑模项为 −1.661～−0.667，最终力矩为 0.139～1.133；相邻 191 次变化有 16 次接近 30 raw/s 上限，IMU 样本年龄均为 0 ms。这段记录中角度大体单向变化，未覆盖用户观察到的全部抖动时刻或完整停止后的保持，因此不能用曲线否定其现场观察，也不能把不同方向、起点的 0.1／0.2／0.4 三段直接排成同工况性能曲线。当前板上保留 0.2 版；未再改动重力配平。`python tools/workflow/verify.py --fast` 的 TODO 与文档检查通过，工具测试 221 项中仍有 1 项因缺少已有独立依赖 `tools/referee_sim/referee_sim_app` 而导入失败；最终长时保持、停止和端部未验收。

## 2026-12-18 再次云台联调：首轮记录仍是旧数据

用户转而要求主要检验云台控制性能，重新确认四轮离地、供电限流、发射机构物理断电、无机械干涉且能立即失能。代理只启用 `tools/openocd_running_inspection.cfg` 的不停核、只读 SWD 会话；日志 `build/MC02-0173-pitch-oscillation/gimbal-readonly-preflight.log` SHA-256 为 `b044ddfbe52f3996c63d70ef8cc349ac38f2501deb1f45e517f526b8e0db2913`。动作前匹配 0.2 版 Build ID `dacc48b65a180cf8f3c49426af3b96b193f114f1`，`integrated_functions_diag=0`、运动与发射许可为 0、`pitch_enabled=0`、`pitch_last_torque=0`；原始 `gimbal-preflight-20261218.json` SHA-256 `4d120a3b64372a299a07805c20e88a02696a8a8273e5a920728c678698c1fb61`。

用户自行完成一次低幅 pitch 点动并回复已失能。动作后只读状态仍匹配同一 Build ID，执行器、运动、发射许可和 pitch 力矩为 0；`gimbal-postaction-20261218.json` SHA-256 为 `aed864eb0e5ec569b5ac7c958635937bb95ad9a37ef82b6bf3bbb0126bad45a0`。随后读得 `gimbal-control-pitch-01.jsonl`，其 SHA-256 与既有 `pitch-gain-02-trace-01.jsonl` 完全相同：`e9fb52fba9a97c8197d20ddb7de834beb96765beb315ca193b4b151dc5540c38`。代码确认记录冻结后不再覆盖，只有 `GimbalPitchInit` 会清空；故这不是本次动作的新波形，不能重复绘图或据此评价本次点动。此轮 OpenOCD 已关闭；后续在失能状态下复位主控并核对零许可，重新采集结果见下节。

## 2026-12-18 复位后的新 pitch 记录

用户在失能状态下复位主控。第一次复核时 `uwTick` 仍持续增长、冻结环仍保存旧数据，因此没有将当时的操作当作已复位；随后重新复核得到 `uwTick=36888 ms`、记录数 0，Build ID 仍为 0.2 版 `dacc48b65a180cf8f3c49426af3b96b193f114f1`，执行器与发射许可、pitch 力矩均为 0。只读 OpenOCD 会话日志在 `build/MC02-0173-pitch-oscillation/gimbal-readonly-reset-recheck.log`。

用户完成一次低幅 pitch 上下动作并切回失能。动作后 `gimbal-post-newaction.json` 记录 `uwTick=98433 ms`、运动与发射许可为 0、`pitch_enabled=0`、力矩为 0，Build ID 未变。新读取的 `gimbal-control-pitch-02.jsonl` SHA-256 为 `9188b586e2f5f9d86a7577a31c4c246016482e43304fa8bf188df169b47eb242`，与旧记录不同；192 拍每拍 2 ms，共覆盖 382 ms，冻结原因为目标移动结束。图见[本次 pitch 波形](gimbal-control-pitch-02.png)，PNG SHA-256 为 `38de60557f7127a382a676576a2320433ed4e349f53b427be1bfaebbb0926b89`。

这段目标从 −21.087° 上行到 −6.834°，IMU 实测从 −19.594° 到 −9.398°；末端目标领先实测约 2.564°，全段最大绝对误差约 2.592°。最终力矩参考在 0.826～2.238，未达到 ±3.6 上限；其与滑模项之差逐拍约为 1.8，表明常值配平仍存在。191 次相邻滑模输出变化中，37 次接近配置的 30 raw/s 变化率上限；记录中的 IMU 样本年龄均为 0 ms。该短段角度曲线没有出现大幅往返，但不覆盖整段动作和长时间保持，不能凭它宣称抖动消失。用户现场反馈“轻微抖动或稍慢，但可接受”，所以保留 0.2 版，不继续改增益或重力项。大／小 yaw 没有本次控制拍内移动波形；pitch 长时保持、停止后响应和端部仍需另行验收。只读 OpenOCD 会话现已关闭。

本次仅整理实测证据，没有修改或重新烧录固件。`python tools/workflow/verify.py --fast` 的 TODO 与文档链接检查通过；工具测试 221 项中仍有 1 项因缺少独立依赖 `referee_sim_app` 而导入失败。
