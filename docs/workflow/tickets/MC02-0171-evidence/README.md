# MC02-0171 软件验证记录

基线：固件交付分支 `c3e108cb`；上位机 ROI `e67c4d28`。上位机源码未修改，原工作区未覆盖。产物来自独立 `feat/restar-roi-autoaim` 工作树。基线 `commissioning_integrated_cmd.c` 的 SHA256 为 `6E21B67318E731C094A5FDCC2CDB9E708D5A6705D546A5DF0CAF966C89B6953C`；新文件为 `B699EB51D53AF82EE312E597F6E5B930AF9C3625D06B1AAE76650522AFF1763C`。

## 已执行

- `cmake --preset commission-integrated-aim-rel`：配置成功。
- `cmake --build --preset commission-integrated-aim-rel -j4`：ARM ELF 链接成功，FLASH 296204 B、RAM 119120 B；这是软件构建记录，不是板上时限结论。
- `cmake -S tests/host -B build/wsl/host-autoaim -G Ninja -DCMAKE_BUILD_TYPE=Debug`：配置成功。
- `cmake --build build/wsl/host-autoaim --target commissioning_integrated_aim_test -j4` 与 `ctest --test-dir build/wsl/host-autoaim -R production_integrated_vision_priority --output-on-failure`：1/1 通过。覆盖免手势 READY、mode 1/2/0、超限 pitch 拒绝、超时回遥控、无线失联／重连。
- `cmake --build build/wsl/host-autoaim --target integrated_aim_shooter_test -j4` 与对应 `ctest -R production_integrated_vision_shooter`：1/1 通过。使用生产发射入口核对双轮 100 ms 就绪、−6 rad/s、mode 1 停拨弹及视觉过期时整组停止。
- 原人工整车 `commission-integrated-rel` 重新配置和 ARM 链接成功。
- 首次 `verify.py --fast` 在工具测试因独立 `referee_sim_app` 缺失而退出 1；将已有独立仓库以本地软链接接入后重跑，TODO、文档和工具检查通过，工具测试 221 项中 4 项跳过。
- 首次 `verify.py --host` 在新测试的格式编译标志检查失败，补齐 `-Wformat` 系列标志后重跑通过；Debug、Release 各 942/942 项通过。修改测试用例后又单独执行两项自瞄回归，2/2 通过。

首次已烧录的 ELF SHA256 为 `91E8E2BDF493BE5F51C99921B42A84CDD983C2A88AF7DD1ABA86C7BDA5DAC126`；同路径现已由 USB 修正版构建覆盖，不能再把旧 SHA 当作当前文件摘要。回退时可使用本次整片备份恢复烧录前的板上内容；恢复前仍须备份届时的参数，避免覆盖后来修改的值。也可选择原 `commission-integrated-rel` 预设重新构建；本次自瞄修改位于独立工作树，不覆盖原人工整车分支。

## 2026-12-05 DAP 状态与单独烧录

用户确认板卡为裸板，执行器供电物理断开。Windows 识别 Horco CMSIS-DAP v2（VID:PID `FAED:4870`）；自动探针扫描误报为 J-Link，实际操作始终显式使用 `interface/cmsis-dap.cfg`。第一次只读连接返回 `CMSIS-DAP command CMD_INFO failed`，没有读到 MCU，也没有烧录；用户重插后，同一只读配置连接成功。烧录前，匹配原版 ELF 的探针记录确认运行固件 Build ID 为 `ad10dbedf51b490988e8aee4c71d8576c47defea`、`init_stage=5`、`init_failed=0`，USB 为 ready、发送超时和恢复尝试均为 0。隔离观察固件不含遥控字段，`--rc` 报缺少符号，因此没有把该次输出解释为遥控状态。

烧录前按 100 kHz、64 KiB 分块读取 `0x08000000` 起 1 MiB。第 10 块途中 DAP 报 `cannot read IDR`，只得到 8 KiB；保留 `flash-09.partial.bin`，没有拿它拼接备份，也没有烧录。用户再次检查并重插探针后，重新读取该块和后六块。最终 16 块均为 65536 字节，合并整片 SHA256 为 `d59292182be2ba336048fc42417923f9a30f1353cc0bca70fe025aa2bcf38308`；其中 `0x080C0000` 起 256 KiB 参数区 SHA256 为 `413f4da1afa9483a6bf156cb7124f05276927eb843ce5d040c85725257120de4`，与上次板上记录相同。原始文件在 `build/MC02-0171-hil/flash-before/`，合并文件为 `flash-before.bin` 和 `parameters-before.bin`。

确认 ELF Build ID 为 `48503ee60cd8ace03fb028f4fdb0bb427e7ffdae`、配置为 `commissioning/integrated_aim/usb/sp`，程序及初始化数据的 FLASH 装载范围到 `0x0804850c`，未触及参数区。使用 `openocd -f interface/cmsis-dap.cfg -f target/stm32h7x.cfg -c 'adapter speed 100' -c 'init' -c 'program build/wsl/commission-integrated-aim-rel/Basic_Framework_MC02_commissioning_integrated_aim.elf verify reset' -c 'shutdown'`，退出码 0，日志明确显示 `Programming Finished`、`Verified OK`、`Resetting Target`。擦除补齐范围止于 `0x0805ffff`，仍不涉及参数区。完整输出见 `build/MC02-0171-hil/flash-aim.log`。

烧录后，用只读 DAP 与新 ELF 匹配，Build ID 为 `48503ee60cd8ace03fb028f4fdb0bb427e7ffdae`；`init_stage=5`、`init_failed=0`，两次读取 tick 增长。遥控没有接入：`online=0`、`enable_requested=0`、`estop_latched=1`、`fault_flags=1`（RC offline）、`safety_state=6`；视觉接收与发送计数均为 0，IWDG 复位标志为 0。参数区重新读取四个 64 KiB 块，烧录前后 262144 字节逐字节相同，SHA256 均为 `413f4da1afa9483a6bf156cb7124f05276927eb843ce5d040c85725257120de4`。对应日志见 `build/MC02-0171-hil/` 下的 `init-final-complete.log`、`rc-final-complete.log`、`vision-final-complete.log` 和 `parameters-after.log`。

收尾时主机只枚举 DAP 的 COM9，未枚举 STM32 USB CDC；本轮未打开业务串口、未发送任何 SP 帧，故 DTR、下行接收和上行回包尚未板上验证。全部 OpenOCD 进程已退出；没有使执行器动作。

记录上述结果后重新执行 `python3 tools/workflow/verify.py --fast`，TODO、文档链接与工具检查通过；工具测试 221 项中 4 项跳过。原始输出见 `build/MC02-0171-hil/verify-fast-after.log`。

## USB CDC 未枚举的定位与软件修正

用户接上主控 USB-C 数据线后，主机仍只看到 DAP COM9，没有 STM32 的 VID:PID `0483:5740`。这是可重复的枚举失败，不把 USB-C 供电成功当作 USB 数据通路已工作。查看首版 ELF 的符号发现 `VisionInit` 和 `USBTransportInit` 在，却没有 `MX_USB_DEVICE_Init`、`USBTransportProcess`、`USBTransportProcessRx`、`USBPortStart` 或 `usb_observation`。源码中自瞄整车复用了 `MC02_PROFILE_COMMISSIONING_CHASSIS`，而 `Core/Src/freertos.c` 和 `modules/motor/motor_task.c` 把该标记视为“纯底盘、不运行 USB”；因此 USB 生命周期任务根本没有启动，主机无法枚举。

只对 `MC02_PROFILE_COMMISSIONING_INTEGRATED_AIM` 放开 USB 初始化、周期推进、接收派发和健康显示；纯底盘与原人工整车保持原条件。扩展 `check_firmware_profile.py`：自瞄固件若缺少 USB 启动、接收或视觉目标入口就失败。修正后 ELF 链接出上述 USB 函数和 `usb_observation`，ARM 构建成功，FLASH 302904 B、RAM 124656 B。新 ELF Build ID 为 `c372858978a3e3d2acde7d29283c841253d70c7c`，SHA256 为 `6B25358A15E8C99E0B9DB1D067742160345F627A019583F4B3514BBBA795E403`。原始构建日志为 `build/MC02-0171-usb-fix-build-final.log`。符号检查（不带 `--build-dir`）和 `test_integrated_firmware_profile.py` 的四项测试通过；带 `--build-dir` 的源码清单检查在原人工整车基线也报“缺少 portable framework source”，故未将它记为本次修正通过。

用户已确认继续在裸板、执行器断电条件下重新备份和烧录修正版，后续只发送 mode 0。软件回归：`python3 tools/workflow/verify.py --host` 941/941 通过；`--fast` 222 项中跳过 4 项，其余通过。首次 `--fast` 因本工作树未接入已有独立 `referee_sim` 仓库而报模块缺失；临时软链接到原仓后重跑通过，软链接已移除。更新证据和教学文档后又重跑一次，仍通过。原始日志在 `build/MC02-0171-usb-fix-host.log` 与 `build/MC02-0171-usb-fix-fast-final.log`。

## 2026-12-05 修正版烧录与 mode 0 通信

烧录前再次以 100 kHz、16 个 64 KiB 块只读备份在板固件；16 块长度均为 65536 字节，合并的 1 MiB Flash SHA256 为 `B1B270D72C5F2F7A7F0B31CE0AFF8853A6506764BF77864FBB985412D2226AE0`。其中参数区 SHA256 为 `413F4DA1AFA9483A6BF156CB7124F05276927EB843CE5D040C85725257120DE4`。文件及原始日志在 `build/MC02-0171-usb-reflash/`。随后使用 `openocd -f interface/cmsis-dap.cfg -f target/stm32h7x.cfg -c 'adapter speed 100' -c 'init' -c 'program build/wsl/commission-integrated-aim-rel/Basic_Framework_MC02_commissioning_integrated_aim.elf verify reset' -c 'shutdown'`，退出码 0，日志显示 `Programming Finished`、`Verified OK`、`Resetting Target`；补齐擦除到 `0x0805ffff`，未触及 `0x080C0000` 参数区。烧录后重读四块参数区，逐字节等于烧录前，SHA256 不变。

主机此前只列出 DAP COM9；修正版启动后新增 `STMicroelectronics Virtual COM Port (COM14)`，VID:PID `0483:5740`。只读 DAP 快照匹配新 ELF Build ID `c372858978a3e3d2acde7d29283c841253d70c7c`，`init_stage=5`、`init_failed=0`、tick 增长，USB `phase=ready`。此时遥控已在线，快照为 `online=1`、`fault_flags=0`、`estop_latched=0`、`safety_state=1`；与上一轮遥控离线状态不同，但执行器仍按用户确认物理断电。

第一次调用 `tools/protocol_observer_serial.py --port COM14 --count 10` 在第一份有效回包处主动报“回包非空闲 mode=0”，退出码 1；没有继续发送。复核协议发现它是隔离诊断版工具，误把上行状态 `mode` 当作下行命令回显。`ins_task.c` 在 READY 时填上行 `mode=1`，并不表示 MCU 收到了 mode 1 下行。于是用只调用 `neutral_frame()` 的有限串口测试重新发送 10 份固定 29 字节 `5350000000000000000000000000000000000000000000000000009971`，每份下行 mode 均为 0；收到 102 份 43 字节 SP 上行，CRC 错误 0、状态 mode 均为 1，退出码 0。串口原始摘要在 `mode0-safe-test.log`。DAP 随后读到 `vision_rx_count` 由 1 增至 11、`vision_crc_error_count=0`、`vision_tx_count=105`；USB `rx_blocks=11`、`rx_dispatched=11`、`tx_completed=105`、`timeouts=0`、`tx_errors=0`。一次 USB 记录读取碰到发布序号变化，探针脚本退出 2；下一次重读取到稳定记录，未把瞬时竞争当作硬件故障。所有自启 OpenOCD 进程均已停止。

## 2026-12-05 mode 1/2 空仓试验准备

用户确认现场已改为空仓、限流、云台活动范围无障碍且有人能立即断电；云台、双摩擦轮和拨弹电机接电，底盘轮电机断电。最初 DAP 读到遥控开关左 3、右 2，会请求底盘运动；现场人员改为双下后，复读两次均为左 2、右 2。此时 `online=1`、`fault_flags=0`、`estop_latched=0`、`safety_state=1`，启动完成且 tick 增长，USB `phase=ready`。只读记录在 `build/MC02-0171-mode12/`；本阶段未烧录新固件。

在已有主机测试构建中单独运行 `production_integrated_vision_priority` 和 `production_integrated_vision_shooter`，2/2 通过，日志为 `build/MC02-0171-mode12-host.log`。增加由现场人员手动运行的短时入口 `tools/integrated_aim_operator_trial.py`，不用上位机仓库的固定 1 rad 目标。入口先用 mode 0 等 READY，再用上行当前 yaw、pitch 作为目标；限制 0.5～5 秒，前馈为零，当前 pitch 超过 ±25°、READY 丢失、状态超时或姿态偏离超过 3° 时停止，并尝试重复发 mode 0。脚本编解码和停机帧的离线测试 3/3 通过；更新文档后重跑 `verify.py --fast`，225 项工具测试中跳过 4 项，其余通过，日志为 `build/MC02-0171-mode12-fast-final.log`。代理未运行实物串口试验，mode 1/2 的运动和反馈仍待现场人员执行与探针采集。

## 2026-12-05 首次人工 mode 1 试验未接管

首次操作命令在主仓库目录执行，`Tee-Object` 因日志目录不存在而报 `DirectoryNotFoundException`；随后 DAP 只读检查 `vision_rx_count=11`，未见新帧。改为独立工作树目录后，现场人员执行了两次 mode 1 短时试验，报告云台和摩擦轮均未动。脚本两次都在发送阶段报 `READY 已撤销`，尝试发送 mode 0 后退出；原始输出在 `build/MC02-0171-mode12/operator-mode1.log`（第二次覆盖了第一次）。探针采集的 `vision_rx_count` 最终到 208，CRC 错误保持 0；5 Hz 采样中 `integrated_vision_mode_diag` 只见 0 和 1，摩擦轮与拨弹参考均为 0。采样分辨率不足以证明从未短暂进入 mode 1，但没有持续接管或电机目标的证据。探针原始记录为 `live-diag-retry.jsonl`，采集尾部因 OpenOCD 读取失败提前结束；不能把缺失时段写成完整覆盖。

失败后用 DAP 只读 `send_data`，解码到 pitch `0.679 rad`（约 38.9°），高于固件配置的最大允许值 35°；这可能使视觉 mode 1 被拒绝。但该值取得于试验后，旧脚本没有打印启动时的姿态，尚不能确认两次发送时也是同一角度。为避免再次盲试，人工入口现支持 `--mode 0` 只读预检并打印起始状态，失败时也会打印已发送帧数和最后上行状态；离线测试确认 mode 0 预检全程只生成 mode 0 帧。更新后 `verify.py --fast` 的 226 项工具测试中跳过 4 项，其余通过，日志为 `build/MC02-0171-mode12-preflight-fast.log`。mode 1 不重复，mode 2 尚未发送。

## 未完成

尚未单独测 MCU 任务周期、云台角度符号或空仓动作；也未验证视觉超时回退及遥控掉线的板上行为。CDC 枚举和旧版 mode 0 收发通过，不代表新版云台运动通过；后续试验状态见下节。

## 2026-12-06 下止点回中位与新 mode 语义

现场人员第三次运行旧 mode 1 脚本时，预检上行 `yaw=-2.383134365 rad`、`pitch=-0.013420740 rad`、状态帧 82、CRC 错误 0；发送 1 帧 mode 1 后最后状态 mode 0，脚本报 `RuntimeError: READY 已撤销`，现场报告机构仍未动。旧映像的 DAP 只读样本连续 20 次为 `feedback_valid_functions=5`，即底盘和发射有效而云台位缺失；`gimbal_pose_sequence=0`。因此第三次失败不能归因于发送瞬间 pitch 超出限位；云台反馈位为何缺失仍待定位，不能通过放宽安全许可掩盖。

用户将目标改为：机械下止点约 −38°，使能后无论遥控或 USB 都先以最高 20°/s 回到物理 0°；mode 0 已使能并跟踪云台，mode 1 再开 6000 rpm 摩擦轮，mode 2 再以正向 6 rad/s 送料。源码将 mode 0 纳入视觉目标检查和云台许可，允许接管时的下止点角输入但保留正常 −35° 软件下限；共享三轴云台任务从实测位置起步，到 0°±1° 才响应外部目标。抬升目标和闭环速度请求均限制为 20°/s。`robot_control_feedback_runtime.c` 增加三个只读变量，以便下一次上板区分反馈汇总与最终复核的失效阶段。旧人工脚本依赖 mode 0 卸力，入口现已停用；新版不再把 mode 0 作为无动作测试或停机帧。

本轮只做本机验证。定向主机命令 `cmake --build build/wsl/host-autoaim --target commissioning_integrated_aim_test gimbal_three_axis_test gimbal_pitch_test -j4` 与 `ctest --test-dir build/wsl/host-autoaim -R "production_integrated_vision_priority|production_gimbal_three_axis$|production_gimbal_pitch_loop" --output-on-failure` 均退出 0，3/3 通过；额外 `python -m unittest tests.tools.test_integrated_aim_operator_trial -v` 退出 0，4/4 通过。ARM 命令 `cmake --build --preset commission-integrated-aim-rel -j4` 退出 0，原始日志 `build/MC02-0171-ramp-firmware.log`。首次 `verify.py --fast` 因本工作树缺少未跟踪的 `tools/referee_sim` 链接，工具测试报 `ModuleNotFoundError: referee_sim_app`；临时建立指向已有本机工具的链接并重跑后，226 项中跳过 4 项、其余通过，链接已移除，原始日志 `build/MC02-0171-ramp-fast.log`。`verify.py --host` 941/941 通过，日志 `build/MC02-0171-ramp-host.log`。新版尚未烧录、未发送新 mode 0/1/2 帧，也未证明云台反馈许可、机械速度或机构动作符合目标。

首次 `verify.py --firmware` 在 `bench-debug` 的源码清单检查报 `selected-source report is missing a portable framework source`，原因是检查脚本把只在观察构建选入的 `vision_protocol_observer.c` 误列为所有固件必选；已将其移到可选清单。重跑 `verify.py --firmware --presets bench-debug` 退出 0，日志 `build/MC02-0171-ramp-bench-check.log`。该验证入口没有自瞄整车预设，所以另用 `cmake --build --preset commission-integrated-aim-rel -j4` 和 `check_firmware_profile.py` 对自瞄 ELF 单独核对，两项均退出 0，日志 `build/MC02-0171-ramp-aim-final.log`。新 ELF 的 SHA256 为 `4431526853c71dc843f445f9811a8f52fb469c1678c26f259824998586d6f6dc`；它是待现场验证的产物，不是板上现有映像。

文档和检查脚本更新后重跑 `verify.py --fast`，226 项工具测试中跳过 4 项、其余通过，日志 `build/MC02-0171-ramp-fast-final.log`。最终定向三项主机回归 3/3 通过，日志 `build/MC02-0171-ramp-targeted-final.log`；随后增加停机后重新抬升的断言，单独运行 `gimbal_three_axis_test` 退出 0。新固件仍未上板。

## 2026-12-06 新版烧录与只读调试

用户确认现场空仓、云台活动范围无障碍、供电限流且有人可立即断电；云台、摩擦轮和拨弹接电，底盘断电，上位机关闭，遥控在线并保持双下。先用 `openocd -f tools/openocd_running_inspection.cfg` 只读连接成功，再以 100 kHz 分 16 块读取 `0x08000000` 起整片 1 MiB Flash，每块均为 65536 字节。备份在 `build/MC02-0171-ramp-flash/flash-before.bin`，SHA256 `60deac7a7cfaa6883a146f229095591b04ae7cafa4cae3b6229bfe8c55d96b31`；原片包含旧 Build ID `c372858978a3e3d2acde7d29283c841253d70c7c`。烧录前参数区 SHA256 为 `413f4da1afa9483a6bf156cb7124f05276927eb843ce5d040c85725257120de4`，与此前记录相同。所有分块与原始日志保存在 `build/MC02-0171-ramp-flash/flash-before/`。

通用 `openocd_flasher.py` 首次调用因本机安装版本不识别 `--no-save-profile` 而退出 2，未烧录。随后使用已验证的 CMSIS-DAP + STM32H7 配置执行 `openocd ... -c "init; program <ELF> verify reset; shutdown"`，退出 0，日志明确记录 `Programming Finished`、`Verified OK` 和复位，见 `build/MC02-0171-ramp-flash/flash-new.log`。新 ELF SHA256 为 `4431526853c71dc843f445f9811a8f52fb469c1678c26f259824998586d6f6dc`，板上 GNU Build ID 为 `9005500644c60a7cf302847c535977f33fe203d6`。复位后重读参数区四块，与烧录前 262144 字节逐字节一致，SHA256 未变；原始文件在 `build/MC02-0171-ramp-flash/parameters-after/`。

只读 DAP 的 `--init` 两次采样为 `init_stage=5`、`init_failed=0`、tick 增长；`--rc` 为在线、双下、无故障、无急停、READY。刚启动时 `gimbal_feedback_collect_diag=5`、`gimbal_feedback_pose_age_diag=UINT32_MAX`，云台反馈话题尚未发布；小 yaw 实例已登记在 CAN2，接收 ID `0x20A`，但电机反馈时间戳为 0。CAN2 的总接收帧数增长，不能据此认为该 ID 的反馈已到。现场人员核对电源、接线和 ID 6 后报告均正确；之后 DAP 观察到小 yaw 时间戳开始增长，云台话题持续发布，连续 12 次采样反馈位均为 7、最终复核位均为 7。不能确定最初缺样的具体原因，仍需在动作试验中持续观察。原始记录为 `postflash-state-*.log`、`gimbal-motors-readonly.log`、`can-readonly-*.log`、`mini-rx-*.log`、`feedback-stability-*.log`。

USB 初次读到 `waiting-configuration` 且主机无 STM32 COM 口；现场重插 USB-C 数据线后，Windows 枚举 `VID_0483&PID_5740` 为 COM14。截止本节，未向新固件发送任何 SP 控制帧、未启动云台或发射机构动作。新建 `tools/integrated_aim_ramp_trial.py` 作为现场人员手动运行的限时 mode 0 入口；它先只读预检，再只发送当前 yaw、0° pitch 目标，结束时停止发送而不重复发 mode 0。离线测试 3/3 通过，现场结果仍待执行。

新入口加入后运行 `python3 tools/workflow/verify.py --fast`，229 项工具测试中跳过 4 项、其余通过，原始日志 `build/MC02-0171-ramp-hil-fast.log`。本轮仅新增主机脚本和文档，已烧录 ELF 未改动。
