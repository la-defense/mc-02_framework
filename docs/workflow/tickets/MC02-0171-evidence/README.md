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

## 2026-12-06 首次 mode 0 抬升及 40°/s 软件调整

现场人员手动运行 `python .\tools\integrated_aim_ramp_trial.py --port COM14 --seconds 3 --empty-bench-confirmed --mode0-moves-gimbal`。终端结果：`sent_mode=0`、`sent_frames=116`、`status_frames=601`、`crc_errors=0`、`pitch_change_deg=38.98503077803666`；起始 pitch 为 `0.6854214072227478 rad`，结束为 `0.005004261154681444 rad`。现场反馈：云台确实抬升，停发后又掉下去，无异响，但不够平滑且偏慢。上行 `mode=1` 是 READY 状态，不是下行 mode 1 回显。

同步 DAP 只读采样保存在 `build/MC02-0171-ramp-flash/ramp-live.jsonl`：68 组记录中，41 组处于视觉云台许可有效期；云台反馈位均为 7，回中位目标从 −38.1495° 到 0°，首次采到完成约在开始后 2.668 秒。约 13 Hz 样本间隔估算的实际抬升角速度中位数为 14.38°/s、最大 19.08°/s，不代表样本间的瞬时峰值。停发后视觉期限届满，功能许可变为 0，pitch 回到约 `0.685 rad`，与当前双下遥控档位不保持云台一致。不能把停发后的回落解释为 mode 0 跟踪故障。

根据现场要求把 `gimbal.c` 回中位目标上限从 20 改为 40°/s，并按 80°/s² 加速及接近 0° 减速；`gimbal_pitch.c` 回中位速度环目标上限同步改为 40°/s。原 20°/s ELF 已另存为 `build/MC02-0171-ramp-flash/firmware-20dps-verified.elf`，SHA256 `4431526853c71dc843f445f9811a8f52fb469c1678c26f259824998586d6f6dc`，供回退；修改未覆盖此前的整片 Flash 与参数备份。主机单项回归 `production_gimbal_pitch_loop`、`production_gimbal_three_axis` 及其四种启动场景、`production_gimbal_three_axis_smc_selection` 共 7/7 通过。初版 40°/s ARM ELF 构建成功，SHA256 `0b3855d7644873f5953aaba08a4d43cb6543a00af6dba98664bb8097d0b3f3b9`，固件画像检查通过；此处是当时的软件结果，后续烧录与试验见下节。原始构建输出在 `build/MC02-0171-ramp-flash/build-40dps.log`。

## 2026-12-06 初版 40°/s 烧录与早停

用户再次确认空仓、限流、云台行程无障碍、底盘断电、遥控双下、上位机关闭且有人可断电。烧录前以 100 kHz、16 个 64 KiB 块完整读取 1 MiB Flash，所有块均为 65536 字节；合并 SHA256 `e431f4c4a4f7446638f7d4084314c675c4ea675c6984826202b1f8d274cb6869`。备份内 GNU Build ID 为旧版 `9005500644c60a7cf302847c535977f33fe203d6`，与保存的 20°/s ELF 相符。参数区 SHA256 `413f4da1afa9483a6bf156cb7124f05276927eb843ce5d040c85725257120de4`。首次备份命令把 Windows 反斜杠路径交给 OpenOCD，报无法打开目标文件、退出 1、该块为 0 字节；改用正斜杠后重读成功，没有把失败块当成有效备份。原始记录位于 `build/MC02-0171-ramp-40dps/flash-before/`。

使用已核对 SHA256 的 `firmware-40dps-built.elf` 执行 CMSIS-DAP `program ... verify reset`，OpenOCD 退出 0，日志显示 `Programming Finished`、`Verified OK`、`Resetting Target`；新板上 Build ID `c46c8fac4f1104a6d8336f3859bcb071be9159bf`。只读探针看到 `init_stage=5`、`init_failed=0`、tick 增长、遥控在线双下、`fault_flags=0`、ESTOP 未锁存、READY；云台反馈功能位为 7。COM14 仍枚举。烧录后重读四个参数块并逐字节比较，262144 字节完全一致，SHA256 不变。日志见 `build/MC02-0171-ramp-40dps/flash-40dps.log`、`postflash-*.log`、`observations/`、`parameters-after/`。

现场人员首次运行新版 3 秒 mode 0 命令，脚本报 `RuntimeError: READY 已撤销；停止发送`，现场确认云台完全未动且无异响。同步 DAP 只读捕获 61 组记录，`vision_rx_count` 只到 2；首组 `integrated_vision_mode_diag=1`（已选 mode 0），但功能许可为 0、pitch 力矩为 0，角度维持在约 `0.679 rad`，之后视觉帧过期。探针得到的反馈位仍为 7；事后遥控仍在线双下、无故障、READY。该采样约 12 Hz，不能覆盖最初的毫秒级状态变化，因此不能据此断言是哪项最终复核失败。原始帧计数、轨迹和终端报错分别在 `ramp-live.jsonl`、`trial-sampler.stdout.log` 与用户终端输出；本轮没有完成 40°/s 运动验收，mode 1/2 仍未试。

源码检查发现 `CommissioningIntegratedCmdTask()` 在最终无线／视觉／姿态复核或发布失败时，一律调用 `DisableAll(1u)`，会清掉 READY 资格；真实无线帧或姿态话题在任务执行期间更新也会进入这条路径。此机制可以解释短暂 READY 撤销，但尚无毫秒级失败原因记录，不能把它定为此次唯一根因。改动后，自瞄版在最终失败时撤销底盘、云台、发射目标，向安全管理提交全功能禁止输入，保持无线仍在线时的 READY 资格，并增加 `integrated_commit_park_count_diag` 供 DAP 计数；若连全禁止输入也不能提交，仍按原路径失能。人工整车版不变。对应主机测试把最终无线复核置为失败，核对目标清除、许可为 0、READY 资格保留，新一拍可恢复。修正 ELF SHA256 `c752f02fec94c948138060467aa9b4d5315d94e5d2210dfaf4a970d119994c82`、Build ID `77f1473298cd5881db8e057815026414c30e0dd2`；本节记录的软件检查与随后烧录结果分开，见下节。

## 2026-12-06 READY 早停修正版烧录

用户确认现场条件仍满足空仓、限流、无障碍、有人可断电，底盘断电、遥控双下，试验脚本与上位机均已关闭，并允许重新烧录。此前初版 40°/s ELF 已保存在 `build/MC02-0171-ramp-40dps/firmware-40dps-built.elf`，SHA256 `0b3855d7644873f5953aaba08a4d43cb6543a00af6dba98664bb8097d0b3f3b9`。本次烧录前再次以 16 个 64 KiB 块读取整片 Flash，全部长度正确，合并 SHA256 `1c5b68269d1c01e8c710dffc0c45e80a53d6c64fe174cee22aeb21b98e8bdb1b`，其 Build ID 与初版 40°/s ELF 的 `c46c8fac4f1104a6d8336f3859bcb071be9159bf` 相符。参数区 SHA256 仍为 `413f4da1afa9483a6bf156cb7124f05276927eb843ce5d040c85725257120de4`。备份文件在 `build/MC02-0171-ramp-retry/flash-before.bin` 和 `parameters-before.bin`。

对 SHA256 已核对的 `firmware-40dps-retry-fix.elf` 运行 `openocd -f interface/cmsis-dap.cfg -f build/MC02-0171-ramp-flash/openocd_target.cfg -c "init; program <绝对 ELF 路径> verify reset; shutdown"`，退出 0，日志显示烧录、验证与复位完成，见 `build/MC02-0171-ramp-retry/flash-retry-fix.log`。烧录后四个参数块均读满，合并 262144 字节与烧录前逐字节一致。新 ELF Build ID `77f1473298cd5881db8e057815026414c30e0dd2` 由只读探针核对；`init_stage=5`、`init_failed=0`、tick 增长，遥控在线、双下、故障 0、ESTOP 未锁存、READY；云台反馈汇总与最终位均为 7，`integrated_commit_park_count_diag=0`，视觉接收计数为 0。COM14 仍枚举。原始快照在 `build/MC02-0171-ramp-retry/postflash-*.log` 与 `observations/`。修正版单项主机测试、固件画像检查通过；`verify.py --host` 的 Debug 和 Release 各 941/941 通过，`--fast` 的 229 项工具测试跳过 4 项、其余通过。现场 mode 0 复测尚待人员手动执行，其结果不能由这些软件检查代替。

现场人员随后仅运行一次 3 秒 mode 0：终端输出 `sent_frames=107`、`status_frames=604`、`crc_errors=0`、`pitch_change_deg=0.02316800166468325`，报告没有使能也没有动作。DAP 同步 55 组只读记录中，32 组仍选中视觉 mode 0，云台反馈汇总及最终位全为 7，READY 诊断全为 1，但功能许可和 pitch 力矩全为 0，回中位目标始终为 0；`integrated_commit_park_count_diag` 从 85 增至 1513，约每个 2 ms 命令周期都撤销目标。原始轨迹在 `build/MC02-0171-ramp-retry/ramp-live.jsonl`，SHA256 `3271933171edba21cb006a40e806fd2873e33adbeeabbb0d487e730eece49fed`。因此上次保留 READY 的修正只避免了脚本早停，并没有恢复云台许可，仍不能验收 40°/s 抬升；现场已暂停重试，mode 1/2 未执行。

为区分失败环节，再增加只读 `integrated_precommit_functions_diag` 和 `integrated_commit_last_failure_diag`：后者记录 1 无线快照变化、2 手动运动复核、3～10 视觉帧／姿态／期限／许可／发布等步骤、11 其他末段失败。每一步仍保持原先的“失败即不发布”行为，且延续本拍全部停目标的退让路径；没有放宽遥控失联、故障或电机反馈限制。针对最终无线复核和云台许可不足的主机回归已通过，ARM 构建及固件画像检查通过。诊断 ELF `build/MC02-0171-ramp-retry/firmware-40dps-reason-diag.elf` SHA256 为 `4e589a267696a085e28d44b4ecaf917570c16314f5f4242146b8c8cbeb044de9`、Build ID `85a067a0c6481fd6fe2d14624f2e51184bb35401`。此处仅记录软件检查；尚未烧录该诊断 ELF。

用户再次确认空仓、限流、无障碍、有人可断电，底盘断电、遥控双下、COM14 程序关闭，并允许诊断版烧录及一次 mode 0 复测。烧录前按 100 kHz 完整读取 16 个 64 KiB 块，合并 1 MiB Flash SHA256 `90a720eb07c2e277394c5f2d87c7a0303dd697909c9c16e7aea5f2d43e28233d`；其 Build ID 是修正版 `77f1473298cd5881db8e057815026414c30e0dd2`。参数区 SHA256 仍为 `413f4da1afa9483a6bf156cb7124f05276927eb843ce5d040c85725257120de4`，备份在 `build/MC02-0171-ramp-reason-diag/flash-before.bin`。对诊断 ELF 执行 `program ... verify reset`，OpenOCD 退出 0，日志显示烧录、验证和复位完成；烧录后重读四块参数区，262144 字节与烧录前逐字节相同。新 Build ID `85a067a0c6481fd6fe2d14624f2e51184bb35401` 由只读探针核对；初始化完成、无失败、遥控在线双下、无故障和急停、READY，云台反馈位 7，视觉接收计数及退让计数均为 0。`verify.py --host` 的 Debug、Release 各 941/941 通过，`--fast` 工具测试 229 项中 4 项跳过，其余通过。原始记录在 `build/MC02-0171-ramp-reason-diag/`；诊断版现场动作与失败步骤尚待一次人工 mode 0 试验。

现场人员随后只运行一次 mode 0，终端输出 `sent_frames=106`、`status_frames=599`、`crc_errors=0`、`pitch_change_deg=0.009295887460387354`，云台仍完全未动。DAP 47 组轨迹中，27 组选择了视觉 mode 0，反馈位始终为 7，READY 始终为 1，但本拍初始功能许可、最终功能许可、pitch 力矩均为 0；失败步骤每次为 9（云台许可不足），退让计数由 108 增至 1515。原始轨迹 SHA256 为 `7d776b2c99a20058555d0d15de7a88ac41734578eb72b861931c04155a4f024a`。停发后的 DAP 只读内存又读到 `control_local_wait=7`；这与安全管理记录局部禁止、等待新来源的路径一致。

检查 `robot_safety.c` 的 `ControlPublishLocked()`：提交全功能禁止会把原本可用的功能记为失去，并设置 `control_local_wait` 和恢复起点。下拍恢复功能请求时，旧遥控帧仍早于起点，许可为 0；若因此又提交全禁止，起点会再次后移，形成每 2 ms 重复退让。修正只针对最终失败步骤 9 且云台本来就无许可的情况：撤销底盘与云台话题、停止发射电机参考，但不再重复提交全功能禁止；其他失败仍执行原退让，遥控失联、故障和反馈过期的禁止不变。真实 `robot_safety_control_test` 验证一次全禁止、解除禁止、等待新无线时间后功能恢复；整车命令测试验证 mode 0 无云台许可及 mode 1 仅有发射许可时都不重复刷新起点。第一份修正 ELF SHA256 `fd8f31c3d0c4405361c02072605bf2a98f32a2589079ccab1606bbeccb2eb38f`、Build ID `7fa16b59b1be798e5e5e278dbf6d5c24f35f5938`，未烧录；随后又将回中位轨迹的减速也限制到 80°/s²，形成最终候选 ELF SHA256 `e92078ae7eae42ede813cb85ed6b3a44d2b621a68656373cc7e6e390526cadf0`、Build ID `fb03090699d9369e01996c59afc8aba877850dfe`。目标速度仍不超过 40°/s，主机五种启动场景测试 5/5 通过，ARM 构建与固件画像检查通过；此处仅软件验证，最终候选仍待烧录和现场复测。

## 2026-12-06 恢复起点修正版烧录

用户确认现场条件保持空仓、限流、无障碍、有人可断电，底盘断电、遥控双下、COM14 程序关闭，并允许备份烧录及一次 mode 0 复测。烧录前完整读取 16 个 64 KiB 块，合并 Flash SHA256 `5d6307a173d945af1ba26cee972a05089a7e124bec4282486977e54d59b2eb7a`；内含诊断版 Build ID `85a067a0c6481fd6fe2d14624f2e51184bb35401`。参数区 SHA256 `413f4da1afa9483a6bf156cb7124f05276927eb843ce5d040c85725257120de4`。完整备份及分块日志在 `build/MC02-0171-ramp-recovery-fix/flash-before.bin` 和 `flash-before/`。

对 SHA256 `e92078ae7eae42ede813cb85ed6b3a44d2b621a68656373cc7e6e390526cadf0` 的 `firmware-final.elf` 执行 `program ... verify reset`，OpenOCD 退出 0，日志显示 `Programming Finished`、`Verified OK` 和复位；补齐擦除止于 `0x0805ffff`，未触及 `0x080c0000` 参数区。烧录后四块参数均读满，合并 262144 字节与烧录前逐字节相同。只读探针核对板上 Build ID `fb03090699d9369e01996c59afc8aba877850dfe`，初始化阶段 5、无失败、遥控在线双下、故障 0、ESTOP 未锁存、READY、反馈功能位 7；视觉接收与退让计数仍为 0。COM14 枚举正常。最新 `verify.py --host` Debug、Release 各 941/941 通过；`--fast` 229 项工具测试中 4 项跳过，其余通过。原始记录在 `build/MC02-0171-ramp-recovery-fix/`。现场 mode 0 结果尚待人工命令与 DAP 采样，不能把本节的烧录验证当成运动验收。

现场人员执行一次 mode 0，终端输出 `sent_frames=114`、`status_frames=602`、`crc_errors=0`、`pitch_change_deg=38.37932872198586`，确认云台抬升，但主观感觉仍不够平顺、响应偏慢。DAP 同步 49 组记录中有 29 组处于 mode 0 且云台功能许可为 2、反馈位为 7，退让计数始终为 0；目标从约 −37.23° 到 0°，实际角从约 −37.53° 抬升，约 1.49 秒到 −0.82°，随后保持在约 −0.3°。粗采样计算的实际角速度中段约 29～33°/s，最大约 33.37°/s；目标角一度领先实际角约 8.42°，接近中位时目标已接近 0° 而实际仍约 −5.6°。采样间隔约 0.1 秒，不能排除间隔中的更高峰值。采到的 pitch 协议力矩约 1.81～2.76，未达到配置上限 3.6；不等于完整的高频力矩波形。停发后视觉过期、功能许可清零，云台回落；与当前双下遥控回退规则一致。原始 DAP 轨迹 `build/MC02-0171-ramp-recovery-fix/ramp-live.jsonl` 的 SHA256 为 `91f8983fde31f5d6852c4818c244f55aead914506797e1887cc854f01d4064f0`。

用户提出用 ROI 上位机测试程序进一步查看实际 pitch 变化率。检查未修改的 `restar-25-roi` 提交 `e67c4d2`：`tests/gimbal_test.cpp` 每约 9 ms 调用 `gimbal.send(true, test_fire && fire, 1, 0, 0, 0, 0, 0)`，默认也会持续发送下行 mode 1、固定 yaw 1 rad，并转动摩擦轮；`-f` 还可能发 mode 2。它不适合作为当前“只测 pitch 抬升”的直接入口，因此没有运行。上行 `pitch_vel` 在 MCU 的 `ins_task.c` 来自 `INS.Gyro[Y]`，而 pitch 闭环用 `INS.Gyro[X]`；两者不一致，暂不把该字段作为实际 pitch 速度结论。为取得更密的实物数据，只扩展本仓库现场人员手动运行的 mode 0 工具：记录上行 pitch 角及单调时钟到 CSV，按约 100 ms 的位置差计算抬升速率、90 分位和到 5°／1° 的时间；仍只发 mode 0、保持原有起点、姿态和 READY 停止条件，不改上位机仓库。离线编解码及记录测试 8/8 通过；新工具尚未用于现场，记录格式和速度结果待验证。

## 2026-12-06 测速首试早停与 READY 回报修正

现场人员运行新版 mode 0 测速，脚本报 `RuntimeError: READY 已撤销；停止发送`，报告 pitch 动了一下随后失能。CSV `build/MC02-0171-rate/mode0-20261206-175012.csv` 只有相隔 10.334 ms 的两条上行角度，分别为 37.912529° 和 37.913916°；不足以计算抬升速度，也不能用这两条数据否定现场观察。事后 DAP 只读三次确认遥控在线双下、无离线事件、故障 0、急停未锁存、READY；初始化阶段 5、无失败。另在不开下行控制的情况下只读 COM14 八秒，解出 1333 帧、CRC 错误 0，1324 个轮询样本均回报 mode 1。板上事故瞬间没有同步 DAP 记录，不能据事后状态排除一次短时 IMU 或反馈失效。

源码与主机回归揭示一个可重现的早停路径：上次失能后，首次 mode 0 解开云台禁止时，安全管理仍要求禁止之后的新遥控来源；在新无线帧到达前功能许可为 0，`RobotSafetyUpdate()` 将状态设为 SAFE，INS 上行随即回报 mode 0。测速脚本见到一帧 mode 0 即停发。真实安全管理测试把“全禁止→解除禁止，但遥控来源尚旧”重现为 READY 断言失败（`production_safety_control_manager` 第 230 行）；修正后该断言通过，同时验证此时云台许可为 0、击发不允许。修正只在调试策略 5、人工使能和核心状态正常、人工来源尚新鲜、所请求机构原始反馈有效时保持上行 READY；局部恢复仍要等新的遥控帧，电机许可并未提前放行。现有板上仍是修正前固件；此改动尚未烧录及复测，不能认定现场故障已消除。新测量、完整验证与目标固件检查日志在 `build/MC02-0171-rate/`。

`verify.py --host --firmware` 通过：Debug／Release 主机测试各 942/942，固件验证通过。另对实际 `commission-integrated-aim-rel` 预设单独构建及画像检查；第一次画像命令误把 `commissioning_integrated_aim` 当作 `--profile`，参数解析退出 2，改为 `--profile commissioning --commissioning-target integrated_aim` 后通过。候选 ELF 为 `build/MC02-0171-rate/firmware-ready-report-fix.elf`，SHA256 `baf7324321c230267e91f152082ec4901adb3643ab21ba9413ea5fa5bcd36796`，Build ID `fbf3186269e9d6aa3658c9eff0aa8c2db913d634`。尚未烧录。

## 2026-12-06 READY 回报修正版烧录与静态检查

现场人员确认空仓、限流、云台无障碍、底盘断电、遥控双下、有人可立即断电，COM14 程序关闭，并允许烧录及 mode 0 复测。烧录前用匹配旧 ELF 的只读 DAP 检查：遥控三次均在线双下、无离线事件、故障 0、急停未锁存、READY；初始化阶段 5、无失败。以 OpenOCD 100 kHz 分 16 个 64 KiB 块读取整片 Flash，全部命令退出 0、块大小正确；合并 1 MiB SHA256 `ad300868c77341cc3efeca6f4f217ebfe08d86779d6e5649408cc388bb85490d`，包含旧 Build ID `fb03090699d9369e01996c59afc8aba877850dfe`。参数区 256 KiB SHA256 `413f4da1afa9483a6bf156cb7124f05276927eb843ce5d040c85725257120de4`。

核对候选 ELF SHA256 后，执行 `openocd -f interface/cmsis-dap.cfg -f build/MC02-0171-ramp-flash/openocd_target.cfg -c "init; program <候选 ELF 绝对路径> verify reset; shutdown"`，退出 0，日志显示 `Programming Finished`、`Verified OK`、`Resetting Target`。烧录补齐擦除止于 `0x0805ffff`。烧录后四个参数块均读满，合并 262144 字节与烧录前逐字节相同，SHA256 未变。使用新 ELF 的只读探针检查：初始化阶段 5、无失败；遥控三次在线双下、故障 0、急停未锁存、READY；云台反馈汇总和最终功能位均为 7，视觉接收计数 0、pitch 力矩 0。只读打开 COM14 两秒，收到 333 帧状态、CRC 错误 0，183 个轮询样本均为上行 mode 1，pitch 约 0.682 rad；未发送下行控制。原始备份、每块日志、烧录和检查记录位于 `build/MC02-0171-ready-report-flash/`。新版 mode 0 的现场运动结果仍待人员运行，不能由静态检查替代。

若要恢复烧录前整片 Flash，使用 `build/MC02-0171-ready-report-flash/flash-before.bin`，先复核上述 SHA256，再在现场许可下执行 `openocd -f interface/cmsis-dap.cfg -f build/MC02-0171-ramp-flash/openocd_target.cfg -c "init; program <备份 BIN 绝对路径> 0x08000000 verify reset; shutdown"`。该恢复命令尚未执行，不能写成已验证恢复。

现场人员随后运行一次 3 秒 mode 0：脚本发送 275 帧，接收 599 帧上行状态、CRC 错误 0，回报 pitch 从约 +39.10° 下降到约 +0.33°，对应物理抬头从约 −39.10° 到约 −0.33°。按上行角度与本机时间差计算，约 100 ms 窗口的抬升速度峰值 35.826°/s、90 分位 34.603°/s；到物理 −5°、−1° 的时间分别为 1.351 秒、1.538 秒。现场确认平顺抬到中位，随后无力下放。同步 DAP 50 组只读记录中，30 组处于视觉 mode 0，云台许可位为 2、反馈位为 7，`integrated_commit_park_count_diag` 全程 0；停发后视觉过期、许可和 pitch 力矩归零，符合双下遥控回退时卸力的当前设计。没有在这次试验中运行 mode 1/2，也没有测双轴画圆。CSV `build/MC02-0171-rate/mode0-20261206-181750.csv` SHA256 `4594171d598ace55a038868f2b2875df52486301fdccd5601bc05039a82e2c2c`；DAP `build/MC02-0171-ready-report-flash/ramp-live.jsonl` SHA256 `d6f733875c2ad72d16581528ba904929825061f1afedf74e8d3c5c0ba0270815`。

用户确认新增双轴 mode 0 试验以当前 yaw、物理水平 pitch 为圆心，yaw 和物理 pitch 各 ±5°、相位递增画一圈；现场仍为空仓、两轴无障碍、限流、底盘断电、遥控双下且有人可断电。新增 `tools/integrated_aim_circle_trial.py` 供现场人员执行：只读预检机械下止点与 READY，先送水平目标到物理 −1° 附近；随后 1 秒移到圆周起点、4 秒画圆、1 秒返回圆心。全程下行 mode 0，速度和加速度字段为 0；上行 READY 消失、超时或姿态越界即停发并保存 CSV。离线测试核对协议 CRC、角度边界、仅发送 mode 0、失去 READY 后停发，以及 CSV 写出；双轴实物尚未运行，不把离线结果当作动作验收。

现场人员随后执行该脚本并报告“两轴能正常运动，但幅度太小”。CSV `build/MC02-0171-circle/circle-20261206-182548.csv` 共 698 条样本，全部上行 mode 1；其中画圆阶段 362 条、约 3.99 秒。目标 yaw 和 pitch 各跨 10°，回报实际 yaw 约跨 5.154°、pitch 约跨 8.785°；因此小幅度并不只是设定半径 5°，yaw 跟随也有滞后。同步 DAP 123 组记录中，77 组处于视觉 mode 0、云台许可位 2，所有反馈位为 7，退让计数始终为 0；停发后许可归零。CSV SHA256 `c7a33ecc936e5584a97faf2265a22a021e107f11fb9e058b995b16df7df198d3`，DAP SHA256 `8d049a5bdd56cd1f34999aef9194023264ff51a21596f71ad57c861f849596bc`。

用户要求继续空仓接电分级测试 mode 1/2，确认无弹、底盘轮电机断电、云台／摩擦轮／拨弹反馈及供电限流、遥控双下、两轴无障碍、有人可立即断电。决定先单独 mode 1，再依据摩擦轮和拨弹的探针与现场结果决定是否进入 mode 2。新增 `tools/integrated_aim_mode1_trial.py`：先用 mode 0 抬到中位，随后 2～4 秒固定当前 yaw、水平 pitch 连续发送 mode 1，正常结束再发一秒 mode 0 撤销发射；任何上行 READY 丢失、姿态偏离或超时即停发。离线测试核对帧格式、仅出现 mode 0/1、顺序、错误时停发与 CSV 保存；现场 mode 1 尚未运行。

mode 1 现场留下三份 CSV：`mode1-20261206-183311.csv` 只到回中位阶段 32 条、约 0.34 秒；`mode1-20261206-183326.csv` 完成回中位 144 条、mode 1 269 条和正常收尾 mode 0 90 条，上行 503 条均为 READY，弹丸计数 0；`mode1-20261206-183434.csv` 又只到回中位阶段 118 条、约 1.30 秒。用户确认中间完整试验的摩擦轮正常转动、拨弹盘全程未转、摩擦轮事后停稳；前后两次是用户在发送期间手拨 yaw，实际 yaw 各偏离起点约 5°，触发脚本的姿态停止条件。同步 DAP 采样器只捕获了首个中断试验的 12 秒窗口，见 `build/MC02-0171-mode12/mode1-live.jsonl`；它没有覆盖中间那次 mode 1，不能用该 DAP 文件证明 6000 rpm 参考已到达。完整试验 CSV SHA256 `18d2d3700cc11410fee28c292808977814d6a85dccb604f9cae72ab89a36bd58`。用户反馈手拨时 yaw 保持力矩很弱，要求下一版固件改进；该问题另记 MC02-0172，当前固件不在 mode 2 前临时调参。

为继续空仓分级验收，新建 `tools/integrated_aim_mode2_trial.py`：mode 0 回中后，mode 1 升速 5 秒、mode 2 送料请求 0.8 秒、mode 1 撤拨弹 0.3 秒、mode 0 撤摩擦轮 1 秒。它只检查上行 READY、姿态范围、串口超时与弹丸计数；是否真正给拨弹参考须同时看 DAP 的 `shooter_wheels_ready_diag` 和 `shooter_loader_ref_diag`，不能只看脚本发送了 mode 2。脚本尚未现场运行。

现场人员随后运行一次 mode 2 分级试验，并报告固件能完成相应动作。CSV `build/MC02-0171-mode12/mode2-20261206-184514.csv` 记录 140 条 mode 0 回中、451 条 mode 1 升速、73 条 mode 2 送料请求、28 条 mode 1 停拨弹及 91 条 mode 0 停摩擦轮；783 条上行状态均为 READY，弹丸计数均为 0。CSV SHA256 为 `6ab6dc21e15bf5a2f1e39c39454b94cca94e6cfe75a91b149b4cd3cd582444a0`。同步 DAP 只读 124 组记录中，`mode_diag=3` 的 7 组均有双轮就绪位 1、拨弹参考 −6 rad/s、摩擦轮参考约 628.319 rad/s；之后拨弹参考回到 0。DAP 文件 `build/MC02-0171-mode12/mode2-live.jsonl` SHA256 为 `097897bbb7e57dda7057d7cfd02f51a30602b138a56a95bc9463e2f6087100cf`。这些记录与空仓送料的现场反馈一致；没有独立测速仪，不能据此认定摩擦轮实际转速精度或拨弹盘的长期稳定性。真实相机驱动的 `standard_mpc` 尚未运行。

## 2026-12-06 真实相机联调抖动与 MCU 候选修正

现场确认空仓、底盘断电、云台及摩擦轮供电限流、拨弹物理断电、遥控双下、有人可断电。相机使用 `standard4.yaml`，在 WSL 以临时 MVS 运行库执行 8 秒取帧，终端连续显示约 145～155 fps；这只证明相机可取帧。随后由现场人员运行 12 秒 `standard_mpc` 禁拨弹配置 `build/MC02-0171-mode12/standard4-tracking-only.yaml`（SHA256 `3fab79eb10285e11cd0b640450eda8685c939775f77c67526149794fe67fd387`，`fire_thresh: 0`）。终端显示 `/dev/ttyACM0` 以 921600 波特打开、收到首个姿态、切换到 `AUTO_AIM`，相机采集线程随后启动并正常退出；终端没有给出串口每帧的发送时间。现场人员报告云台在使能与失能之间快速切换并抖动，立即停止上位机且切断云台和摩擦轮电源。没有继续带电重试。

同步 DAP 只读记录 `build/MC02-0171-joint/joint-tracking-live.jsonl`（SHA256 `016bf8d92964228d37ae84174369f19298b8232f4a41a1408976960cba70f41d`）有 152 组、覆盖 17.947 秒。合法视觉接收计数增加 183；首末增量采样相隔 10.212 秒，约 17.82 帧／秒。云台功能位在 0 与 2 之间发生 44 次采样可见的切换；云台反馈最终位 152/152 均为 7，READY 152/152 均为 1，回中完成位始终为 0。采样中没有摩擦轮或拨弹参考。上位机录像元数据 `2026-12-06_19-25-09.txt` 有 222 行，但这不是串口发送数；上位机日志 SHA256 `ef43cb40197fd7e7273f534fe4535e416a2657eb5a64f3fd48a7319a8799f113`。DAP 约每 0.12 秒读一组，不能还原每个 SP 帧的准确间隔，也无法单独判定发送端、USB/IP 或接收端哪个环节拖慢了有效接收。

源码核对：旧 SP 目标最长使用 50 ms，视觉守护的传输和数据期限也为 50 ms；过期会清目标并通过离线回调清接收时刻。双下遥控在无视觉时本就不请求云台，所以这些间隙会撤销电机许可，下一合法帧又重新使能和回中。17.82 帧／秒的平均有效接收率已经低于每 50 ms 一帧的最低连续需求；它能解释当前抖动，但尚需修正版实测核对完整因果链。上位机代码未改。

主机测试先在原实现运行 `commissioning_integrated_aim_test`，注入 60 ms 无帧后于第 154 行失败：云台话题与许可均不能持续，退出 1。候选 MCU 改动只作用于 `commissioning/integrated_aim`：SP 目标及发射仍在 50 ms 到期，守护离线回调延后到 300 ms；双下档的短间隙只允许云台按进入间隙时锁定的实际姿态保持，摩擦轮和拨弹停；其他遥控工作档位立即回手动，超过 300 ms 回双下失能，遥控掉线仍急停。主机回归覆盖 60～210 ms 保持、保持期间姿态变化而目标不漂移、mode 2 到期停发射、超过 300 ms 停云台、新帧恢复、人工档位回退，以及保持提交失败后必须等新帧才能恢复。另一项回归用生产 `VisionInit()` 检查自瞄构型守护期限为 300 ms、普通 SP 构型仍为 50 ms。`verify.py --host` 最终 Debug／Release 各 942/942 通过，`verify.py --fast` 共 241 项、跳过 4 项、其余通过；自瞄与原人工整车 ARM 构建、各自的 `check_firmware_profile.py` 检查均退出 0。原始验证日志放 `build/MC02-0171-joint/`。候选 ELF 为 `build/MC02-0171-joint/firmware-gap-hold-candidate.elf`，SHA256 `2f156c603289fa5de8a427a44c08cc231db041acb91d1f3ad74b01f4fb7fc830`，Build ID `d22bb331188ffb6ed5b27d1df7796451c5d76433`。第一次用改名副本做画像检查时，工具因 ELF 文件名与预设不符拒绝；改用同一构建目录下的原名 ELF 后检查通过，未修改二进制。候选上板与静态结果见下节；尚无实物抖动复测，mode 1/2 在真实相机下的发射稳定性也不能由本次 mode 0 联调推断。

## 2026-12-06 短间隙保持版烧录与静态检查

用户确认云台、摩擦轮、拨弹及底盘执行器均物理断电，主控与 DAP 仍供电，上位机及 COM 程序已关闭；仅授权完整备份、烧录和静态只读检查。首次备份读取时，旧 OpenOCD 会话返回 `Error connecting DP`，第 0 块为 0 字节，没有烧录。关闭旧会话、重新以 100 kHz 连接后，`build/MC02-0171-joint/backup_live_flash.py` 从 `0x08000000` 起读取 16 个 64 KiB 块，逐块长度均为 65536 字节。合并文件 `build/MC02-0171-joint/flash-before-gap-hold.bin` 为 1048576 字节，SHA256 `5e527ac0dbcb53a2b915edeb094080aaba0775e99736201e0f472e4b411bec6c`；参数区 SHA256 `413f4da1afa9483a6bf156cb7124f05276927eb843ce5d040c85725257120de4`。备份中的旧 Build ID 为 `fbf3186269e9d6aa3658c9eff0aa8c2db913d634`。分块摘要和原始日志在同目录的 `flash-before-gap-hold.json`、`flash-before-blocks/`、`flash-backup-console.log`。

核对候选 ELF SHA256 后，以 `openocd -f interface/cmsis-dap.cfg -f build/MC02-0171-ramp-flash/openocd_target.cfg -c "init; program D:/RoboMasterRelated/OpenSourseProject/developing/build/restar-autoaim-adapter/build/MC02-0171-joint/firmware-gap-hold-candidate.elf verify reset; shutdown"` 烧录；退出 0，`build/MC02-0171-joint/flash-gap-hold.log` 记录 `Programming Finished`、`Verified OK`、`Resetting Target`。补齐擦除止于 `0x0805ffff`，未触及 `0x080c0000` 参数区。烧录后只读前 4096 字节含新 Build ID `d22bb331188ffb6ed5b27d1df7796451c5d76433`、不含旧 Build ID；重读参数区 262144 字节与备份逐字节相同。原始文件是 `postflash-head.bin`、`postflash-parameters.bin`、`postflash-read.log`。

按新 ELF 解析 RAM 地址后，只读 DAP 的初始化、遥控、USB 和视觉快照均退出 0：`init_stage=5`、`init_failed=0`、tick 增长；遥控在线且双下、无故障及急停、READY；USB 为 ready，`rx_dispatched=0`；视觉接收和 CRC 错误计数均为 0。另按 ELF 符号位置读取三次：`integrated_functions_diag=0`、`integrated_vision_gap_hold_diag=0`、摩擦轮两路与拨弹参考均为 0，tick 持续增长。首份临时静态记录误用了 tick 地址，已保留在 `postflash-static-diag.log` 但不作 tick 证据；`postflash-static-diag-corrected.log` 改用 ELF 的 `uwTick` 地址后才作上述结论。对应原始记录为 `postflash-init.log`、`postflash-rc.log`、`postflash-usb.log`、`postflash-vision.log` 与 `observations/`。只读检查后 OpenOCD 已退出；没有启动相机或向 MCU 发送 mode 0/1/2，因此尚不能判断带电时是否消除了抖动。

文档改动后的 `verify.py --fast` 首次因独立 `referee_sim_app` 未在本工作树导入而失败，241 项中 1 项导入错误、4 项跳过；未影响板上状态。随后在 WSL 以 `PYTHONPATH=/mnt/d/RoboMasterRelated/OpenSourseProject/developing/tools/referee_sim` 指向已有独立仓库重跑，241 项中 4 项跳过、其余通过，TODO 和文档链接检查也通过。两次原始记录为 `verify-fast-postflash.log` 和 `verify-fast-postflash-retry.log`。

恢复旧版时，可在再次确认执行器断电、备份当时参数区后，使用同一 DAP 配置对 `flash-before-gap-hold.bin` 执行 `program <备份绝对路径> 0x08000000 verify reset`。这条恢复命令尚未在额外副本上实测；完整备份含当时参数，直接恢复会覆盖之后的参数变化。

## 2026-12-06 相机复测与空目标转向

用户要求直接用真实相机复测，并确认仅云台接电，摩擦轮、拨弹和底盘物理断电；空仓、云台无障碍、供电限流、遥控在线双下且现场有人可立即断电。沿用未修改的 ROI `standard_mpc` 二进制和 `standard4-tracking-only.yaml`，后者 SHA256 `3fab79eb10285e11cd0b640450eda8685c939775f77c67526149794fe67fd387`、`fire_thresh: 0`。第一次 8 秒启动时 WSL 已自动退出，USB/IP 附加随之消失，程序报 `Failed to open serial: ... No such file or directory` 并退出 1；DAP 49 组读数中视觉接收与功能请求均为 0，未进入动作试验。原始记录为 `camera-retest-run.log`。

随后保持 WSL 实例运行，`usbipd attach --wsl --busid 2-13` 和 `--busid 4-4` 均退出 0，Linux 重新列出相机和 `/dev/ttyACM0`。通过 `build/MC02-0171-joint/camera_retest_bounded.py` 运行同一配置，命令中的 `timeout --signal=INT --kill-after=2s 8s` 到时退出 124；日志记录串口 921600 打开、收到首个姿态、进入 `AUTO_AIM`、相机采集启动并结束，未见串口或相机错误。监测脚本在 1.5 秒内云台许可切换三次时会提前请求退出，这次未触发。原始上位机日志 `camera-retest-upper.log` SHA256 `422b85f9b6fbaa14db82c7c2f29676578f84c85899058428f321cdc4b797c370`。

DAP 只读轨迹 `camera-retest-live.jsonl` SHA256 `9cf025dee83aa819c78ed99fa701b46070d7d4c26e418c78e10cf89c3e96361b`，105 组覆盖 8.219 秒；首次视觉接收在约 1.266 秒，活动段 6.953 秒内接收计数增至 107，按此窗口约 15.39 帧／秒。云台功能许可只从 0 变成 2 一次，89 个活动样本均为 2；其中 43 个样本处于短间隙保持，回中完成位在约 2.836 秒变为 1。所有样本 READY 为 1、反馈最终位为 7，两只摩擦轮及拨弹参考均为 0，采样未见 mode 1/2。采样间隔不能提供每份 SP 帧的真实间距，也不能排除样本间短暂事件。程序结束后 `camera-retest-poststop.log` 两次读取均见功能许可 0、三路发射参考 0；上位机进程与 OpenOCD 均已退出。

现场人员确认相机前没有装甲板；云台确实抬升，但 yaw 随后约转了半圈，无碰限位、异响或线缆拉扯，之后已切断云台执行器电源。因此前一项许可反复撤销在本次采样中未重现，但无目标 yaw 运动不正确，不能将联调验收为通过。源码显示 ROI `Planner::plan(std::nullopt)` 返回 `control=false`，`io::Gimbal::send()` 将它编码为 mode 0、六个 float 为 0；MCU 旧逻辑却照常把 yaw=0 当作绝对目标。这里的负载内容来自源码和无目标条件推断，本轮 DAP 没有逐字节抓取下行负载。

用户确认全零 mode 0 只表示合法通信及无目标：云台保持使能，pitch 仍按既定斜坡回到 0°，yaw 固定接管时的实际方向；非全零 mode 0 继续跟踪。先在原 `commissioning_integrated_aim_test` 注入约 172° 的 IMU yaw 与全零 mode 0，测试于第 154 行失败、退出 8，直接重现发布绝对 yaw=0°。MCU 修正后，单项测试覆盖连续全零帧、60 ms 间隙、非全零 mode 0、mode 1 全零仍按目标档处理，以及目标消失后重新锁 yaw，1/1 通过；`verify.py --host` Debug 和 Release 各 942/942 通过。新 ARM ELF 链接及固件画像检查退出 0，原人工整车预设也重新链接并通过画像检查；`verify.py --fast` 的 241 项工具测试跳过 4 项、其余通过，TODO 与文档链接检查通过。候选 `build/MC02-0171-joint/firmware-idle-zero-candidate.elf` SHA256 `1465bd55d378cff908720fee7d5cd87e3bd6c770856bbc1897306d309e85edf6`、Build ID `55cfd4a34401ff05038e62a2ca5b050736e89f0e`；原始测试与构建输出在 `idle-zero-red.log`、`idle-zero-green*.log`、`idle-zero-mode1-regression.log`、`verify-host-idle-zero.log`、`verify-fast-idle-zero.log`、`firmware-idle-zero-*.log` 和 `manual-idle-zero-build-profile.log`。此候选尚未烧录，也未做手持装甲板的带电跟踪复测。下一次烧录与动作需重新确认现场条件；摩擦轮、拨弹和底盘仍应断电。

## 2026-12-06 空目标版烧录与静态检查

用户确认云台、摩擦轮、拨弹和底盘执行器均物理断电，主控与 DAP 供电，遥控双下，`standard_mpc` 及其他串口程序关闭，并只允许备份、烧录与静态只读检查。烧录前用 `build/MC02-0171-idle-zero-flash/backup_live_flash.py` 从 `0x08000000` 读取 16 个 64 KiB 块，每块长度和 SHA256 均校验成功。合并备份 `build/MC02-0171-idle-zero-flash/flash-before-idle-zero.bin` 为 1048576 字节，SHA256 `c2370070989dfb21af06744ce08444f41a543eb5813dc3a3be245b64e1d8a3ce`，含旧 Build ID `d22bb331188ffb6ed5b27d1df7796451c5d76433`；参数区 SHA256 仍为 `413f4da1afa9483a6bf156cb7124f05276927eb843ce5d040c85725257120de4`。分块、汇总及原始输出在同目录的 `flash-before-blocks/`、`flash-before-idle-zero.json`、`flash-backup-console.log` 和 `backup-verify.log`。

核对候选 ELF SHA256 后执行 `openocd -f interface/cmsis-dap.cfg -f build/MC02-0171-ramp-flash/openocd_target.cfg -c "init; program D:/RoboMasterRelated/OpenSourseProject/developing/build/restar-autoaim-adapter/build/MC02-0171-joint/firmware-idle-zero-candidate.elf verify reset; shutdown"`，退出 0。`flash-idle-zero.log` 显示 `Programming Finished`、`Verified OK`、`Resetting Target`；补齐擦除止于 `0x0805ffff`，未触及参数区。烧录后只读前 4096 字节含新 Build ID `55cfd4a34401ff05038e62a2ca5b050736e89f0e`，不含旧 Build ID。重读参数区 262144 字节与烧录前逐字节相同，见 `postflash-head.bin`、`parameters-before.bin`、`parameters-after.bin`、`postflash-read.log` 与 `postflash-verify.log`。

新 ELF 对应的 DAP 快照均退出 0：初始化阶段 5、无失败且 tick 增长；遥控在线双下、无故障急停、READY；USB 为 ready、接收派发 0；视觉接收和 CRC 错误计数均为 0。另按新 ELF 解析符号后连续三次读到云台功能请求 0、间隙保持 0、摩擦轮两路及拨弹参考 0，见 `postflash-init.log`、`postflash-rc.log`、`postflash-usb.log`、`postflash-vision.log`、`postflash-static-diag.log`。OpenOCD 已退出，本次没有启动相机或发送任何 SP 控制帧，不能把静态检查当成手持装甲板跟踪验收。

若需恢复烧录前状态，先再次确认执行器断电，并备份届时可能变化的参数，再用同一 DAP 配置将 `flash-before-idle-zero.bin` 作为原始 BIN 从 `0x08000000` 烧回并校验。完整备份包含当时参数；恢复步骤尚未在额外副本上实测。

## 2026-12-06 手持装甲板录像重放

空目标修正版在只给云台接电的条件下先做 6 秒无目标相机试验：DAP 记录 94 帧新下行，云台许可只从 0 变为 2 一次，yaw 实际变化约 −1.64°，pitch 从物理约 −39.88° 到接近 0°；现场确认只抬 pitch、yaw 基本保持、无异常。再做 6 秒手持目标试验时，用户没来得及把装甲板放进视野，不能据此评价跟踪。两份只读轨迹在 `build/MC02-0171-idle-zero-flash/camera-idle-zero-live.jsonl`、`camera-target-short-live.jsonl`。

随后用户将点亮的红色装甲板预先放在相机前，确认仅云台接电、其余执行器物理断电，允许最长 12 秒。`standard_mpc` 用 CPU、`standard4` 标定及 `fire_thresh: 0` 的临时配置运行，外层 `timeout` 返回 124；DAP 轨迹 `camera-target-12s-live.jsonl` 有 131 组、覆盖 11.222 秒，期间视觉接收增加 177 帧，诊断档位同时出现 mode 0 和 mode 1，没有 mode 2，拨弹参考始终为 0。云台许可大部分时间为 2 或 6，但约第 6.23 秒有一组样本降为 0，下一组恢复；粗采样不能确定它持续了多少毫秒。yaw 实际相对起点到约 +15.07° 时触发脚本保护；脚本的停止请求没有在外层 12 秒超时前确认进程退出，故不能算作成功提前制动。结束后探针见许可和发射参考为 0，用户确认已切断云台电源，反馈“跟踪不佳、偶有抖动”，未报告碰限位或线缆异常。轨迹 SHA256 `a4e17d7d47e66ef7b6d5c7942bcfd44ed7b9acb58880e71c578ca37f72dee57f`，上位机日志 SHA256 `777c2f2d981fc375bbfc13fce8d71ef75ef298fdfb817e943990c46f6e914239`。现场摩擦轮、拨弹和底盘均物理断电，软件摩擦轮参考不等于实物动作。

把原版 ROI 的 `auto_aim_test` 编译后，使用同一临时 CPU 配置离线重放 `restar-25-roi/records/2026-12-06_22-59-11.avi`，没有打开 MCU 串口；279 份绘图数据中 102 帧检出一块装甲板、177 帧未检出。原录像共 280 帧，离线程序的 279 份绘图数据不能当成在线发送帧数。录像中两条灯条常贴近画面边缘、只出现一条或完全出画；按配置的灰度阈值 150 粗看，280 帧里只有 28 帧可见两条未贴边的亮条。粗阈值统计不是 YOLO 识别结果；识别数来自原版离线程序。绘图数据 `offline-autoaim-plot.jsonl` SHA256 `c270c4efba3ceaed21866e31998d8522038cccb94b9a2af187b40c0bdd9faeb7`。这支持先改善目标在画面中的位置，但还不能确定那次许可短暂降为 0 的原因，也不能据此调大 PID。

## 2026-12-06 移远目标后的 30 秒试验与回中起始角修正

用户确认红色装甲板移远、仅云台接电、空仓限流、遥控双下且有人可立即断电，允许最长 30 秒试验。脚本仍在 15° yaw 偏离、1.5 秒内三次云台许可变化、mode 2／拨弹目标或 READY 撤销时请求停机，并把上次因权限不足未生效的 `pkill` 改为 root 调用；本次无保护触发，不能据此证明提前停止逻辑已在实物触发时可靠。`camera_target_30s_retest.py` 只在 `build/`，未改 ROI 仓库源码。相机与 CDC 均经 USB/IP 附加到 WSL，`standard_mpc` 外层 30 秒超时返回 124，进程结束后已核对无残留；USB/IP 随 WSL 退出自动脱离，DAP 会话随后也关闭。

DAP `camera-target-30s-live.jsonl` 共 346 组、跨度 30.426 秒，视觉接收从 380 增到 956（新增 576 帧），全部样本 READY 为 1、反馈汇总位为 7，云台许可在约第 1.26 秒从 0 到 2，此后 331 组样本均保持 2；采样未见 mode 1/2 或发射参考，退让计数一直为 0。可是 pitch 原始读数对应物理 −40.107° 至 −40.065°，回中目标诊断始终 0，回中完成位始终 0；现场确认云台完全未动、试验时确实接电，结束后已物理断电。`last_failure=9` 在试验前已是 9，全程不变，因此不能用它认定这次发生了步骤 9 失败。结束后两次只读均见许可 0、两轮和拨弹参考 0。轨迹 SHA256 `a2e869be9a6fd659c9fe93861396383a54b7500f598ee6e128e8f6dc966b3344`，上位机日志 SHA256 `542b0fac4b80e5d297560781b6d355f6db7604f049879dfe72e56a5ef9da968f`；新录像 `restar-25-roi/records/2026-12-06_23-10-47.avi` 共 753 帧，按灰度 150 的粗阈值均无亮点。云台始终朝下，录像不能用来判断移远后的识别能力。

源码检查定位到拒绝条件：`sentinel_config.c` 中普通 pitch 下限为 −35°，`GIMBAL_PITCH_RECOVERY_MARGIN_DEG` 为 5°，`PrepareStartupAim()` 要求起始读数不低于 −40°，否则 `DriveTrackingAxes()` 调用 `StopAllAxes()`。这与 30 秒试验中约 −40.1° 的读数、零回中目标及完全无动作相符。候选只允许起始角测量比 −40° 再低 1°；第一份回中目标仍钳在 −40°，后续只向 0° 走，普通跟踪下限仍为 −35°。主机回归先在旧代码的 `gimbal_three_axis_test recovery-edge` 命中 `CHECK failed: FindAction(MOTOR_ACTION_STOP, MOTOR_YAW) == NULL`，再验证 −40.1° 可进入回中且下一拍力矩为向上、−41.1° 仍停机；Debug／Release 各 943/943 通过。自瞄和原人工整车 ARM 预设均构建并通过画像检查。候选 ELF 为 `build/MC02-0171-idle-zero-flash/firmware-pitch-edge-candidate.elf`，SHA256 `ccd2e6ddea7796a975f959a45fcbd132bee088a9a47ec4612a30d527cd748182`，Build ID `0d99bac38f9c8dae6db2f4e16ecd7ede4f830479`。**此候选尚未烧录**，现场机械止点与 IMU 零位偏差仍待核对；不能把软件回归写成回中或跟踪已经实物通过。原始构建与测试记录在 `build/MC02-0171-idle-zero-flash/`。

修改前的 `gimbal.c` 逐字节副本保存在 `build/MC02-0171-idle-zero-flash/gimbal-before-edge.c`，SHA256 `fa8d610ad942ad8f3ba1d195b2f2e1956bbfac3ed950bf5103463fa0fbdfd891`；本次修改后的源码 SHA256 为 `5403eea4d645d11544413784b90f61a3961cbfa9f4d977995ec4f93aa83497b6`。恢复时可从该副本覆盖源码，或用修复前 Git 提交取回；已在额外副本 `gimbal-restore-trial.c` 上覆盖并与修复前 Git 内容逐字节比较，摘要相同，未触碰当前源码。板上仍是上次空目标版，并未被本次软件改动覆盖。

首次直接运行 `python tools/workflow/verify.py --fast` 时，工具测试因本工作树未带独立的 `tools/referee_sim/referee_sim_app` 而报 `ModuleNotFoundError`、退出 1；TODO 和文档检查已通过。改为在 WSL 设置 `PYTHONPATH=/mnt/d/RoboMasterRelated/OpenSourseProject/developing/tools/referee_sim` 后运行同一 `--fast` 入口，241 项工具测试通过、4 项跳过，TODO 与文档链接检查也通过；没有把外部模拟器复制进本工作树。两次原始输出分别为 `verify-fast-recovery-edge.log` 和 `verify-fast-recovery-edge-with-referee-path.log`。
随后对最终文档再运行相同的 `--fast` 入口，仍通过；输出为 `verify-fast-recovery-edge-final.log`。

## 2026-12-07 双向抓包与 pitch 跟踪抖动候选

电脑重启后，先复用保存的相机录像和 DAP 轨迹。随后经现场确认仅云台接电、摩擦轮／拨弹／底盘物理断电、空仓限流、遥控双下且有人可断电，运行原版 `standard_mpc` 与临时串口透明代理。第一次抓包前没有放装甲板，134 个下行帧都是全零 mode 0；yaw 超过 15° 是现场人员手拨，不能算视觉主动跟踪。第二次在红色装甲板进入画面后抓到 159 个 29 字节下行帧，其中 mode 0 为 55 个、mode 1 为 104 个；MCU 合法接收计数恰好增加 159，CRC 错误没有增加。抓到 1424 个 43 字节上行帧，均为 READY；独立逐位 CRC 算法核对两向所有抓到的帧，头和 CRC 均有效。MCU 发送提交计数增加 1425，较抓到的帧多 1，可能在抓包边界之外；不能据此宣称每一次提交都被上位机收到。上行弹速均为 30 m/s、弹丸计数均为 0。原始帧、解码 CSV 和图像分别在 `build/MC02-0171-pitch-edge-flash/sp-target12b-*.bin`、`sp-target12b-*.csv`、`sp-target12b-wire-plot.png`，逐帧统计见 `sp-target12b-wire-analysis.json`。下行 SHA256 `84f5ef31e19a07f7cc3f5ca4d6002ed7f47c2fd437487646b267728b06d7730a`，上行 SHA256 `7c59952657f0d00c8b620e362c09e6bfded378f983958d01f4210d0adad80ad7`。

第二次试验约 8.8 秒时因 yaw 偏离起点超过 15° 自动结束。现场确认是云台自主跟踪，但 pitch 明显剧烈上下抖动；随后确认云台执行器已物理断电。`sp-target12b-wire-plot.png` 同时画出视觉下行目标与 MCU 上行实测角。下行 pitch 目标相邻帧最大跳变约 19.3°，pitch 速度字段到 −7.61 rad/s；上行实测 pitch 在相同时间段往复变化。由此可定位到视觉目标本身含急变，且 MCU 原路径把角度目标直接交给 pitch 闭环；现有记录尚不能排除闭环增益也放大了抖动。录像 `restar-25-roi/records/2026-12-07_18-20-21.avi` 可见红色装甲板靠近画面下沿。没有在这次试验中触发 mode 2，不能用它验证带电送料。

离线修正候选仅作用于视觉非空目标的 pitch：在 `commissioning_integrated_cmd.c` 的发布前调用 `VisionPitchSlewStep()`，从新鲜实测角起步，目标最高变化速度 120°/s、目标加速度 600°/s²；空目标、断流或失能清除上一段速度，yaw、回中轨迹、发射许可和 50 ms 视觉有效期限不变。这两个上限是本次抖动诊断的待现场校准候选，不是电机实测极限。生产整车命令测试先在旧实现的第 177 行失败：一拍内把约 −5.7° 直接交给云台；修正后 `production_integrated_vision_priority` 通过。`vision_mechanical_limits_and_conversion` 用本次抓包 4.5～5.9 秒的 28 个 pitch 目标重放，核对每拍输出的变化速度上限，并验证稳定的 20° 目标最终可到达；两项定向测试均通过。候选尚未烧录，**剧烈抖动是否消除仍待限流、仅云台接电的实物复测**。本次没有再向 MCU 发送控制帧。

另以 `gcc -shared` 编译真实 `vision_control.c`，用 `replay_target12b_pitch.py` 将同一次抓包按近似 2 ms 命令周期送入该 C 函数，使用时间最近的上行 pitch 作为起点。4.5～6.0 秒内，原始视觉 pitch 目标跨约 30.78°，候选输出目标跨约 7.60°；结果在 `sp-target12b-pitch-replay.csv` 和 `.json`。重放假设固定 2 ms 周期、上行角与下行时间近似对齐，**不是固件上板或实际电机抖动幅度**。尤其目标丢失转成全零 mode 0 时，现有空目标保持行为仍可能产生切换瞬态，现场须单独观察。
对比图 `sp-target12b-pitch-replay.png` 将该片段的原始下行目标、实际上行 pitch 与候选离线输出画在一起；紫线是模拟结果，不能当作新固件实测轨迹。

验证记录：`production_integrated_vision_priority` 和 `vision_mechanical_limits_and_conversion` 两项定向主机测试通过；第一次 `verify.py --fast` 因在 Windows 设置的 `PYTHONPATH` 未传入 WSL 而缺少独立仓库 `referee_sim_app`，退出 1；改为在 WSL 命令中显式设置该路径后，241 项工具测试通过、4 项跳过，TODO 与文档链接检查通过。`verify.py --host --build-root /home/mc02/build/vision-pitch-slew-host-verify` 的 Debug 与 Release 各 943/943 项通过；`verify.py --firmware --build-root /home/mc02/build/vision-pitch-slew` 退出 0，固件阶段通过。单独的 `commission-integrated-aim-rel` ARM 构建和 `check_firmware_profile.py --profile commissioning --commissioning-target integrated_aim --role single` 也退出 0。候选 ELF 是 `build/MC02-0171-pitch-edge-flash/firmware-pitch-slew-candidate.elf`，SHA256 `84c35a61ca524a2c05db87e8eb7f95713561db7ab7a963e4879bb0e2d4f752dc`，Build ID `bf2625ba98e3bf137fa015131dd3b249b575ad20`。原始日志分别为同目录的 `verify-fast-pitch-slew.log`、`verify-fast-pitch-slew-fixed.log`、`verify-host-pitch-slew.log`、`verify-firmware-pitch-slew.log` 和 `build-pitch-slew-aim-final.log`。候选尚未烧录。
文档与 TODO 写完后再次运行 `verify.py --fast`，仍为 241 项通过、4 项跳过，原始输出在 `verify-fast-pitch-slew-final.log`；未将测试程序的“板上固件身份核对失败”预期输出误当作本次上板实测。

## 2026-12-07 pitch 限速版备份、烧录与静态检查

现场确认云台、摩擦轮、拨弹和底盘执行器均物理断电，主控与 DAP 供电、遥控在线双下、上位机和串口程序关闭，只授权完整备份、烧录和静态只读检查。旧 OpenOCD 会话第一次只读返回 `Error connecting DP`，未备份或烧录；关闭两条遗留会话后用相同的 100 kHz SWD 配置重连，`SWD DPIDR 0x6ba02477`、CPU examination 成功。新会话只读见 READY=1、云台和发射参考均为 0；执行器断电时反馈汇总位为 0，不把它当成接电时反馈有效的证据。

烧录前从 `0x08000000` 起读取 16 个 64 KiB 块，每块长度和摘要均校验。合并备份 `build/MC02-0171-pitch-slew-flash/flash-before-pitch-slew.bin` 为 1048576 字节，SHA256 `820b204aaa4c7e671c5795f5ab210a2f6bf0835b69e0cd683e99254a1b965ef3`，前 4096 字节含旧 Build ID `0d99bac38f9c8dae6db2f4e16ecd7ede4f830479`；参数区 SHA256 `413f4da1afa9483a6bf156cb7124f05276927eb843ce5d040c85725257120de4`。逐块原始文件、摘要和控制台输出在同目录的 `flash-before-blocks/`、`flash-before-pitch-slew.json`、`flash-backup-console.log`。另从备份提取只含参数区之前 786432 字节的 `flash-before-code.bin`，SHA256 `478e0b8661897f3c3a0d2a273d62b2d2226946a463dd048e88b5a4eb49022f88`；在额外副本上检查它与完整备份前缀逐字节一致。

候选 ELF 的最大 Flash 装载地址低于 `0x080c0000` 参数区；烧录前复核 SHA256 为 `84c35a61ca524a2c05db87e8eb7f95713561db7ab7a963e4879bb0e2d4f752dc`。关闭只读会话后执行 `openocd -f interface/cmsis-dap.cfg -f build/MC02-0171-ramp-flash/openocd_target.cfg -c "init; program D:/RoboMasterRelated/OpenSourseProject/developing/build/restar-autoaim-adapter/build/MC02-0171-pitch-edge-flash/firmware-pitch-slew-candidate.elf verify reset; shutdown"`，退出 0；`flash-pitch-slew.log` 记录 `Programming Finished`、`Verified OK`、`Resetting Target`，额外擦除止于 `0x0805ffff`。随后再次用独立 OpenOCD 进程执行 `verify_image` 并重读 Flash 头和参数区，退出 0；头部含新 Build ID `bf2625ba98e3bf137fa015131dd3b249b575ad20`、不含旧 ID，参数区 262144 字节与备份逐字节一致。原始读取文件为 `postflash-head.bin`、`postflash-parameters.bin`，日志为 `postflash-verify-read.log`。

按**新 ELF** 取符号地址连续三次只读 DAP：tick 从 54056 增到 54730，READY=1，视觉接收计数 0，云台功能位、两路摩擦轮参考和拨弹参考均为 0；另读到急停锁存 0、故障标记 0、视觉 CRC 错误 0、发送丢弃 0。执行器断电导致反馈汇总位为 0。记录在 `postflash-static.jsonl`、`postflash-static-console.log` 和 `postflash-faults.json`；检查后已关闭 OpenOCD。**没有启动相机或发送 mode 0/1/2，本次不能证明带电 pitch 抖动已改善。**

若需恢复旧代码，须再次确认执行器断电、备份届时参数，再用相同 DAP 配置将 `flash-before-code.bin` 从 `0x08000000` 烧回并校验；这份代码片段不包含参数区。完整备份 `flash-before-pitch-slew.bin` 包含当时参数，不能不经确认直接覆盖现有参数。恢复烧录本身尚未上板试验。
文档和 TODO 更新后的 `verify.py --fast` 退出 0，241 项工具测试通过、4 项跳过，原始输出为 `build/MC02-0171-pitch-slew-flash/verify-fast-postflash.log`。

## 2026-12-07 pitch 限速版相机复测与 yaw 跟随不足

用户先确认仅云台接电、其余执行器物理断电，空仓限流、遥控在线双下、云台无障碍且有人可立即断电。新版在无装甲板的 8 秒相机试验中，DAP 录到 54 组数据，云台反馈位均为 7、READY 均为 1；视觉接收计数增加 108，pitch 原始角从约 +40.68° 到 +0.26°，yaw 仅变化约 0.91°。上位机退出后功能和发射参考回到 0。现场回复动作正常、无异常。原始记录在 `build/MC02-0171-pitch-slew-flash/camera-idle-pitch-slew-live.jsonl`。

随后仅云台接电做两次红色装甲板试验，摩擦轮、拨弹和底盘仍物理断电。首次设相对起点 15° 的 yaw 停机条件，约 8 秒时按条件结束：透明代理保存 120 个下行帧和 1236 个上行帧，全部头和 CRC 正确，MCU 接收计数从 108 增至 228。用户要求取消该相对 15° 条件并延长到 30 秒；再次确认现场条件后运行，保留 READY、三轴反馈、误拨弹和短时许可反复变化的停止条件。30 秒试验按 `timeout` 正常结束，未触发这些条件；探针 159 组采样中反馈位均为 7、READY 均为 1，收尾后功能位和发射参考为 0。mode 1 阶段探针曾记录两只摩擦轮的目标参考分别为 +628.319 和 −628.319 rad/s，但两轮物理断电，不能据此说它们转动。拨弹参考全程 0。

30 秒透明抓包有 593 个上位机→MCU 的 29 字节帧，mode 0 为 370 个、mode 1 为 223 个，没有 mode 2；MCU 接收计数从 228 增至 821，正好增加 593，CRC 错误计数仍为 0。MCU→上位机收到 5121 个 43 字节帧，头和 CRC 全部正确，全部报告状态 mode 1、弹丸计数 0。下行原始字节 SHA256 `28d1e2ada5c9978c5418d76b51104fed0cd3518589bdefbf8ffa9fd41772e787`；上行原始字节 SHA256 `e38126d7876720f683c5fc24fb18e41c73ca62cdc841ff32db1c9369e555918e`。上行 yaw 实测范围约 −67.06°～−28.54°；下行有目标时的 yaw 范围约 −65.90°～−19.01°。原始字节、逐块时间、CSV、校验摘要和图像在 `build/MC02-0171-pitch-slew-flash/sp-pitch-slew-target30-*`，DAP 记录为同目录的 `camera-pitch_slew_target30-relay-live.jsonl`（SHA256 `167c3d1a2ff4768d39538f3ce31ecbc44ec40188b0b7135907cacaa9658d9177`）。图中橙线是有目标的下行角度、紫线是稀疏 DAP 云台指令、蓝／绿线是上行实测；mode 0 的全零目标没有画成绝对归零指令。

对每个 mode 1 帧配对发帧前 30 ms 内最近的上行 yaw，212 对的目标与实测绝对角差中位数约 3.34°、90 分位约 10.95°、最大约 19.77°。mode 1 分成 12 段，最长连续约 2.11 秒；上位机日志还在两处记录 `Target diverged!`。录像 `restar-25-roi/records/2026-12-07_19-00-11.avi` 共 734 帧、标称 30 fps；抽看的画面有完整双灯条，也有仅一条灯条贴近下边缘，以及完全看不到亮点的帧。以灰度值 150 做**独立画面统计**，320 帧无超过此值的像素，204 帧有亮点靠近 30 像素边界；这不是 ROI 检测器的输出，不能直接等同于装甲板识别失败。原始录像和 `target30-video-brightness.json` 可供复核。

用户报告装甲板向右移动时 yaw 跟随幅度不足、目标很快出画。现有证据说明**抓到的**下行帧均被 MCU 计入合法接收，下位机也确实转动；同时目标时有时无，快速目标下 yaw 还有接近 20° 的瞬时落后。装甲板出画可能使上位机改发全零 mode 0，MCU 按已确认规则保持当前 yaw；反过来，下位机转动滞后也可能促成出画。因此**尚不能只归咎于上位机或下位机**，也不能在未量两只 yaw 电机的参考／实际速度前贸然增大增益。下一步宜先用现有录像和下行时间对齐目标位置，再在现场许可下做固定 yaw 角阶跃，分开测目标断续与电机响应。30 秒试验后现场已切断云台电源；该轮 pitch 手感未单独报告。

## 2026-12-07 人工回中与双 yaw 分配的离线候选

用户报告上一轮相机试验向右跟踪幅度不足，又补充人工整车的左下右中应能独立使能云台；人工使能后 pitch 曾从下止点抬升到中位，接着剧烈晃动并落回下方。用户确认云台执行器已物理断电，本轮只做源码分析、主机回归与 ARM 构建，**未烧录、未接电或发送控制帧**。

旧 `integrated_rc_mode.c` 在左下右中返回 `INTEGRATED_IDLE`，整车命令又把人工云台发布绑在底盘运动的分支里；因此该档没有云台目标。旧 `VehicleManualPlanStep()` 在首次使能时从约 −40° 的真实 pitch 生成 −35° 目标；`gimbal.c` 的回中斜坡暂时覆盖它，斜坡完成后旧目标立即要求向下。这是可在代码与主机测试复现的目标跳变，但未证明它是现场全部抖动的唯一原因。

候选改动让左下右中只请求并发布人工云台，不发布底盘或发射目标；保留双下 1 秒 READY 步骤。内部云台反馈增加回中完成位，人工规划在未完成时给 0° pitch 且不积分摇杆，完成的第一拍仍给 0°；既已回中的人工模式切换从实测位置起步。SP 上下行帧布局不变。视觉非空目标另试 8° 启动／4° 停止的大 yaw 追中门限，人工与空目标继续用配置中的 15°／10°；大 yaw 的 120°/s 最高速与电机 PID/SMC 增益未改。此门限只改变两个 yaw 电机承担角差的时机，不能补回相机已经丢失的目标，也不能据此宣称电机响应已变快。

定向主机测试曾在旧代码失败：左下右中没有人工云台目标、回中前规划输出 −35°、12° 视觉目标下大 yaw 不提前承担；候选实现后 `integrated_rc_mode_test`、`commissioning_vehicle_plan_test`、`commissioning_integrated_cmd_test`、`commissioning_integrated_aim_test`、`commissioning_vehicle_cmd_test`、`gimbal_three_axis_test` 及新增 `vision-follow` 场景通过。`verify.py --fast` 首次因本 worktree 未带入独立的 `tools/referee_sim` 包报 `ModuleNotFoundError: referee_sim_app`，不是本次控制逻辑失败；在 WSL 命令中设 `PYTHONPATH=/mnt/d/RoboMasterRelated/OpenSourseProject/developing/tools/referee_sim` 后重跑，241 项通过、4 项跳过。原始输出在 `build/MC02-0171-yaw-rc-candidate/verify-fast.log` 与 `verify-fast-fixed.log`。`verify.py --host --build-root /home/mc02/build/yaw-rc-candidate` 初次在新增 CTest 注册前 Debug、Release 各 943/943 项通过，日志为同目录 `verify-host.log`；注册视觉双 yaw 用例后重跑，各 945/945 项通过，日志为 `verify-host-final.log`。`verify.py --firmware --build-root /home/mc02/build/yaw-rc-candidate` 退出 0，日志为 `verify-firmware.log`。目标 `commission-integrated-aim-rel` 单独 ARM 构建、profile 检查均退出 0，日志为 `build-aim.log`、`check-aim-profile.log`。保留候选 ELF `build/MC02-0171-yaw-rc-candidate/firmware-yaw-rc-candidate.elf`，大小 3779932 字节，SHA256 `c9520288c06f8b9305912e93242720cf3db827a0a107b133791b2c808e3dce70`，Build ID `a443196dfcbcb2c8dfff778547c4229cba78dc3d`。现场 pitch 与 yaw 效果均待新固件备份烧录后，在单独确认的限流、仅云台接电条件下验收。
更新教学文档、规格和 TODO 后再跑 `verify.py --fast`，退出 0，241 项通过、4 项跳过，原始日志为 `build/MC02-0171-yaw-rc-candidate/verify-fast-final.log`。

## 2026-12-07 yaw／人工回中候选的备份、烧录与静态检查

现场确认四类执行器均物理断电，主控和 DAP 供电、遥控在线双下，上位机及串口程序关闭；授权完整备份、烧录 SHA256 `c9520288c06f8b9305912e93242720cf3db827a0a107b133791b2c808e3dce70` 的候选并只做静态只读检查。本次没有启动相机、发送 SP 控制帧或给执行器接电。

烧录前 `openocd -f interface/cmsis-dap.cfg -f build/MC02-0171-ramp-flash/openocd_target.cfg -c "init; mdw 0x08000000 1; shutdown"` 退出 0、读到旧向量 `0x24020000`。第一次持续 OpenOCD 会话的 RAM 读取报 `error submitting USB write: Input/Output Error`，未开始备份或烧录；检查到另一条遗留 OpenOCD 占用 Telnet 4444，关闭两条旧会话后同样只读探测退出 0。重新启动唯一会话后，旧 ELF 地址的三次静态样本 tick 从 2162394 增至 2163064，READY=1，功能位、摩擦轮和拨弹参考为 0；控制台原始输出为 `build/MC02-0171-yaw-rc-candidate/preflash-static-console-retry.log`。

`python build/MC02-0171-yaw-rc-candidate/backup_live_flash.py` 从 `0x08000000` 连续读取 16 块、每块 65536 字节，退出 0；逐块长度和 SHA256 与合并文件再次核对。完整备份 `flash-before-yaw-rc.bin` 为 1048576 字节，SHA256 `90f10afb090d5c99100f42c9548769c259fe6129c83845a9d8f97ab0def80a32`，前 4096 字节含旧 Build ID `bf2625ba98e3bf137fa015131dd3b249b575ad20`。末 262144 字节参数区 SHA256 `413f4da1afa9483a6bf156cb7124f05276927eb843ce5d040c85725257120de4`。另存只含参数区之前 786432 字节的 `flash-before-code.bin`，SHA256 `44bbed47c084f844122f76678d35e4d3eb44e0abfbd379bf911e5f4d8571e446`，与完整备份前缀逐字节相同。清单和原始读数在同目录 `flash-before-yaw-rc.json`、`flash-before-blocks/`、`flash-backup-console.log`、`backup-verify.log`。新 ELF 的 Flash 装载段止于 `0x0804aca8`，低于参数起点 `0x080c0000`。

使用 `openocd_flasher.py --artifact <本次ELF> --interface cmsis-dap --target <本次目标cfg> --no-detect -v` 烧录。脚本报告“烧录成功，校验通过”，但随后自身访问未定义的 `args.no_save_profile` 抛出 `AttributeError`，**脚本最终退出 1**；因此不能只凭脚本报告宣称验证完成，原始输出见 `flash-candidate.log`。独立 `verify_image` 首次因 CPU 未 halt 报 `not halted (start target algo)`，第二次请求 halt 时目标状态异常并报 `Failed to write memory at 0x20000034`；这两次均未作为成功证据，也未重复烧录。随后用不执行目标端校验算法的 OpenOCD `dump_image` 只读回读：前 306344 字节与本次构建生成的 BIN **逐字节相同**，SHA256 均为 `1aa0b43eb69457e3544ada921e7c71c919e7ebf79a5d33d4ed4083ff14c36785`；新头部含 Build ID `a443196dfcbcb2c8dfff778547c4229cba78dc3d`、不含旧 ID。参数区 262144 字节与烧录前备份逐字节相同，摘要仍为 `413f4da1afa9483a6bf156cb7124f05276927eb843ce5d040c85725257120de4`。原始文件为 `postflash-code.bin`、`postflash-head-readonly.bin`、`postflash-parameters.bin`，逐项比较记录在 `postflash-readback-check.json`；回读命令退出 0。由独立读回相等判定板上代码和参数正确，不把失败的 `verify_image` 写成通过。

首轮静态脚本读到 tick 固定 151918、功能和电机参考为 0，脚本退出 1。Telnet `targets` 确认 CPU 为 `halted`，这是前述失败的 halt／校验会话留下的状态；执行 `reset run` 后再次 `targets` 读到 `running`。随后按**新 ELF** 的符号地址三次只读：tick 8063→8392→8721，READY 均为 1，视觉接收计数 0、云台功能许可 0、两路摩擦轮参考和拨弹参考均为 0；另读到急停 0、故障标记 0、视觉 CRC 错误 0、发送丢弃 0。原始记录为 `postflash-static-console.log`（停核时失败）、`postflash-resume.log`、`postflash-static-console-after-resume.log`、`postflash-static.jsonl`、`postflash-faults.json`。执行器断电导致反馈汇总位为 0，不能用此证明带电反馈正常。检查后关闭 OpenOCD。

若需恢复旧代码，先重新确认四类执行器断电，并备份届时的参数，再从 `0x08000000` 烧回 `flash-before-code.bin`，核对代码与当前参数区；完整备份含当时参数，不应不经确认整片覆盖。恢复烧录未实际执行。新版人工 pitch 是否不再掉下、右中左下是否真实只使能云台、视觉 yaw 是否改善，均尚未带电验证。
补录现场证据、更新教学文档和 TODO 后执行 `verify.py --fast`，退出 0：241 项通过、4 项跳过；原始输出为 `build/MC02-0171-yaw-rc-candidate/verify-fast-postflash.log`。

## 2026-12-07 新版仅云台遥控试验出现顿挫，停止带电复测

新版静态检查后，现场确认仅云台三轴接电，摩擦轮、拨弹、底盘断电，空仓限流、行程无障碍、遥控在线且有人可立即断电；操作者自行拨动遥控，DAP 只读采样 18 秒，程序 `build/MC02-0171-yaw-rc-candidate/capture_manual_gimbal.py` 退出 0，保存 `manual-gimbal-live.jsonl` 共 87 组及 `manual-gimbal-trace.svg`。采样开始时回中完成位已经为 1，**没有捕获从下止点抬升的过程**。所有采样的运动模式为 4（独立云台）、功能位为 2（仅云台）、反馈汇总位为 7；视觉接收计数不变，摩擦轮及拨弹参考为 0。这些约 5 Hz 的点不能证明点与点之间没有短暂许可或反馈变化。

在该段里，云台任务收到的 yaw 目标范围约 −47.14°～+159.46°，增减均出现，最大连续目标变化接近配置的 120°/s；因此“右侧目标完全没有进入命令任务”与**已采到的时段**不符。但脚本没有同步记录实际 yaw、两台电机的目标／速度／电流，不能判断是大 yaw、小 yaw、机械阻力、控制分配或输入方向导致右转不足。操作者现场报告：独立云台档顿挫强烈，向右推摇杆时微动后顿住，向左可转；无碰限位或异响，现已切断云台执行器电源。该不良表现不能写成改进已验收。视觉大 yaw 8°／4° 新门限只在非空视觉目标标志置位时使用，本次纯遥控命令该标志为 0，不能直接把顿挫归咎于这个视觉门限。

pitch 的物理角按安装符号 `pitch_sign=-1` 换算；现场只读范围约 −23.56°～+2.12°，人工 pitch 命令约 −24.16°～+1.69°，同拍绝对误差中位数约 0.43°。操作者确认**未动 pitch 摇杆**，所以约 24° 的 pitch 命令变化需要继续查遥控原始通道、任务状态或重新取当前姿态的条件；现有低频采样不能据此断言是闭环抖动。先前我把 IMU 原始 `+23.6°` 误述成物理抬头 `+23.6°`，已当场更正为物理约 `−23.6°`；该数也不是回中后上冲的证据。

在执行器全部断电后，经现场允许第一次只读遥控通道 15 秒，`capture_rc_channels.py` 退出 0、收 72 组、无线新帧序号增加 1065；该窗口左右摇杆原始值均为 0，左开关从 2 变 3、右开关为 2，未捕获预期的水平摇杆动作。原始输出 `rc-channels-live.jsonl`、`rc-channels-console.log`。操作者要求等其确认后再采集；本段未做带电重试，下一段记录其再次确认后的断电采集。

## 2026-12-07 断电复采定位独立云台偏角停转，并完成第二版离线候选

操作者再次确认后，仅以 DAP 只读采集 15 秒，未发送控制帧，四类执行器始终物理断电。`capture_rc_channels.py` 退出 0，`rc-channels-second.jsonl` 保存 71 组，无线新帧序号增加 1057。操作者只推动左摇杆水平轴：水平原始值 `rocker_l_` 为 −660～+660，竖直 `rocker_l1` 却为 −158～+114；71 组里 27 组竖直绝对值超过原有 30 死区，9 组超过 100；这 27 组均伴随绝对值至少 300 的水平输入，且竖直幅度不足水平的三分之一。两个开关始终为左下、右中（数值 2、3）。这能说明命令任务收到非零竖直通道，尚不能区分摇杆机械、发射机混控或 DBUS 解码哪个环节引入。

水平值连续保持 −660 的约 9.5～12 秒内，yaw **目标**升至约 109° 后不再继续增加；无线新帧和 pitch 目标仍更新。源码显示 `INTEGRATED_GIMBAL_ONLY` 被错误映射成 `VEHICLE_PLAN_FOLLOW`：大 yaw 相对车头 40° 后减小向外目标速率，70° 时归零，以等待底盘追随；但独立云台档不请求底盘，偏角不会被底盘消除。现场所说“接近 ±90° 后停住”与这项软件规划限制相符，不能据此断定机械恰在 ±90° 卡住。首次带电记录未采两只 yaw 电机实测，故目标停住之外的顿挫原因仍未穷尽。

第二版候选新增独立云台规划模式，不请求底盘速度，也不套用底盘跟随档的 40°～70° 向外减速。对水平主导的输入，水平绝对值至少 300 且竖直绝对值不足其三分之一时，忽略该拍竖直输入；明显的斜向操控仍可调 pitch，但大幅水平动作时小幅刻意竖直微调也会被忽略。先在主机测试中重现旧逻辑的偏角停转，再以大 yaw 相对车头约 100°、水平满杆及竖直串扰 −158 验证 yaw 目标仍增加、pitch 不被带走、底盘目标为零；整车命令层两个配置也做了对应测试，纯规划测试另覆盖相反方向和正向竖直串扰。`verify.py --host` 的 Debug／Release 各 945/945 项通过，原始日志 `build/MC02-0171-gimbal-only-fix/verify-host.log`；`verify.py --firmware` 退出 0，原始日志同目录 `verify-firmware.log`；`verify.py --fast` 241 项通过、4 项跳过，原始日志同目录 `verify-fast.log`。这些都是本次未烧录代码的离线结果。

目标 `Basic_Framework_MC02_commissioning_integrated_aim.elf` 已单独 ARM 构建及 profile 检查，均退出 0。保留 ELF `build/MC02-0171-gimbal-only-fix/firmware-gimbal-only-fix.elf`，SHA256 `a27ecee74e10e5a0e53cb9a98b83b28b4256bd71cabfeab959f447d77b422ebb`，Build ID `3537862c8b43c4f96d03a974c862c13e8da50df8`。**未烧录第二版，也未在带电状态验证**；板上仍是第一版 SHA256 `c9520288…e3dce70`。在当时，绕过 70° 停转后的线缆与机械安全行程尚待现场确认，故未安排越界动作。若日后获准烧录，先重新确认执行器全断电、保留板上当前 Flash 与参数备份，再按短时、有限角度的试验逐级验证，并同步采集大小 yaw 电机实测及参考。原始只读记录和首次带电目标图均在 `build/MC02-0171-yaw-rc-candidate/`；第二次断电采集的四轨图为 `build/MC02-0171-gimbal-only-fix/rc-channels-second.svg`，其中 yaw 是命令目标，不是电机实测。

随后操作者确认大 yaw 可连续旋转、无缠线；这是现场提供的机械条件，尚非由本次 DAP 或软件测得。首次带电试验出现顿挫，因此即使机械可连续转动，第二版仍需单独授权烧录，并从短时、小角度试验起步。

## 2026-12-07 第二版完整备份、烧录与断电静态读回

现场再次确认云台、摩擦轮、拨弹、底盘执行器均物理断电，主控板和 DAP 供电、遥控在线双下，`standard_mpc` 与其他串口程序关闭；授权完整备份、烧录 SHA256 `a27ecee74e10e5a0e53cb9a98b83b28b4256bd71cabfeab959f447d77b422ebb` 的第二版并只做静态检查。探针单次连接探测退出 0；本轮没有发送 SP 帧、打开相机或给执行器接电。

烧录前，OpenOCD Telnet 从 `0x08000000` 起分 16 块读出整片 1048576 字节 Flash，每块 65536 字节，脚本退出 0。合并文件 `build/MC02-0171-gimbal-only-fix/flash-before-gimbal-only.bin` SHA256 为 `912b1f1978ad1ba08b7de0f8894c33d79ebcd20649d6640b98ff019c2621f64d`；逐块长度与 SHA256 再核对、重新拼接与合并文件逐字节相同。备份前 306344 字节与上一版烧录后的只读代码逐字节相同，含旧 Build ID `a443196dfcbcb2c8dfff778547c4229cba78dc3d`。末尾参数区 262144 字节 SHA256 `413f4da1afa9483a6bf156cb7124f05276927eb843ce5d040c85725257120de4`。另存待恢复用的前 786432 字节 `flash-before-code.bin`，SHA256 `e7af52a55394d5c8e6dd4f56aa08961e7dd71909c65b72a6fbfe4f6c6bd13e71`。清单及原始输出为 `flash-before-gimbal-only.json`、`flash-before-blocks/`、`flash-backup-console.log`。

调用 `openocd_flasher.py --artifact build/MC02-0171-gimbal-only-fix/firmware-gimbal-only-fix.elf --interface cmsis-dap --target build/MC02-0171-ramp-flash/openocd_target.cfg --no-detect -v`。工具先报告“烧录成功，校验通过”，之后仍因自身读取不存在的 `args.no_save_profile` 抛 `AttributeError`，**脚本最终退出 1**；原始输出为 `flash-candidate.log`。没有把脚本的成功字样或失败退出单独当成 Flash 结论。独立 OpenOCD 只读回前 306408 字节，与新 ELF 转出的 BIN 逐字节相同，SHA256 均为 `7b796c1a846ef1b55cf63428beae65325ab1f38913e37a06b6cb98ff5dcc725f`；新 Build ID `3537862c8b43c4f96d03a974c862c13e8da50df8` 在头部，旧 Build ID 不在。参数区 262144 字节与本次烧录前备份逐字节相同。`readback_after.py` 退出 0，结论和原始回读在 `postflash-readback-check.json`、`postflash-code.bin`、`postflash-parameters.bin`、`postflash-readback-console.log`。

按新 ELF 的符号地址只读三次，MCU tick 343994→344351→344743，READY 均为 1、视觉接收计数 0、云台及发射功能许可 0、两只摩擦轮与拨弹参考均为 0；急停、故障、视觉 CRC 错误和发送丢弃计数均为 0。`read_postflash_static.py` 和 `read_postflash_faults.py` 均退出 0，原始数据为 `postflash-static.jsonl`、`postflash-faults.json`。这只证明板上版本、参数及静态运行状态，不能证明带电 yaw、pitch 已改善。已关闭 OpenOCD，会后继续保持执行器断电。

如需恢复烧录前的第一版代码，先重新确认四类执行器断电，另行备份届时参数，再将本次 `flash-before-code.bin` 从 `0x08000000` 烧回并读回核对；**不要直接整片覆盖当前参数区**。恢复尚未实际执行。第二版的独立云台效果须在新的现场许可下从短时、小角度试验起步，同时记录大小 yaw 的参考与实测；没有这一步就不能把“目标不再被软件停住”写成“电机已经跟上”。

## 2026-12-13 相机自瞄时云台许可反复切换

用户报告相机自瞄期间云台反复使能、撤销，且左开关中、右开关下比双下更明显。提醒先停止 SP 发送并物理切断执行器电源；截至本段记录，尚未得到这次事故后的断电确认，因此本轮不再进行带电动作或烧录。

只读 DAP 使用板上当前 ELF `a27ecee7…22ebb` 的符号地址，头部 4096 字节与该候选一致；约 7878 ms 的 30 组采样里，遥控序号增加 563，视觉合法接收计数增加 169，CRC 错误没有增加，云台反馈汇总均为 7，急停与故障为 0。采到的运动模式始终为 0（人工运动未选中），功能许可只有 2、6；**这次未读取遥控开关原始值，无法确认是双下，也没有直接采到左中右下档或在这些低频点看到许可归零**。`integrated_commit_last_failure_diag` 一直为 9，但停机计数没有增加，这个编号是历史值，不能认定当前仍在第 9 步失败。功能值 6 表示采样时发射功能也曾获得许可，故要求停止所有 SP 发送并切断执行器电源。原始记录为 `build/MC02-0171-enable-chatter-20261213/readonly-live.jsonl`、`readonly-summary.json`、`capture-console.log`，只读会话已关闭。

代码层找到两处相邻问题。视觉 `ReadVision` 在最后一帧超过 50 ms 后不再选择目标；原间隙保持却同时要求接收器的 `has_valid_frame` 已清除、帧龄不超过 300 ms 且开关双下。生产接收器到 300 ms 才清标志，故 50～300 ms 的保持条件通常不成立；这一点**也影响双下**，不能单凭它解释用户感到的档位差异。左中右下还被原档位条件排除，并在有新视觉帧且底盘命令有效时，每拍先撤销云台话题再发布视觉云台目标；双下没有这一步。该撤销发生在关中断后的提交段，成功同拍重发时不一定能被云台任务读到，但它是不必要的状态变化，提交失败时会留下撤销。主机命令任务测试把接收器标志改为真实的 300 ms 时序：旧代码在 60 ms 保持断言失败；另一个测试在左中右下连续视觉帧时读到每拍重复撤销，修正前退出 1，报 `line 237: invalidations[1]==chassis_vision_gimbal_revokes`。候选按帧接收时刻保持云台至 300 ms，并在视觉仍接管时不做逐拍撤销；新鲜目标仍只用 50 ms，过期后停止发射，遥控掉线仍急停。此为离线候选；板上仍是上述 ELF，现场消抖效果尚未验证。

最终代码的定向 `commissioning_integrated_aim_test` 退出 0。`verify.py --host` 退出 0，Debug／Release 各 945/945 项通过，原始日志为 `build/MC02-0171-enable-chatter-20261213/verify-host-final.log`；`verify.py --firmware` 退出 0，日志为同目录 `verify-firmware-final.log`。目标 `Basic_Framework_MC02_commissioning_integrated_aim.elf` 的 ARM 构建与 profile 检查均退出 0，检查识别为 commissioning/single/integrated_aim/USB。保留候选 `build/MC02-0171-enable-chatter-20261213/firmware-gap-fix.elf`，SHA256 `0e24440a863b5fa943b2fd88a369bc82e636b42cc6d7ce0d6a66b25c23d54e5f`，Build ID `dfdf3de322ea011c155cea66402e1f0529d8e3f4`；原板上 ELF SHA256 `a27ecee74e10e5a0e53cb9a98b83b28b4256bd71cabfeab959f447d77b422ebb` 未覆盖。新 ELF **未烧录**，不能把离线测试算作现场动作验收。

`PYTHONPATH=/mnt/d/RoboMasterRelated/OpenSourseProject/developing/tools/referee_sim python3 tools/workflow/verify.py --no-wsl --fast` 退出 0：241 项通过、4 项跳过；日志为同目录 `verify-fast-final.log`。未写入板上 Flash，也未做恢复烧录；若需要回到原板上版本，保留的原 ELF 可在重新确认执行器断电并备份当前 Flash 后按原烧录流程恢复，恢复操作本轮未验证。

## 2026-12-13 整车自瞄修正版备份、烧录与静态检查

现场确认云台、摩擦轮、拨弹、底盘执行器全部物理断电，主控板与 DAP 供电，遥控在线双下，`standard_mpc` 和其他串口发送程序关闭；授权完整备份、烧录和断电静态检查。候选仍是完整 `commissioning_integrated_aim` 整车 ELF，SHA256 `0e24440a863b5fa943b2fd88a369bc82e636b42cc6d7ce0d6a66b25c23d54e5f`，不是另一个仅云台构建。OpenOCD CMSIS-DAP 探测退出 0；这条命令的日志没有输出预期的 `mdw` 数值，因此不把它算作烧录前 Flash 读取证据。

保持 MCU 运行，用 OpenOCD Telnet `dump_image` 从 `0x08000000` 分 16 块读出整片 1048576 字节 Flash；`backup_live_flash.py` 退出 0。独立重拼 16 块、逐块核对长度与 SHA256、再与合并文件比较，全部相同。备份 `build/MC02-0171-gap-flash-20261213/flash-before-gap-fix.bin` 的 SHA256 为 `45b586d8107aa4ff4890d55f6be142b1819812445a6cd0cefcfe0fa440c7f7da`；其前 306408 字节与上一版 `candidate-code.bin` 逐字节相同，旧 Build ID `3537862c8b43c4f96d03a974c862c13e8da50df8` 存在。另存参数区之前 786432 字节的 `flash-before-code.bin`，SHA256 `e56eee42756e90e06214443425299689ba5028d68eaaf8e25c8906ea5041f240`。参数区 SHA256 为 `413f4da1afa9483a6bf156cb7124f05276927eb843ce5d040c85725257120de4`。原始分块、控制台和核对结果分别见同目录 `flash-before-blocks/`、`flash-backup-console.log`、`backup-verify.json`。

关闭备份会话后，运行 `openocd -f interface/cmsis-dap.cfg -f build/MC02-0171-ramp-flash/openocd_target.cfg -c "program <候选ELF> verify reset exit"`，退出 0，日志含 `Programming Finished`、`Verified OK`、`Resetting Target`，原始输出为 `flash-program-verify.log`。随后重新连接 DAP，只读回前 306456 字节：与候选 ELF 转出的 BIN 逐字节相同，SHA256 均为 `23f972e9d84ed3f09dec513ac65187f80f8ba2f337801eeeab8016d38e12bf86`。新 Build ID `dfdf3de322ea011c155cea66402e1f0529d8e3f4` 存在，旧 Build ID 不在。重读参数区 262144 字节与本轮烧录前备份逐字节相同；`readback_after.py` 退出 0，结果为 `postflash-readback-check.json`，原始文件为 `postflash-code.bin`、`postflash-parameters.bin`、`postflash-readback-console.log`。这两项独立比较确认板上代码与参数，不只依赖烧录程序的成功提示。

按新 ELF 符号地址做三次断电静态读取，MCU tick 为 258950→259297→259647，READY 均为 1，视觉接收计数与云台、发射功能许可均为 0，两只摩擦轮及拨弹参考均为 0；急停、故障、视觉 CRC 错误及发送丢弃计数均为 0。`read_postflash_static.py`、`read_postflash_faults.py` 均退出 0，原始记录为 `postflash-static.jsonl`、`postflash-faults.json` 及相应 console 日志。`feedback_final=7` 只表示本轮采到反馈汇总，不代表执行器接电。检查后已关闭 OpenOCD；本轮没有启动相机、发送 SP 控制帧或进行带电动作。新固件是否消除左中右下的云台反复卸力，仍待另行确认现场条件后复测。

若要恢复烧录前的代码，先再次确认四类执行器断电，并备份届时参数；用 `flash-before-code.bin` 从 `0x08000000` 烧回代码区，再独立读回核对，**不要直接整片覆盖现有参数区**。`flash-before-code.bin` 已重新打开，与本次完整备份的前 786432 字节逐字节相同，记录为 `restore-copy-verify.json`；恢复烧录本身没有执行。

更新现场记录、TODO 和第 38 篇学习笔记后运行 `verify.py --fast`，退出 0：241 项通过、4 项跳过；原始输出为同目录 `verify-fast-postflash.log`。

## 2026-12-14 正前方装甲板触发 yaw 大幅反向回转

现场报告识别正前方装甲板后，云台从上往下看突然逆时针回转。操作者确认 `standard_mpc` 已停止，云台、摩擦轮、拨弹、底盘执行器已物理断电，主控板和 DAP 仍供电；未报告碰限位、线缆拉扯或异响。本轮仅连接 CMSIS-DAP 只读，不发送 SP 帧、不停止 MCU、不复位、不烧录，也不运行相机。板上仍是前一版整车自瞄 ELF，SHA256 `0e24440a863b5fa943b2fd88a369bc82e636b42cc6d7ce0d6a66b25c23d54e5f`；读回的 Flash 前 4096 字节与该 ELF 的代码前缀相符，前缀 SHA256 `715b815f8ec08f9f4d4175adbacdc9af83a7adefa15d9e622692a59af42f2e81`。

DAP 三次样本的 MCU tick 从 1580283 增至 1580946，合法视觉接收计数均为 2501，yaw 连续角末值约 −196.997°，摩擦轮和拨弹参考均为 0。功能许可为 2，不能写成“软件完全失能”；它可能来自当前遥控档位，本轮没有读取开关原始值。旧静态脚本因预设功能许可必须为 0，在打印三次真实读数后以 `AssertionError` 退出 1；原始控制台及离线换算分别为 `build/MC02-0171-yaw-wrap-20261214/dap-static-console.log`、`dap-yaw-analysis.json`。计数未增长说明这些样本没有抓到事故下行，故无法证明那一瞬间上位机发送的具体 yaw。DAP 会话已关闭。

源码核对发现 ROI `tasks/auto_aim/planner/planner.cpp` 用 `tools::limit_rad()` 将下行 yaw 放在 ±180°；MCU `application/gimbal/gimbal.c` 的 `ComputeThreeAxisYawRefs()` 却把它直接当成与 `ins.yaw_total_rad` 同一圈的连续角。若当前为 −197°，ROI 下发同朝向的 +163°，旧代码会把差值算成 +360° 并交给双 yaw 分配。这是与现象吻合、在代码中可复现的跨圈错误；相机外参、电机方向和实际闭环仍须在带电复测中分别核对。

回归先在生产 `GimbalTask()` 路径构造“当前 −197°、视觉 +163°”输入，旧代码给出错误的大 yaw 电机参考，定向命令 `integrated_gimbal_test vision-wrap` 退出 1，失败断言在 `tests/host/gimbal_three_axis_test.c:491`，原始输出 `build/MC02-0171-yaw-wrap-20261214/red-test.log`。候选仅在 `vision_tracking` 为真时用 `remainderf` 选取距离当前连续 yaw 最近的等价角；人工和空目标路径保持原样，并拒绝非有限角度。相同定向命令修复后退出 0，+5° 目标使小 yaw 参考朝同一侧微调，见 `green-test.log`。`verify.py --host --build-root /home/mc02/build/yaw-rc-candidate` 退出 0，Debug／Release 各 946/946 项通过，`verify-host.log`；`verify.py --firmware` 退出 0，`verify-firmware.log`。单独 ARM 构建完整 `commissioning_integrated_aim` 目标退出 0，profile 检查识别为 commissioning/single/integrated_aim/USB，见 `build-aim.log` 与 `check-aim-profile.log`。

保留原 ELF `build/MC02-0171-yaw-wrap-20261214/firmware-gap-fix.elf`；本次候选为同目录 `firmware-yaw-wrap.elf`，3780276 字节，SHA256 `ae2cddcf718096ed717382a9737202aacc4be0aee1c6e4d6b08e1c108134d4fd`，Build ID `5f5a29ec452642c523c693ec1b0e9d7fc1593a2e`。**截至此处的离线阶段，候选尚未烧录，也未做带电相机跟踪试验；后续烧录见下一节。** 上板前须重新核对四类执行器物理断电、遥控双下、上位机关闭，并获准完整备份 Flash；带电复测另行确认，仅给云台接电且同步记录下行 yaw、IMU 连续 yaw、大小 yaw 电机参考与反馈。已有离线回归不能宣称现场问题已消失。

## 2026-12-14 跨圈修正版完整备份、烧录与异常静态输入

上述离线候选完成后，现场另行确认四类执行器物理断电、主控板和 DAP 供电、遥控在线双下、视觉及串口程序关闭，并授权完整备份、烧录及断电静态检查。OpenOCD CMSIS-DAP 以 100 kHz 连接；`backup_live_flash.py` 从 `0x08000000` 起分 16 块只读整片 1048576 字节 Flash，退出 0。`verify_backup.py` 独立核对每块长度、重新拼接、旧代码前缀及旧 Build ID，均相符。备份 `build/MC02-0171-yaw-wrap-20261214/flash-before-yaw-wrap.bin` SHA256 `6f8812632dacefbb44b52c06fe3ed5e0f2a02f6334bfc58839c7513b91c9887e`；参数区 SHA256 `413f4da1afa9483a6bf156cb7124f05276927eb843ce5d040c85725257120de4`。另存只含参数区以前 786432 字节的 `flash-before-code.bin`，SHA256 `fe36502e4abcd2f99aa688e18ff2475aa2916dda285aa70a11cc6bb36f52e928`，与完整备份前缀逐字节相同。原始分块、控制台和独立检查在同目录 `flash-before-blocks/`、`flash-backup-console.log`、`backup-verify.json`。

重新核对 ELF SHA256 后，执行 `openocd -f interface/cmsis-dap.cfg -f build/MC02-0171-ramp-flash/openocd_target.cfg -c "program build/MC02-0171-yaw-wrap-20261214/firmware-yaw-wrap.elf verify reset exit"`，退出 0，原始日志 `flash-program-verify.log` 包含 `Programming Finished`、`Verified OK`、`Resetting Target`。随后独立 DAP 只读回前 306552 字节：与新 ELF 转出的 `candidate-code.bin` 逐字节相同，双方 SHA256 均为 `ca7823f56e1ac498b7c66dc30ef5653f3a8d1c11bcf6265533fd76b55c99732c`；新 Build ID 存在、旧 ID 不在。参数区 262144 字节与烧录前逐字节相同。`readback_after.py` 退出 0，证据为 `postflash-readback-check.json`、`postflash-code.bin`、`postflash-parameters.bin` 及相应原始日志。

首次静态检查**未符合预期**：`read_postflash_static.py` 在打印三组读数后因原定“功能许可和电机参考为零”的断言退出 1。样本里视觉接收计数 1494→1502，功能许可为 6、2、6，曾见非零摩擦轮目标 `±628.3185`，拨弹目标为 0；这些是 MCU 软件请求，不能当作电机已实际转动。立即提醒现场切断全部执行器电源并停止发送，暂停后续测试。操作者回复已全部断电、停止发送，现场无机构运动或异常；此后仅重做只读检查。保留首次原始记录 `postflash-static-before-stop.jsonl`、`postflash-static-console.log`，不以“烧录校验通过”掩盖这次异常输入。未证实发送源具体是哪个进程，不能把它归因于 `standard_mpc`。

停止发送后的三次样本中，MCU tick 302984→303663，视觉接收计数均为 2083，云台／发射功能许可及两轮、拨弹参考均为 0，`read_postflash_static.py` 退出 0；故障、急停、视觉 CRC 错误和上行丢弃计数均为 0，故障脚本也退出 0。原始记录为 `postflash-static-after-stop-console.log`、`postflash-static.jsonl`、`postflash-faults-console.log`、`postflash-faults.json`。DAP 会话已关闭。本次确认的是板上版本、参数未变和发送停止后的静态状态，**没有验证识别装甲板时 yaw 的实际转向**；现场保持执行器断电，带电相机复测需再次确认条件并单独授权。

若需恢复烧录前的代码，先再次确认四类执行器断电并备份届时参数，再把本次 `flash-before-code.bin` 从 `0x08000000` 烧回，独立读回比较；不要用整片备份覆盖当前参数区。恢复操作未执行，不能标作已验证恢复。

文档、TODO 和教学笔记更新后，`verify.py --fast` 退出 0：241 项通过、4 项跳过，原始输出为 `build/MC02-0171-yaw-wrap-20261214/verify-fast-postflash.log`。

## 2026-12-14 miniPC 发帧期间的云台失能与拨弹停顿

操作者说明 MCU 虚拟串口已接到另一台 miniPC；本机只能通过 DAP 只读，不能把本机没有打开串口解释为视觉停止。用户确认空仓无弹、执行器可由现场人员立即断电，并明确 miniPC 仍在发帧；本轮没有从本机发 SP 帧、启动相机、烧录或让执行器动作，也没有得到四类执行器的准确供电清单。OpenOCD CMSIS-DAP 以 100 kHz 连接并在采样后关闭。只读脚本与原始数据在 `build/MC02-0171-loader-20261214/`：`read_rc_shooter.py`、`rc-shooter-initial.jsonl`、`rc-shooter-feedback.jsonl`、`rc-shooter-readonly.jsonl`、`read_feedback_plan.py`、`feedback-plan.json` 及控制台日志。解析地址使用当前板上跨圈 ELF `build/MC02-0171-yaw-wrap-20261214/firmware-yaw-wrap.elf`，本轮未改板上程序。

最后一组连续样本中，视觉合法帧计数 8292→8357，无线帧序号 126490→126657；遥控左、右开关均为 3（中档），READY=1、运动档=2、故障=0、急停=0。曾读到视觉诊断 3（mode 2），但功能许可只为 0 或 1；云台反馈汇总及最终值均为 5，缺云台位 2。姿态话题年龄约 2～3 ms。电机表 index 4 是 CAN1 ID 5 的大 yaw，要求有效多圈位置，最后被采集器接纳的来源时刻 435111 ms，而该次 MCU tick 约 1846222 ms；其 CAN 反馈序号仍增长、速度和电流有效，但 `output_position_trusted=0`。index 5 小 yaw 为 CAN2 ID 6，不要求多圈位置，采集器接纳时刻约 1845779 ms。断点定位是大 yaw 多圈位置失信后云台反馈不满足许可，而非遥控中/中本身禁止云台或视觉帧没有解析；CAN 断续的现场根因尚未确认。DAP 一次顺序读取耗时约数百毫秒，因此同组脚本前后时间与单台电机反馈的表面年龄不可直接当成 CAN 延迟证据。

旧 `LoaderReferenceAim()` 以双轮到速并稳定 100 ms 为拨弹条件，mode 2→1 立即停拨弹；最终提交又要求当拍 mode 与 `feed` 完全一致。旧接收器 `VisionExpireIfStale()` 在整车自瞄构型仍按 50 ms 清 `has_valid_frame`，所以只改命令任务的 300 ms 发射保持不能生效。候选针对三轴云台在停止命令已发、**大 yaw** 速度和电流反馈新鲜且速度连续低于 0.2 rad/s 100 ms 后才调用 `DJIMotorRebaseReference()`；它不在运动中重建或绕开反馈许可。发射候选将首次 mode 2 作为送料锁存起点，mode 1/2 继续，mode 0、USB 离线、遥控或反馈／许可失败清除；双轮到速只保留诊断。接收器仅对整车自瞄构型把合法档位保存至 300 ms，云台角度目标仍只用 50 ms。

定向主机回归先观察旧实现失败：`integrated_gimbal_test big-rebase` 断言失败，`gimbal-red-test.log`；旧发射测试断言失败，`shooter-red-test.log`；旧命令任务 50～300 ms 保持测试失败，`cmd-red-test.log`；新增真实接收器边界测试在 51 ms 读到无效帧，`vision-expiry-red.log`。修正后对应测试均退出 0，见 `gimbal-green-test.log`、`shooter-green2-test.log`、`commissioning_integrated_aim_test.log`、`vision-expiry-green.log`。首次全量主机构建因单板测试替身缺 `DJIMotorRebaseReference` 链接失败；将重建逻辑限定在三轴整车构型后重跑通过。一次单独 ARM 构建通过，但 profile 检查误用了不存在的 `--integrated-aim` 参数，退出 2；改用 `--commissioning-target integrated_aim --vision-transport usb` 后退出 0，均保留 `build-aim.log` 和 `check-aim-profile.log`。

最终 `verify.py --host --build-root /home/mc02/build/yaw-rc-candidate` 退出 0，Debug、Release 各 947/947 通过，原始日志 `verify-host.log`；`verify.py --firmware` 退出 0，日志 `verify-firmware.log`。单独 ARM 构建完整 `Basic_Framework_MC02_commissioning_integrated_aim.elf` 通过，profile 检查识别 commissioning/single/integrated_aim/USB。候选复制为 `build/MC02-0171-loader-20261214/firmware-loader-gimbal.elf`，3780636 字节，SHA256 `61dbd7cbd0764fffd8ffa8ebfa263d0b2dfe5bbcf09bcfccc475959e6eca1e44`，Build ID `cd91ee8edb9291477b5d7fe91dabb23a820b9ce6`。`verify.py --fast` 在 TODO 和本证据补充后复跑退出 0，241 项通过、4 项跳过；原始日志为 `verify-fast-final.log`。**此候选尚未烧录，300 ms 连续送料与大 yaw 重建均没有带电实测。**下一步须先确认全部执行器物理断电、miniPC 停止发送且主控/DAP 供电，再另获准备份、烧录和静态检查；带电云台与拨弹试验还需分别确认供电、空仓、限流及现场断电手段。

## 2026-12-14 连续送料候选的备份、烧录与中止的遥控试验

用户确认四类执行器物理断电、主控板和 DAP 供电、miniPC 停止发送，并授权完整备份、烧录和断电静态检查。第一次 `backup_live_flash.py` 在 `0x0804C2C0` 因 `Failed to read memory` 中断，第 5 块只得 49152 字节，脚本退出 1，**未烧录**；随后 OpenOCD 一次初始化报 `CMD_INFO failed`。操作者重新检查探针与供电并允许从失败块继续只读备份；第二次连接成功，跳过已核对完整的前 4 块，重读第 5～16 块。`flash-backup-console.log` 保留两次输出。合并的完整 1048576 字节 `flash-before-loader.bin` SHA256 `1fc341078d5af1278b8e44dd2ceef7b4d4008e064c213360d8192e21ad4b5de7`；独立重拼 16 块、比较旧候选代码前缀和 Build ID `5f5a29ec452642c523c693ec1b0e9d7fc1593a2e` 均通过，`verify_backup.py` 退出 0。参数区 SHA256 `413f4da1afa9483a6bf156cb7124f05276927eb843ce5d040c85725257120de4`。只含参数区以前 786432 字节的恢复副本 `flash-before-code.bin` SHA256 `4ff729787bd1fefc446fc008e410650d663ed13d19826bb8032735a5d8a96d64`，未执行恢复烧录。

烧录前只读发现遥控实际为左中右中（3、3），与口头“双下”不符，因此没有立即烧录。操作者调整后，第二轮 5 组 DAP 样本均为双下（2、2）、视觉接收计数不变、功能许可 0、两轮及拨弹目标 0；`preflash-switch-confirm.py` 退出 0。重新核对候选 ELF SHA256 `61dbd7cbd0764fffd8ffa8ebfa263d0b2dfe5bbcf09bcfccc475959e6eca1e44` 后，执行 `openocd ... program firmware-loader-gimbal.elf verify reset exit`，退出 0，日志含 `Programming Finished`、`Verified OK` 和复位。独立 DAP 只读回 306888 字节代码，与新 ELF 转出的 `candidate-code.bin` 逐字节一致，SHA256 均为 `10e8f031dac8ffddaf24c82663974c33e8234e83d5a7c1816dcabb54549f6fed`；新 Build ID `cd91ee8edb9291477b5d7fe91dabb23a820b9ce6` 存在，旧 ID 不在。参数区 262144 字节与烧录前逐字节相同；`readback_after.py` 退出 0，详见 `postflash-readback-check.json`、代码／参数读回和原始日志。

新 ELF 的三次断电静态样本中 MCU tick 为 267759→268428，视觉接收计数、功能许可、两轮和拨弹参考均为 0，READY=1，故障、急停、视觉 CRC 错误及上行丢弃计数为 0。`read_postflash_static.py` 与 `read_postflash_faults.py` 均退出 0。此时执行器断电，云台反馈位 0 是预期条件，不能用于证明带电时恢复成功。

随后用户另行确认仅云台接电、其他三类执行器断电，空仓、限流、行程无障碍、有人可断电，并同意自行拨遥控做独立云台档；本机仍只用 DAP 读取。`capture_manual_gimbal.py` 首个样本就读到**左中右上（3、1）**，不是约定的左下右中：运动档 2、功能位 7、两轮软件目标 `+628.3185/−628.3185 rad/s`、拨弹目标 0。脚本据非云台功能目标立即停止，未继续 18 秒采样；`manual-gimbal-live.jsonl` 只有 1 组。该点还读到云台反馈位 7、回中完成位 1、pitch 约 −0.25°（IMU 原始角），但遥控档位不符，不能把它当成独立云台档验收或证明大 yaw 重建的长期稳定性。操作者确认随后拨回双下、切断全部执行器电源，现场无机构运动或异常。再次只读 3 秒的 14 组样本里摩擦轮和拨弹目标全为 0，功能采样值为 2；遥控开关从 2、2 变为 2、3，故不能声称这段一直保持双下。原始输出为 `manual-gimbal-console.log`、`postmotion-safecheck.jsonl`、`postmotion-safecheck-console.log`。已关闭 OpenOCD；**没有继续带电试验，也没有从本机向 MCU 发送控制帧**。持续送料的 mode 2 行为与视觉断线 300 ms 仍待现场逐级验证。

## 2026-12-14 相机联调 pitch 抽动的只读排查

操作者报告在 miniPC 自瞄时 pitch 上下抽动、DM pitch 时使能时失能。先要求停止视觉并切断四类执行器电源；操作者回复已停发、全断电且无碰限位、异响或线缆拉扯。本机只用当前板上 ELF `firmware-loader-gimbal.elf` 的符号地址连接 CMSIS-DAP 100 kHz，不发送 SP 帧、不烧录、不复位。首次四组只读样本 MCU tick 605125→606682，视觉计数均为 2707，遥控双下、功能许可 0、pitch 应用使能 0、力矩 0、`gimbal_pitch_same_ms_hold_diag=0`。DM 模式事件环 head=count=87；只读保存前 5120 字节。IMU 轨迹两个冻结槽的触发时刻为 316280、317708 ms，原因码均为 6（使能请求保持时安全控制代际变化），早于本轮后来出现的抽动；不能用它们直接判断最近一次 pitch 波动的 IMU 状态。

DM 环每条记录 40 字节，`event=1/7/4` 分别为使能命令排队、CAN 接受、DM 反馈确认使能；`event=9/3/8` 分别为应用停止本地闭环、失能命令排队、CAN 接受。首次保存的 87 条有效记录已有 14 组使能确认和 14 组应用停用，没有事件 5（DM 反馈主动撤销使能）或 6（使能失败）。这证明固件确实反复下达停机与重新使能，不是仅凭肉眼推断，也不能仅因没有 5/6 就排除 DM 反馈短时过期、CAN 缺帧或上游安全许可波动。具体是哪一个上层分支调用 `StopPitch()`，旧事件环没有记录。

操作者随后说明“正在测试、仅云台接电且已稳定”，要求先分析已有记录。此时 DAP 另三组只读显示视觉合法帧计数 2977→2991、mode 2、预提交功能值 6，说明 miniPC 仍在发帧；此前“已停发”并不适用于这一时段。`integrated_commit_last_failure_diag=9` 没有同步变化，`integrated_commit_park_count_diag=0`，所以不能把失败码 9 认作此刻故障。为避免继续抽动，没有安排新的带电动作。操作者最终确认再次停发并切断全部执行器电源；第二次只读 MCU tick 903850→905057，视觉计数稳定在 6843，遥控双下、功能许可及发射目标均为 0，pitch 使能与力矩为 0。DM 事件环 head=count=123；123 条有效记录共 20 次 DM 反馈确认使能、20 次应用停机，仍无事件 5/6。最近几次停机→重新确认使能间隔可短至 28、48、72 ms；20 段使能中 4 段不足 1 秒。原始证据和离线统计在 `build/MC02-0171-pitch-jitter-20261214/` 的 `pitch-static.jsonl`、`dm-mode-trace.bin`、`dm-mode-trace.json`、`failure-state.jsonl`、`after-stop.jsonl`、`dm-mode-trace-after-stop.bin`、`dm-mode-trace-after-stop.json`、`imu-header-console.log`、`analysis.json` 与各脚本／控制台日志。DAP 会话已关闭。

当前可确定的是**软件路径反复调用 DM 停止／失能**，这与现场看到的使能抖动相符；若停机经过 `StopAllAxes()`，还会清除 pitch 回中状态，并可能在下次使能时造成上下顿挫。尚未同步记录每次停机时的视觉帧龄、云台反馈位、IMU 新鲜度、命令话题状态和安全代际，不能在现有证据下把根因唯一归到上位机角度、CAN、IMU 或某个遥控档位。源码另有可复核的竞争窗口：mode 1/2 切到 mode 0 会撤销发射功能，`ControlPublishLocked()` 对失去的功能推进全局 `control_generation`；云台电机仍用旧代际参考，直到整车命令任务发布新云台目标。安全更新与新目标发布之间未由同一临界区覆盖，云台任务若恰好运行，可能按代际不符主动停止。它与 28～72 ms 的停用／重新使能间隔相容，但现有 DM 环没有 mode 与代际字段，不能证明实际每次都由此引起。下一步应先在全断电条件下添加或使用停机原因的内部短环记录，分别标记命令过期、三轴反馈／IMU 失效、许可代际变化及目标非法；离线验证后再按单独授权上板。不能以直接增大 PID 或放宽反馈有效期限代替定位。

本轮只改诊断记录、TODO 与学习笔记，没有修改或烧录固件。文档更新后 `verify.py --fast` 退出 0，241 项通过、4 项跳过；原始输出为 `build/MC02-0171-pitch-jitter-20261214/verify-fast.log`。

## 2026-12-14 低位目标抬头的代码复现与停机原因候选

本轮继续按“先查代码、实际动作另行确认”的范围工作；没有启动 miniPC 相机、向 MCU 发帧、接通执行器或烧录。当前板上仍是 Build ID `cd91ee8edb9291477b5d7fe91dabb23a820b9ce6` 的整车自瞄固件。已保存的 `sp-pitch-slew-target30-down.csv` 有 593 个合法下行帧，其中 223 个为目标档、370 个为全零 mode 0；目标并不连续。代码 `CommissioningIntegratedCmdTask()` 对全零帧把 yaw 锁在接管位置，却用 `current_aim.pitch=0` 发布 pitch。ROI 无目标会发送该帧，因此低位目标一旦暂时丢失，下位机就会主动要求抬回水平。这是与用户约定不符的确定代码问题；旧抓包不能证明最近一次低位装甲板恰在每个抬头瞬间丢识别，也不能证明使能／失能全部由此导致。

生产命令测试在旧实现上增加“实测原始 pitch 0.20 rad、从 mode 1 转为全零 mode 0”用例。运行 `cmake --build /home/mc02/build/joint-jitter-verify/host-debug --target commissioning_integrated_aim_test -j4 && .../commissioning_integrated_aim_test`，构建成功，执行在第 170 行 `fabsf(idle_pitch-0.20f*57.2957795f)<0.01f` 失败，退出 1。修正后同命令退出 0；测试还覆盖持续空帧时不跟着外力移动、50～300 ms 短间隙不回 0°，以及回中未完成时仍以 0° 为回中目标。实现仅在首次空目标取一次有效 IMU pitch；yaw 的既有锁定和非空目标限速不变。

旧 DM 事件环能证明软件停机，却没有分支原因。`gimbal.c` 候选增加 32 项只读 `gimbal_stop_trace`，每次从跟踪转为停机才记录一次：1 命令话题缺失／过期、2 明确失能、3 非有限目标、4 回中准备失败、5 三轴 yaw 计算失败、6 电机参考拒绝、7 pitch IMU／目标无效、8 DM 反馈过期只清力矩、9 外部停机。每项也保留时间、上一拍原始 pitch 命令、停机时原始 pitch 实测、命令代际、IMU／DM 反馈年龄与视觉跟踪标志。`integrated_gimbal_test vision-wrap` 检查“缺命令只记一次且保留上一拍视觉标志”，通过；完整主机 Debug／Release 各 947/947 通过，日志 `build/MC02-0171-pitch-jitter-20261214/verify-host-final.log`。该短环尚未在板上，不能拿旧 DM 环直接按新原因码解释。

下次实物判因需要先在四类执行器断电、miniPC 停发时备份并烧录候选，独立读回确认；之后仅云台接电，在空仓、限流和有人可立即断电条件下让现场人员启动短时相机试验。本机只用 DAP 读取新停机环、旧 DM 模式环和姿态／命令状态，不从本机发 SP。若再次抽动，应立即停发并断电，先读取已保存的事件，不靠持续带电等待故障。上板与带电步骤均未获本轮新授权，尚未执行。

本轮也对**仍在板上的旧固件**做了断电只读复核。OpenOCD `init` 后只读 RAM，不 halt、reset 或写内存，随后 `shutdown`，退出 0。约 1 秒内 `uwTick` 从 `0x002a9b11` 到 `0x002a9f4c`，视觉合法帧计数两次均为 `0x3639`（13881），DM 事件 head 两次均为 231，遥控开关读到 2、2，云台功能许可、pitch 应用使能和力矩均为 0。另读 5120 字节 DM 环，读取前后 head/count 均为 231/128，最近记录仍呈应用停机、请求失能、再次请求使能的序列；末条停机时间 1697578 ms，早于本次静态采样。原始输出 `build/MC02-0171-pitch-jitter-20261214/dap-static-20261214-followup.log`、`dm-trace-followup-console.log`，原始环与解析分别为 `dm-mode-trace-followup.bin`、`dm-mode-trace-followup.json`。这确认当前停发后的静态状态，不能还原最近一次带电抽动的上层停机原因。

最终整车自瞄候选为 `build/MC02-0171-pitch-jitter-20261214/firmware-idle-pitch-stop-trace.elf`，SHA256 `df4d13d935105e27c00325d513b445e2391d26be332f3c954d5ce182244e9afe`，Build ID `0df474b989610d5016fe6382216f1d71b07a9abb`。完整 `commissioning_integrated_aim` ARM 构建和 profile 核对均退出 0；链接报告 RAM 使用 126064/131072 字节（96.18%），32 项诊断环占用约 1280 字节。余量不大，现场仍要注意任务栈和日志负载；这一编译结果不能证明带电实时性。**该 ELF 只保存在本地，未写入 MCU。**

最终 `verify.py --host` 的 Debug／Release 各 947/947 项通过，原始日志 `build/MC02-0171-pitch-jitter-20261214/verify-host-final.log`；默认 `verify.py --firmware` 退出 0，日志 `verify-firmware-final.log`；`verify.py --fast` 241 项通过、4 项跳过，日志 `verify-fast-final.log`。这些仍是离线结果。

## 2026-12-14 空目标俯仰修正版备份、烧录与断电检查

操作者确认四类执行器全部物理断电、主控板和 DAP 供电、遥控在线双下、miniPC 停发，并授权完整 Flash 备份、烧录及断电静态检查；带电动作未获本轮授权。烧录前 OpenOCD 只读两次：视觉接收计数均为 `0x3bde`（15326），功能许可 0，遥控开关 2、2；无 OpenOCD 遗留进程。执行代码与参数复核时均未启动相机或发送 SP 帧。

`backup_live_flash.py` 从 `0x08000000` 分 16 块读出 1048576 字节，退出 0；`verify_backup.py` 逐块核对、重拼、确认旧代码前缀与旧 Build ID，退出 0。完整备份为 `build/MC02-0171-pitch-idle-flash-20261214/flash-before-pitch-idle.bin`，SHA256 `e10ba3383d662d5536acb48025c62fc40fc3678e9ef74091bb47a130ddc2151c`。参数区 SHA256 `413f4da1afa9483a6bf156cb7124f05276927eb843ce5d040c85725257120de4`；另存代码区恢复文件 `flash-before-code.bin`（786432 字节），SHA256 `b7aa6b4bf99c063f5840adb4561f60a3770e4e4179d86c16e44504e0f0c26c7e`，已确认与完整备份前缀逐字节一致。原始记录为同目录 `flash-backup-console.log`、`backup-verify.json` 和 `flash-before-blocks/`。

候选 ELF SHA256 再次核对为 `df4d13d935105e27c00325d513b445e2391d26be332f3c954d5ce182244e9afe`。执行 `openocd -f interface/cmsis-dap.cfg -f build/MC02-0171-ramp-flash/openocd_target.cfg -c "program build/MC02-0171-pitch-jitter-20261214/firmware-idle-pitch-stop-trace.elf verify reset exit"`，退出 0，日志含 `Programming Finished`、`Verified OK` 与 `Resetting Target`。其后独立通过 DAP 读回前 307544 字节：与 ELF 转出的 `candidate-code.bin` 逐字节相同，SHA256 `eb031a59ac68580df666eea552f24a50e5aa4a6e21d6456a7f80ce31096fc074`；新 Build ID `0df474b989610d5016fe6382216f1d71b07a9abb` 存在，旧 ID 不在。再读 262144 字节参数区，与备份逐字节相同。`readback_after.py` 退出 0，`postflash-readback-check.json` 及原始 BIN、控制台日志均在同目录。

按新 ELF 符号地址只读三次：MCU tick 324828→325738，视觉接收计数始终 0，遥控 2、2，功能许可 0，pitch 应用使能与力矩 0，两只摩擦轮及拨弹软件参考 0，故障及急停位 0；新增停机环 head 为 0。`postflash_static.py` 退出 0，原始输出为 `postflash-static-console.log`、`postflash-static.jsonl`。`feedback_final=7` 仅是反馈汇总读数，不能据此断言执行器已接电。检查后关闭 OpenOCD；没有进行任何带电动作。

恢复时须重新确认四类执行器断电、备份届时参数，仅将 `flash-before-code.bin` 写回 `0x08000000` 的代码区，再独立读回核对；不要用整片备份覆盖当前参数。**恢复烧录未实际执行或验证。** 当前只能确认新版本正确写入且静态状态符合预期；pitch 失能的现场原因和低位目标跟踪效果，须另行确认仅云台接电的短时试验后用新旧事件环对照判断。

文档与 TODO 更新后的首次 `python3 tools/workflow/verify.py --fast` 因 WSL 中缺少独立裁判模拟仓库的 `PYTHONPATH`，在 `test_referee_interaction_sim` 导入时报 `ModuleNotFoundError: referee_sim_app`，退出 1；原始日志为 `verify-fast-postflash.log`。改用 `PYTHONPATH=/mnt/d/RoboMasterRelated/OpenSourseProject/developing/tools/referee_sim python3 tools/workflow/verify.py --no-wsl --fast` 后退出 0，241 项通过、4 项跳过，日志为 `verify-fast-postflash-with-referee.log`。第一次失败是测试依赖路径问题，不是固件或文档检查通过的证据，也没有因此改动板上程序。

## 2026-12-14 本机相机、双向 SP 与 DAP 同步试验

板上仍是 SHA256 `df4d13d935105e27c00325d513b445e2391d26be332f3c954d5ce182244e9afe` 的空目标修正版。相机与 MCU CDC 接入 WSL，本机 DAP 只读；ROI `standard_mpc` 未修改，临时配置沿用 `standard4` 标定，`fire_thresh: 0` 阻止上位机请求 mode 2。`camera_detect_test` 只打开相机并显示 `detection` 窗口，操作者确认红色装甲板有稳定检测框。两轮带电试验均由操作者确认仅云台接电、其余执行器断电、空仓限流且可立即断电；原始记录集中在 `build/MC02-0171-perf-20261214/`，没有从本机绕过串口协议直接给电机目标。

首轮最多 10 秒：原始串口代理记录下行 149 帧、上行 1742 帧，独立逐位 CRC 全部通过；下行 mode 0 为 56 帧、mode 1 为 93 帧，无 mode 2。下行相邻帧间隔 95 分位 137.5 ms、最大 254.4 ms，61 处超过 50 ms，但没有超过 300 ms。3 帧 mode 1 的 pitch 超出 MCU 输入范围。DAP 云台反馈位持续为 7，试验中及停发后停机环出现原因 1（云台命令缺失／过期），IMU 与 DM 反馈年龄约 1 ms、3 ms；其中后两次发生在上位机停止后，不能都归为活跃跟踪故障。操作者表示跟随效果不好，随后确认云台动力电源已切断。原始数据为 `sp-target10-*`、`camera-target10-relay-live.jsonl`、`gimbal-stop-trace.bin`、`dm-mode-trace.bin`；逐帧摘要 `analysis.json`，对时图 `target10-angles.png`。

按要求先显示检测框、再进行第二轮。第一次尝试 30 秒试验时，DAP 预检报 `error submitting USB write`／`cannot read IDR`，**尚未启动**相机或 `standard_mpc`。操作者断开云台动力并重插探针；新的只读预检见遥控 2、2、READY 1、云台反馈位 7、功能许可和电机参考为 0，相机 SDK 枚举 1 台、`/dev/ttyACM0` 存在。操作者重新确认现场条件后才启动第二次尝试。脚本在约 7.8 秒内读到云台许可从有到无，按约定提前停发，**未完成 30 秒**；操作者确认随后已切断云台电源，未报告机构异常。`sp-target30-upper.log`、`sp-target30-relay-run.log` 和 `camera-target30-relay-live.jsonl` 保存了退出与 DAP 读数。

第二轮逐帧核对 111 帧下行、1263 帧上行，帧头与 CRC 均正确；下行 mode 0 为 38 帧、mode 1 为 73 帧，无 mode 2。下行间隔中位 31.8 ms、95 分位 105.7 ms、最大 148.7 ms；40 处超过 50 ms，零处超过 300 ms。6 份连续的 mode 1 帧原始 pitch 为 −26.37°…−41.77°，低于当前 MCU 接受的 −25°，随后上位机转为全零 mode 0。试验中的新停机事件发生在 MCU 1412052 ms，原因 1；此前最近的抓包 mode 0 约 44 ms，后一个 mode 0 约 36 ms 后到达。另一条 1412922 ms 事件发生在上位机退出后，不能当作跟踪中再次失能。新事件的 IMU／DM 年龄为 1／3 ms，DAP 反馈位一直为 7；末次采样 `vision_hold_blocked=1`、云台功能许可 0。原始双向字节为 `sp-target30-pc-to-mcu.bin` 与 `sp-target30-mcu-to-pc.bin`，时间块为 `sp-target30-wire-chunks.jsonl`，单独读取 `uwTick` 的校时结果为 `clock-anchor-target30.json`，只读停机环为 `gimbal-stop-trace-target30.bin`、`dm-mode-trace-target30.bin`，分析为 `analysis-target30.json`，图为 `target30-angles.png`。DAP 多字段逐项读取，图中绿色许可点不代表同一瞬间的原子状态。

同一份上行原始帧解码后，1263 帧的状态 mode 均为 1（表示 READY，**不是**“云台功能一定获准”）；yaw 为 −127.64°…−110.70°、原始 pitch 为 0.95°…39.89°，跟 DAP 角度轨迹同向变化。四元数模长为 0.998312…0.998315，弹速字段始终为 30.0 m/s、弹数始终为 0；这些是实际填进上行帧的数值，其中弹速不能由此当作实测出膛速度。双向六个下行运动字段和九个上行浮点字段均无 NaN／Inf。逐帧 CRC 与字段布局证明这两段抓包没有帧错位或字段漏发；DAP 读数和串口发帧非原子同步，不能宣称每一帧都与同一时刻的传感器样本逐位一致。

代码核对出可复现的缺口：旧 `ReadVision()` 拒绝超出机械范围的 pitch，`vision_gap_hold` 却只在最近一帧已超过 50 ms 时保持。越界帧不断到达时，目标不可用而接收时间仍很新，双下档遂可能撤销云台许可。停机环证明这次是命令缺失／过期路径而非 IMU 或 DM 反馈丢失；越界帧、50 ms 帧龄和安全许可变化与该停机相关，但现有 DAP 采样不能把单一帧确定为唯一触发点。先按保守保持方案增加生产测试，旧代码在第 249 行失败、初版候选通过。操作者随后要求比赛中大幅视觉输入仍尽量跟踪；因此没有把该初版候选当作最终方案，也中断了正在运行的旧候选 ARM 全预设检查（退出 130，原始日志 `verify-firmware-invalid-hold.log`）。

最终离线候选把**有限但越界**的 pitch 压到物理可达范围，yaw 仍用同一帧跟踪；整车自瞄目标期限从 50 ms 改为 120 ms，其他视觉命令路径继续 50 ms。第二轮 40 个超过 50 ms 的下行间隔只有 2 个超过 120 ms；首轮相应为 61 个和 12 个。NaN、Inf 等数值无效帧仍只按最后一份可用目标保持云台，至多 300 ms，不续发射。生产命令测试先在钳位改动前对真实 `CommissioningIntegratedCmdTask()` 失败（第 249 行，退出 1），再在 50 ms 期限下对 100 ms 继续跟踪断言失败（第 209 行，退出 1）；最终定向构建与 `commissioning_integrated_aim_test`、`vision_limits_test`、`robot_cmd_task_test` 均退出 0。旧源文件 SHA256：`commissioning_integrated_cmd.c` 为 `ee35302f2ca3cdc563e1593a239559fb2608da9fef053502823cce517a316734`，`commissioning_integrated_cmd_test.c` 为 `5ceb8ae08dfff896e785f6ade89cd2cfe69a0d39a0f8a0843350144847a7b415`；新文件对应 SHA256 为 `5586dc6c8a301a1db01796ea642dcc4f47fb2318cdc45369470d932a7cf9916e` 和 `06aee65a833ba859b9c9fc138bc4a2edfb73083a25e67e1f2bdfc3f8e551812a`。`verify.py --host` Debug／Release 各 947/947 项通过，日志 `verify-host-final.log`；`verify.py --fast` 241 项通过、4 项跳过，日志 `verify-fast-final.log`；`verify.py --firmware` 全预设退出 0，日志 `verify-firmware-final.log`。整车自瞄 ARM 构建及构型检查另行退出 0，ELF 为 `firmware-vision-clamp-120.elf`（3785584 字节、SHA256 `3bd6a1d3c0463383244c77b39ebd0535e81e2c6fd4deeb27bd1646233e07a347`、Build ID `48b9b2b9bdeed00146d8cd9aecfb36ce7d478576`），构型检查识别 commissioning／single／integrated_aim／USB；原始日志 `build-aim-final.log`、`check-aim-profile-final.log`。该构型 RAM 使用 126096／131072 字节（96.20%），编译成功不等于带电实时性已验收。**此候选尚未烧录，也未证明实物跟踪稳定。**

为使后续每次试验沿用同一种读图方法，增加只读工具 `tools/aim_sp_trace_plot.py` 和 4 项离线测试。它从透明代理的 JSONL 重新拼帧、逐位核对 CRC，记录错误、非有限值及截断尾字节；画出下行目标、上行角度、DAP 许可及可选停机时刻。仅在 DAP 已回中、云台许可有效且目标未过期时配对统计；全零 mode 0 不算目标。旧板上固件应传 `--control-max-age-ms 50 --pitch-min-deg -25 --pitch-max-deg 40`；待上板候选应传 `--control-max-age-ms 120 --clamp-pitch --pitch-min-deg -25 --pitch-max-deg 35`。这些参数来自各自代码，不可用候选规则重算旧试验后声称旧固件当时已按新规则运行。首次回放生成 `target10-reusable.png/json` 与 `target30-reusable.png/json`；两份原始抓包分别有 149／1742、111／1263 帧，双向 CRC 错误、非有限帧和尾部残字节均为 0，旧输入范围外 pitch 分别为 3、6 帧。旧版有效跟踪区间的 yaw 绝对角误差中位数分别约 8.86°、6.78°，90 分位约 21.39°、19.55°；pitch 分别约 9.56°／27.93° 与 4.99°／13.53°（中位数／90 分位）。两个试验目标动作和时长不同，不能仅凭这些数值判断版本优劣。简单波形相关性给 yaw 约 440／460 ms 的探索值，但相机与串口读块时间戳、断续目标和短试验会影响它，**不是已测得的闭环固定延迟**；pitch 相关性未达输出条件，摘要留空。图与 JSON 都来自旧版带电数据回放，**新 ELF 只完成离线构建，未在实物上产生新的性能曲线**。同一 ELF 用 `arm-none-eabi-objcopy -O binary` 导出 `firmware-vision-clamp-120.bin`，307656 字节，SHA256 `e2759554ea462cac2a35069a60c4f7b783e5368ea4a4b2c22c7791f388a11e7d`；独立 `readelf` 显示 ARM ELF32，入口 `0x08044a09`。工具与文档补充后的 `verify.py --fast` 共 245 项通过、4 项跳过，日志 `verify-fast-with-plot.log`。用户要求本轮不烧录或带电调试，按此停止。
