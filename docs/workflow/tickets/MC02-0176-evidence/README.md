# MC02-0176 本机综合调试固件记录

范围见[规格](../../specs/commissioning-integrated-vision.md)，状态以 [TODO](../../../../.Doc/TODO.md) 为准。本次只做本机修改、编译和主机桩件测试，没有烧录或控制实体机器人。

## 基线

工作树起点为 `feat/gimbal-three-axis-smc` 的 `55b66d58`。此前烧录并验证失能 `mode=0` 通信的是 `commissioning/vision_gimbal`，其候选 ELF SHA-256 为 `F37F12C09A4505B3960199888D5A596303E44FC5A8A40881B7205A099536A5F7`；它只含云台和视觉，不含底盘、发射执行入口，见 [MC02-0175](../MC02-0175-evidence/README.md)。原 `commissioning/integrated` 含人工九档整车和空仓发射，没有 `VISION` 模块、USB RX 派发或视觉命令入口。`robot-single-rel` 在已记录的 WSL 配置中因未确认的 APP-10／MC02-0058 数据拒绝配置，本次未绕过拒绝条件。

## 本机检查

| 命令／对象 | 实际结果 |
|---|---|
| `wsl.exe -d Ubuntu-22.04 --cd /mnt/d/RoboMasterRelated/OpenSourseProject/developing/build/attitude-continuity-fix --exec cmake --preset commission-integrated-vision-rel` | 退出 0，生成独立 `integrated_vision` 构建目录。 |
| `wsl.exe ... --exec cmake --build --preset commission-integrated-vision-rel` | 首次退出 1：`goal_y` 拼写错误；修正为 `goal_yaw` 后增量构建退出 0。最终链接 FLASH 304976/786432 B、RAM 124784/131072 B（95.20%，余 6288 B）；内存余量偏小，需上板前复核栈水位。最终编译仍报 `sentinel_config.c` 初始化器的 `-Wmissing-braces` 告警，不影响退出状态。 |
| `wsl.exe ... --exec ctest --test-dir build/wsl/host-debug --output-on-failure -R 'production_(robot_control_policy\|integrated_vehicle_command\|integrated_vision_command\|integrated_shooter_external\|integrated_vision_shooter)'` | 5/5 通过；覆盖策略、原人工路径、视觉切源及 mode 1/2／mode 0／断线、双轮就绪后拨弹、许可和反馈失效。均为桩件与纯计算，不代表实车。 |
| `python tools/workflow/verify.py --host --parallel 4` | 最终重跑退出 0；Debug 与 Release 各 944/944 通过。原始日志 [`build/MC02-0176-verify-host-final.log`](../../../../build/MC02-0176-verify-host-final.log)，SHA-256 `1B99421C74477C1BC90A31F9DA9157D810149E41656236960FA7840BB4350193`；前一轮完整通过日志另存 `build/MC02-0176-verify-host.log`。 |
| `wsl.exe ... --exec python3 tools/workflow/check_firmware_profile.py --profile commissioning --commissioning-target integrated_vision --role single --vision-transport usb --ui-disabled --build-dir build/wsl/commission-integrated-vision-rel --nm arm-none-eabi-nm build/wsl/commission-integrated-vision-rel/Basic_Framework_MC02_commissioning_integrated_vision.elf` | 首次退出 1，发现 `USBTransportProcessRx` 没有被整车电机任务调用；修正其配置分支、重建后退出 0，检查 USB/SP、整车和发射源码与链接符号一致。最终输出 [`build/MC02-0176-profile-final.log`](../../../../build/MC02-0176-profile-final.log) SHA-256 `8B92F2E29DB7DEDF38CD6485A85D31B9D2C2053B1001C2C5BDF05ACBEC2F6D59`。 |
| `python tools/workflow/verify.py --fast` | 退出 1。TODO 与文档链接检查通过；225 项工具测试中 4 项跳过、1 项因本机缺少已有独立目录 `tools/referee_sim/referee_sim_app` 无法导入。原始日志 [`build/MC02-0176-verify-fast.log`](../../../../build/MC02-0176-verify-fast.log)，SHA-256 `C98DD1806BF325C1912D8C3824EC31C8FB990DFD2A257C434D22EDB1C056486F`。不把整条检查记为通过。 |
| `python tools/workflow/verify.py --firmware --parallel 4` | 退出 0，默认裸板预设构建及隔离检查通过；它不包含本次独立综合预设，不能代替上方的专用 ARM 与 ELF 检查。原始日志 [`build/MC02-0176-verify-firmware.log`](../../../../build/MC02-0176-verify-firmware.log)，SHA-256 `DD1D6188A060AA1606436F939E3F5B590BFEAE76039A083636EDF9D7DEFC36D2`。 |
| `wsl.exe ... --exec cmake --preset commission-integrated-rel`、`wsl.exe ... --exec cmake --build --preset commission-integrated-rel`，以及两种综合 ELF 的 `check_firmware_profile.py` | 原人工综合版配置、构建和 profile 检查均退出 0；新视觉综合版最终 profile 检查也退出 0。原始构建日志 [`build/MC02-0176-integrated-regression.log`](../../../../build/MC02-0176-integrated-regression.log) SHA-256 `E97B9FEE918D2589502FD59898E5EFA4E95CB40428E0C4DF692AE340CFFCD601`；两项 profile 输出 [`build/MC02-0176-profile-checks.log`](../../../../build/MC02-0176-profile-checks.log) SHA-256 `CC778D211045B36A20B60D8E92B4CDFC48A9AF4F1B5B194EFB4D2B8DC44C7B06`。 |
| `python tools/workflow/check_todo.py .Doc/TODO.md --summary`；`python tools/workflow/check_docs_links.py --root .` | 两条各退出 0，文档检查 232 个文件、2721 条链接，缺失 0、提醒 17；忽略的 `build/` 产物链接及既有外部目录提醒按脚本规则保留。原始输出 `build/MC02-0176-todo-check.log`／`build/MC02-0176-docs-check.log`。 |

最终 [`ELF`](../../../../build/wsl/commission-integrated-vision-rel/Basic_Framework_MC02_commissioning_integrated_vision.elf) 为 3,771,468 B、SHA-256 `320BCEB90B82B8087BB706C35DB3390828277261E94BE13AA863A136AB5860D6`，Build ID `a85c693b5d0c3faff1708295a3a45ec4e7cdca98`；[`BIN`](../../../../build/wsl/commission-integrated-vision-rel/Basic_Framework_MC02_commissioning_integrated_vision.bin) 为 304,976 B、SHA-256 `8BFBBE1CBE763313D7A6EBA338B643EC96EFBD7B9F76845EC9EE545E1543DF9C`。`arm-none-eabi-readelf -lW` 的最后一个 Flash LOAD 止于 `0x0804A750`，低于参数区起点 `0x080C0000`；这是静态地址检查，没有执行擦写。最终 ARM 原始输出 [`build/MC02-0176-final-arm.log`](../../../../build/MC02-0176-final-arm.log) SHA-256 `DDF4ACA11125B702136CA0925E310651DD1F42BB9A1FBB83B36A52A59D485213`。本轮没有 OpenOCD、实体 USB 命令、板上角度波形和发射机构运行记录。
