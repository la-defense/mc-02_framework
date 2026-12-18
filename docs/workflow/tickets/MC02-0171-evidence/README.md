# MC02-0171 三轴滑模本机证据

参考 [Sliding](https://github.com/GreenHand314/Sliding) 和 [smc_controller](https://github.com/xinruilee04/smc_controller) 的滑模面、趋近项与边界层思路，沿用本仓库小 yaw 的 `GimbalSmcUpdate`。整车调试配置将大 yaw、小 yaw 和 pitch 接入同一计算；两台 GM6020 使用各自编码器角度与速度，pitch 使用 IMU 物理角度与角速度。大 yaw 的世界系跟随目标仍按真实时间差分，整车模式继续检查底盘测速期限，避免叠加两次底盘转速。pitch 输出叠加原有重力补偿，并受 DM 协议力矩上限限制。单独云台配置仍可选原 PID。

## 本机验证

- `python3 tools/workflow/verify.py --host`：最终代码的 Debug 940/940、Release 940/940 通过。相关测试覆盖 pitch 闭环、三轴滑模选择、整车底盘补偿和整车滑模失效处理。
- `cmake --preset commission-vehicle-rel` 与 `cmake --build build/wsl/commission-vehicle-rel --parallel 8`：通过，生成 `Basic_Framework_MC02_commissioning_vehicle.elf`。配置时传入三个受限整车确认开关，分别为 `MC02_VEHICLE_GIMBAL_LIMITS_CONFIRMED=TRUE`、`MC02_VEHICLE_COMMISSIONING_CHASSIS_CONFIRMED=TRUE`、`MC02_VEHICLE_MANUAL_INPUT_CONFIRMED=TRUE`。构建报告为 RAM 90.05%、Flash 37.09%。
- `cmake --preset commission-integrated-rel` 与 `cmake --build build/wsl/commission-integrated-rel --parallel 8`：通过，生成 `Basic_Framework_MC02_commissioning_integrated.elf`；同样传入上述三个配置开关。构建报告为 RAM 90.15%、Flash 37.15%。
- `python3 tools/workflow/check_todo.py .Doc/TODO.md --summary`、`python3 tools/workflow/check_docs_links.py --root .` 和 `git diff --check`：通过。文档链接检查覆盖 225 篇、2656 个链接，无缺失；保留 8 条已有外链提醒。

`python3 tools/workflow/verify.py --fast` 的工具测试中有 221 项通过、1 项导入错误：此工作树没有独立依赖 `tools/referee_sim/referee_sim_app`。同一外部依赖问题已记于 MC02-0168。`verify.py --firmware` 不接受这两个本地整车预设，因此使用上面的 CMake 命令构建。`check_firmware_profile.py` 对两份产物的来源检查均停在既有清单差异：脚本固定要求 `modules/master_machine/vision_protocol_observer.c`，而两个整车预设均未选入该文件；本次未修改这两处源码选择逻辑。

## 2026-12-18 整车联动版烧录

用户明确选择 `commission-integrated-rel`，并确认现场四轮离地、主电源限流、发射机构物理断电、遥控保持失能。使用 CMSIS-DAP（序列号 `507211307360`）和 `target/stm32h7x.cfg`，SWD 速率 100 kHz。烧录前以当前板上 `firmware-idle-pitch-stop-trace.elf` 匹配运行身份；两次只读状态均为 `ROBOT_SAFE`、左右开关 3、`enable_requested=0`、`fault_flags=0`。该诊断映像的 Build ID 为 `0df474b989610d5016fe6382216f1d71b07a9abb`。

先将 `0x08000000` 起 1 MiB Flash 按 64 KiB 分块备份到 `build/MC02-0171-flash-20261218/`，OpenOCD 退出码 0，16 块大小均为 65536 字节。合并的 `flash-before-full.bin` SHA-256 是 `6cef5946ecadcedae624f3baa3c2b4796f5d9788e78ed480e88a527e6a62c708`；从其中提取的 `parameters-before.bin` 为 `0x080C0000` 起 256 KiB，SHA-256 是 `413f4da1afa9483a6bf156cb7124f05276927eb843ce5d040c85725257120de4`。原始命令和输出保留在同目录的 `backup.cfg`、`backup.log`。需要恢复原映像时，应先确认现场仍满足失能和断电条件，再用这份全片备份按 BIN 基址 `0x08000000` 写入并校验；恢复会同时覆盖备份之后的参数变化，本次未执行恢复。

写入的 ELF 是 `build/wsl/commission-integrated-rel/Basic_Framework_MC02_commissioning_integrated.elf`，SHA-256 为 `e1ca231ca404c4cb46822a695de7c6b0e3a317850727d4d83224707a6ec28ed1`，来源提交 `e3275eb7`。调用 `flash-openocd` 脚本，OpenOCD 执行 `program {ELF绝对路径} verify reset exit`，脚本报告烧录及校验成功。脚本随后在保存 profile 时因缺少 `no_save_profile` 参数抛出 `AttributeError`，因此外层进程退出码为 1；没有重复烧录。独立只读检查得到板上复位向量 `0x08040ebd`、Build ID `6240ac068fbc0bf83eb3550b869ce080bef04c83`，均与目标 ELF 一致；随后两份状态仍为 `ROBOT_SAFE`、左右开关 3、`enable_requested=0`、`fault_flags=0`。原始结果见同目录 `flash.log` 和 `observations/20261218T100421.525173Z_1504/`。

烧录后的参数区分块回读退出码为 1：探针报告 `CMSIS-DAP command mismatch`、`CMD_LED failed`，随后 `Failed to read memory at 0xe000edf0`。只读到了首块的前 12288 字节，这段与备份逐字节相同；余下参数区**没有完成回读校验**。依据[实车上车调试](../../../development/哨兵实车上车调试.md)的失败处理规则，保存 `parameters-after.cfg`、`parameters-after.log` 和部分文件后停止，没有重试或改用其他探针。

## 待现场验收

烧录和失能启动已确认，三轴尚未使能测试。滑模增益是初始值，尚未测得三轴实际响应；参数区完整回读也待探针恢复后单独完成。由现场操作者依照[实车上车调试](../../../development/哨兵实车上车调试.md)先失能核对方向，再低幅检查三轴保持、往返、端部、抖动、温升和失能卸力；记录测量结果后再整定。此项在 `.Doc/TODO.md` 保持未完成。
