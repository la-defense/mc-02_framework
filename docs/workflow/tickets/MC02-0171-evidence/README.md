# MC02-0171 三轴滑模本机证据

参考 [Sliding](https://github.com/GreenHand314/Sliding) 和 [smc_controller](https://github.com/xinruilee04/smc_controller) 的滑模面、趋近项与边界层思路，沿用本仓库小 yaw 的 `GimbalSmcUpdate`。整车调试配置将大 yaw、小 yaw 和 pitch 接入同一计算；两台 GM6020 使用各自编码器角度与速度，pitch 使用 IMU 物理角度与角速度。大 yaw 的世界系跟随目标仍按真实时间差分，整车模式继续检查底盘测速期限，避免叠加两次底盘转速。pitch 输出叠加原有重力补偿，并受 DM 协议力矩上限限制。单独云台配置仍可选原 PID。

## 本机验证

- `python3 tools/workflow/verify.py --host`：最终代码的 Debug 940/940、Release 940/940 通过。相关测试覆盖 pitch 闭环、三轴滑模选择、整车底盘补偿和整车滑模失效处理。
- `cmake --preset commission-vehicle-rel` 与 `cmake --build build/wsl/commission-vehicle-rel --parallel 8`：通过，生成 `Basic_Framework_MC02_commissioning_vehicle.elf`。配置时传入三个受限整车确认开关，分别为 `MC02_VEHICLE_GIMBAL_LIMITS_CONFIRMED=TRUE`、`MC02_VEHICLE_COMMISSIONING_CHASSIS_CONFIRMED=TRUE`、`MC02_VEHICLE_MANUAL_INPUT_CONFIRMED=TRUE`。构建报告为 RAM 90.05%、Flash 37.09%。
- `cmake --preset commission-integrated-rel` 与 `cmake --build build/wsl/commission-integrated-rel --parallel 8`：通过，生成 `Basic_Framework_MC02_commissioning_integrated.elf`；同样传入上述三个配置开关。构建报告为 RAM 90.15%、Flash 37.15%。
- `python3 tools/workflow/check_todo.py .Doc/TODO.md --summary`、`python3 tools/workflow/check_docs_links.py --root .` 和 `git diff --check`：通过。文档链接检查覆盖 225 篇、2656 个链接，无缺失；保留 8 条已有外链提醒。

`python3 tools/workflow/verify.py --fast` 的工具测试中有 221 项通过、1 项导入错误：此工作树没有独立依赖 `tools/referee_sim/referee_sim_app`。同一外部依赖问题已记于 MC02-0168。`verify.py --firmware` 不接受这两个本地整车预设，因此使用上面的 CMake 命令构建。`check_firmware_profile.py` 对两份产物的来源检查均停在既有清单差异：脚本固定要求 `modules/master_machine/vision_protocol_observer.c`，而两个整车预设均未选入该文件；本次未修改这两处源码选择逻辑。

## 待现场验收

本次没有烧录或驱动实车。滑模增益是初始值，尚未测得三轴实际响应。由现场操作者依照[实车上车调试](../../../development/哨兵实车上车调试.md)确认安全条件后，先失能核对方向，再低幅检查三轴保持、往返、端部、抖动、温升和失能卸力；记录测量结果后再整定。此项在 `.Doc/TODO.md` 保持未完成。
