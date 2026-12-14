# MC02-0173 大 yaw 与 pitch 滑模离线候选

2026-12-15。关联[整车自瞄规格](../../specs/restar-roi-autoaim-mcu.md)、[学习笔记39](../../../学习笔记/39-云台三轴滑模控制的单位与切换.md)和[参考仓库核对](smc-reference-notes.md)。只改本仓库 MCU 源码与配置，未改 ROI 上位机；**本轮没有连接探针、烧录、发送视觉帧或让执行器动作**。

## 代码与控制边界

改动前基线提交为 `ffc160807de4263db590eb2e1a951d45d036d845`。该提交中 `application/gimbal/gimbal_smc.c`／`gimbal_pitch.c`／`gimbal.c`／`application/config/sentinel_robot/sentinel_config.c` 的 SHA256 依次为 `2008c5867546656d03d436bb0d3628de20f31302b1eb8c0c207cab55563abfcc`、`7f3f41e70434dc0ad57902856854aeba5d906da2246c99ada4360fb042359a75`、`f9fb623fe991dd60dfd818fef7403cbefe3ca87e96798508a2f2c4953d422151`、`5d02fa6839c4634c049ad753f6f0153f14a3431eb5f4484b1a6a074d86774c69`；由 Windows `git show HEAD:<路径>` 的原始字节计算，原文件未覆盖。

大 yaw 增加独立 `big_yaw_smc_enabled`／`big_yaw_smc` 配置。启用时 DJI 驱动使用 `OPEN_LOOP`，关闭底盘速度前馈；应用以新鲜的编码器连续位置和角速度计算 GM6020 原始驱动值。反馈代际变更或整组停机时清空历史。pitch 的 `smc_enabled` 只影响回中后的普通跟踪，回中斜坡与 PID 不改；从 PID 切换的第一拍沿用上一份力矩，再按变化率限制。pitch 滑模积分受限，修正力矩与最终 DM 力矩达到上限时不再同向积累；IMU、DM 期限及 ±3.6 总力矩限制保留。小 yaw 现有滑模参数未变。配置只在 `commissioning_integrated_aim` 开启大 yaw 与 pitch 两轴选择，其他构型仍用原 PID。各轴驱动比例是待实物辨识的候选值。

## 离线验证

在 WSL Ubuntu-22.04 运行 `cmake --build build/wsl/host-autoaim --target gimbal_smc_test gimbal_pitch_test gimbal_three_axis_test integrated_gimbal_test -j 4`；新增 `production_integrated_gimbal_all_axis_smc` 检查大 yaw 原始输出模式、正反向参考、初次为零、单拍变化上限、反馈代际清零与反馈失效停机；pitch 测试检查 PID→滑模的力矩连续性、正反向和过期归零；数值测试检查积分饱和与重置。第一次三轴定向测试因测试夹具原有 `gyro_rad_s[X]=1.25` rad/s，正向目标下得到负修正力矩；将固定目标场景的模拟角速度设为 0 后通过。新增负向 yaw 断言时测试又失败：夹具的小 yaw 在 17°，相对配置的 284.21° 中位约偏 93°，导致 IMU 总 yaw 不等于大 yaw 物理角；把小 yaw 设到已配置的机械中位后，正反向测试通过。两次修正都只改测试输入，不表示真实机构已定向或整定。

`python3 tools/workflow/verify.py --no-wsl --host --build-root build/wsl`：Debug 与 Release 各 948/948 通过，原始 `build/MC02-0173-smc-20261215/verify-host-final.log`。三轴测试中新增“滑模边界参数为 0 时初始化拒绝”的断言后，重新构建并单独运行 3 项定向测试，3/3 通过；最终完整 host 再次各 948/948 通过。`PYTHONPATH=/mnt/d/RoboMasterRelated/OpenSourseProject/developing/tools/referee_sim python3 tools/workflow/verify.py --no-wsl --fast --build-root build/wsl`：245 项通过、4 项跳过，文档定稿后的原始记录为 `verify-fast-final.log`。`python3 tools/workflow/verify.py --no-wsl --firmware --build-root build/wsl`：全部默认裸板预设通过，原始 `verify-firmware.log`。这些检查不含真实电机动力学。

整车自瞄预设 `cmake --build build/wsl/commission-integrated-aim-rel -j 4` 成功，ARM 链接报告 FLASH 309200/786432 B、RAM 126320/131072 B（96.37%）。第一次把构建与 profile 检查合在一条 Windows→Bash 命令时，PowerShell 提前展开了 `$rc`，包装脚本报 `integer expression expected` 且未执行 profile 检查；构建本身已链接成功。随后单独运行 `check_firmware_profile.py ... --profile commissioning --role single --commissioning-target integrated_aim`，退出 0，报告 `PASS: commissioning/single linked profile, receive consumers, and selected sources`。原始 ARM 构建输出在 `build-aim.log`；没有把包装脚本错误记作 profile 通过。

交付副本为 `build/MC02-0173-smc-20261215/firmware-all-axis-smc.elf`（3793668 B，SHA256 `a5b121c1042d52f878eccbfa7200baf259ac851aa40b9b5a56120a89b30602d1`，Build ID `8f8dedca1120d375dbb1918466053d8ccc1a1525`）及 `firmware-all-axis-smc.bin`（309200 B，SHA256 `512a5d01447602d45f94f73d85fd35b7ef8796ae0989c447e3f2c1b17f341ad6`）；从最终 ELF 用 `arm-none-eabi-objcopy -O binary` 生成并重新打开核对大小与摘要。最终 `build-aim-final.log` 与 `check-aim-profile-final.log` 是改动定稿后重跑的原始记录。板上现有固件未改，不需要执行硬件恢复。若要撤回本候选的软件选择，将 `big_yaw_smc_enabled` 与 `pitch_control.smc_enabled` 都设为 0 并重建；仅替换旧 ELF 而不核对源码提交和参数，不算可复现回退。

## 尚缺的现场证据

主机测试证明数值界限和调用路径，不证明大 yaw 比原 PID 快，也不证明 pitch 抖动已消失。尤其 pitch 目标附近的 IMU 噪声、真实速度反馈与力矩方向仍须分轴限流验证；两轴一起改动的候选不宜直接用作第一次带电试验。须另行获得现场供电条件与烧录授权后，先只启用大 yaw、再只启用 pitch，最后合并。每轮保存固件 SHA、双向 SP 原始帧、DAP 角度／速度／许可和同一动作的目标－实测图，比较角误差分位数、换向延迟及力矩变化；出现抖动或反向立即停发并断电。
