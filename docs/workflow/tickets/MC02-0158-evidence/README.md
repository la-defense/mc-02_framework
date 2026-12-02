# MC02-0158 证据

任务状态见[TODO](../../../../.Doc/TODO.md)。

用户要求yaw移动至少翻倍、处理小yaw端部抖动、pitch提速并将行程扩大至−35°～+25°。用户确认pitch本轮基本无抖动，暂不改其保持闭环；小yaw机械端点约±90°；大yaw临时挂线已排除。

基线固件665f296c，build/MC02-0158/baseline-motion.jsonl共203行，其中49行DM运行；不停核顺序读取，不能用于高频频谱或同刻PID等式分析。记录到大yaw跟踪误差、小yaw速度突增，姿态无效累计为0。

实现：人工yaw60→120°/s，pitch15→45°/s；大yaw追中30→120°/s，并在接近停止门限时逐渐减速。小yaw软件范围±80°；参考从当前可信多圈编码器角加相对角误差生成，避免跨圈时整圈跳变。pitch受限调试范围−35°～+25°，其他profile保留旧pitch范围。

先运行production_gimbal_follow的新起停断言，旧实现失败；修改后通过。production_gimbal_three_axis用额外一圈反馈复现旧参考失败，新实现通过。扩展pitch边界和反向行为回归。原始构建、采样、备份与烧录日志存放build/MC02-0158。

验证记录：`python3 tools/workflow/verify.py --host --build-root build/MC02-0157-host` 最终运行Debug／Release各902/902通过（host-final.log）；新增pitch边界与真实359.9→0.1跨圈场景包含在最终回归。ARM构建与`check_firmware_profile.py --profile commissioning --commissioning-target gimbal --build-dir build/wsl/commission-gimbal-debug`通过。初次profile检查因缺少compile_commands.json失败，重新配置导出该数据库后通过。

`verify.py --fast`中TODO与文档链接通过；工具198项运行，4项跳过、1项导入错误，原因仍是未安装的`referee_sim_app`，与本轮固件变更无关，不能记作完整fast通过。已按humanizer-zh复核新增说明，保留现场归因与速度测量的范围。

烧前分16块读取完整1MiB Flash，程序前281772字节与保存的665f296c ELF导出二进制逐字节一致，参数区与前轮一致。完整Flash SHA-256为e7e6efbdd1e641cfd17f0794bd43b15d4c45520a8cba2705be8449c1271f7482；参数SHA-256为413f4da1afa9483a6bf156cb7124f05276927eb843ce5d040c85725257120de4。烧录前再次只读确认失能、DM关闭、无故障。

新固件Build ID f0b82f6f9f0595c424e3650479ca1dab51e7187d，100kHz OpenOCD出现Programming Finished、Verified OK及Resetting Target；擦除结束到0x0805FFFF，未涉及0x080C0000参数区。启动只读身份匹配，失能SAFE、故障0、DM关闭、参考0、IMU有效及无效计数0。参数区完整回读与运动现场复测仍在进行。

新版本完整256KiB参数回读与烧前逐字节一致，SHA-256仍为413f4da1afa9483a6bf156cb7124f05276927eb843ce5d040c85725257120de4。运动前pitch约−0.04°，失能、SAFE、无故障，开始记录motion-trial.jsonl；记录包含原始摇杆、开关、总yaw、小yaw单圈／连续位置及pitch闭环。实际动作仅由用户操作遥控执行。

首轮移动现场反馈：“明显加快，小yaw抖动得到改善，pitch更快，但是向上的时候好一些，向下的时候有细微卡顿和抖动”。之后用户再次确认小yaw仍会抖，并询问删除积分。小yaw角度／速度Ki均已为0，pitch积分保留。首轮采样显示pitch速度范围约−0.64～+0.88rad/s，发生下放与换向；低速顺序读取无法定位毫秒级力矩突变。停止读取后发现用户仍使能，已请求并收到“已失能”；随后只读确认SAFE、DM关闭、故障0及姿态无效0。

第二轮限制pitch人工命令速度变化为180°/s²，保持满速和限位；保护性停止不经过平滑。测试覆盖满速可达、每拍加速度、换向连续及无效间隔；实际下放和小yaw效果等待复测。

用户补充剩余小yaw抖动仅接近右端，尚不确定是否扯线，明确要求本轮先保留，另记MC02-0159。后续仅继续pitch平滑，yaw保持首轮已验证的设定。

平滑版本沿用本轮完整Flash／参数备份，并保留已校验的首轮f0b82f6f ELF及完整烧后参数，未修改参数。烧录前即时只读再次确认失能、DM关闭、故障0；中途曾发现用户重新使能，程序在写入前停止，收到明确“已失能”并复核后才继续。新Build ID e2069db2a70a13493b656f1b9b210e04cbb627ab，程序Programming Finished／Verified OK／Resetting Target通过，擦除只到0x0805FFFF。启动失能SAFE、DM关闭、参考0、故障0、姿态无效0。完整参数复核与pitch下放对比进行中。host-smooth.log记录Debug／Release各902/902通过；最终仅删除未采用的yaw平滑分支，pitch平滑、纯函数及原先yaw修复保留，ARM及profile检查通过。

pitch平滑版完整参数再次逐字节一致。用户复测反馈“下放还是会有部分抖动、卡顿现象，两端正常，反向正常”，因此不把起停平滑记作下放问题已解决。采样中目标范围精确达到−35°／+25°，板上姿态读数约−35.7°～+25.6°，属于本轮观测而非机械角度独立标定；姿态无效始终0，最后失能SAFE、DM关闭、无故障。

第三轮根据此前近静态保持约1.8的反馈，将调试profile配平前馈1→1.8，并把速度Ki从6降至1.5，速度Kp仍3、总限幅仍3.6。降低积分时同步补足实测保持偏置，避免削弱原有保持力；该组合是待现场对比的调参，不预先确定卡顿根因。新增生产pitch回归检查零误差配平、速度偏差两侧的支撑力调整及失能立即归零，Debug／Release分别通过；数值修改ARM及profile通过。小yaw右端仍按用户要求暂缓。

配平版本Build ID ca90baff4f6fa674da6a2eb3743ee1315238cc8d，烧录verify及启动身份复核通过，失能SAFE、DM关闭、参考0、故障0、姿态无效0。沿用本轮已保存的整片备份、最近完整参数回读及前版ELF，参数区回读与现场下放复测进行中。

后续用户要求准备整车并继续提速，转MC02-0160统一交付。最终目标pitch75°/s、角速度参考1.5rad/s、加速度300°/s²与5ms速度环输出滤波尚待整车实测。

发现并以真实GimbalPitchUpdate接口复现同毫秒重复调用返回0力矩：pitch-same-ms-red.log记录旧实现在`Update(...1001,1001)==torque`失败。PlatformTimeNowMs取HAL_GetTick，HAL由TIM23中断递增，任务拍点则用FreeRTOS计数。修正后同毫秒新鲜反馈保持上次成功输出，长间隔清PID归零；新增下放支撑力保持、过期同毫秒立即停、重新使能首帧、长间隔重入与数值失败重入回归，Debug／Release通过（pitch-same-ms-green.log）。新增gimbal_pitch_same_ms_hold_diag只累计实际保持非零力矩的次数，保留供下次现场核对。此处定位的是确实存在的零力矩分支，不宣称全部实车下放抖动已验证消除。
