# MC02-0203｜跟踪不申请发射，切回遥控不沿用右上档

2026-12-20 · [任务清单](../../../../.Doc/TODO.md) · [来源选择](../../specs/commissioning-integrated-vision.md) · [第 33 篇学习笔记](../../../学习笔记/33-受限整车联测与统一人工来源.md) · [输入、候选和日志散列](verification.json)

**本次只做软件验证，没有烧录或操作设备。** 最近一次[烧录记录](../MC02-0202-evidence/README.md)的 Build ID 以 `2c232bde` 开头，旧版收到跟踪请求仍可能让摩擦轮转动。新候选以 `3e21b045` 开头。二者的协议包长度相同，不能靠包长或串口名区分。`firmware/latest` 保留此前烧录清单。

## 故障在哪里

原综合视觉版只要选中视觉，就会申请发射功能。旧执行入口也接受跟踪模式。切回人工时，右开关如果一直在上档，旧逻辑会把拨杆位置再次当作手动请求。这两种情况都可以在 `fire_allowed=0` 下发生，因为整车调试版另有空仓测试权限。

- [命令任务](../../../../application/cmd/vehicle/commissioning_integrated_cmd.c)收到 `mode=1` 后撤销发射请求，不再为旧的主动制动续期。视觉只在原来的五个联动组合里接管云台；平移、跟随和小陀螺仍按遥控选。双下卸力；左下右中只允许手动云台。没有改 pitch 控制、配平或视觉角度范围。
- [接收快照](../../../../application/vision/master_process.c)增加本地非零请求计数，不改线上 SP 下行 29 字节、上行 43 字节或板上波形格式。同一批里先跟踪后释放，即使缓存只剩释放帧，也能发现之前的跟踪请求。若跟踪或释放被后续帧覆盖，重复读取最后一帧也不能恢复旧输出。
- 视觉退出后，右开关一直停在上档，旧请求不会恢复。必须先收到序号已更新的非发射档遥控帧，重复读取旧右中不算。若提交前才收到跟踪请求，撤销本拍待提交的旧动作，下一拍重新判断。
- [许可策略](../../../../framework/runtime/safety/robot_control_policy.c)和[反馈过滤](../../../../framework/runtime/safety/robot_safety.c)分别防止过期视觉、来源改变时保留发射功能。[电机入口](../../../../application/cmd/commissioning/commissioning_friction.c)另行拒绝跟踪模式，撤销双轮和拨弹参考。模式 2 的既有空仓请求仍受原检查约束，不增加自动击发入口，不绕过双轮就绪要求。

## 软件证据

| 检查 | 结果与范围 |
| --- | --- |
| 修复前与反例 | 原 10 项定向测试都通过，但沿用旧定义。新增断言先后复现执行入口、跟踪、退出、提交竞争、安全许可、反馈恢复、同批释放与停止被覆盖这 8 类问题。对应 `red-*-ctest` 返回 8；逐项修复后的 `green-*-ctest` 返回 0。 |
| [九档与交还](../../../../tests/host/application/commissioning/commissioning_integrated_cmd_test.c) | 原人工九档及带新跟踪帧的九档各检查 9×9 种切换。跟随／小陀螺、两种非零模式、释放／断线／超时／目标不合法，共 16 种交还组合。持续右上均未复用旧请求。 |
| [执行入口](../../../../tests/host/application/commissioning/integrated_shooter_test.c)和 [USB 接收](../../../../tests/host/application/vision/vision_auto_send_test.c) | 检查参考、稳定计时、旧制动，以及同一批跟踪与释放、坏 CRC、提交窗口插帧。跟踪不依赖发射电机反馈。主机替身不代表实物已经停转。 |
| 中间失败 | 增加同批覆盖测试时，早期全量运行的 Release 有 1 项失败，报 `line 260`，与 `red-batch-ctest` 相同。修复接收快照后重新构建，未用早期产物交付。 |
| 工作流 | TODO、文档检查通过，266 份文档中 3,345 条链接无缺失，17 条提醒未涉及本次票据。工具测试共 284 项，280 项通过，4 项跳过。`tools-skip-check.log` 列出原因：缺少绘图依赖 1 项、旧版崩溃记录 1 项、专用诊断 ELF 2 项。 |
| 最终主机回归 | Debug 943/943，Release 943/943。定向 11/11，另以 AddressSanitizer 和 UndefinedBehaviorSanitizer 跑同组 11/11。 |
| 交叉构建 | `bench-rel` 构建及 6 个未确认正式配置的拒绝检查通过。`commission-integrated-vision-rel`、`commission-integrated-rel`、`commission-vision-gimbal-rel` 均通过构建与配置检查。综合视觉版 FLASH 306,800 / 786,432 字节，两个参数区链接占用均为 0。 |

### 上位机只跟踪副本

`restar-25-roi` 的研究目录为 `research/projects/autoaim-perf-20261218/reproduce/track_only_0203/`。本机已有未提交的通信实现，本次未修改那些文件或生产配置。构建时按散列核对输入，在构建目录产生发送副本。仅当原有限时入口的判断通过才跟踪；握手、丢目标、失效和正常退出要释放，不能无条件填 1。结构体入口遇到未知模式或非有限值一律清空释放。

用相同的 298 组输入对比两种发送实现。原接口有 255 包不属于 0/1，是枚举全部字节值等反例产生的结果，不是实际运行统计。候选每轮 295 包释放、3 包跟踪，其他模式、格式错误、模式错误和数值错误全为 0。[MC-02 的 SP 解析器](../../../../framework/modules/communication/vision/vision_protocol.c)每轮均还原 298/298 包，连续三轮的六个字段都逐字节一致。在新的构建目录关闭硬件入口后再跑三轮，也得到相同结果。两次用了同一组固定输入。

实际运行的只有内存测试，替身拒绝 `MC02_IN_MEMORY` 以外的端口名。另行链接的 x86-64 `track_only_mpc_0203` 未启动。没有替换 `standard_mpc`、`auto_aim_debug_mpc` 或另一台计算机上的程序，也没有验证真实串口延迟、设备重连、图像识别、云台跟随、上偏或轮速。现场跟随问题仍见 MC02-0186。

## 复核和恢复

本机 WSL Ubuntu 22.04，GCC/G++ 11.4.0、CMake 3.22.1、Arm GCC 10.3.1。原始记录放在 `build/MC02-0203-tracking-only/`。每个验证命令的 `.json` 保存参数、时间、退出码和输出散列，`.log` 为对应输出。完整命令以记录为准，主要入口如下：

- `python3 tools/workflow/verify.py --no-wsl --host`、`--firmware`、`--fast` 分开执行，使用独立的 WSL 构建目录和 `--parallel 4`。
- `cmake --preset commission-integrated-vision-rel -B "$B"`、`cmake --build "$B" --parallel 3`，再用 `tools/workflow/check_firmware_profile.py` 核对角色、来源、传输与链接。三套预设各用自己的构建目录，见 `final-build-*.json`。
- 上位机测试用 `ctest --output-on-failure -V --repeat until-fail:3`，复现步骤见研究目录 README。`upper-cross-inspect` 记录串口替身检查，`upper-cross-test` 记录接收端比对，`upper-default-cross` 是关闭硬件入口后的独立复跑。
- `candidate/` 存本机候选，`final-candidate.log` 核对 ELF 和 HEX 转出的字节与 BIN 一致。按 `verification.json` 区分候选和旧版。未写入板载参数，不需要恢复设备。
- 需要撤销本次源码改动时，先在独立副本核对版本。MC-02 用 `delivery.patch`；视觉研究项目用 `research-notes.patch`，路径相对于 `autoaim-perf-20261218`。先 `git apply -R --check`，再对同一副本反向应用。不要把研究补丁直接应用到生产目录，也不要用旧版的模式含义进行跟踪联测。
