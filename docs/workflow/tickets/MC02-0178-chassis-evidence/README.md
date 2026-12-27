# MC02-0178｜将独立轮腿工程合入步兵底盘分支

## 来源和范围

`infantry-chassis` 原提交为 `801d89de7a6d4436805ac1441d994bc4936a05ab`，独立工程 `infantry` 为 `e596812c6cdcaeddba07ae6eddda9a3532236020`，共同祖先为 `3db4db58`。合入前两边独有 40、20 个提交。底盘分支的 40 个提交中，37 个也在当时的 `main`（`e7341fe8`）上，另 3 个是底盘分支的建立、通用验证和交付记录。

以底盘分支为基线，移入独立工程 `ab672fce..e596812c` 的 15 个轮腿提交的净改动。此前 5 个双板实验提交、调试数组、旧固件、构建目录及未跟踪的媒体文件没有随之移入。四髋与 L1、R1 原图只留本机，本分支不引入独立工程的提交历史或图片对象。保留本分支原先的[产品身份](../../../../vehicle/product.json)和旧任务，不启用实机配置。

| 内容 | 本分支入口 |
|---|---|
| 接线记录、量程、只收不发及驱动测试 | [四髋说明](../../../../vehicle/wheel_leg_robot/README.md) · [字节对照](../../../学习笔记/轮腿电机参数记录与协议量程.md) |
| 几何、标定及同步反馈待核项 | [实拍与推导](../../../学习笔记/39-轮腿实拍与双平行四边形.md) · [软零位](../MC02-0178-hip-capture-evidence/four-hip-zero-estimates.json) |
| C 计算、Python 基准与动态轨迹复算 | [运动学](../MC02-0178-kinematics-evidence/README.md) · [单腿状态](../MC02-0178-leg-state-evidence/README.md) |
| 后续测量和开发顺序 | [开发路线](../../specs/infantry-chassis-wheel-leg.md) · [唯一任务清单](../../../../.Doc/TODO.md) |

本分支的 MC02-0174 和第 33 篇学习笔记已有其他主题，故轮腿材料改用 MC02-0178 和第 39 篇。历史报告里的提交号、构建目录、固件检查和哈希只描述当时的独立工程。保留两份 `results.json` 的原始字节，里面的旧编号、文件名和哈希不指向本分支当前版本；复测使用下列命令及新目录。

## 合并时查出的差异

1. [达妙驱动](../../../../framework/platform/mc02/bsp/motor/dm/dmmotor.c)同时保留远端原有的状态跟踪、旧入口和轮腿的按实例解码。每帧只解码一次，状态和读值在同一临界区更新。四髋只读配置在驱动层拒绝输出，错号不刷新有效时间。
2. 首次专项回归有 1 项失败：`production_dm_motor_range-mixed` 用了独立工程的旧默认量程 12.5/30/10。本分支原值为 12.5/45/18，不能改全局宏让测试通过。按本分支基线验证固定字节 `0xA38`；原独立工程 `0xBFF` 与四髋 `0x8BD` 在纯协议测试中继续单独检查。
3. 完整构建发现另一目标 `integrated_quad_dispatch_test` 也复用 `dm_motor_test.c`。改为只给 `dm_motor_test` 编入四髋配置及其用例；其余三个派发测试无需四髋头文件或配置。复测时以符号表确认这三个程序没有链接四髋配置函数。

## 原图与公开记录分开验证

[来源清单](../../../../vehicle/wheel_leg_robot/source_images.sha256)只保存相对文件名和 SHA256。公开检出没有原图库时，核对读值表、姿态记录与清单的一致性，输出 `Manifest only`；不能据此声称重读了原图。本机用 `--check --require-originals` 逐张通过 25/25。测试还覆盖缺文件、字节变更及两台电机互换有效来源的情况。有原图目录却缺文件时，程序不得按无图库处理。

## 从仓库根目录复测（Linux / WSL）

```sh
b="$HOME/infantry-git-e596812c"
e=docs/workflow/tickets
python3 -B -X utf8 tools/workflow/check_product_layout.py --root .
python3 -B -X utf8 tools/workflow/verify.py --no-wsl --fast
python3 -B -X utf8 tools/workflow/verify.py --no-wsl --host --build-root "$b" --parallel 5
python3 -B -X utf8 tools/wheel_leg/generate_motor_readback.py --check
python3 -B -X utf8 "$e/MC02-0178-leg-observation-evidence/verify.py"
python3 -B -X utf8 "$e/MC02-0178-hip-capture-evidence/replay.py"
lib="$b/host-debug/libwheel_leg_kinematics_host.so"
cc -std=c11 -O2 -fno-fast-math -fPIC -shared modules/motor/DMmotor/dm_protocol.c -o "$b/dm.so" -lm
python3 -B -X utf8 "$e/MC02-0178-hip-capture-evidence/compare_c.py" "$b/dm.so"
python3 -B -X utf8 tools/wheel_leg/compare_kinematics.py "$lib"
python3 -B -X utf8 "$e/MC02-0178-kinematics-evidence/compare_feedback.py" "$lib" "$b/dm.so"
python3 -B -X utf8 tools/wheel_leg/compare_leg_state.py "$lib"
python3 -B -X utf8 "$e/MC02-0178-leg-state-evidence/compare_state_feedback.py" "$lib" "$b/dm.so"
```

合入前原底盘分支的主机电机专项通过 18/18，工具回归 246 项中跳过 5 项。首次选用的 CTest 前缀未匹配任何测试，改用 `^production_(dm_motor|motor_feedback)_` 后取得上述 18 项结果。合入后的电机、协议、轮腿和共享派发专项通过 30/30。核对产品身份和预设通过，根目录未配置固件的 CMake 请求按预期被拒绝。

主机 Debug 的 20,000 组状态对照与 10,000 组模拟反馈解码结果逐项等于独立工程记录。这里验证的是移植前后算法一致性，未连接硬件、改写零位、烧录或下发电机控制量。

无原图的独立检出中，参数和摘要核对通过；显式要求原图时按预期拒绝。快速验证运行 339 项，跳过 5 项，未出现失败；文档检查覆盖 253 份文件、2,953 条链接，没有缺失，另有 16 条提醒。主机 Debug、Release 各通过 953/953，ARM 格式诊断通过 16/16。

当前分支还复现了[原远端 CI](https://github.com/la-defense/mc-02_framework/actions/runs/50350180511)失败的练习检查。在 `801d89de` 的干净导出中，`check_exercises.py` 报告第 21 篇笔记链接到未跟踪的独立模拟器 TODO。把链接改为说明该文件归属和位置的文字，保留原检查，练习 4/4 通过。单独用 ARM 交叉编译器重建的运动学与状态静态库、非启动测试 ELF 的 SHA256 与原记录相同。这不是整机固件构建或实机运行结果。
