# MC02-0178｜单腿运动学 C 移植与对照（2026-12-24）

> 以下数字、文件哈希和固件记录来自原独立工程。合入后路径改为 MC02-0178，保留历史 results.json 的原始字节；当前分支尚无可构建的整机固件。本分支核对结果见[合入验证](../MC02-0178-chassis-evidence/README.md)。

[头文件](../../../../application/chassis/wheel_leg/wheel_leg_kinematics.h) · [C 实现](../../../../application/chassis/wheel_leg/wheel_leg_kinematics.c) · [Python 基准](../../../../tools/wheel_leg/leg_kinematics.py) · [逐项结果及文件摘要](results.json) · [公式和调用示例](../../../学习笔记/39-轮腿实拍与双平行四边形.md)

## 验证了什么

同一份 C 源码在主机 Debug、Release 和 Cortex-M7 指令仿真中分别通过 **20,000 组常规姿态、3,120 组共线附近姿态和 11 个单独边界用例**。三种环境重复使用同一批输入，不相加。M7 对照运行交叉编译出的 ARM 指令和目标端数学库。未连接实车、烧录固件或写电机零位。

- `WheelLegAnglesFromPositions` 按 ID 4/1 或 3/2 区分两杆，允许交换输入顺序，拒绝错侧、重复和未指定方向。按 `q = s × (p − p₀)` 换算。量程检查不能代替机械限位。程序不读取串口，不证明两路同步。
- `WheelLegForward` 以髋轴为原点，x 朝前、z 朝上；两段绝对杆角从正下向前为正。一次算出轮心、腿长、摆角和雅可比。伸直或反折时返回 SINGULAR，仅保留几何位置等诊断数据，雅可比清零。
- `WheelLegInverse` 要求调用方传入 `sin(β−α)` 的符号。越界、共线或非法输入都不返回候选角。正下参考由调用方提供，[四髋估计表](../MC02-0178-hip-capture-evidence/four-hip-zero-estimates.json)没有编进 C 库。

[原底盘入口](../../../../framework/modules/kinematics/unsupported/wheel_leg.c)仍返回不支持并清空四个轮速。五个现有裸板预设没有链接新算法。此次产物是单腿数学库，不是平衡控制器。

## 对照结果

[对照程序](../../../../tools/wheel_leg/compare_kinematics.py)使用与原 Python 测试相同的种子 174 和 10,000 组双分支输入，再取 CAD 保存姿态附近 ±15° 的 100 × 100 网格。两侧各 10,000 组；正、负弯曲分支分别 5,000 和 15,000 组。先检查电机配对，再用同一轮心比较逆解。角差按整圈等价计算，位置读数本身不折回。

| 常规姿态最大绝对差 | 主机 Debug | 主机 Release | M7 指令仿真 | 本次比较上限 |
|---|---:|---:|---:|---:|
| 轮心平面距离（m） | 0 | 5.56e−17 | 7.86e−17 | 1e−12 |
| 腿长（m） | 5.56e−17 | 5.56e−17 | 1.12e−16 | 1e−12 |
| 摆角（rad） | 0 | 4.45e−16 | 8.89e−16 | 1e−12 |
| 雅可比元素（m/rad） | 0 | 2.78e−17 | 2.78e−17 | 1e−12 |
| 同一轮心的逆解角（rad） | 3.56e−15 | 3.56e−15 | 7.11e−15 | 1e−10 |
| 正解再逆解与输入角之差（rad） | 1.29e−14 | 1.29e−14 | 1.29e−14 | 1e−10 |

表中非零数向上取三位有效数字。用两次独立的 Python 正解作中心差分，雅可比预测与位置差分的最大差小于 1.42e−10 m；虚功两侧最大差小于 1.44e−10 J。数值只反映这些输入下两种计算的差异。

**共线附近单列。** 由两杆夹角到 0 或 π 的距离取 12 个值，遍历两个方向和 65 个大腿角。1,300 组被判为奇异，另 1,820 组按指定分支往返成功。近边界的最大角差约 2.09e−10 rad，轮心回算差小于 2.43e−16 m。角差单独按 1e−8 rad 检查，不能拿常规样本误差代替。

**独立孔距和反馈对照。** [反馈测试](compare_feedback.py)复用[连杆交点算法](../MC02-0178-leg-observation-evidence/verify.py)，按 V、S、T 轴心恢复轮心，再把同一网格的 20,000 条模拟载荷交给[现有 C 解码器](../../../../framework/modules/motor/dm/dm_protocol.c)。两种主机构建结果相同：

| 10,000 组 CAD 网格的轮心对照 | 最大平面距离 |
|---|---:|
| 未量化的 C 正解与独立孔距算法 | 0.000185 mm |
| 经 16 位位置量化和单精度解码后，与未量化的 C 正解相比 | 0.086203 mm |
| 经量化、解码的 C 正解与独立孔距算法 | 0.086146 mm |

三行最大值不一定来自同一姿态。**这些不是实车精度、实车可达范围或控制限值。** 还缺少同姿态同步实帧、独立杆角和轮心测量、断电基准复核及机械干涉记录。

## 发现与修正

- [C 边界回归](../../../../tests/host/vehicle/wheel_leg/wheel_leg_kinematics_test.c)发现直接输入 0.04、0.46 m 时，轴距加减的末位舍入会把共线误报为越界。现用小量舍入余量区分范围，再按 `|cos(β−α)| ≥ 1 − 10⁻¹²` 拒绝不确定的分支。没有把越界位置压回边界。
- 本机 Unicorn 2.1.4 最初同时指定 MCLASS 标志和 M7，回读为 M33，首条双精度绝对值指令失败。现在使用 Thumb 模式后指定 M7，并且[脚本](compare_m7.py)检查回读型号。最终在仿真中完成 68,071 次函数调用。
- 在独立副本上分别故意丢掉方向符号、误用相对膝角、颠倒 z、固定逆解分支、写错雅可比列和去掉共线检查，六次均被对照程序发现。C 手算测试通过 AddressSanitizer 和 UndefinedBehaviorSanitizer；启用 `-ffast-math` 的试编译按预期被拒绝。

## 复现

下列命令在仓库根目录的 WSL Bash 中运行。主机 CTest 不需要仿真器。使用新建的本地构建目录，保留原工程配置。

```bash
b="$HOME/infantry-kin-c-98379729"
e=docs/workflow/tickets/MC02-0178-kinematics-evidence
python3 -B -X utf8 tools/workflow/verify.py --no-wsl --host --build-root "$b" --parallel 6
# 仅历史工程运行过：python3 -B -X utf8 tools/workflow/verify.py --no-wsl --firmware --build-root "$b" --parallel 6
python3 -B -X utf8 tools/workflow/verify.py --no-wsl --fast
cc -std=c11 -O2 -fno-fast-math -shared -fPIC modules/motor/DMmotor/dm_protocol.c -lm -o "$b/libdm_decode.so"
for cfg in host-debug host-release; do
  ctest --test-dir "$b/$cfg" -V -R 'wheel_leg_kinematics|production_chassis_kinematics|wheel_leg_motor_readback'
  python3 -B -X utf8 "$e/compare_feedback.py" "$b/$cfg/libwheel_leg_kinematics_host.so" "$b/libdm_decode.so"
done
```

快速验证的 TODO 和文档检查均通过，工具测试 278 项中 274 项通过、4 项跳过。主机 GCC 11.4.0 的 Debug 和 Release 各通过 913 项。扩展边界扫描后，两套构建各复跑 4 项相关测试，均通过。既有 `bench-debug`、`bench-rel`、`rcdiag-debug`、`rcdiag-rel`、`identdiag-debug` 均通过构建和配置隔离检查。

以下是独立 ARM 构建与可选指令仿真。编译器为 arm-none-eabi-gcc 10.3.1。**此 ELF 没有启动代码或中断向量表，不可烧录。** 其中的链接地址只供仿真脚本使用。

```bash
mkdir -p "$b/m7"
opt=(-mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard -O2 -fno-fast-math)
arm-none-eabi-gcc "${opt[@]}" -std=c11 -fstack-usage -ffunction-sections -fdata-sections \
  -c application/chassis/wheel_leg_kinematics.c -o "$b/m7/wheel_leg_kinematics.o"
arm-none-eabi-ar rcsD "$b/m7/libwheel_leg_kinematics.a" "$b/m7/wheel_leg_kinematics.o"
arm-none-eabi-gcc "${opt[@]}" -nostartfiles --specs=nosys.specs \
  -Wl,-e,WheelLegForward,-Ttext=0x08000000,-Tdata=0x20000000 \
  "$b/m7/libwheel_leg_kinematics.a" -lm -o "$b/m7/kinematics.elf"
python3 -m pip install --target "$b/emu" --only-binary=:all: --no-deps unicorn==2.1.4 pyelftools==0.32
PYTHONPATH="$b/emu" python3 -B -X utf8 "$e/compare_m7.py" "$b/m7/kinematics.elf"
```

单独的目标文件代码段为 928 B，不包含数学库。编译器报告的三个接口自身栈帧分别为 8、56、40 B，不含调用链。未测板上耗时或任务栈峰值。上板前还要确认采样时间、有效期和位置连续性，不能从这些测试推断可用控制频率。
