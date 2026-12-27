# MC02-0178｜Infantry 单腿状态解算与对照

> 以下数字、文件哈希和固件记录来自原独立工程。合入后路径改为 MC02-0178，保留历史 results.json 的原始字节；当前分支尚无可构建的整机固件。本分支核对结果见[合入验证](../MC02-0178-chassis-evidence/README.md)。

2026-12-24，基线 `b7e78078`。本次验证的是同一组输入经不同公式计算后是否一致。**没有实车同步速度样本**，没有连接串口或 CAN、修改零位、烧录或输出。下文的误差是数值差，不能当作实车精度。

## 使用方法

[接口](../../../../application/chassis/wheel_leg/wheel_leg_state.h) · [C 实现](../../../../application/chassis/wheel_leg/wheel_leg_state.c) · [可编译示例](example.c) · [推导和手算](../../../学习笔记/39-轮腿实拍与双平行四边形.md) · [完整结果和 SHA256](results.json)

- `WheelLegStateFromAngles` 读大腿和小腿相对车架的绝对角及其角速度。大腿长 0.210 m，小腿长 0.250 m。两角都从车架正下方往车头量。不要把小腿角改成相对膝角。
- `WheelLegStateFromFeedback` 读同侧两路已解码样本。左后 4、左前 1，右后 3、右前 2，顺序不限。每一路的位置和速度应来自同一帧。调用方参考[四髋记录](../MC02-0178-hip-capture-evidence/four-hip-zero-estimates.json)提供各自的方向与可用参考，速度传原符号。参考只是估计值，跨上电是否保持仍需核实。
- 反馈入口用同一单调时钟检查两帧是否来自未来、最旧一帧是否过期、二者时差是否超过上限。恰好等于上限可用，最大时差为零时必须同刻。时限由调用方提供，不做时间补偿。时间检查不能代替核对帧来源、状态和轴端。
- 只在返回 `WHEEL_LEG_STATE_OK` 时使用四项输出：髋轴到轮心的长度 **m**、车体系摆角 **rad**、伸长为正的腿长变化速度 **m/s**、前摆为正的摆角速度 **rad/s**。失败时非空输出清零；不能当作静止或收腿。沿用原正解的共线判断，伸直或反折附近若原雅可比不可用，整组返回 `SINGULAR`。只看位置可单独用原正解。

## 三条计算路径

C 用正解的雅可比求轮心速度，再沿腿和垂直于腿的方向投影。[Python 基准](../../../../tools/wheel_leg/leg_state.py)直接对余弦定理和虚拟腿相对大腿的偏角求导。[对照脚本](../../../../tools/wheel_leg/compare_leg_state.py)还用原位置正解分别求取前后一个、两个步长的值，按四点中心差分算速度。摆角差取短弧，速度本身不折回。

三个环境都使用同一批 20,000 组合成输入：固定种子 174 的 10,000 组随机姿态，以及 CAD 保存姿态附近 100 × 100 网格。每组同时检查杆角入口、反馈入口。四种 ID 顺序各 5,000 组。下表是这批输入相对独立 Python 解析式的**最大绝对差（向上保留三位有效数字）**，未把三次重复当作 60,000 组不同姿态。

| 环境与入口 | 腿长 m | 摆角 rad | 伸缩速度 m/s | 摆角速度 rad/s |
|---|---:|---:|---:|---:|
| 主机 Debug / Release，杆角 | 1.12e−16 | 1.78e−15 | 2.67e−14 | 1.09e−12 |
| 主机 Debug / Release，反馈 | 2.09e−16 | 5.67e−15 | 4.80e−14 | 1.82e−12 |
| Cortex-M7 指令仿真，杆角 | 1.12e−16 | 2.00e−15 | 2.67e−14 | 1.09e−12 |
| Cortex-M7 指令仿真，反馈 | 2.23e−16 | 5.78e−15 | 4.80e−14 | 1.88e−12 |
| 对照允许差 | 1e−12 | 1e−12 | 1e−12 | 1e−10 |

- 与四点差分相比，20,000 组的两项速度最大差分别小于 8.29e−11 m/s、1.46e−9 rad/s。另跑 2,049 点变速轨迹，摆角跨过 ±π 共 4 次，两项最大差分别小于 1.83e−12 m/s、1.33e−11 rad/s。差分允许差为 2e−9 m/s、1e−7 rad/s。
- 另扫 3,120 个接近伸直、折叠的输入：1,300 个按原共线规则拒绝，1,820 个通过，后者摆速最大解析差小于 2.00e−12 rad/s。另查 10 组错误反馈及恰好等于时限的有效样本。M7 共执行 45,180 次入口调用，未测板上耗时或栈峰值。
- 主机 Debug 对原 20,000 组逐一加整圈、两杆同时转相同角度、叠加共同角速度、反向运动和前后镜像，共 100,000 项关系检查。11 份刻意改错的临时副本均被测试发现，包括速度互换、忽略左侧符号、错把前杆当相对角、漏查时差和失败时残留旧值。这些副本未进入工程。
- [C 边界测试](../../../../tests/host/vehicle/wheel_leg/wheel_leg_state_test.c)通过普通构建以及地址、未定义行为和浮点除零检查。`-ffast-math` 构建按预期失败。[Python 独立用例](../../../../tests/tools/wheel_leg/test_leg_state.py)通过 5 项。仓库快速检查通过，工具测试共 298 项，其中 4 项跳过。主机 Debug、Release 分别通过 915/915 项。五套既有固件均通过原配置检查，逐一查符号表，没有链接新状态入口。

## 反馈量化与实车数据

[解码对照](compare_state_feedback.py)用工程的 [dm_protocol.c](../../../../framework/modules/motor/dm/dm_protocol.c) 解码 20,000 个合成载荷，组成 10,000 个网格姿态。位置 16 位、速度 12 位，合成杆速绝对值不超过 3 rad/s。两种比较回答不同问题：

| 对照对象（主机 Debug / Release） | 腿长 m | 摆角 rad | 伸缩速度 m/s | 摆角速度 rad/s |
|---|---:|---:|---:|---:|
| 共同使用解码后输入，C 对 Python | 1.12e−16 | 1.34e−15 | 1.89e−15 | 9.95e−14 |
| C 用解码后输入，Python 用量化前输入 | 7.86e−5 | 1.59e−3 | 4.51e−3 | 7.36e−2 |

表中最大差均向上保留三位有效数字，不是所有姿态的误差上限。±45 rad/s 映射到 0…4095 时，2047 和 2048 分别约为 −0.01099 和 +0.01099 rad/s。只借用 [L1](../MC02-0178-static-geometry-evidence/left-l1.json)、[R1](../MC02-0178-static-geometry-evidence/right-r1.json) 的归档位置，给两路速度分别填入这两个码，组合得到的表观伸缩速度绝对值可达约 2.424 mm/s，表观摆速约 0.01099 rad/s。未加死区或滤波。分次截图只能复核位置，原位置预览在改动前后逐字节一致，记录中的 `measured_rates` 仍为 `null`。

## 复现（仓库根目录，Linux / WSL）

```sh
b="$HOME/infantry-leg-state-b7e78078"
e=docs/workflow/tickets/MC02-0178-leg-state-evidence
python3 -B -X utf8 tools/workflow/verify.py --no-wsl --fast
python3 -B -X utf8 tools/workflow/verify.py --no-wsl --host --build-root "$b" --parallel 5
# 仅历史工程运行过：python3 -B -X utf8 tools/workflow/verify.py --no-wsl --firmware --build-root "$b" --parallel 5
python3 -B -X utf8 tests/tools/test_leg_state.py
python3 -B -X utf8 tools/wheel_leg/leg_state.py --demo
cc -std=c11 -O2 -fno-fast-math -Iapplication/chassis "$e/example.c" \
  application/chassis/wheel_leg_{kinematics,state}.c -lm -o "$b/example"
"$b/example"
cc -std=c11 -O2 -fno-fast-math -fPIC -shared modules/motor/DMmotor/dm_protocol.c -lm -o "$b/libdm_decode.so"
for mode in debug release; do
  lib="$b/host-$mode/libwheel_leg_kinematics_host.so"
  ctest --test-dir "$b/host-$mode" -R wheel_leg_state --output-on-failure
  python3 -B -X utf8 tools/wheel_leg/compare_leg_state.py "$lib"
  python3 -B -X utf8 "$e/compare_state_feedback.py" "$lib" "$b/libdm_decode.so"
done
```

[指令仿真](compare_state_m7.py)复用原运动学环境（Unicorn 2.1.4、pyelftools 0.32）。单独链接的 ELF 只供仿真调用，没有启动代码，不用于烧录。接上文的 Bash 变量：

```sh
m="$b/m7"
mkdir -p "$m"
opt=(-mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard -O2 -fno-fast-math)
for mod in wheel_leg_kinematics wheel_leg_state; do
  arm-none-eabi-gcc "${opt[@]}" -std=c11 -pedantic -Wall -Wextra -Werror -Wshadow -Wconversion -Wdouble-promotion -ffunction-sections -fdata-sections -fstack-usage -c "application/chassis/$mod.c" -o "$m/$mod.o"
done
arm-none-eabi-ar rcsD "$m/libwheel_leg_state.a" "$m/wheel_leg_state.o" "$m/wheel_leg_kinematics.o"
arm-none-eabi-gcc "${opt[@]}" -nostartfiles --specs=nosys.specs -Wl,-e,WheelLegStateFromFeedback,-Ttext=0x08000000,-Tdata=0x20000000,-Map="$m/leg_state.map" "$m/libwheel_leg_state.a" -lm -o "$m/leg_state.elf"
# 若已在当前 Python 环境安装这两个依赖，可省去 PYTHONPATH。
PYTHONPATH="$HOME/infantry-kin-c-98379729/emu" python3 -B -X utf8 "$e/compare_state_m7.py" "$m/leg_state.elf"
```

本机原始日志、差异补丁、恢复核验和 ARM 静态库放在 `build/infantry-leg-state-20261224/`。完整数值、输入文件按 LF 计算的 SHA256 和 ARM 文件原始 SHA256 见本目录 [results.json](results.json)。
