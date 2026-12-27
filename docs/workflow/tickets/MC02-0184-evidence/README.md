# MC02-0184 · USB 导航版软件验证

基线 `c7925405ee13bcc09c09d7b0fe30c12bb8bef476`。原 `commission-vehicle-rel` 能构建，但没有导航预设，ELF 没有 USB 收包派发入口。原 `robot-single-v2-rel` 因核心机械配置未确认而拒绝配置。本次不改变该限制，另设 `commission-navigation-rel`，沿用单板受限整车的轮速、功率、加速度和急停检查。

## 本机结果

WSL Ubuntu 22.04，CMake 3.22.1，arm-none-eabi-gcc 10.3.1。构建目录可自行指定。除上述预期拒绝外，下列检查均返回 0。

| 检查 | 结果 |
|---|---|
| `python3 tools/workflow/verify.py --fast` | TODO 和文档链接检查通过；工具测试共 246 项，跳过 5 项，无失败。 |
| `python3 tools/workflow/verify.py --host` | Debug 和 Release 各 946/946 通过。包含真实导航命令入口的人工授权、非零方向、共同期限、掉线及切档检查，另测大 yaw 跨零、90° 和反馈过期。 |
| [上位机双向测试](../../../学习笔记/39-独立USB导航与桥接互验.md) | 使用外部包的原始 C++ 代码，ASan、UBSan 下通过。遍历 48 个拆分点和 49 个单字节损坏位置，另测错误长度、类型、NaN、超限、拼包、缺块、重连、计时回绕、忙时丢帧。上位机从一次 40 B 上行中分别读出两组实际测试值。 |
| `python3 tools/workflow/verify.py --firmware --presets bench-rel` | 裸板构建、源码隔离和生产配置拒绝检查通过。 |
| `python3 tools/workflow/presets.py --check-cmake` | 原预设清单通过。 |
| 导航版和原 `commission-integrated-vision-rel` | 分别通过 ARM 链接及 `check_firmware_profile.py`。导航版必须有 USB 初始化、收发及大 yaw 读口，不能有 SP 视觉和发射入口。 |

导航版复现命令：

```sh
cmake --preset commission-navigation-rel
cmake --build --preset commission-navigation-rel
dir=build/wsl/commission-navigation-rel
python3 tools/workflow/check_firmware_profile.py "$dir/Basic_Framework_MC02_commissioning_navigation.elf" --build-dir "$dir" --profile commissioning --commissioning-target navigation --role single --vision-transport usb --ui-disabled
```

上位机参考包未修改，也未拷入固件仓库。输入文件 SHA-256：

- `include/sentry_serial_bridge/protocol.hpp`：`c544d04db203e18b4bd5e3d2ad5485a069dd4838ffc0fc54bc9f27f298abb045`
- `src/crc.cpp`：`54c8a27249757ca82860b777c86bbbbe8d3708d52da03865cfe7a82fc2adde8b`

## 边界与恢复

本次没有连接或烧录 MC-02，没有运行 ROS 2 节点。实测 USB 枚举、5 ms 发送周期、关节零位与方向、底盘运动和失联后的实际停车距离仍需现场验收。普通 RAM 静态占用 124592 / 131072 B，尚未测任务栈余量。切回 `sentry-vision` 可取回分支拆分前的源码和视觉固件；切换 Git 分支不会改写板上程序。
