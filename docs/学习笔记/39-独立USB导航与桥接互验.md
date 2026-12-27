# 独立 USB 导航：从一帧速度到大 yaw 反馈（MC02-0184）

`commission-navigation-rel` 独占 USB CDC。桥接节点使用 `/dev/ttyACM0`、115200、8N1，默认从 `/cmd_vel` 取速度，`control_gimbal: false`。不要让 SP 视觉进程打开同一端口。

| 方向 | ID | 载荷 / 整帧 | 内容 |
|---|---|---|---|
| 下行 | 0x01 | 43 / 49 B | 载荷偏移 4、8、12 分别是 vx、vy、wz。保留字段、云台角和末尾三个标志不触发动作。 |
| 上行 | 0x1D | 12 / 18 B | 大 yaw 样本时刻、按安装方向换算的 IMU pitch、大 yaw 相对角。角度用 rad。 |
| 上行 | 0x1E | 16 / 22 B | 四轮中最早的采样时刻、车体系 vx、vy、wz，单位 m/s、m/s、rad/s。 |

[收发实现](../../application/navigation/sentry_navigation.c)使用 `5A | 载荷长度 | ID | CRC8 | 载荷 | CRC16`。CRC8 只算前三字节，CRC16 从 5A 算到载荷末尾，低字节先发。两种上行帧可共用一次 40 字节 USB 提交，各有独立的校验。某组反馈过期就不发该组；发送忙时等下一轮新样本。这里没有发送可选的 `0x02` IMU 帧。pitch 是 IMU 估计，不是独立的 pitch 编码器测量，桥接节点只把 yaw 发布到关节话题。

**为什么不能直接发送枪口方向？** [关节读取](../../application/gimbal/gimbal.c)用大 yaw 单圈浮点角减去车型零位 88.24°，绕回 ±180°，再按安装方向换成弧度。若大 yaw 指向左侧 90°、小 yaw 又左偏 15°，关节仍应报约 1.571 rad，而不是 105° 或世界航向。失能且确认机械安全时，保持底盘不动，手转大 yaw，观察 `ros2 topic hz /joint_states` 和 `ros2 run tf2_ros tf2_echo base_link gimbal_yaw`。目标频率约 200 Hz；检查方向、幅度和 RViz 中底盘是否保持不动。这些需要现场验证。

**为什么速度不再旋转？** 上位机已把速度转回车头系。[命令入口](../../application/cmd/vehicle/commissioning_vehicle_cmd.c)选 `VEHICLE_PLAN_CHASSIS`，不叠加跟随转速。例如左移 0.4 m/s 在旧消息里是向右 −400 mm/s，底盘收到后再换回左正。加速阶段会先出现较小数值。上位机 0.3 s 未收到速度时仍发送零速，规划器按加速度限制减速；USB 本身断流超过 50 ms 则直接撤销目标。两者都不表示车体瞬间静止。

安全管理同时检查遥控、导航、整车反馈和急停。双下只请求使能，左下右上后才接受新速度，退出该档位不会改用摇杆。云台保持接管时的实际姿态。首次联测条件见[上车手册](../development/哨兵实车上车调试.md)。

## 不连车复现双向测试

下列双向测试依赖仓库外的上位机包。只跑普通主机回归不能代替互验。在仓库根目录执行，先把 `bridge` 设为上位机包路径；测试直接编译其 `crc.cpp`，用 `buildFrame` 发包并用 `parseFrame` 验收回包，不依赖 ROS 运行时。

```sh
bridge=/path/to/sentry_serial_bridge
out=$(mktemp -d)
flags="-Iapplication/navigation -Iframework/common/checksum -Iframework/platform/api -Iframework/runtime/usb -Wall -Wextra -Werror -fsanitize=address,undefined -fno-omit-frame-pointer -no-pie"
gcc -std=c11 $flags -c application/navigation/sentry_navigation.c -o "$out/nav.o"
gcc -std=c11 $flags -c framework/common/checksum/crc.c -o "$out/crc.o"
g++ -std=c++17 $flags -I"$bridge/include" tests/interop/navigation/sentry_bridge_interop.cpp "$bridge/src/crc.cpp" "$out/nav.o" "$out/crc.o" -o "$out/interop"
"$out/interop"
```

见[双向测试源码](../../tests/interop/navigation/sentry_bridge_interop.cpp)和[原提交验证记录](../workflow/tickets/MC02-0184-evidence/README.md)。
