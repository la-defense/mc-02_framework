# 麦轮步兵 · Mecanum-Infantry

本分支用通用框架驱动一块大疆 C 板（STM32F407IGH6），负责四轮底盘和两轴云台。DT7 / DR16 接 DBUS，哨兵的 `restar-25-roi` 通过 micro USB 虚拟串口传 SP。两个摩擦轮和拨盘只读反馈。

**先看 [接线、标定与九档操作](vehicle/mecanum_robot/README.md)。** 首次接板先用 `c-observe`，不接执行器。`c-vision` 是会输出电流的限幅联调版，不是已经在实车验收的比赛固件。**双上现在是小陀螺，标定和停机用双下。**

[固件和版本核对](firmware/README.md) · [产品声明](vehicle/product.json) · [为什么要分开两个 Yaw](docs/学习笔记/39-麦轮步兵的两个偏航角与视觉接管.md)

## 在 WSL 仓库根目录构建

需要 Python 3、CMake 3.21 以上、Ninja、Arm GNU 工具链及 newlib nano。主机回放还需要本机 GCC。以下命令不会烧录。

```sh
python3 tools/workflow/check_product_layout.py --branch Mecanum-Infantry
python3 tools/workflow/verify_product.py --parallel 4
```

看到 `c-observe ... CAN TX=False` 和 `c-vision ... CAN TX=True` 后，分别从 `build/wsl/c-observe/` 与 `build/wsl/c-vision/` 取同名 ELF、HEX 和 BIN。VS Code 默认构建任务执行同一检查。只改一版时可用 `cmake --preset c-vision && cmake --build --preset c-vision`。

```sh
# 整个框架和本车的工具、主机 Debug / Release、固件检查
python3 tools/workflow/verify.py --fast --host --firmware --parallel 4
# 只跑本车回放，不要求下载视觉仓库
cmake -G Ninja -S vehicle/mecanum_robot/tests -B build/mi-host
cmake --build build/mi-host --parallel 4
ctest --test-dir build/mi-host --output-on-failure
```

如需和实际视觉工作树互测，见 [上位机离线验证](vehicle/mecanum_robot/README.md#离线互通)。不传上位机目录时，不会运行外部 C++ 用例。

## 在哪里改

| 需求 | 入口 |
|---|---|
| 电机接线、轮径、轴距与轮距 | [wire.c](vehicle/mecanum_robot/src/wire.c) |
| 安装方向、零点、IMU 与行程 | [calibration.c](vehicle/mecanum_robot/src/calibration.c) |
| 使能、失联与手动控制 | [supervisor.c](vehicle/mecanum_robot/src/supervisor.c)、[control.c](vehicle/mecanum_robot/src/control.c) |
| CDC、SP 和姿态符号 | [usb.c](vehicle/mecanum_robot/board/usb.c)、[vision.c](vehicle/mecanum_robot/src/vision.c) |
| CAN 帧最终出口 | [transmit.c](vehicle/mecanum_robot/board/transmit.c) |
| 生产源码清单与 F407 启动 | [core.cmake](vehicle/mecanum_robot/cmake/core.cmake)、[firmware.cmake](vehicle/mecanum_robot/cmake/firmware.cmake) |

新任务在 [.Doc/TODO.md](.Doc/TODO.md) 使用 MI 编号。本线从 [通用框架 main](https://github.com/la-defense/mc-02_framework/tree/main) 单独建立，不是原有的 `infantry-chassis` 或 `infantry-gimbal`。只合入需要的公共修复，不把整车分支合回主线。原五线的 [分工和同步规则](docs/workflow/specs/branch-layout.md)不变。原工作流的 push 触发列表不包含本分支，交付前须按上面的命令本地验证。
