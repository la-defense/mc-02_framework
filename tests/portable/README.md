# 跨板编译验收

在仓库根目录运行 `python3 tests/portable/check_targets.py`。需要 GNU Arm Embedded 工具链
（gcc、readelf、nm 和 newlib），不依赖已配置车型。只需要一块板时用 `--board rm-c` 或 `--board mc02`。

[同一清单](sources.txt) 在两种处理器上分别编译云台端、底盘端。角色宏用于展开生产通信分支，
不写入产品声明。报告目录每次新建，保留各对象的目标属性、符号、实际依赖文件和编译命令。
一个成功的主机测试不能代替它：两者虽都显示 ARM v7E-M，但 M4 的单精度与 M7 的双精度
浮点属性不同。详见 [C 板说明](../../framework/platform/rm-c/README.md) 和
[ST H723VG](https://www.st.com/en/microcontrollers-microprocessors/stm32h723vg.html)。

检查对象仍保留对 `Platform*` 的未解析引用，这是有意的。证明的是通用代码通过接口调用，
不是板级实现已经链接、CAN 已通或任务时序已在板上验证。
