# RoboMaster 开发板 C 型

步兵云台板型由车队确认是 **STM32F407IG**。[编译档](target.json) 指定 Cortex-M4、
单精度浮点和 hard-float ABI。型号资料：[ST F407IG](https://www.st.com/en/microcontrollers-microprocessors/stm32f407ig.html)、
[RoboMaster C 型](https://www.robomaster.com/zh-CN/products/components/general/development-board-type-c)。

`rm-c` 表示硬件，不等于 `gimbal`。在仓库根目录用
`python3 tests/portable/check_targets.py --board rm-c` 分别把两种角色的公共清单编成目标文件。
没有使用 MC-02 的启动文件、HAL、内存布局，也没有加载哨兵配置。

这里还不是可烧录的板级包。没有引脚和资源绑定，没有启动、链接、上电或实板验收；
`vehicle/product.json` 继续保持未配置，不能借用另一块板的固件预设。
