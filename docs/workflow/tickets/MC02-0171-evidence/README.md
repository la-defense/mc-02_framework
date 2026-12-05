# MC02-0171 软件验证记录

基线：固件交付分支 `c3e108cb`；上位机 ROI `e67c4d28`。上位机源码未修改，原工作区未覆盖。产物来自独立 `feat/restar-roi-autoaim` 工作树。基线 `commissioning_integrated_cmd.c` 的 SHA256 为 `6E21B67318E731C094A5FDCC2CDB9E708D5A6705D546A5DF0CAF966C89B6953C`；新文件为 `B699EB51D53AF82EE312E597F6E5B930AF9C3625D06B1AAE76650522AFF1763C`。

## 已执行

- `cmake --preset commission-integrated-aim-rel`：配置成功。
- `cmake --build --preset commission-integrated-aim-rel -j4`：ARM ELF 链接成功，FLASH 296204 B、RAM 119120 B；这是软件构建记录，不是板上时限结论。
- `cmake -S tests/host -B build/wsl/host-autoaim -G Ninja -DCMAKE_BUILD_TYPE=Debug`：配置成功。
- `cmake --build build/wsl/host-autoaim --target commissioning_integrated_aim_test -j4` 与 `ctest --test-dir build/wsl/host-autoaim -R production_integrated_vision_priority --output-on-failure`：1/1 通过。覆盖免手势 READY、mode 1/2/0、超限 pitch 拒绝、超时回遥控、无线失联／重连。
- `cmake --build build/wsl/host-autoaim --target integrated_aim_shooter_test -j4` 与对应 `ctest -R production_integrated_vision_shooter`：1/1 通过。使用生产发射入口核对双轮 100 ms 就绪、−6 rad/s、mode 1 停拨弹及视觉过期时整组停止。
- 原人工整车 `commission-integrated-rel` 重新配置和 ARM 链接成功。
- 首次 `verify.py --fast` 在工具测试因独立 `referee_sim_app` 缺失而退出 1；将已有独立仓库以本地软链接接入后重跑，TODO、文档和工具检查通过，工具测试 221 项中 4 项跳过。
- 首次 `verify.py --host` 在新测试的格式编译标志检查失败，补齐 `-Wformat` 系列标志后重跑通过；Debug、Release 各 942/942 项通过。修改测试用例后又单独执行两项自瞄回归，2/2 通过。

固件文件：`build/wsl/commission-integrated-aim-rel/Basic_Framework_MC02_commissioning_integrated_aim.elf`，SHA256 `91E8E2BDF493BE5F51C99921B42A84CDD983C2A88AF7DD1ABA86C7BDA5DAC126`。未烧录。回退方法：选择原 `commission-integrated-rel` 预设重新构建；本次自瞄修改位于独立工作树，不覆盖原人工整车分支。

## 未完成

尚未烧录本固件，也未连接 USB CDC 或探针；没有真实上下行字节回读、DTR 握手确认、MCU 任务周期测量、云台角度符号核对或空仓动作验收。按仓库裸板 HIL 边界，不在当前环境发送使电机转动的 mode 1/2。禁止把以上主机断言写成实机结果。
