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

固件文件：`build/wsl/commission-integrated-aim-rel/Basic_Framework_MC02_commissioning_integrated_aim.elf`，SHA256 `91E8E2BDF493BE5F51C99921B42A84CDD983C2A88AF7DD1ABA86C7BDA5DAC126`。回退时可使用本次整片备份恢复烧录前的板上内容；恢复前仍须备份届时的参数，避免覆盖后来修改的值。也可选择原 `commission-integrated-rel` 预设重新构建；本次自瞄修改位于独立工作树，不覆盖原人工整车分支。

## 2026-12-05 DAP 状态与单独烧录

用户确认板卡为裸板，执行器供电物理断开。Windows 识别 Horco CMSIS-DAP v2（VID:PID `FAED:4870`）；自动探针扫描误报为 J-Link，实际操作始终显式使用 `interface/cmsis-dap.cfg`。第一次只读连接返回 `CMSIS-DAP command CMD_INFO failed`，没有读到 MCU，也没有烧录；用户重插后，同一只读配置连接成功。烧录前，匹配原版 ELF 的探针记录确认运行固件 Build ID 为 `ad10dbedf51b490988e8aee4c71d8576c47defea`、`init_stage=5`、`init_failed=0`，USB 为 ready、发送超时和恢复尝试均为 0。隔离观察固件不含遥控字段，`--rc` 报缺少符号，因此没有把该次输出解释为遥控状态。

烧录前按 100 kHz、64 KiB 分块读取 `0x08000000` 起 1 MiB。第 10 块途中 DAP 报 `cannot read IDR`，只得到 8 KiB；保留 `flash-09.partial.bin`，没有拿它拼接备份，也没有烧录。用户再次检查并重插探针后，重新读取该块和后六块。最终 16 块均为 65536 字节，合并整片 SHA256 为 `d59292182be2ba336048fc42417923f9a30f1353cc0bca70fe025aa2bcf38308`；其中 `0x080C0000` 起 256 KiB 参数区 SHA256 为 `413f4da1afa9483a6bf156cb7124f05276927eb843ce5d040c85725257120de4`，与上次板上记录相同。原始文件在 `build/MC02-0171-hil/flash-before/`，合并文件为 `flash-before.bin` 和 `parameters-before.bin`。

确认 ELF Build ID 为 `48503ee60cd8ace03fb028f4fdb0bb427e7ffdae`、配置为 `commissioning/integrated_aim/usb/sp`，程序及初始化数据的 FLASH 装载范围到 `0x0804850c`，未触及参数区。使用 `openocd -f interface/cmsis-dap.cfg -f target/stm32h7x.cfg -c 'adapter speed 100' -c 'init' -c 'program build/wsl/commission-integrated-aim-rel/Basic_Framework_MC02_commissioning_integrated_aim.elf verify reset' -c 'shutdown'`，退出码 0，日志明确显示 `Programming Finished`、`Verified OK`、`Resetting Target`。擦除补齐范围止于 `0x0805ffff`，仍不涉及参数区。完整输出见 `build/MC02-0171-hil/flash-aim.log`。

烧录后，用只读 DAP 与新 ELF 匹配，Build ID 为 `48503ee60cd8ace03fb028f4fdb0bb427e7ffdae`；`init_stage=5`、`init_failed=0`，两次读取 tick 增长。遥控没有接入：`online=0`、`enable_requested=0`、`estop_latched=1`、`fault_flags=1`（RC offline）、`safety_state=6`；视觉接收与发送计数均为 0，IWDG 复位标志为 0。参数区重新读取四个 64 KiB 块，烧录前后 262144 字节逐字节相同，SHA256 均为 `413f4da1afa9483a6bf156cb7124f05276927eb843ce5d040c85725257120de4`。对应日志见 `build/MC02-0171-hil/` 下的 `init-final-complete.log`、`rc-final-complete.log`、`vision-final-complete.log` 和 `parameters-after.log`。

收尾时主机只枚举 DAP 的 COM9，未枚举 STM32 USB CDC；本轮未打开业务串口、未发送任何 SP 帧，故 DTR、下行接收和上行回包尚未板上验证。全部 OpenOCD 进程已退出；没有使执行器动作。

记录上述结果后重新执行 `python3 tools/workflow/verify.py --fast`，TODO、文档链接与工具检查通过；工具测试 221 项中 4 项跳过。原始输出见 `build/MC02-0171-hil/verify-fast-after.log`。

## 未完成

尚无 USB CDC 枚举和真实上下行字节回读，也没有 DTR 握手、MCU 任务周期测量、云台角度符号核对或空仓动作验收。按仓库裸板 HIL 边界，本轮不发送使电机转动的 mode 1/2。DAP 启动和失联状态通过，不代表自瞄运动通过。
