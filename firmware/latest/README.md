# 哨兵最新综合调试候选

本目录对应 `sentry` 的源码提交 `edba5d4594b388c92d4c11e3fc90aab18b4444b0`，预设为 `commission-integrated-vision-rel`。源码身份、工具版本、文件大小和 SHA-256 以 [manifest.json](manifest.json) 为准。

**本版已于 2026-12-19 烧录并通过校验、复位与失能启动检查，仍不是已验收的带弹比赛固件。** 本次只读观察为 SAFE、故障 0、功能许可和云台／发射参考为 0，没有发送视觉命令或执行机构运动；记录见 [MC02-0178](../../docs/workflow/tickets/MC02-0178-evidence/README.md)。固件本身仍含云台、底盘、摩擦轮和拨弹驱动能力，不能因 `fire_allowed=0` 就把它当成完全无电机输出的裸板观察版。

## 文件与构建

- [ELF](Basic_Framework_MC02_commissioning_integrated_vision.elf)：保留调试符号，Build ID 为 `8e5e529f978a56ce160a397d059efe19c19d455d`。
- [BIN](Basic_Framework_MC02_commissioning_integrated_vision.bin)：304824 B；本机静态检查的加载结束地址为 `0x0804A6B8`，不包含参数区，但这不是实际擦写范围验证。

在 WSL Ubuntu-22.04 的本仓库根目录执行：

```sh
cmake --preset commission-integrated-vision-rel -B /home/mc02/build/mc02-sentry-layout-20261219
cmake --build /home/mc02/build/mc02-sentry-layout-20261219 --parallel 4
python3 tools/workflow/check_product_layout.py --root .
```

这次与 `7c79bc01` 比较，运行源码、参数和构建预设未改；整理的是产品目录、配置选择入口、测试与说明。替换源目录和构建目录后，244 条编译命令一致，生成的 `mc02_build_config.h` 逐字节相同。新 ELF/BIN 与旧文件的大小和哈希不同，不能据此宣称二进制相同。

## 验证范围

构建归档阶段的 ARM 配置、完整编译、专用 profile 检查和产物身份检查通过。RAM 使用 124784/131072 B（95.20%），板上栈余量、USB 时序和机构联动仍待验收。编译保留 `sentinel_config.c` 的 `-Wmissing-braces` 告警。

历史 MC02-0176 的主机 Debug/Release 各 944 项通过，但该轮 `--fast` 因本机缺少独立 `tools/referee_sim/referee_sim_app` 未全过；不能将历史结果写成本次全部通过。原始命令、输出和哈希见[本轮构建记录](../../docs/workflow/tickets/MC02-0177-evidence/sentry-build.md)，控制行为见[综合调试规格](../../docs/workflow/specs/commissioning-integrated-vision.md)。
