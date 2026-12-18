# MC02-0177 哨兵分支重新构建记录

任务状态以 [TODO](../../../../.Doc/TODO.md) 为准。本次在 `sentry` 的 `edba5d4594b388c92d4c11e3fc90aab18b4444b0` 上重新构建；开始时工作树干净。构建目录 `/home/mc02/build/mc02-sentry-layout-20261219` 在配置前不存在，没有覆盖历史产物。

## 命令与结果

以下 ARM 命令在 WSL Ubuntu-22.04、本仓库根目录运行。工具为 ARM GCC 10.3.1 20210621、CMake 3.22.1、Ninja 1.10.1。

```sh
cmake --preset commission-integrated-vision-rel -B /home/mc02/build/mc02-sentry-layout-20261219
cmake --build /home/mc02/build/mc02-sentry-layout-20261219 --parallel 4
python3 tools/workflow/check_firmware_profile.py --profile commissioning --commissioning-target integrated_vision --role single --vision-transport usb --ui-disabled --build-dir /home/mc02/build/mc02-sentry-layout-20261219 --nm arm-none-eabi-nm /home/mc02/build/mc02-sentry-layout-20261219/Basic_Framework_MC02_commissioning_integrated_vision.elf
arm-none-eabi-readelf -n /home/mc02/build/mc02-sentry-layout-20261219/Basic_Framework_MC02_commissioning_integrated_vision.elf
arm-none-eabi-readelf -lW /home/mc02/build/mc02-sentry-layout-20261219/Basic_Framework_MC02_commissioning_integrated_vision.elf
```

五条命令均退出 0。构建完成 246 个步骤；专用检查输出 `PASS: commissioning/single linked profile, receive consumers, and selected sources`。`sentinel_config.c` 初始化器仍有 `-Wmissing-braces` 告警，不影响退出状态。

新 Build ID 为 `8e5e529f978a56ce160a397d059efe19c19d455d`。FLASH 使用 304824/786432 B；RAM 使用 124784/131072 B（95.20%，余 6288 B）；DTCMRAM 使用 68416 B、RAM_D2 使用 23552 B、RAM_D3 使用 128 B。最后一个 Flash LOAD 的物理地址为 `0x0804A2AC`、文件长度为 `0x40C`，结束地址（不含）为 `0x0804A6B8`，低于参数区起点 `0x080C0000`。这仅是静态地址检查，没有擦写实测。

## 与整理前版本的关系

```sh
git diff --exit-code 7c79bc01 edba5d4594b388c92d4c11e3fc90aab18b4444b0 -- Core application bsp modules USB_DEVICE Drivers Middlewares CMakePresets.json
```

该命令退出 0，无差异输出；运行源码、参数和预设未改。CMake 增加产品配置检查，并允许源码选择测试显式指定 fixture 目录；真实哨兵仍选择 `application/config/sentinel_robot`。

旧构建位于 `build/attitude-continuity-fix/build/wsl/commission-integrated-vision-rel`。新旧各 244 条编译命令及源码集合，在替换 Linux/Windows 源目录和构建目录后完全一致；生成的 `mc02_build_config.h` 逐字节相同，源码选择报告替换目录后相同。首次比较脚本未替换 Windows 调试映射路径，且使用了系统默认 GBK 读取 UTF-8 头文件，退出 1；修正比较命令后退出 0，没有改动固件源码。

新 BIN 比旧 BIN 少 152 B，ELF/BIN 哈希也不同。源路径和调试映射改变可能影响路径字符串与调试数据，本次未做逐段归因，不把“源码和选项一致”写成“二进制完全相同”。

## 交付与未做事项

产物已复制到 [firmware/latest](../../../../firmware/latest/README.md)，其 [manifest.json](../../../../firmware/latest/manifest.json) 记录 `source_commit=edba5d45...`。ELF 为 3736892 B、SHA-256 `2e0bac130a467108d7454f490df371fd89209665a7a634680b4772d22dd949c4`；BIN 为 304824 B、SHA-256 `6b0d1f0e5323ec9659e7b4510ea2b33034a00e76ecf0548e11a1bbfc519fccb3`。

`python3 tools/workflow/check_product_layout.py --root .` 退出 0，核对产品配置、源码祖先关系及真实产物哈希/大小；`python3 tools/workflow/check_docs_links.py --root .` 退出 0，236 个文档、2739 条链接，缺失 0、提醒 17。暂存后读取 `git show :firmware/latest/<文件名>`，ELF/BIN 的 Git blob 均与磁盘逐字节相同，SHA-256 与清单一致。原始输出分别在 `build/MC02-0177-sentry-package-check.log`、`build/MC02-0177-sentry-docs-check.log`、`build/MC02-0177-sentry-git-blob-check.log`。

这是空仓综合调试候选，未烧录；本轮未连接硬件、未发送视觉帧、未运行任何电机。正式 `fire_allowed=0` 不等于固件没有测试驱动能力。带弹、热量、真实弹速、卡弹恢复和板上实时行为没有因此得到验收。

历史 MC02-0176 的 Debug/Release 各 944 项通过；其 `--fast` 因缺少独立目录 `tools/referee_sim/referee_sim_app` 导入失败，未全过。本次打包没有把该历史失败改记为通过，也没有冒称重新运行了全套主机检查；工作流整理的其他检查另见本票据主记录。

## 原始日志

原始日志均位于仓库 `build/`，下表 SHA-256 对应本次实存文件。

| 文件 | SHA-256 |
|---|---|
| `MC02-0177-sentry-configure.log` | `51185F578B2A8EB03A488A02770A749DB90D998AF1AB05BDEA0AFCDED008E41A` |
| `MC02-0177-sentry-build.log` | `FA8E0BB4B7786295EBCB1F78574D3209471E2045B095984BC536C038B43BF60A` |
| `MC02-0177-sentry-profile.log` | `FBA99E0F84AA8E5C96707CC91F052D33736F43346378370E72C117A673D74CD1` |
| `MC02-0177-sentry-build-id.log` | `474332BD095AAEE03FF3BFC134D56FBCB00E6064FAC624E16042CF089E54463A` |
| `MC02-0177-sentry-load.log` | `3B01C7F2E0E57459CFE09935BED5655671DA6D82573D83312450E117B3C46F16` |
| `MC02-0177-sentry-flags-compare-final.log` | `874B90A290400FEE1DAAE7B9E7476B9DBF69C655001D42189EB8AE4E7F89357D` |
