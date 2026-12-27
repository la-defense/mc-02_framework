# 哨兵视觉

**`sentry-vision` · 单板 · 达妙 MC-02**

[产品声明](vehicle/product.json) · [应用逻辑](application/README.md) · [车型配置](vehicle/README.md) · [接线与参数](vehicle/sentinel_robot/sentinel_config.c) · [模块选择](vehicle/sentinel_robot/sentinel_build.cmake)

产品预设 `commission-integrated-vision-rel` 使用 [整车视觉命令](application/cmd/vehicle/commissioning_integrated_cmd.c) 的 `CommissioningIntegratedCmdTask`。本预设只用 USB/SP 跟踪目标，不编入发射驱动。带弹发射和板上联动未验收。

**[第一次用这个框架？从改一个参数开始](docs/学习笔记/00-第一次改配置与编译固件.md)**　不接板子，亲眼看见程序读到的数值，再改回去。

[框架分层](framework/README.md) · [验证入口](tests/README.md) · [工具](tools/README.md) · [双板通用对象验证](tests/portable/README.md) · [MC-02 生成与恢复](framework/platform/mc02/regeneration/README.md) · [C 板边界](framework/platform/rm-c/README.md)

## 本地检查

VS Code 默认验证本线正式产品，不下载。标有“MC-02 台架”的构建、调试和烧录项使用独立的 `bench-debug`，不是本车产品。

在 WSL 仓库根目录执行。以下命令只做软件验证，不连接车辆。

```sh
python3 tools/workflow/verify.py --fast
python3 tools/workflow/verify.py --host
python3 tests/portable/check_targets.py
python3 tools/workflow/verify_product.py
```

最后一条命令单独构建本分支的正式预设，检查命令源、实际配置、链接内容与启动约束。输出在 `build/wsl/commission-integrated-vision-rel/`。[历史交付清单](firmware/latest/manifest.json)记录当时的源码提交、Build ID 和文件摘要；不代表当前源码已烧录或实车验收。

## 到哪里提交

通用修复先交 `main`，仅本车的改动留在对应业务线。旧 `sentry` 标识只映射至视觉，不代表导航。见[五线分工、同步与确认规则](docs/workflow/specs/branch-layout.md)。

| 分支 | 内容 |
|---|---|
| [main](https://github.com/la-defense/mc-02_framework/tree/main) | 共用应用、框架、平台和验证工具 |
| [infantry-chassis](https://github.com/la-defense/mc-02_framework/tree/infantry-chassis) | 轮腿离线解算和底盘配置 |
| [infantry-gimbal](https://github.com/la-defense/mc-02_framework/tree/infantry-gimbal) | 大疆 C 板云台，无实车固件 |
| [sentry-vision](https://github.com/la-defense/mc-02_framework/tree/sentry-vision) | 视觉跟踪 |
| [sentry-导航分支](https://github.com/la-defense/mc-02_framework/tree/sentry-导航分支) | 独立导航 |

[任务清单](.Doc/TODO.md) · [开发文档](docs/README.md) · [学习笔记](docs/学习笔记/README.md) · [MC-02 外设重建](framework/platform/mc02/regeneration/README.md) · [移植历史、来源与许可](docs/history/README-legacy.md)
