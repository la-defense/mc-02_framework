# 步兵云台

**`infantry-gimbal` · 云台角色 · 大疆 C 板（`rm-c`）**

[产品声明](vehicle/product.json) · [应用逻辑](application/README.md) · [车型配置](vehicle/README.md)

从 [云台行为](application/gimbal/gimbal.c) 阅读通用实现。当前没有实车命令入口，不生成可烧录固件；仍需核实电机型号、编号、方向、接线、几何、限位与双板协议。

**[第一次用这个框架？从改一个参数开始](docs/学习笔记/00-第一次改配置与编译固件.md)**　不接板子，亲眼看见程序读到的数值，再改回去。

[框架分层](framework/README.md) · [验证入口](tests/README.md) · [工具](tools/README.md) · [双板通用对象验证](tests/portable/README.md) · [MC-02 生成与恢复](framework/platform/mc02/regeneration/README.md) · [C 板边界](framework/platform/rm-c/README.md)

## 本地检查

VS Code 只提供主机与跨板对象验证，默认运行主机测试。两种检查都不会生成可下载固件。

在 WSL 仓库根目录执行。以下命令只做软件验证，不连接车辆。

```sh
python3 tools/workflow/verify.py --fast
python3 tools/workflow/verify.py --host
python3 tests/portable/check_targets.py
```

`cmake --preset framework-unconfigured`、固件构建和归档应明确拒绝。`tests/fixtures/sentinel_robot` 仅供主机回归，不是本分支的实车数据。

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
