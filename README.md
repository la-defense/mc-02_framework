# MC-02 步兵底盘板开发入口

本仓库面向 STM32H723／达妙 MC-02。`infantry-chassis` 是步兵底盘分支，板卡角色为 `chassis`。已接入轮腿离线算法、四髋只读参数和主机测试。**尚无完整步兵实机配置或可烧录固件**，不使用哨兵参数代替步兵实测值。

## Infantry 轮腿开发

[开发顺序](docs/workflow/specs/infantry.md) · [四髋配置](application/config/wheel_leg_robot/README.md) · [从杆角到轮心](docs/学习笔记/39-轮腿实拍与双平行四边形.md) · [C 状态接口](application/chassis/wheel_leg_state.h) · [分支合入验证](docs/workflow/tickets/MC02-0178-chassis-evidence/README.md)

在仓库根目录运行 `python3 -B tools/wheel_leg/leg_state.py --demo`，可用合成数据查看车体系腿长、摆角及两项变化速度。四髋正下参考仅供离线复核，未写入驱动。同步反馈、方向、上电基准和机械限位仍需实车确认。公开分支只包含读值、计算结果和[来源摘要](application/config/wheel_leg_robot/source_images.sha256)，不含本次实车照片或调试截图。

| 长期分支 | 用途 | 固件入口 |
|---|---|---|
| [main](https://github.com/la-defense/mc-02_framework/tree/main) | 通用框架、驱动、算法、协议与测试 | 无；`framework-unconfigured` 会明确拒绝构建 |
| [sentry](https://github.com/la-defense/mc-02_framework/tree/sentry) | 哨兵最新开发源码与实际配置 | 查看该分支 `repository/product.json` 和 `firmware/latest/` 清单 |
| [infantry-gimbal](https://github.com/la-defense/mc-02_framework/tree/infantry-gimbal) | 步兵云台板开发 | 当前尚无已实现配置，不提供可烧固件 |
| [infantry-chassis](https://github.com/la-defense/mc-02_framework/tree/infantry-chassis) | 步兵底盘板开发 | 当前尚无已实现配置，不提供可烧固件 |

分支表示持续开发线，标签表示固定历史版本。日常任务直接在对应长期分支提交，不再为每个任务创建分支。配置与固件清单随产品分支维护；main中的 `tests/fixtures/sentinel_robot/` 只用于历史参数回归，不能作为实车配置。

## 本地检查

```sh
python3 tools/workflow/verify.py --fast
python3 tools/workflow/verify.py --host
```

运行 `cmake --preset framework-unconfigured` 应在工具链初始化前报告产品未配置。main不能直接运行旧的 `bench-*` 或 `robot-*` 固件预设；需要固件时使用已配置的兵种分支。

- [四分支布局与版本管理规则](docs/workflow/specs/four-branch-layout.md)
- [任务清单](.Doc/TODO.md) · [文档导航](docs/README.md) · [学习笔记](docs/学习笔记/README.md)
- [框架移植与上游历史说明](docs/README-legacy.md)（保留原README正文、来源及许可说明）

本次整理保留历史版本和未提交工作，不代表尚未实现的步兵配置已经可用，也不替代任何上板验收。
