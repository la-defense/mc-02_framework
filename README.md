# MC-02 哨兵开发固件

本仓库面向 STM32H723／达妙 MC-02。当前 `sentry` 保留哨兵实际配置、三轴滑模、USB/SP 自瞄、整车运动和空仓发射调试源码。默认构建为 `commission-integrated-vision-rel`；带弹发射和板上联动尚未验收。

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

在 WSL 仓库目录运行 `cmake --preset commission-integrated-vision-rel` 和 `cmake --build --preset commission-integrated-vision-rel`。交付固件放在 `firmware/latest/`，以清单中的源码 SHA、Build ID、SHA256 和验证范围为准；它不代表已烧录或可带弹运行。

- [四分支布局与版本管理规则](docs/workflow/specs/four-branch-layout.md)
- [任务清单](.Doc/TODO.md) · [文档导航](docs/README.md) · [学习笔记](docs/学习笔记/README.md)
- [框架移植与上游历史说明](docs/README-legacy.md)（保留原README正文、来源及许可说明）

本次整理保留历史版本和未提交工作，不代表尚未实现的步兵配置已经可用，也不替代任何上板验收。
