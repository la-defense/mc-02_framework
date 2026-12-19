# MC-02 哨兵 · USB 导航版

本分支 `sentry-导航分支` 对接 ROS 2 的 `sentry_serial_bridge`。用 `commission-navigation-rel` 构建单板固件，USB CDC 只跑导航，未编入 SP 视觉和发射模块。**这是受限整车候选版，不是无输出裸板固件。尚未烧录或实车验证。**

- 下行：100 Hz 的 `0x01` 只取车头系速度。合平移限 1 m/s，角速度限 90°/s；不接管云台目标。
- 上行：收到合法下行后，每 5 ms 尝试回传大 yaw 关节角 `0x1D` 和轮速估计 `0x1E`。遥控未使能也能读反馈。先看[协议与检查方法](docs/学习笔记/20-SP固定帧与CRC校验.md)。
- 运动授权：双下保持 1 秒仅请求使能，左下右上且有切档后的新帧才允许导航。离档、断线或超过 50 ms 没有有效指令就撤销目标，不回退为摇杆或自旋。首次运动须由现场人员确认四轮架空、电源限流、发射机构物理断电。

| 长期分支 | 用途 | 固件入口 |
|---|---|---|
| [main](https://github.com/la-defense/mc-02_framework/tree/main) | 通用框架、驱动、算法、协议与测试 | 无；`framework-unconfigured` 会明确拒绝构建 |
| [sentry-vision](https://github.com/la-defense/mc-02_framework/tree/sentry-vision) | 原 sentry 视觉开发线 | `commission-integrated-vision-rel` |
| sentry-导航分支 | 独立 USB 导航 | [固件清单](firmware/latest/manifest.json) |
| [infantry-gimbal](https://github.com/la-defense/mc-02_framework/tree/infantry-gimbal) | 步兵云台板开发 | 当前尚无已实现配置，不提供可烧固件 |
| [infantry-chassis](https://github.com/la-defense/mc-02_framework/tree/infantry-chassis) | 步兵底盘板开发 | 当前尚无已实现配置，不提供可烧固件 |

分支表示持续开发线，标签表示固定历史版本。日常任务直接在对应长期分支提交，不再为每个任务创建分支。配置与固件清单随产品分支维护；main中的 `tests/fixtures/sentinel_robot/` 只用于历史参数回归，不能作为实车配置。

## 本地检查

```sh
python3 tools/workflow/verify.py --fast
python3 tools/workflow/verify.py --host
```

在 WSL 仓库目录运行 `cmake --preset commission-navigation-rel` 和 `cmake --build --preset commission-navigation-rel`。构建输出位于 `build/wsl/commission-navigation-rel/`，已归档的候选固件放在 [firmware/latest/](firmware/latest/)。

- [分支布局与版本管理规则](docs/workflow/specs/four-branch-layout.md)
- [任务清单](.Doc/TODO.md) · [文档导航](docs/README.md) · [学习笔记](docs/学习笔记/README.md)
- [框架移植与上游历史说明](docs/README-legacy.md)（保留原README正文、来源及许可说明）

本次整理保留历史版本和未提交工作，不代表尚未实现的步兵配置已经可用，也不替代任何上板验收。
