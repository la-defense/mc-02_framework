# MC02-0178｜Infantry 项目建立记录

2026-12-24。工程从原轮腿工作树 `707a8e26877a3f417647dacb208395082521b841` 独立检出，分支 `infantry`，保留该提交及其历史。起点的 Git 树为 `9470cf0a700ed3d7e91ca45995d9acfa8caae693`。项目建立只增加工作区入口并整理说明，没有更改控制代码、生成表、编译选项或电机数据。

## 进度依据

- 《实现轮腿平衡机器人控制》：MC-02 与 C 板的分工、总线分配、主腿轴距和轮胎半径；用户确认左右镜像后推算轮距。原总装文件名为 `平衡总装.SLDASM`。几何按旧对话记录引用，本次未重算质量属性。
- 《实现轮腿平衡机器人控制 (2)》：先做固定腿长静立、防漂移与抗扰。仿真指标属于提议，见[开发路线](../../specs/infantry-chassis-wheel-leg.md)。
- 原独立工作树 `ab672fce` 的双板 RTOS 实验记录了 605.053 秒裸板通信；[电机版本记录](../MC02-0178-motor-versions-evidence/README.md)区分用户确认的 1 Mbit/s 与工具识别结果。两者都没有记录六电机实车闭环。
- [轮腿解算入口](../../../../framework/modules/kinematics/unsupported/wheel_leg.c)的 `WheelLegCalculate` 会清零非空输出并返回 `CHASSIS_KINEMATICS_UNSUPPORTED`。不能把现有通用底盘入口当成已实现的轮腿控制器。
- 原框架主线 `18270a04` 的陀螺零偏修复不在当前起点的祖先提交中。此项只做了版本和代码比对，未在 Infantry 上复现实验或移植。

## 本机验证

1. `python3 tools/wheel_leg/generate_motor_readback.py --check`：参数和只读 C 表一致。`python3 -m unittest discover -s tests/tools -p test_wheel_leg_readback.py -v`：8/8 通过。
2. WSL 下以 Debug 构建 `tests/host` 的 `dual_can_rx_registry_test`、`dm_motor_test`、`dm_protocol_test`、`wheel_leg_motor_readback_test`，运行这四个目标对应的 CTest 用例，21/21 通过。范围包括登记限制、量程、只接收拒发和参数换算。
3. 首次运行 `python3 tools/workflow/verify.py --fast` 时，独立依赖 `referee_sim_app` 不在 Git 检出内容中，一项导入失败。从原工作树复制 `tools/referee_sim/referee_sim_app/` 的 27 个 Python 源文件并逐个比对 SHA256，单项重跑通过。该目录沿用原有忽略规则，重新检出时需要单独准备这份测试依赖。
4. 补齐依赖后重跑 `--fast` 通过。TODO 格式检查通过；212 份文档的 2,655 条链接无缺失，8 条提醒涉及仓库外资料。工具测试共 216 项，212 项通过、4 项跳过。上面的 8 项读值测试包含在 216 项中。

本机原始输出保存在 `build/infantry-setup/`。未连接、烧录或使能硬件，未执行整车仿真。初始版本 `707a8e26` 属于独立工作树，不保证在远端历史中可检出。本分支按[合入记录](../MC02-0178-chassis-evidence/README.md)验证。
