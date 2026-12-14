# 大 yaw 与 pitch 滑模参考仓库核对

关联 MC02-0173（整车自瞄见 MC02-0171）。本页只记录 2026-12-15 读取两个用户指定仓库后的源码结论，不表示 MC-02 已完成参数整定或上板试验。参考代码暂存在忽略目录 `build/reference/smc-research/`，未移入固件源码。

## 两份参考各自提供什么

| 来源 | 看到的控制方法 | 与 MC-02 的关系 |
| --- | --- | --- |
| [GreenHand314/Sliding，提交 `d7f2cea`](https://github.com/GreenHand314/Sliding/tree/d7f2cea07307bc28af0c6488959230a649a69ead) | [README](https://github.com/GreenHand314/Sliding/blob/d7f2cea07307bc28af0c6488959230a649a69ead/README.md) 推荐 `EXPONENT` 位置滑模控制 yaw，推荐含位置误差积分的 `EISMC` 控制 pitch；[设计文档](https://github.com/GreenHand314/Sliding/blob/d7f2cea07307bc28af0c6488959230a649a69ead/Documentation/SMC_Doc.tex) 将 pitch 滑模面写为 `s = c₁e + ė + c₂∫e dt`，用积分应对重力造成的稳态误差。 | 大 yaw 可参考线性滑模面；pitch 可参考积分项思路，但它的输出是抽象电流 `u`，不能直接作为 DM4310 的力矩数值。 |
| [xinruilee04/smc_controller，提交 `a5ad374`](https://github.com/xinruilee04/smc_controller/tree/a5ad3746196fd1683af0da2ab1b1a87d419e884b) | [README](https://github.com/xinruilee04/smc_controller/blob/a5ad3746196fd1683af0da2ab1b1a87d419e884b/README.md) 专讲 yaw 的普通滑模和快速终端滑模；普通形式为 `s=ė+Ce`、`ṡ=−ε·sat(s)−K·s`，并说明饱和函数用于减弱抖振。 | 可对照大 yaw 的滑模面和连续边界层；没有 pitch 的重力补偿或 DM 力矩适配方案。 |

## 不能原样接进本固件的地方

- `Sliding` 的 [`ErrorUpdate()`](https://github.com/GreenHand314/Sliding/blob/d7f2cea07307bc28af0c6488959230a649a69ead/code/Sliding.cpp) 用头文件写死的 `SAMPLE_PERIOD=0.002` 求目标导数与积分；MC-02 控制任务虽有名义周期，仍要用实际相邻时刻计算 `dt`，在任务超时、反馈中断或同毫秒重入时处理历史状态。其 `EISMC` 会累计位置误差，源码提供 `Integval_Clear()`，但未在该积分更新处看到限幅；本机若试验该方法，应给积分边界，并在停机、许可丢失和重新使能时清掉旧积分。[源码与固定周期定义](https://github.com/GreenHand314/Sliding/blob/d7f2cea07307bc28af0c6488959230a649a69ead/code/Sliding.hpp)
- `smc_controller` 的 [`SMC_Tick()`](https://github.com/xinruilee04/smc_controller/blob/a5ad3746196fd1683af0da2ab1b1a87d419e884b/SMC/slidingmodec.cpp) 直接用相邻目标的差当 `target_dot`，没有除以本机实际 `dt`；进入 `error_eps` 时先返回，未更新 `target_last`。其类还[包含 STM32F4 HAL 头文件](https://github.com/xinruilee04/smc_controller/blob/a5ad3746196fd1683af0da2ab1b1a87d419e884b/SMC/slidingmodec.h)，不能直接用于 STM32H723 的 C 固件。公式可以参考，源码不作直接移植。
- 两仓库当前检出的 Git 文件列表里均未找到 LICENSE、COPYING 或明确的许可文本；“公开可读”不能当成允许复制源文件。本次仅记录公开的控制思路，MC-02 的实现、注释、测试独立编写；若日后需要合入原代码，先取得许可证或作者授权。[Sliding 文件树](https://github.com/GreenHand314/Sliding/tree/d7f2cea07307bc28af0c6488959230a649a69ead) · [smc_controller 文件树](https://github.com/xinruilee04/smc_controller/tree/a5ad3746196fd1683af0da2ab1b1a87d419e884b)

## 对本机两轴的具体取舍

MC-02 目前已有[小 yaw 滑模控制](../../../../application/gimbal/gimbal_smc.c)，按真实毫秒间隔计算目标导数，并检查角度与角速度是否属于同一输出轴。大 yaw 现由 GM6020 的 DJI 串级电机驱动接收位置参考；将滑模输出改为原始电机驱动量，需要先确定电机工作模式、反馈角度与速度坐标及正号，不能把小 yaw 的 `drive_gain` 和 `output_max` 直接共用。[大、小 yaw 分配和反馈检查](../../../../application/gimbal/gimbal.c)

pitch 现以外部 IMU 角度及角速度闭环，向 DM4310 下发有 ±3.6 限幅的力矩参考，并带 1.8 的静态配平项。若做 pitch 积分滑模，应把位置误差、角速度和力矩统一到“物理抬头为正”的方向，保留回中、软件上下限、DM 反馈 20 ms 与 IMU 5 ms 检查；再分别设置积分范围、边界层和力矩变化率。它与 GM6020 的原始驱动量不是同一个单位，不应共用参数。[pitch 当前闭环](../../../../application/gimbal/gimbal_pitch.c) · [车型配置](../../../../application/config/sentinel_robot/sentinel_config.c)

上述建议是从仓库方程和本机接口得出的**适配方案**，不是性能结论。现有相机曲线包含目标断续和云台许可撤销，不能用它证明换成滑模就会缩短延迟或消除 pitch 抖动。离线候选须先在相同输入上与现有控制器比较目标／实测角误差、输出峰值、换向与重新使能行为；实际参数仍要由后续获准的限流、空仓试验校准。
