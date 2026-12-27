# MC02-0215｜跟得上指令，为什么还容易被拨动？

这里用独立伺服台的原理解释[三轴离线算例](README.md)。文献不能代替本机外力矩、电流或角位移的测量。

## 跟踪和抗扰要分开看

改变参考角，观察实际角能否跟上，测的是跟踪。固定参考角，观察外载使实际角偏离多少，测的是抗扰。两项试验的输入不同，不能用前一项的误差代替后一项。[MathWorks 的对照示例](https://www.mathworks.com/help/slcontrol/ug/tune-pid-controller-to-balance-tracking-and-disturbance-rejection-performance.html)

按 [MIT《Robotic Manipulation》第 8 章](https://manipulation.mit.edu/force.html)的关节刚度模型，重力补偿抵消自重，位置反馈提供恢复力矩，速度反馈提供阻尼。即使无外载时跟得准，系统仍可能很柔顺。在单轴、小位移、重力已平衡、未饱和且没有积分消除静差的条件下，可以用两个平衡点估算局部静刚度：`K ≈ |Δ外力矩 / Δ角度|`。角度用弧度，力矩经标定后才能报 N·m/rad。仅凭手感，缺少力和力臂，算不出刚度。撤载后的回位时间和反向超调要单独记录。即使在简化的二阶系统中，两项也会受惯量和阻尼影响，见 [Modern Robotics 11.4](https://modernrobotics.northwestern.edu/nu-gm-book-resource/11-4-motion-control-with-torque-or-force-inputs-part-1-of-3/)。

## 位置死区、边界层和输出上限各管什么？

[本仓滑模函数](../../../../framework/modules/control/gimbal_smc.c)先扣除角度死区，再由位置和速度误差形成滑模变量。速度误差为零时，死区内的微小位移不会增加这一路的位置纠偏。切换项在边界层内连续变化。离开边界层后，切换项达到上限，线性项还可能继续变化。函数最后才限制总输出的幅度和每拍的变化量。如果小误差时输出还没碰到上限，单独放宽上限不会改变这里的静态斜率。

较宽的边界层能减轻高频切换，但可能留下更大静差。[MathWorks 的饱和函数说明](https://www.mathworks.com/help/slcontrol/ug/design-sliding-mode-control-reaching-law.html)指出了这项取舍。[Boiko 的研究](https://www.tandfonline.com/doi/abs/10.1080/00207721.2011.652233)还表明，存在模型没有包含的额外动态时，连续函数在边界层内过陡也可能引起抖振。

## 积分与扰动观测器适合什么情况？

如果参考角固定却一直有偏差，先看输出是否饱和，再查是否有持续偏载。输出到顶后，继续累积同向误差可能拖慢撤载后的恢复。若在仿真中引入慢积分，可比较两种方法：在会加重饱和时暂停积分，或用限幅前后的差值修正积分。有并联前馈时，回算须区分前馈和反馈各自承担的部分。[MathWorks 的抗积分饱和示例](https://www.mathworks.com/help/simulink/slref/anti-windup-control-using-a-pid-controller.html)

扰动观测器需要可信的名义模型。惯量、驱动换算、采样周期、反馈类型和测量噪声都会影响稳定性与可用带宽。观测值还可能包含摩擦和传动间隙的影响，不能直接当成外力测量。[Sariyildiz 等的离散伺服研究，见图 15 及实验讨论](https://arxiv.org/pdf/2010.08075)
