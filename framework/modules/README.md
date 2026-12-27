# 框架组件

- [算法](algorithm/)提供数值接口，CMSIS 实现在 [backends/cmsis](algorithm/backends/cmsis/)。[运动学](kinematics/)里的 `unsupported` 仅为占位，不是可选底盘。
- [传感器](sensors/)负责采样与协议，[姿态模块](imu/)通过 [ports](imu/ports/) 取用安装信息和传递样本。只有选择了视觉输入的应用才负责上行。板级采样失败和开机标定仍走原有安全路径。
- [通信](communication/)包含帧、校时、裁判和板间链路。业务组帧在[视觉应用](../../application/vision/)；操作者输入在[输入转换](input/)。
- [电机](motor/)保存设备接口和通用协议；依赖 FDCAN、HAL 的实现随平台构建。具备目录不等于板卡支持，判断依据是产品预设、编译数据库和实际头依赖。
- `experimental`、`legacy` 和[设计占位](../../docs/design/pending/README.md)均不能当作本车已启用模块。旧版[目录说明](../../docs/history/application/module.md)仅作历史参考。
