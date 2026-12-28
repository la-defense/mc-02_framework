# SV-0001｜视觉联动对照 A：把车轮空转与云台偏转分开

基础提交为 `eb8de49d`，已合入 [FW-0009](../FW-0009-evidence/README.md)。固件选 `commission-integrated-vision-rel`。只涉及哨兵综合视觉版的双 yaw 分解、行程余量和分窗记录；不改底盘目标、公共滑模库和其他车型。模式 1、2 均只跟踪，未选入发射驱动，IMU 加热关闭。旧版固件档案未改。候选调参另见 SV-0002。

## 能在主机上复现的差异

| 输入 | 更改前 | 对照 A |
|---|---|---|
| 底盘 0.6 rad/s，大轴等速反向，末端静止，编码器取整 | 大轴参考峰值 1713.248 | 0；−0.6 和正负 π rad/s 也为 0 |
| 只有轮速显示 ±2 rad/s | 曾尝试直接用轮速估计大轴速度，大小轴峰值为 3000 和 4400，弃用 | 两轴峰值均为 0，真实末端旋转仍有反向制动 |
| 小轴反馈换段 | 大轴沿用旧输出 | 两轴重建时基；四元数失效、轮速过期时停止 |
| 小轴静止在 ±72°，仍请求外转 | 继续向外推 | 不再向外追，已有外向速度时制动，向内目标可退出 |

数字是生产控制函数给电机替身的参考，不代表实测电流。位置取整和轮速空转是两组不同的反例。行程余量来自估值模型：40 ms 来帧、24° 往返叠加平移转动时，未留余量的版本曾越过 80°。余量会限制大角度下的小轴分配，不能当成额外可用行程。

[记录器](../../../../application/diagnostics/sentry_pitch_record.c)首次使用独立头文件时未通过产品头文件边界检查，改为复用现有记录接口，没有放宽检查。Linux 主机链接缺少数学库，给两个记录测试显式链接 `m` 后重跑。DTCM 统计占 1344 B，观测段共 65,440 B，距链接限额只余 96 B。原 SPR2 格式不变，地址须按对应 ELF 解析。

## 核验

- `python3 -B tools/workflow/check_product_layout.py --branch sentry-vision`、`python3 -B tools/workflow/verify_product.py --parallel 5`：通过产品身份、源码选择和 ARM 链接检查。独立从 ELF 提取 BIN 并逐字节核对。
- `python3 -B tools/workflow/verify.py --fast --host --firmware --no-wsl --parallel 5`：在 WSL 内执行。工具 338 项，其中跳过 5 项，主机 Debug、Release 各 951 项通过，5 个台架预设通过（含 identdiag-debug）；6 个未配置正式预设按预期拒绝。
- `python3 -B tests/portable/check_targets.py`：检查双板型、双角色的通用对象。主机定向测试覆盖数值反例、输入期限、切换、禁发射、C 与 Python 统计互验、时间回绕、故障及错版拒绝。
- [统计文件与使用条件](../../specs/commissioning-integrated-vision.md) · [角速度推导和误差口径](../../../学习笔记/33-受限整车联测与统一人工来源.md)。没有接入探针或实车，没有取得独立姿态或力矩。
