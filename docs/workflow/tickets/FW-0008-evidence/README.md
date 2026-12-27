# FW-0008：复查新手练习

[跟着做](../../../学习笔记/00-第一次改配置与编译固件.md) · [配置来源](../../../../tests/host/CMakeLists.txt) · [日志用例](../../../../tests/host/framework/runtime/log_test.c) · [产品检查](../../../../tools/workflow/verify_product.py)

用 WSL 里的独立 Git 副本试写文中示例。主线取 `1b2c4329`，步兵底盘 `36802fb2`，步兵云台 `d4e89638`，哨兵视觉 `ebfb57aa`，导航 `1a15c3fd`。复查时使用 Python 3.10、CMake 3.22、Ninja 1.10 和 GCC 11。两个哨兵产品另用 ARM GCC 10.3。

## 一个数字能说明什么

按照文中命令配置 `tests/host`，编译 `sentinel_chassis_config_test`，运行 `production_sentinel_chassis_config`。五份副本分别观察同一个测试：

| 操作 | 预期与实测 |
|---|---|
| 不改变参数，只在检查指针后打印 | 五线都读到 14.3，测试通过。主线和两条步兵线取样本，两条哨兵线取本车配置。 |
| 哨兵两线只改样本 | 两次都仍是 14.3，测试通过。不能靠“通过”来判断改对了文件。 |
| 修改测试实际读取的头文件，保留原期望 | 五次都打印 15.3，原来与 14.3 比较的检查报错，CTest 退出 8。换成其他失败原因不算复现。 |
| 恢复数值，再移除打印 | 五线都先读回 14.3；去掉打印后重编重测通过。头文件和测试文件的 SHA-256 各自与练习前相同，Git 无待交变更。 |

`production_log_compile_cap` 五线都通过。它检查程序如何拒绝超过编译上限的等级，不能替代读取板上记录。教程中两次计数之差是说明读法的例子，不是硬件采样。

## 个人预设与团队预设

在两条哨兵线上分别用临时 `CMakeUserPresets.json` 配置并构建 `learn-status`：

- `CMakeCache.txt` 记录 `STATUS`，编译命令含 `-DMC02_LOG_COMPILED_MAX_LEVEL=2`，`check_firmware_profile.py` 对本目录的 ELF 报 `PASS: bench_safe/single`。两次故意改用 `INFO`，CMake 都拒绝。
- 项目脚本不认识个人预设，`verify.py --firmware --presets learn-status --dry-run` 两次都因未知预设退出 2。移走个人文件，再在副本中模拟团队登记。
- 只往 `OFFICIAL` 加一项、未把它排除在默认构建之外时，预设测试两次都报告 `6 != 5`。改成仅点名验证后，`python3 -m unittest tests.tools.build.test_presets tests.tools.workflow.test_branch_policy` 视觉线通过 14 项、导航线通过 13 项（视觉线多一项只读观察预设测试），`verify.py --firmware --presets learn-status --parallel 2` 两次均验证了台架 ELF。最后撤回临时登记，工作目录无差异。

## 构建产品与实物验收

另在五份工作副本执行 `python3 tools/workflow/verify_product.py --parallel 4`。已配置的两条线分别链接并检查了 `integrated_vision` 和 `navigation` 目标、活动配置、命令源和启动路径。其余三条按预期拒绝生成产品。在步兵云台副本执行 `python3 tests/portable/check_targets.py --board rm-c`，两种角色各通过 22 个目标对象的架构、调用和头文件依赖检查。

没有把 `learn-status`、打印语句或临时质量写入仓库配置。没有新增实际产品、更新历史固件、连接实物或烧录。本文只演示登记步骤和现有软件的验收边界。
