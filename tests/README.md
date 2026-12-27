# 从哪一层开始验证

下表命令都在仓库根目录执行，不操作设备。要交付固件，不能用主机测试或只编译通用对象来替代实际产品验证。

| 情形 | 命令 | 重点 |
|---|---|---|
| 只改文档、流程或工具 | `python3 tools/workflow/verify.py --fast` | 任务、链接、[工具](tools/)和[契约](contracts/) |
| 修改 C 实现 | `python3 tools/workflow/verify.py --host` | 主机 Debug、Release；检查用例名而不只核对数量 |
| 修改跨平台接口 | `python3 tests/portable/check_targets.py` | [双板双角色](portable/README.md)，核对对象和实际依赖 |
| 改 MC-02 外设输入 | `python3 tools/workflow/regenerate_mc02.py --check-sdk` | 轻量检查不能替代[两次真实生成](../framework/platform/mc02/regeneration/README.md) |
| 改动影响已配置产品 | `python3 tools/workflow/verify_product.py` | 查本线真实应用、配置来源、链接结果与原交付上电路径 |

[主机入口](host/CMakeLists.txt)按顺序引入[分组清单](host/cmake/)。测试源码按 [应用](host/application/)、[框架](host/framework/)、
[车型](host/vehicle/)、[板级](host/platform/)和[集成](host/integration/)划分。
[模拟头](host/fakes/)只给需要它的目标，并保留原查找优先级。[辅助代码](host/support/)不参与产品链接。

未配置线只有主机可以使用[历史样本](fixtures/sentinel_robot/)。主机选样本不表示本线已有产品。
新增 Python 测试包时保留 `__init__.py`，可用 `python3 -m unittest discover -s tests -t . -p 'test_*.py'` 单独检查。

[导航互操作样例](interop/navigation/sentry_bridge_interop.cpp)需要外部串口桥的协议头；普通主机回归不据此宣称跨仓库验收。
