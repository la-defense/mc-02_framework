# FW-0001：五条线的原始基线与产品验证

以 2026-12-27 的远端提交为输入。`git bundle verify` 通过，在额外副本恢复 46 个远端引用，涵盖分支、标签和 PR 引用。逐文件比对 16,419 条 Git 文件记录的 SHA-256。备份文件 `original.bundle` 的 SHA-256 为 `4bb3951987efc9e3cfe8e5c47d9d8e360c6c79f9876931ace07b7ab68bb41d4a`。

| 输入分支 | 原提交 | 文件数 | FW-0001 的 Python 用例数（含跳过） |
|---|---|---:|---:|
| main | e7341fe8 | 3216 | 249 |
| infantry-chassis | 282d27ed | 3296 | 342 |
| infantry-gimbal | 690a543c | 3216 | 249 |
| sentry-vision | 9b6783af | 3437 | 318 |
| sentry-导航分支 | af59a61f | 3254 | 249 |

- WSL Ubuntu 22.04，`python3 tools/workflow/verify.py --fast`：五线退出 0，每线跳过 5 项。产品身份及预设检查通过。`check_product_layout.py --branch` 用真实分支通过、使用错误目标拒绝。
- 三条未配置线根 CMake 配置、`verify.py --firmware` 和 `--archive` 都因未配置拒绝。五条线执行 `cmake -S tests/host -G Ninja` 检查配置来源：主线及步兵使用历史夹具，哨兵使用活动配置。额外副本保留夹具但移除活动文件时，已配置产品报告缺失并停止。
- 原版两条产品线直接按各自预设构建并运行 `check_firmware_profile.py`。改后两线以 `python3 tools/workflow/verify_product.py --parallel 2` 构建、核对命令源及 ELF，均通过。未替换历史交付或操作实机。
- 本记录只说明这一批实际运行的检查；后续移动路径时须重新验证。任务状态见 [TODO](../../../../.Doc/TODO.md)。
