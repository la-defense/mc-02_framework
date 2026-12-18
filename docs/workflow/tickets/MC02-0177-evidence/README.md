# MC02-0177 框架分支检查记录

范围见[四分支布局](../../specs/four-branch-layout.md)，任务状态只在[TODO](../../../../.Doc/TODO.md)维护。本文件记录本机main配置隔离和测试，分支归档与远程事务由同一任务继续补充。

main从 `7c79bc01` 的框架源码建立；哨兵活动配置移入测试fixture，参数未改。根CMake读取版本化产品文件，未配置时拒绝生成固件；主机测试仍通过独立工程运行。本轮不连接硬件、不烧录。

## 实际验证

| 命令／检查 | 实际结果 |
|---|---|
| `cmake --preset framework-unconfigured`（WSL） | 退出1，准确提示 `MC02 product is unconfigured`，在 `project()` 和编译器初始化前停止；无固件生成。 |
| `python tools/workflow/verify.py --firmware --dry-run` | 退出1，提示当前产品未配置，未执行旧哨兵预设。 |
| `python tools/workflow/presets.py --check-cmake` | 退出0；未配置分支只有明确拒绝的入口，没有固件构建预设。 |
| `python -m unittest discover -s tests/tools -p test_presets.py` 与 `test_verify.py` | 分别8项、13项通过。固件清单漂移仍用完整临时预设测试，未配置产品另测拒绝行为。 |
| `python tools/workflow/verify.py --fast --parallel 4` | 最终退出1；TODO和文档链接通过；242项工具测试只有1项因缺少既有外部 `referee_sim_app` 导入失败，4项跳过。首轮新增的5项失败已修复并重跑：源码选择测试显式注入fixture目录，未配置产品实际验证观察和运动请求均拒绝；没有忽略这些失败。 |
| 哨兵配置移动 | 六个文件的Git内容ID均与 `7c79bc01` 原路径相同；额外记录原始字节SHA-256。未改机械参数和控制逻辑。 |

原始输出位于 `build/MC02-0177-configure-rejection.log`、`build/MC02-0177-firmware-rejection.log`、`build/MC02-0177-fast.log`、`build/MC02-0177-fast-final.log` 与 `build/MC02-0177-fixture-hashes.log`。`--host` 的冷构建正在进行，尚未记录为通过；完成后补充真实结果。
