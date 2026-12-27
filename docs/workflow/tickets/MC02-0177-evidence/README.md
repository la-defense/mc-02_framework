# MC02-0177 框架分支检查记录

范围见[四分支布局](https://github.com/la-defense/mc-02_framework/blob/e7341fe814d1bf74ff67df2013c0b08b1018af00/docs/workflow/specs/four-branch-layout.md)，任务状态只在[TODO](../../../../.Doc/TODO.md)维护。本文件记录本机main配置隔离和测试，分支归档与远程事务由同一任务继续补充。

main从 `7c79bc01` 的框架源码建立；哨兵活动配置移入测试fixture，参数未改。根CMake读取版本化产品文件，未配置时拒绝生成固件；主机测试仍通过独立工程运行。本轮不连接硬件、不烧录。

## 实际验证

| 命令／检查 | 实际结果 |
|---|---|
| `cmake --preset framework-unconfigured`（WSL） | 退出1，准确提示 `MC02 product is unconfigured`，在 `project()` 和编译器初始化前停止；无固件生成。 |
| `python tools/workflow/verify.py --firmware --dry-run` | 退出1，提示当前产品未配置，未执行旧哨兵预设。 |
| `python tools/workflow/presets.py --check-cmake` | 退出0；未配置分支只有明确拒绝的入口，没有固件构建预设。 |
| `python tools/workflow/presets.py --list` 与 `python tools/workflow/verify.py --list` | 均退出0，明确显示未配置，不再列出可构建的哨兵固件。 |
| `python -m unittest discover -s tests/tools -p test_presets.py` 与 `test_verify.py` | 分别9项、14项通过。固件清单漂移仍用完整临时预设测试，未配置产品另测拒绝行为与清单展示。 |
| `python -m unittest discover -s tests/tools -p test_referee_sim_checkout_gate.py` | 2项通过：独立仓库完全缺席时显式跳过；已存在但缺包时仍报告 `ModuleNotFoundError`。 |
| `python tools/workflow/verify.py --fast --parallel 4` | 最终退出0；TODO和文档链接通过；246项工具测试完成，5项跳过。其中1项是独立 `tools/referee_sim` 未检出，本轮没有验证该集成。 |
| `python tools/workflow/verify.py --host --parallel 4` | 退出0；Debug和Release各944/944通过，总用时442.8秒。配置目录移动后，原主机测试范围保持不变。 |
| 哨兵配置移动 | 六个文件的Git内容ID均与 `7c79bc01` 原路径相同；额外记录原始字节SHA-256。未改机械参数和控制逻辑。 |

首轮fast有5项新增失败和1项外部仓库导入错误。新增失败经修复后重新执行：源码选择测试显式注入fixture目录；未配置产品实际验证观察和运动请求均被拒绝。第二轮剩下外部仓库导入错误。该独立仓库已被 `.gitignore` 排除，不随干净clone提供；现在仅在整个路径不存在时声明跳过，路径存在后的导入或实现失败仍报错，并由临时目录中的独立进程验证这两种情况。

原始输出保留在 `build/MC02-0177-configure-rejection.log`、`build/MC02-0177-firmware-rejection.log`、`build/MC02-0177-fast.log`、`build/MC02-0177-fast-final.log`、`build/MC02-0177-fast-clean-clone.log`、`build/MC02-0177-host.log` 与 `build/MC02-0177-fixture-hashes.log`。前两轮失败记录未覆盖。主机回归通过只说明源码和配置选择行为符合测试，不能替代实车运行验证。

分支、远程引用、未提交文件备份和恢复结果见[迁移记录](repository-migration.md)。本任务关闭只代表仓库布局完成，不关闭 MC02-0176 的现场综合联动验收。
