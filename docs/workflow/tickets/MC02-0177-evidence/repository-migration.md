# 四分支迁移记录

关联 [MC02-0177](README.md)，任务状态只在 [TODO](../../../../.Doc/TODO.md) 维护。

整理前本地 8 条分支、GitHub 16 条分支，8 个历史工作树。哨兵基线选用刚交付的 `7c79bc01`，不是按分支名猜测；旧自瞄分支另有 38 个独有提交、双 CAN 分支另有 8 个独有提交，均单独归档，没有混入综合候选。

## 备份和恢复

- 本机备份：`D:/RoboMasterRelated/repository-backups/mc02-20261219-021239/`，包括整理前全部引用 bundle、带 WIP 标签的 bundle、工作树清单、二进制补丁、原始文件及 SHA256、当时综合候选 ELF/BIN。
- 三个脏工作树分别有 15、12、1 个文件。改动存入本机 `archive/20261219-021239/wip/worktree-0`、`worktree-1`、`worktree-4`，不混入 sentry，也未发布这些 WIP 标签。
- `restore-wip.py` 在额外 clone 中逐组恢复并校验全部 28 个原始文件 SHA256。首轮仅用 Git 恢复发现换行转换导致字节差异；最终脚本在还原 Git 改动后覆盖备份的原始文件，三组均通过。恢复命令例如 `python restore-wip.py 0 D:/temporary-mc02-recovery`，目标必须尚不存在。
- 32 个已提交历史版本标签已推送并通过 `git ls-remote --tags` 逐个核对 SHA。原分支与标签对应关系见 [归档清单](../../../../repository/archive-20261219.json)。旧 GitHub Release 和本机忽略的 build 日志、固件均未删除。
- 历史工作树保留原 HEAD 并 detached。WSL 的 scratch-remote 路径虽被 Windows 标为 prunable，实为有文件的工作树，本轮未执行 prune。

## 已完成检查

本地分支已经只剩 main、sentry、infantry-gimbal、infantry-chassis。main 无活动实机配置；两条步兵分支通过产品检查，实际运行根 CMake 均以未配置原因拒绝，未生成占位固件。产品校验脚本在 Windows/WSL 各 14 项通过；CI YAML 可解析，17 个 shell 步骤通过 `bash -n`，匹配 main 的分支身份通过、错误 sentry 身份被拒绝。日志见 `build/MC02-0177-product-test.log` 和 `build/MC02-0177-ci-validation.log`。

四条开发分支的远程发布及旧分支删除尚未执行，待本机产物和共同变更合并完成后核对。整个整理过程不连接硬件、不烧录、不写板载参数。
