# 四分支迁移记录

关联 [MC02-0177](README.md)，任务状态只在 [TODO](../../../../.Doc/TODO.md) 维护。

整理前本地 8 条分支、GitHub 16 条分支，8 个历史工作树。哨兵基线选用刚交付的 `7c79bc01`，不是按分支名猜测；旧自瞄分支另有 38 个独有提交、双 CAN 分支另有 8 个独有提交，均单独归档，没有混入综合候选。

## 备份和恢复

- 本机备份：`D:/RoboMasterRelated/repository-backups/mc02-20261219-021239/`，包括整理前全部引用 bundle、带 WIP 标签的 bundle、工作树清单、二进制补丁、原始文件及 SHA256、当时综合候选 ELF/BIN。
- 三个脏工作树分别有 15、12、1 个文件。改动存入本机 `archive/20261219-021239/wip/worktree-0`、`worktree-1`、`worktree-4`，不混入 sentry，也未发布这些 WIP 标签。
- `restore-wip.py` 在额外 clone 中逐组恢复并校验全部 28 个原始文件 SHA256。首轮仅用 Git 恢复发现换行转换导致字节差异；最终脚本在还原 Git 改动后覆盖备份的原始文件，三组均通过。恢复命令例如 `python restore-wip.py 0 D:/temporary-mc02-recovery`，目标必须尚不存在。
- 32 个已提交历史版本标签已推送并通过 `git ls-remote --tags` 逐个核对 SHA。原分支与标签对应关系见 [归档清单](../../../history/repository/archive-20261219.json)。旧 GitHub Release 和本机忽略的 build 日志、固件均未删除。
- 历史工作树保留原 HEAD 并 detached。WSL 的 scratch-remote 路径虽被 Windows 标为 prunable，实为有文件的工作树，本轮未执行 prune。

## 已完成检查

本地分支已经只剩 main、sentry、infantry-gimbal、infantry-chassis。main 无活动实机配置；两条步兵分支通过产品检查，实际运行根 CMake 均以未配置原因拒绝，未生成占位固件。产品校验脚本在 Windows/WSL 各 14 项通过；CI YAML 可解析，17 个 shell 步骤通过 `bash -n`，匹配 main 的分支身份通过、错误 sentry 身份被拒绝。日志见 `build/MC02-0177-product-test.log` 和 `build/MC02-0177-ci-validation.log`。

## 远程事务及最终核对

四条开发分支已用一次原子推送发布，main为普通快进，没有改写旧提交历史。确认新分支提交号与本地一致后，再用保存的旧SHA逐分支限制删除范围，一次原子删除15条已归档远程分支；随后fetch/prune并复查，GitHub与本地均只剩四条目标分支，upstream一一对应。归档标签在删除前已存在远程，未使用强制覆盖分支历史。

四个工作树分别执行 `verify.py --fast --parallel 4` 均退出0，各246项；根目录sentry有独立裁判模拟器，4项跳过，其他三个干净产品工作树5项跳过。framework的Debug/Release各944项和sentry新ARM/profile检查通过。sentry产物源码为 `edba5d45`，Build ID为 `8e5e529f978a56ce160a397d059efe19c19d455d`，完整SHA和验证范围以该分支 `firmware/latest/manifest.json` 为准。两条步兵分支没有可烧固件，没有将哨兵分板预设改名冒用。

原始输出：各工作树 `build/MC02-0177-four-branch-fast.log`；本机备份目录内 `push-archive-tags.log`、`push-four-branches.log`、`delete-archived-remote-branches.log` 和 `remote-heads-after.json`。GitHub Actions配置已覆盖四分支，本文只记录本机脚本检查，不把远程CI尚未回传的结果写成成功。

日常入口为 `D:/RoboMasterRelated/OpenSourseProject/developing` 的sentry分支。历史工作树及验证用工作树保留为detached，不占用四条开发分支；用户可在根目录直接切换main或步兵分支。原未提交试验没有自动套用到新sentry，要恢复时使用独立备份副本，避免混入尚未复核的参数。

整个整理过程不连接硬件、不烧录、不写板载参数。
