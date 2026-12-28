# MC-02 开发约定

本检出是 `Mecanum-Infantry`（任务前缀 `MI`）。本车接线、F407 固件、SP 适配和回放见[本车入口](vehicle/mecanum_robot/README.md)。此分支可以生成 C 板整车固件；下文的 C 板对象编译限制适用于原五线。不要把产品声明、启动文件和固件归档同步到原五线。

## 先判断在哪条分支改

改文件或分配任务号前，先看 `git status -sb`、[产品声明](vehicle/product.json)和[本线入口](README.md)，读[五线分流与同步](docs/workflow/specs/branch-layout.md)。用一句话说明：**改什么、在哪条线修、哪些线要同步**。按原因和实际使用者判断，不能只看发现问题的分支或文件夹。

- **仅本车型**：本车接线、实测参数、专用策略，且不改变共用行为，在对应车型分支开发、验证、提交。
- **框架问题或改进**：共用应用、驱动、协议、板级支持、构建或工作流，即使只在一台车上暴露，也要保留复现条件，在干净的 `main` 工作目录里修复、验证并提交（新任务用 `FW` 号）。由受影响的车型分支合入该提交，逐线复验；其余分支发版前追平。公共架构、接口、目录、统一 CI 或五线开发规则变动，四线都要合入。
- **两者都有**：先完成公共提交，再由本车合入，最后单独提交本车适配，两个任务互链。开发中才发现共用问题，也按这个顺序拆开，保留已有工作。禁止将整条车型分支合回 `main`。
- **还分不清**：对照主线、调用者和实际构建输入；仍不明确就列出分歧询问用户。未判清前不按车型直推。

## 开发与交付

- [应用逻辑](application/README.md)和[车型数据](vehicle/README.md)并列；共享接口、运行层和板型实现见[框架分层](framework/README.md)。板型、角色和产品是否配置相互独立。大疆 C 板只做通用对象编译；未配置线不生成整车固件。不要向生成区写入手工补丁，按[生成规则](framework/platform/mc02/regeneration/README.md)处理。
- 任务状态只写在 [.Doc/TODO.md](.Doc/TODO.md)。每个未完成项都要有稳定编号、一个类别、一个分诊状态和验收条件；长说明可链接规格或票据。
- 继续“哨兵近期软件交付”目标时，先读[交付路线](docs/workflow/specs/sentinel-software-delivery.md)，按依赖推进本机软件切片；现场条件只在确认后验收，任务状态仍只在 TODO 维护。
- 按[任务与推送规则](docs/agents/issue-tracker.md)登记任务、验证与交付。只有归属同一条线的相关改动才共用分支。
- 本地验证入口是 `python3 tools/workflow/verify.py --fast`；受影响时再用 `--host`、`--firmware`。已配置产品另跑 `python3 tools/workflow/verify_product.py`。证据摘要放 `docs/workflow/tickets/<ID>-evidence/`，`build/` 只放原始日志。
- 查术语和设计决定，见[词汇表](GLOSSARY.md)和[决策记录](docs/adr/)。
- 编写或修改自有代码、测试、脚本、构建配置及配套说明前，先阅读并遵循 [student-code-comments](.agents/skills/student-code-comments/SKILL.md)。
- 每次改动必须提交至少一份新增或实质更新的教学文档，入口为 [docs/学习笔记/README.md](docs/学习笔记/README.md)。已有主题更新原篇；teach 按需使用，课程工作区为 docs/课程/自瞄链路。
- MC-02 台架 HIL 默认只接裸板，所有生成的视觉命令保持禁火，发射机构断电。受限底盘首次运动仅在用户现场确认四轮架空、供电限流、发射机构已断开后，由用户执行。Agent 只提供命令、读取证据和记录结果，不驱动机器人。见[哨兵实车上车调试](docs/development/哨兵实车上车调试.md)。
- 完成验证、教学文档和 TODO 后提交。推送前核对远端基线到目标提交的全部改动。仅本车型可直接推本线；涉及 `main` 或同步主线，按[批次权限](docs/agents/issue-tracker.md)整批确认一次，确认前一条都不推。
- 技能路由见 [skills.md](docs/agents/skills.md)，本地差异见 [skill-overrides.md](docs/workflow/skill-overrides.md)。
- Git 提交使用 fix、feat、docs、chore 等原文类型前缀；摘要和正文用中文。代码标识符、任务编号、产品名及必要技术术语保留原文。
- 任何新增或修改文档的工作，交付前用已安装的写作技能审查一遍：中文用 humanizer-zh，英文用 no-ai-slop，论文类用 anti-defensive-writing，面向 agent 的文档用 writing-for-agents。审查只改表达，不新增事实，不删限定条件。

同名技能以仓库内 `.agents/skills` 为准。涉及 `sp_vision_25` 时，工作流和学习资料仍查本仓库，视觉代码在视觉仓库改。
