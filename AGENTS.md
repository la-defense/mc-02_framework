# Repository guide

先看[产品声明](vehicle/product.json)与[本线入口](README.md)。板型、角色、产品是否配置相互独立，不能把大疆 C 板或未配置线当成可交付的 MC-02 工程。

- [应用逻辑](application/README.md)和[车型数据](vehicle/README.md)并列；共享接口、运行层和板型实现见[框架分层](framework/README.md)。不要向生成区写入手工补丁，按[生成规则](framework/platform/mc02/regeneration/README.md)处理。

- 选择开发线、改配置或同步前，读[五线分支布局](docs/workflow/specs/branch-layout.md)。先按责任分流：通用修改先在 `main` 验证，车型特有修改留在本线。
- Task state lives only in [.Doc/TODO.md](.Doc/TODO.md). Each open item has one stable ID, one category, one triage state, an acceptance condition, and optionally a linked specification or ticket detail.
- 继续“哨兵近期软件交付”目标时，先读[交付路线](docs/workflow/specs/sentinel-software-delivery.md)，按依赖推进本机软件切片；现场条件只在确认后验收，任务状态仍只在 TODO 维护。
- 开发流程、TODO 状态、相关改动共用分支、统一验证阶段及跨仓库交付，以 [docs/agents/issue-tracker.md](docs/agents/issue-tracker.md) 为准。
- 本地验证入口是 `python3 tools/workflow/verify.py --fast`；受影响时再用 `--host`、`--firmware`。已配置产品另跑 `python3 tools/workflow/verify_product.py`。证据摘要放 `docs/workflow/tickets/<ID>-evidence/`，`build/` 只放原始日志。
- Firmware vocabulary and design decisions live in [GLOSSARY.md](GLOSSARY.md) and [docs/adr/](docs/adr/).
- 编写或修改自有代码、测试、脚本、构建配置及配套说明前，先阅读并遵循 [student-code-comments](.agents/skills/student-code-comments/SKILL.md)。
- 每次改动必须提交至少一份新增或实质更新的教学文档，入口为 [docs/学习笔记/README.md](docs/学习笔记/README.md)。已有主题更新原篇；teach 按需使用，课程工作区为 docs/课程/自瞄链路。
- Hardware safety boundary: MC-02 bench HIL is bare-board only by default. Keep all generated vision commands fire-disabled and the shooter de-energized. The restricted-chassis first motion runs only when the user confirms on site that the wheels are off the ground, the supply is current-limited and the shooter is disconnected; the agent supplies commands, reads evidence and records results, and never actuates the robot itself. See [哨兵实车上车调试](docs/development/哨兵实车上车调试.md).
- 完成验证、教学文档和 TODO 后提交。推送前必须检查[批次权限](docs/agents/issue-tracker.md)：仅本车型可直推；涉及 `main` 的整批先确认。技能路由见 [skills.md](docs/agents/skills.md)，本地差异见 [skill-overrides.md](docs/workflow/skill-overrides.md)。
- Git 提交使用 fix、feat、docs、chore 等原文类型前缀；摘要和正文用中文。代码标识符、任务编号、产品名及必要技术术语保留原文。
- 任何新增或修改文档的工作，交付前用已安装的写作技能审查一遍：中文用 humanizer-zh，英文用 no-ai-slop，论文类用 anti-defensive-writing，面向 agent 的文档用 writing-for-agents。审查只改表达，不新增事实，不删限定条件。

Project skills live in `.agents/skills`; a globally installed skill of the same name never replaces them. When a task touches sp_vision_25, use this repository's workflow and learning references while switching the code worktree to the vision repository.
