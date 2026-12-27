# Task tracker: local TODO

## Source of truth

The unchecked item in .Doc/TODO.md is the only authoritative task state. Do not keep a second status field in a specification, ticket, map, PR description, or learning document.

Each active entry has this shape:

    - [ ] **ID** [bug|enhancement] [needs-triage|needs-info|ready-for-agent|ready-for-human] Title. 验收：observable completion condition.

Completed implementation uses [x]. A rejected item uses [x] [wontfix] and a short reason. A task's stable ID remains unchanged when its title or detail changes. Keep all legacy IDs. Assign new firmware tasks by ownership: FW, IC, IG, SV or SN followed by a hyphen and four digits starting at 0001. Reuse upstream FW IDs on merge. The external sp_vision_25 repository keeps VIS25-####.

## Detail files

- Specs: docs/workflow/specs/<feature>.md
- Ticket details: docs/workflow/tickets/<ID>.md
- Task evidence: docs/workflow/tickets/<ID>-evidence/README.md
- Decision maps: docs/workflow/maps/<effort>.md
- Triage inbox and rejected requests: docs/workflow/inbox/ and docs/workflow/out-of-scope/

These files hold rationale, dependencies, evidence, and acceptance detail. They may link to a TODO item but never own its status. When one task spans both repositories, create one linked TODO item in each repository and keep each item's state in its own TODO.

## 开发流程（2026-10-08 起）

1. 明确目标和验收条件，检查相关源码、Git 状态与 TODO。复用已确认的要求和授权，只询问会影响范围、行为或安全的缺失信息。
2. 大功能或跨模块改造写规格并按依赖拆 TODO；简单修复直接在 TODO 记录验收条件，长说明才放票据文件。
3. 领号、改文件前按[五线职责](../workflow/specs/branch-layout.md)判断归属。修复用已有长期分支，不建 `fix/*` 或临时分支。只有同一责任线的相关改动才共用分支。公共修复在 `main` 领 FW 号、实现、验证和提交；本车先合入，再单独处理专属改动。编号在责任线内递增，提交前检查重号。
4. 定位并实现，统一执行下面的验证阶段。
5. 每次改动至少新增或实质更新一份教学文档；已有主题更新原篇，文档引用任务编号、相关代码和验证依据，并更新学习笔记索引。教学文档与固件改动同次提交；视觉改动的教学文档仍集中在 MC-02，两仓库分别提交并关联任务编号与代码 SHA。
6. 验收满足后更新 TODO，并提交已完成的改动。提交格式如 `fix: 修复视觉失联后旧指令残留`；fix、feat、docs、chore 等类型保留原文，摘要和正文用中文。
7. 交付提交 SHA、改动说明、验证结果、教学文档入口及遗留问题，并简短复盘。正式 retro 用于重大故障、阶段结束或用户明确要求。

## 提交与推送权限

先用 `git branch --show-current` 取得当前分支，确认与目标长期分支一致，再用 `python3 tools/workflow/check_product_layout.py --branch "<目标分支>"` 核对产品声明。当前分支为空、身份不符或没有可核对的远端基线时，停止推送。用 `git log --oneline <远端基线>..<待推SHA>` 和 `git diff <远端基线> <待推SHA>` 核查整段提交及实际差异，不只看最后一次提交。即使主线修复已推送，本次合入主线也不属于车型专属改动。

- 仅含本车型专属改动：通过对应验证、核对远端基线和待推提交后，可以直接推到本业务分支。不得夹带其他人的本地提交或公共修改。
- 涉及 `main` 或同步主线：先本地提交并试合入受影响的业务分支，逐线验证。推送前，一次列出各目标分支、远端基线、待推 SHA、内容、验证结果和未同步原因，整批取得用户确认。确认前不推任一分支，确认后不逐支重复询问。目标、基线或提交范围有变，重新核对并确认。推送后回读各目标的远端 SHA。
- 发现冲突、远端更新、未授权提交或验证失败即停止。若部分推送成功，逐支报告。禁止强推，不自动建 PR，不因提交完成自动操作硬件。只在用户要求时做独立代码审查。

## 统一验证阶段

- 将测试先行、构建、回归和必要的上板调试作为同一个验证阶段，按改动选择验证方式。验证可以与实现交替进行。
- 本地入口统一使用 `python3 tools/workflow/verify.py --fast`（TODO 契约、文档链接、工具回归）；受影响时再运行 `--host`、`--firmware` 或 `--all`。已配置产品另用 `python3 tools/workflow/verify_product.py` 核对真实交付预设。verify.py 在 Windows 上自动转交 WSL；构建目录可放在 WSL ext4，例如 `--build-root ~/mc02-build`。
- 结论、命令、通过数、失败原因和未覆盖范围写进 `docs/workflow/tickets/<ID>-evidence/README.md`；`build/` 和 `/tmp` 只放原始日志、ELF、map 和 ZIP。TODO 条目只保留一句结论和票据链接。
- 本仓库本机软件验收使用 WSL 主机测试和 ARM 固件构建；Windows 原生构建不作为验收要求。安全逻辑、协议和复杂故障在生产接口上增加必要的行为回归，适用时用 TDD；简单重构复用现有测试，不为字段布局或实现写法新增测试。
- 只有验收涉及板上行为、确实需要上板调试时才连接硬件。沿用用户已授权的操作范围，确认供电、连接与准确固件 SHA；烧录前按[上车调试手册](../development/哨兵实车上车调试.md)在本机归档匹配的旧 ELF 和有效参数备份。旧版本或参数状态不明时，再读取板上相应区域；写入后核对 OpenOCD 校验、擦除范围和板上身份。
- MC-02 上板验证默认保持裸板、禁止开火。受限底盘的第一次运动是唯一的例外：只在用户现场确认、四轮架空、供电限流、发射机构断电时由用户执行，并按[上车调试手册](../development/哨兵实车上车调试.md)的关卡留证据。主机测试与寄存器观察不能代替电平、VIN 精度或温升等物理验收。
- 相关检查通过后结束验证；只有新改动、失败或具体未解决风险才扩大或重复检查。

## Skills 的选择

技能路由由 [skills.md](skills.md) 维护，推送权限只按本文执行。
