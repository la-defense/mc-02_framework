# Project-specific skill adaptations

The installed skills are pinned to mattpocock/skills in skills-lock.json. These local changes adapt tracker paths, C/C++ exercises, and teaching triggers to this repository. Do not replace them during a skill update without reviewing the diff.

Which task takes which skill, and whether the model may invoke it, is routing: that lives in [docs/agents/skills.md](../agents/skills.md). This file records only the diff from upstream.

| Skill | Project adaptation |
|---|---|
| ask-matt | Groups MC-02 tasks by branch ownership, uses each repository TODO and includes the teaching / learning-note path. |
| setup-matt-pocock-skills | Reads the committed local tracker and domain configuration without asking already-settled setup questions. |
| to-spec / to-tickets | Large features and cross-module changes get specs and dependency-ordered TODO items; simple changes use TODO acceptance directly. Group related changes only within the same owning branch. |
| triage / wayfinder | Use TODO states and docs/workflow notes instead of GitHub issue labels, .scratch, or .out-of-scope. Route MC-02 work by owner before assigning a task number. |
| implement / implement-spec | Follow docs/agents/issue-tracker.md: shared fixes on `main` before vehicle adaptations, one validation phase, mandatory teaching material with every change, local commit, and brief delivery/retro. Apply the push permissions in `docs/agents/issue-tracker.md`; do not start a review or PR automatically. |
| code-review / pr | User-invoked only; removed from the default workflow and from implementation/router handoffs. |
| tdd | Optional method inside the shared validation phase; behavior tests at agreed production interfaces, with existing tests used for simple refactoring. |
| teach | On-demand lessons in docs/课程/自瞄链路; teaching documents are mandatory for every change even when teach is not invoked. |
| retro | Brief reflection accompanies delivery; a formal retrospective is reserved for major failures, phase completion, or an explicit request. |
| scaffold-exercises | Uses host C/C++, CMake/CTest, and local link checks instead of TypeScript and pnpm. |

`wayfinder`, `to-spec`, `to-tickets`, and `triage` lost their `disable-model-invocation` header on 2026-11-05 so the routing table can reach them; FW-0007 later clarified ownership in the local task and implementation instructions without changing how skills are invoked. `implement`, `implement-spec`, and `retro` keep the header and therefore stay manual.

The writing skills remain interactive for substantial co-written articles. Routine task learning notes are drafted from project evidence and trusted sources.
