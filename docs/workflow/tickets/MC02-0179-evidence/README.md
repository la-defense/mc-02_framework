# MC02-0179：bug 修复分支规则

现行流程见 [issue-tracker.md](../../../agents/issue-tracker.md) 第 3 步：修复 bug 直接在四条长期分支中的对应分支提交，不新建 `fix/*` 或临时分支。通用修复先进入 `main`；兵种专用修复进入对应兵种分支。分支归属和同步细节仍以[四分支布局](https://github.com/la-defense/mc-02_framework/blob/e7341fe814d1bf74ff67df2013c0b08b1018af00/docs/workflow/specs/four-branch-layout.md)为准。

教学说明同步到[第 21 篇学习笔记](../../../学习笔记/21-从TODO到可重复验证的工程闭环.md)及[索引](../../../学习笔记/README.md)。本次只修改文档和 TODO，不修改固件或板上状态。

验证：在 `sentry` 工作树执行 `python tools/workflow/verify.py --fast`，退出码 0；TODO 检查通过，文档检查覆盖 239 个文件、2754 条链接且无缺失，工具测试运行 246 项，其中 4 项跳过、其余通过。原始输出保存在本机 `build/MC02-0179-fast.log`；`git diff --check` 通过。文档检查的 17 条提醒为现有仓库外资料和忽略的构建产物引用，未出现新增缺失链接。本次未运行固件构建或上板测试，因为没有修改固件。
