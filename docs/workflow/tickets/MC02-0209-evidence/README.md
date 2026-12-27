# MC02-0209｜先保存探针已经返回的整块数据

2026-12-20 · [记录对照和 SHA-256](verification.json) · [采集器](../../../../tools/sentry_vision/sentry_pitch_capture.py) · [回归测试](../../../../tests/tools/sentry_vision/test_sentry_pitch_journal.py) · [第 33 篇学习笔记](../../../学习笔记/33-受限整车联测与统一人工来源.md)

这次改的是电脑端记录顺序。没有连接 DAPLink、相机或串口，没有发送控制帧，也没有改动或烧录固件。以下都是内存探针测试和历史文件回放。

## 原来在哪一步丢了数据

内存探针先返回第 73 行，再一次返回第 74、75、76 行。旧版在读取后先检查核状态，再逐行解码和检查。任何一步退出，同一块内还没处理的行就丢了。新版在收到地址连续、字数正确的回包后，先把整块写入 `raw.jsonl` 并刷新。测试在下一次查询核状态前重新打开原始文件，已能读到 4 行，每行 36 个字。

| 第 2 次读取 | 旧版能从样本和事件找回的行 | 新版原始行 | 新版解码行 | 本轮结论 |
| --- | --- | --- | --- | --- |
| 严格 SAFE 检查遇到 READY | 73、74 | 73～76 | 73、74 | 失败 |
| 第 74 行有告警 | 73、74 | 73～76 | 73 | 失败 |
| 回包完成后核状态变为 `unknown` | 73 | 73～76 | 73 | 失败 |

复现脚本修改前因丢行退出 1；修改后退出 0，三种场景都保留了 4 行，采集结果仍为失败。另一次测试在第二块写完后直接结束子进程（退出 23），没有执行清理代码，也没生成 `summary.json`。`--check-raw` 仍读到 73～76，返回 `sealed=false`。单元测试还覆盖了末行只写一半、解码文件写入失败、原件被改、跳号、地址错位和回包少一个字。

## 怎样核对保留下来的数据

`--record-only` 按 MCU 时钟记录 120 秒。双下停发、无许可和输出时，准备状态来回变化只计数。模拟每 20 ms 切换一次，共 6,001 行：SAFE 3,001，READY 3,000。结果是 `recorded_only`，即使全程恰好是 SAFE，也不能作 `--passive-after` 的凭证。现有验收和停试规则见[现场说明](../../../development/哨兵实车上车调试.md)。

`--check-raw` 独立检查本地文件，不连接设备。它检查行内校验字、首尾序号和相邻序号，不靠状态是否合格来决定是否计入原始行。`invalid_rows=0` 不能证明没有故障。完整验收还要复核原始行与样本的编号、读取区间、原始字，以及每个样本的派生值、时序和事件。

| 已有记录 | 原时长 | 复用的块数 | 原始行 / 解码行 | 独立回放结果 |
| --- | ---: | ---: | ---: | --- |
| [MC02-0208](../MC02-0208-evidence/README.md) | 120.20 s | 2,143 | 6,011 / 6,011 | 全程 READY，记录完成 |
| [MC02-0204](../MC02-0204-evidence/README.md) | 120.38 s | 2,144 | 6,020 / 6,020 | 全程 READY，记录完成 |
| [MC02-0202](../MC02-0202-evidence/README.md) | 5.54 s | 100 | 278 / 278 | 仍在离开 ±8° 时停止 |

按旧文件的 `span_ns` 还原分块，复用原交付时刻，不按电脑回放速度计时。三份共 12,309 行、443,124 个 32 位字，原始字、编号、读块区间、交付时刻、经过时间、解码字段逐行一致。旧文件保持不变。旧脚本没写出的行无法追回。这次没测新增写入对真实链路耗时的影响。

## 验证与恢复

以下命令在 WSL 的仓库根目录执行。最后两条只读本机测试目录。

```text
export B=/home/mc02/build/MC02-0209-capture-first
python3 -B -m unittest discover -s tests/tools -p 'test_sentry_pitch*.py' -v
python3 tools/workflow/verify.py --no-wsl --host --build-root "$B/verify" --parallel 5
python3 tools/workflow/verify.py --no-wsl --fast --build-root "$B/verify" --parallel 5
python3 tools/sentry_pitch_capture.py --check-raw build/MC02-0209-capture-first/after-final/alarm
python3 tools/sentry_pitch_capture.py --check-raw build/MC02-0209-capture-first/abrupt
```

Windows 和 WSL 各通过 53 项 pitch 工具测试，包括原有 42 项。主机 Debug 和 Release 各通过 948 项，含 C 记录器与 Python 解码器对照。`--fast` 共 301 项，297 项通过、4 项跳过；文档链接缺失 0，保留 17 条提醒。TODO 原有一条长正文提醒。

复现输入、原始输出、退出码、补丁保存在本机 `build/MC02-0209-capture-first/`，测试使用独立目录，未覆盖实测数据。`verification.json` 的 `before` 和 `after` 为工作树文件的 SHA-256，`git_lf_after` 为 Git 统一成 LF 后的 SHA-256。

要撤销本次改动，先确认工作树干净、没有依赖本次改动的后续提交，再用 `git revert` 撤销 MC02-0209 对应提交。也可以在独立副本中用 `git apply --reverse --check` 核对本机的 `MC02-0209.patch`。恢复脚本版本不会改变板上固件。原始日志和解码文件都应保留；旧版没有独立原始文件的检查入口。

已保存的范围是本机收到并写出的完整回包。探针未返回、地址或字数不符的内容不会当成完整行；磁盘写失败或断电也无法保证最后一次写入成功。
