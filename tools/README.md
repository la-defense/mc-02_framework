# 工具入口

日常检查从仓库根目录执行 `python3 tools/workflow/verify.py --fast`。不要把连接串口、探针或板卡的工具当成常规离线测试。

| 目录 | 用途 |
|---|---|
| [workflow](workflow/) | 分支、任务、产品、源码与链接校验，离线构建和归档 |
| [boards/mc02](boards/mc02/) | MC-02 板级测量、崩溃记录、探针快照及 OpenOCD 配置 |
| [diagnostics](diagnostics/) | 单项诊断、采集、解析和监视，部分命令会访问真实硬件 |
| [simulation](simulation/) | 输入重放与视觉链路模拟，接入端口前先确认目标 |
| [analysis](analysis/) | 数值对照、性能测量和图表；只读旧提交时兼容旧目录 |
| [sentry_vision](sentry_vision/) | 本线的 pitch 观测与配对分析 |

[生成外设](../framework/platform/mc02/regeneration/README.md)与[增量构建检查](workflow/check_cmake_incremental_build.py)是两件事。
前者使用固定版本 CubeMX 处理外设输入；后者只检查 CMake 能否正确响应文件增删和路径变化。
[板级 ELF 专项检查](../framework/platform/mc02/checks/)不参与通用目标编译。
