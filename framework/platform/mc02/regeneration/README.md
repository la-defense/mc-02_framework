# 重新生成 MC-02 外设代码

[外设工程](../cubemx/) 整体位于 `framework/platform/mc02/cubemx/`。下文的 `Core`、`USB_DEVICE` 和 SDK 路径均相对于该目录，运行命令仍从仓库根开始。普通开发直接使用仓库里的审定文件。**不要把 CubeMX 的 GUI 输出目录指向仓库。** 生成器不知道产品上电顺序、可选外设的失败恢复方式、USB 的唯一启动者，也不代管 FreeRTOS 任务。

## 检查与生成不是同一件事

在仓库根目录运行：

```sh
python3 tools/workflow/regenerate_mc02.py --check-sdk
```

这一步不调用 CubeMX。它检查工程、适配补丁、31 个外设文件、启动约束和 1,529 个 SDK 文件。普通固件配置会运行轻量检查，内容或文件集合漂移时拒绝构建。CI 另做完整 SDK 核对。

实际生成需要 Windows、Python 3.10 及以上、Git 和下列固定版本的 CubeMX（含自带 Java）。选一个仓库外的目录，使用 ASCII 路径，`--work-dir` 每次必须是新目录。缓存由脚本创建，不要指定自己的主目录。

```powershell
python tools/workflow/regenerate_mc02.py --regenerate --cubemx D:\CubeMX --work-dir D:\mc02-check\first
python tools/workflow/regenerate_mc02.py --regenerate --cubemx D:\CubeMX --work-dir D:\mc02-check\second
```

默认只生成、比对，不写工作树。要从没有 `Core` 和 `USB_DEVICE` 的干净副本恢复时，给上述命令增加 `--restore`。所有输入、输出校验通过后只创建缺失文件；已经存在且不同的文件视为冲突，不覆盖。先保留现场和修改，再到独立副本核对。不要用原始的 `raw` 目录构建产品。

## 哪些东西归谁管

| 输入 | 约束 |
|---|---|
| `Basic_Framework_MC02.ioc` | H723VGT，三路受控电源 PC13/14/15 启动为低；PB10/11 继续拉低，不恢复 I²C2。TIM23 提供 HAL 时基。 |
| `STM32CubeMX.exe` | 6.17.0，DB.6.0.170，外设模板 `STM32Cube FW_H7 V1.13.1`。以 [recipe.json](recipe.json) 内的程序 SHA-256 为准。 |
| 已有平台库 | `generate code` 仅生成外设，不执行 `project generate`。不下载替换 HAL、RTOS、USB 栈或 DSP。工程模板版本不是在库 SDK 升级声明。`.mxproject` 是旧工程的生成历史，保留相对位置，不读取其旧源码清单。 |
| 板级启动 | `board_entry.c` 负责先锁输出、时钟和看门狗保护、按车型选择外设和失效诊断。`scheduler.c` 负责静态默认任务、1280 字栈、业务注册之后的唯一 USB 初始化。`FreeRTOSConfig.h`、系统启动和可选 I²C2 驱动也不交给外设生成器。 |
| 适配差异 | [mc02.patch](mc02.patch) 以标准统一差异记录外设初始化失败回收、时钟期限、时基、回调和 USB 接线等定制。只对已审定的原始文件集合及版本运行 `git apply --check` 和应用，之后逐个检查输出 SHA-256。 |

`commands.txt`、`argv.json`、`generator.log` 和 `exit.txt` 记录本次实际命令、日志和退出状态。`raw` 是生成器输出，`reviewed` 才是复原的编译输入。适配前只统一换行、缩进制表符、行尾空白和生成器写入的年份；原项目中的许可与来源声明保留。旧工程的混合编码注释在拆出启动逻辑时已转为 UTF-8。

CubeMX 第一次启动可能更新器件目录。如果更新器占用超时且尚未生成任何文件，脚本会保留首次记录并复用同一专用缓存自动重试一次。再次超时请保留日志，排查环境后使用新的工作目录。启动时的广告或器件索引信息不能证明生成成功。6.17.0 的 USB 模板会把 `DEVICE_SERIAL0/1/2_CDC_HS` 的整数类型提示记为 `SWIPConfigModel` 错误。只识别这三条已核对的提示，仍须同时满足预期模板版本、结束标志、原始校验、审定结果及 USB 描述符使用 `UID_BASE`；其他生成错误不放行。

## 改板时的边界

相同输入重新生成无需人工补代码。若改引脚、外设、生成器或 SDK，必须按新的板级变更评审，不可为绕过失败只更新哈希。先在隔离目录核实原始差异，再更新必要的工程声明和最小的适配差异。比较两轮完整生成、主机用例名称和产品实际链接结果。`verify_product.py` 检查同名历史交付的 GPIO 初始化指令、直接调用顺序、静态栈、时基和参数区；工具链改变可能导致指令差异，需人工审查而非放宽断言。

软件检查不证明实物电压、电源时序或机械安全。这里的命令不烧录、不启用执行器。
