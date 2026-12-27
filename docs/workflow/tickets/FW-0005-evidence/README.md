# FW-0005：平台隔离与再生成

## 验收范围

五条分支都使用同一套[跨板清单](../../../../tests/portable/sources.txt)，不以分支名替代芯片选择。步兵云台的 STM32F407IG 型号经使用方确认。当前 C 板只有目标编译档，不含启动、引脚、链接或上电验证。`MC02-0136` 关于完整能力和资源描述的后续要求未据此关闭。

- [MC-02](../../../../framework/platform/mc02/README.md)：Cortex-M7 / fpv5-d16；[RM-C](../../../../framework/platform/rm-c/README.md)：Cortex-M4 / fpv4-sp-d16。共同使用 Thumb-2 和 hard-float ABI。
- GNU Arm Embedded 10.3.1。每线对两种芯片各编译云台、底盘两个角色，22 个源文件 × 4 = 88 个真实对象。五线共 440 个。检查 `readelf -h -A`、预定义宏、`nm` 和 `-MD` 依赖。不使用主机替身、车型参数、另一块板的 HAL 或启动代码。
- [桥接](../../../../application/topics/robot_can_bridge.c)实际引用链路服务与板级 CAN；链路实现引用注册和时钟，任务监控引用调度器状态及延时。保留这些外部符号，不用虚构后端链接。
- ARM 的窄枚举让旧下界比较触发 `-Wtype-limits`。协议从 0 起，用静态断言和无符号上界判断等价地拒绝非法值。新增主机回归核对失败时保留原输出，检查工具另有错误架构、ABI、芯片头和夹具注入反例。

## 从空生成目录验证

迁移前后各做四次隔离生成。新位置的 1,562 个 Git 条目（31 个外设输出、1,529 个 SDK 文件、工程配置和元数据）与迁移前逐个核对对象编号和模式。根目录没有第二套工程。每份副本开始都没有 `Core`、`USB_DEVICE`，按[生成说明](../../../../framework/platform/mc02/regeneration/README.md)运行固定的 6.17.0 / DB.6.0.170 / FW_H7 V1.13.1，使用 `--restore`，之后执行 `--check-sdk`、`verify_product.py` 和主机 Debug、Release 验证。不手改生成结果。SDK 取自已锁定的在库版本，不用未审核的生成器副本替换。

| 产品 | 编译单元（原始 → 迁移后） | 主机每模式 | Flash 镜像结束 | 两次 .text SHA-256 |
|---|---:|---:|---|---|
| 视觉 | 244 → 248 | 939 | `0x0804a5d8` | `c9477adebaf6301976b9435cca9cbd325a346fa7403cc28ef0405a06f84df06b` |
| 导航 | 240 → 244 | 935 | `0x08049880` | `2e3cb6de0ba874d00122b99dea8eba71646066ce66d8a7f8db75faa845cd4b51` |

同一产品的 `.isr_vector`、`.text`、`.data`、`.rodata` 各自逐字节相同。两个独立路径的 BIN 均只差 20 字节 GNU build ID；DWARF 保留不同的本地调试路径，不宣称整个 ELF 或 BIN 同哈希。宏里的源码路径改用仓库相对路径。

对照各自历史交付 ELF，受控三路电源复位状态、默认任务静态栈 1,280 个字、业务启动后唯一的 USB 初始化、TIM23 时基均通过检查。应用段没有侵入 `0x080C0000` 起的两个 128 KiB 参数区。`firmware/latest` 未重打包。新增的第 4 个编译单元是从姿态任务分离的安装和轴向配置，实际数据留在车型分支。

## 复核命令

从各分支仓库根目录运行：

```sh
python3 tests/portable/check_targets.py
python3 tools/workflow/regenerate_mc02.py --check-sdk
python3 tools/workflow/verify.py --fast
python3 tools/workflow/verify.py --host
```

仅两条已配置线再跑 `python3 tools/workflow/verify_product.py` 和 `python3 tools/workflow/verify.py --firmware`。两线的 CMake 增量回归均通过，包括拒绝新混入的生成文件和恢复后重建；视觉线另验 `smc-observer-rel`。三条未配置线仍拒绝固件和归档。课程链接首次检查发现旧路径，特别是错误指向已不再定义 `main()` 的同名文件；已改到实际入口，五线的四个离线练习均编译和测试通过。

这些是源码、目标对象、链接结果和主机模型的证据。不涵盖供电波形、实板 USB 枚举、总线时序或上车运行。
