# 哨兵最新综合调试候选

本目录对应 `sentry` 源码提交 `b9adfbbcc9e5bf1c141798fbc73886fe03015f29`，预设为 `commission-integrated-vision-rel`。文件大小、SHA-256 和工具版本见 [manifest.json](manifest.json)。

**2026-12-19 已烧录，校验和复位通过。** 启动后三次只读检查均为 SAFE、故障为零、各功能许可和轴输出参考为零。随后由操作者遥控复测，pitch 已能越过水平，仍有上偏和下放滞后。

## 遥控 pitch

本版恢复原整车配置的 −35°～+25°、配平 1.8、力矩上限 3.6，滑模增益仍为 0.2。视觉目标仍限物理角 −25°～+10°，配平和力矩上限由两种来源共用。详见[综合调试规格](../../docs/workflow/specs/commissioning-integrated-vision.md)和[波形与验证记录](../../docs/workflow/tickets/MC02-0180-evidence/README.md)。

固件仍含云台、底盘、摩擦轮和拨弹驱动路径。`fire_allowed=0` 不表示所有电机都断电。这是空仓调试候选，不能用于带弹验收。机械端点仍未验收。

## 文件与构建

- [ELF](Basic_Framework_MC02_commissioning_integrated_vision.elf)：含调试符号，Build ID 为 `a41ba1100ba8fb947567931f882c02039640fba8`。
- [BIN](Basic_Framework_MC02_commissioning_integrated_vision.bin)：304952 B，加载结束地址（不含）为 `0x0804A738`，参数区始于 `0x080C0000`。

在 WSL Ubuntu-22.04 的仓库根目录执行：

```sh
d=/home/mc02/build/mc02-0180/arm
cmake --preset commission-integrated-vision-rel -B "$d" -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
cmake --build "$d" --parallel 4
python3 tools/workflow/check_product_layout.py --root .
```

本轮主机 Debug、Release 各 946 项通过；综合版 ARM 编译及 profile 检查通过。RAM 使用 124784/131072 B（95.20%），任务栈余量和实时行为仍需实测。
