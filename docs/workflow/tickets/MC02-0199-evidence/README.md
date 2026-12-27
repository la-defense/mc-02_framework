# MC02-0199 · 双下卸力，左下右中只调试云台

2026-12-20，`sentry` 分支，本机离线验证。**没有烧录、复位、接探针、发控制帧或操作电机。** 这里的“撤销”指软件输出；断驱动后机构可能继续惯性运动。开关含义以[整车九档表](../../specs/integrated-vehicle-remote.md)为准，不适用于独立的视觉云台调试固件。

## 为什么旧版不动作

当时的 [MC02-0187 记录](../MC02-0187-evidence/README.md)（清单见 `git show 46a95a38:firmware/latest/manifest.json`）对应源码 `e882b499a318aadd2041e0f0104e541f0280a868`，Build ID `7f6aeba0f6d555a24ad9e6f6d44106a593d6fc17`。核对清单中的 ELF 散列和 Build ID，未重新读取主控。在该提交中，`IntegratedRcModeStep` 只给左中、左上分配运动。左下右中（DBUS 2/3）即使已准备也返回待命。旧命令层还把所有非待命运动都当成需要底盘，只加一项枚举无法实现“仅云台”。

用 GCC 分别构建归档和新版的开关判定函数。未准备和已准备各测九档，18 项中仅已准备的 2/3 从运动编号 0 变为 4。两边均逐拍核查首次双下、断流和重连。两版双下都立即撤销输出；1 秒只用于确认准备资格。

## 本次验证

- 先跑原有 7 项测试，全部通过。加入新预期后，原逻辑在九档表、整车人工命令和整车视觉命令 3 项失败。改后 7 项全通过。另对比规划和主机读数：最初向外偏航用例沿用了上一例的 359° 车头，修正跨圈后相对 +80° 的输入；C 记录头与 Python 解码器同步更新为版本 3。
- 两个命令入口各覆盖 9×9 个起止档组合。只调云台时，左摇杆可更新角度，右杆有输入也不发底盘话题，前档发射驱动和制动请求均撤销。测了失联、姿态不可用、许可缺失、发布失败，以及新旧视觉帧不得在该档接管。所有异常帧都只在主机测试内存中构造。
- [回读工具](../../../../tools/sentry_vision/sentry_pitch_capture.py) 21 项测试通过。第 3 版只把双下且无任何许可、选择、发布和实际计算的记录视为停机；仅云台独立占 `flags` 第 25 位。新增 `--standby` 能校验双下 READY 且无许可，结果不能替代 SAFE 未准备的 `--idle`。正常双下 1 秒后进入 READY，不能据此放行原 `--passive-after`。这里没做任何板上读数。
- Debug 和 Release 各 941/941；默认 ARM 检查含 5 个裸板配置和 6 个正式配置拒绝用例。整车的两个 Release 预设单独构建并通过链接、来源与配置隔离检查。仅视觉版含 pitch 记录环，`--check-elf` 在本机核验候选布局。
- 产品目录、TODO 与文档链接检查通过。工具共 284 项，280 项通过，4 项跳过。

## 候选文件（未烧录）

| 预设 | ELF Build ID | BIN 字节 | BIN SHA-256 |
|---|---|---:|---|
| `commission-integrated-vision-rel` | `3a910842ead4c9868d8b6c77ce9d562f3c294e27` | 306184 | `64e55210ce7231493317a89b1c53913721df7c058d047d9098e724c20208df11` |
| `commission-integrated-rel` | `0cd5f044f7f281b334dd0c8b9924efaeb7205445` | 292876 | `817931a94c53313878fce6a9ee1d1e0dcfc03988ad03c5c1a2afd78d846fd0c2` |

原始记录及未烧录文件位于本机 `build/MC02-0199-remote-switch/`。其中 `table-released.csv`、`table-new.csv` 是开关函数对照，`verified-host.log` 为主机回归，`arm-candidate.log` 为整车构建，`candidate-manifest.json` 和 `candidates/<预设>/` 保存候选散列和产物。保留原来的 `firmware/latest/`，没有把候选标为板上版本。

## 复查方法

在 WSL 仓库根目录设置 `b=/home/mc02/build/mc02-0199-remote-switch`。构建技能的独立脚本缺少 `tool_config`；用项目的 WSL 入口和 CMake 原生命令代替。工作流预设表不接受两个整车预设（首次返回 2），所以默认验证与实际整车预设分别执行。

```bash
python3 tools/workflow/verify.py --no-wsl --fast --build-root "$b/verify" --parallel 5
python3 tools/workflow/verify.py --no-wsl --host --build-root "$b/verify" --parallel 6
python3 tools/workflow/verify.py --no-wsl --firmware --build-root "$b/verify" --parallel 5
for target in integrated integrated_vision; do
    preset=commission-integrated-rel
    if [ "$target" = integrated_vision ]; then preset=commission-integrated-vision-rel; fi
    cmake --preset "$preset" -B "$b/$preset" -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
    cmake --build "$b/$preset" --parallel 4
    python3 tools/workflow/check_firmware_profile.py --profile commissioning \
        --commissioning-target "$target" --role single --vision-transport usb --ui-disabled \
        --build-dir "$b/$preset" --nm arm-none-eabi-nm "$b/$preset/Basic_Framework_MC02_commissioning_$target.elf"
done
```

本次源文件变更可用 `git revert <本次修复提交>` 回退；它不会改变板上程序。旧固件仍以本机已核验的备份为准。后续如要实车验收，须先重新核实固件身份、停机档和[现场条件](../../../development/哨兵实车上车调试.md)，不能凭主机测试判断电机已经卸力。
