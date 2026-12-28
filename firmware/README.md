# 两份固件怎样选

两份都是大疆 C 板 STM32F407IGH6 的独立启动程序。只适用于从 `0x08000000` 直接启动的板子。若板上有引导程序、已有参数区或不确定原镜像范围，先保留能还原的备份并核实布局，不要覆盖。

| 名称 | 可观察的行为 | CAN 控制 |
|---|---|---|
| `c-observe` | 日志以 `OBS` 开头；接收九路反馈、手动标定、SP 回传 IDLE | 不链接 CAN 发送驱动 |
| `c-vision` | 日志以 `VISION` 开头；通过标定、准备、选档后才允许相应运动 | 只可能发送四轮和两轴的组帧 |

发布包中 `latest/` 每种各有 ELF、HEX、BIN。ELF 用于符号与调试；HEX 已带地址，BIN 不带地址。它们是同一镜像的三种表示，不应叠加刷写。[清单](latest/manifest.json)中的 `source_commit` 是生成镜像的源码提交，归档提交在其后。

```sh
# 在仓库根目录检查清单和六个文件的散列，再核对 Git 祖先、文件大小和 ELF 结构
(cd firmware/latest && sha256sum -c SHA256SUMS)
python3 tools/workflow/check_product_layout.py --branch Mecanum-Infantry
python3 vehicle/mecanum_robot/tests/check_image.py firmware/latest/c-observe.elf firmware/latest/c-vision.elf
```

镜像检查必须显示观察版 `can_tx_linked: false`，联调版 `true`；`build_id` 应与清单对应。换工具链重建时 Build ID 可以不同。两项检查都不读取板上内容，也不代表已经烧录或通过实车联调。

需要回到本次源码时，在仓库根目录读取 `source_commit`，用 `git worktree add --detach ../mi-source <源码提交>` 建立独立副本。不要在有改动的工作目录直接回退。恢复板上旧固件只能用该板原来的匹配备份，不能用通用框架主线或另一台车的镜像替代。
