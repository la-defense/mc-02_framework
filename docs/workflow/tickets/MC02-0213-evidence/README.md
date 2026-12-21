# MC02-0213｜写入 MC02-0212 并核对主控身份

[烧录清单](../../../../firmware/latest/manifest.json) · [实测字段、地址范围和日志散列](verification.json) · [第 33 篇笔记](../../../学习笔记/33-受限整车联测与统一人工来源.md)

2026-12-21，现场确认仅主控供电，执行器和发射断电，遥控双下回中，无人拨档，所有上位机停发。写入的是 [MC02-0212](../MC02-0212-evidence/README.md) 交付提交 `18c8e908` 的原始 ELF，没有重新编译。未打开控制串口，也没有发送控制帧。

| 独立只读 | 写入前 MC02-0207 | 复位后 MC02-0212 |
|---|---|---|
| 三次核对的 Build ID | `61be44e0e984c983f2d4ba06cb41178b671d5753` | `8ef2914abbd8030f48dee4defb581536cc1d5836` |
| MCU 时钟 | 237208～238424 ms | 9177～10357 ms |
| 遥控接收计数 | 16915 → 17002 | 626 → 710 |
| 功能许可、力矩参考、故障、视觉收帧 | 均为零 | 均为零 |
| 补读的 SPR2 姿态 | −41.20° | −41.50° |

两次姿态来自不同启动周期，不能把这两个点相减当作漂移或跟随误差。复位后处于双下 READY，俯仰不在水平附近。启动核验到此为止，未用它替代运动前检查。

1. 首次只读预检报 `CMSIS-DAP command CMD_INFO failed`，主控采样为零。关闭连接，现场检查重插并重新确认条件后才重新预检。两次会话的日志分开保存。
2. 核对旧 ELF 与最近一次完整参数备份。用户确认上次烧录后没有标定、保存或另刷。本机归档旧 ELF、BIN、HEX、map、清单和 262144 字节参数副本。参数区未重新回读；本机副本不等于整片 Flash 备份。
3. 按[上车手册](../../../development/哨兵实车上车调试.md)用 CMSIS-DAP、SWD、`target/stm32h7x.cfg` 和 100 kHz 对指定 ELF 执行一次 `program … verify reset exit`。退出码 0，依次出现 `Programming Finished`、`Verified OK`、`Resetting Target`。镜像结束于 `0x0804A5B0`（不含），补齐 16 字节，额外擦除 `0x0804A5C0..0x0805FFFF`，未触及 `0x080C0000` 起的参数区。
4. 新起 `tools/openocd_running_inspection.cfg` 只读会话，400 kHz。用各自 ELF 解析身份和业务字段，旧版 49 项，新版 45 项。新版没有四个旧机构变量，仍核实控制许可、机构请求和 SPR2 记录。只读会话不暂停内核，检查后关闭。主机枚举到 COM14 不等于完成通信测试。

原始命令和日志在 `build/MC02-0213-flash-capture/`。首次预检见 `diagnostics/`，重插后的两次核对见 `inspection2/`。恢复旧文件可对照 `backup/` 和提交 `63f90e34`；恢复本机文件不会回滚主控。旧板仍将模式 2 视为发射请求。

离线复核：`python tools/workflow/check_product_layout.py`、`python tools/sentry_pitch_capture.py --check-elf firmware/latest/Basic_Framework_MC02_commissioning_integrated_vision.elf` 和 `python tools/workflow/verify.py --fast`。 三项都通过。工具测试共 303 项，299 项通过、4 项跳过。
