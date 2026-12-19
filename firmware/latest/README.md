# 哨兵独立 USB 导航候选版

**未烧录，未上车。** 这是带有受限底盘和云台控制的单板固件。USB CDC 只用于导航，不包含 SP 视觉和发射模块。旧视觉固件保留在 [sentry-vision](https://github.com/la-defense/mc-02_framework/tree/sentry-vision/firmware/latest)。

- 预设：`commission-navigation-rel`，板上身份字段：`usb_navigation`。
- 源码：`a5a5c142b3193739896e92dc26efb81125dbe8ec`，ELF Build ID：`a0f2057f59a48c2fb58d70bf60048f898e879ac1`。
- [ELF](Basic_Framework_MC02_commissioning_navigation.elf) · [BIN](Basic_Framework_MC02_commissioning_navigation.bin) · [大小与 SHA-256](manifest.json)
- [上位机协议和联调前提](../../docs/学习笔记/20-SP固定帧与CRC校验.md) · [软件验证记录](../../docs/workflow/tickets/MC02-0184-evidence/README.md)

不要把本目录的候选版本当成板上运行版本。安全条件和旧固件、参数备份要求见[上车手册](../../docs/development/哨兵实车上车调试.md)。
