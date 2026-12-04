# MC02-0170 GitHub交付证据

用户授权整理已完成工程和固件并更新既有GitHub远程仓库。使用la-defense/mc-02_framework，交付分支`delivery/2026-12-05-mc02-0169`，发布标签`mc02-0169-usb-observer-20261205`；本次没有向main推送，没有创建PR。

## 代码范围

固件源码基线5f190daf586c852f4c7bbc512d3300fc8bc6382e，发布准备提交135379b99377e07a4e5f5fa5eacf79832b12d1f7增加README入口、交付说明、清单和教学说明。分支与标签通过一次atomic push建立，ls-remote核对分支提交及标签解引用均等于该提交。

原工作区同时出现未提交云台控制改动，发布在独立worktree中从5f190daf进行；未把这些改动混入固件或代码标签，原工作区恢复到feat/gimbal-three-axis-smc分支并保留其代码。新交付工作区只修改发布文档与清单，未重新构建或烧录固件。

## 固件与公开下载

[测试版本Release](https://github.com/la-defense/mc-02_framework/releases/tag/mc02-0169-usb-observer-20261205)已经公开，draft=false、prerelease=true。发布前逐个核对GitHub返回的asset digest；公开后不带凭据下载全部8个附件，逐个核对文件大小和SHA256，全部相同。固件GNU Build ID仍为ad10dbedf51b490988e8aee4c71d8576c47defea，实际板上验证来自MC02-0169。

| 附件 | 字节 | SHA256 |
| --- | --- | --- |
| MC02-0169-protocol-observer-ad10dbed.zip | 1723319 | `5624046a33b164a1bead3887ee68df6bdac5f7152d0e11993fe0ebf41330c87a` |
| MC02-0169-protocol-observer.bin | 247960 | `50f083ecd9209f76808e672b4760d5d6fb1fbeebab6b9274147b47f31c728de6` |
| MC02-0169-protocol-observer.elf | 3233712 | `d30d8287c74fec14ff916f6b5d38f1db9e761b6327868d82678b9715e502d018` |
| MC02-0169-protocol-observer.hex | 697503 | `e09f530148ba357f141fde1c620ebe3e9f1f945396fb17b1a9ad89156ea423da` |
| MC02-0169-README.md | 3623 | `0b052551802863cbfeb1a0e851cd1fbe63d9605cb7fc238894d5cea51925cd4e` |
| MC02-0169-VALIDATION.md | 5455 | `b2023ab11b7d46a9b5e5577e429d15ecbcf25d8cac682ac080aa26cd259f61fd` |
| release-manifest.json | 1888 | `3ab563b9680a6838838c49666d84fabb71f2af5dec307380f9c8f86a4988722b` |
| SHA256SUMS.txt | 672 | `a7f449d4fe71f0100d99e98971b32e30ebc839e0b7bab08ce63d57aa545a5670` |

源码由GitHub按标签提供ZIP／tar.gz。Release的完整固件ZIP包含ELF／BIN／HEX、工具、清单和板上JSON记录；另提供单独固件与文档。build目录、私有参数原始备份、Git凭据和独立上位机克隆均未提交。

## 验证范围

- 发布准备与完成记录的TODO约定、文档链接和git diff空白检查通过。
- 固件沿用已有WSL Debug／Release各939项、ARM与隔离检查及板上收发结果；本次文档整理不重新声明其他机械验收通过。
- 已知独立referee_sim_app缺失导入的快速工具集合问题保留，不把它描述为全部通过。
- 当前默认GitHub Actions只对main及PR触发，本次交付分支与标签没有作为远程CI通过的证据。

网络曾出现TLS握手中断。Git推送按单次命令使用OpenSSL后端，未禁用证书校验、未改全局配置；上传中断后先读取已存在附件并核对digest，仅补传缺少的附件。临时GitHub凭据只在进程内使用，没有写入发布文件。

原始推送、上传和下载核对记录放build/MC02-0170，完整文件选择见[交付清单](../../../releases/2026-12-05-manifest.json)，说明见[交付入口](../../../releases/2026-12-05.md)。
