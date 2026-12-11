# 双裸板通信工具

只用于 MC02-0172/MC02-0173 的 H723 MC-02 CAN2 ↔ F407 C 板 CAN1，1 Mbit/s 经典 CAN。禁止连接电机或发射机构。

## 构建与身份

在 WSL 工程根目录执行：

```sh
cmake -S bench/dual_can -B build/dual-can/h723 -G Ninja -DBENCH_BOARD=mc02-h723
cmake --build build/dual-can/h723 -j8
cmake -S bench/dual_can -B build/dual-can/f407 -G Ninja -DBENCH_BOARD=dji-c-f407
cmake --build build/dual-can/f407 -j8
```

两个目录分别生成 ELF、BIN、map、`identity.json`。板名必须明确指定，没有默认板型。链接区限于 Flash 前 128 KiB；参数区没有可加载段。固件身份包含板名、编译器、相关源码及头文件哈希；交付另记录 ELF 的 SHA256。

主机诊断 manifest 的每个板条目必须包含 `board`、`role`、`tcl_port`、`diag_addr`、`command_addr` 和 `identity.firmware_tag`；顶层 `abi` 是诊断结构版本。地址从本次 ELF 的 `arm-none-eabi-nm` 取得，不能复用旧 ELF 地址。端口只是主机连接入口，OpenOCD 配置仍须按探针序号和实际芯片 UID 检查。

## 观察与故障阶段

```sh
python tools/dual_can_bench/observe.py --manifest <manifest.json> read
python tools/dual_can_bench/observe.py --manifest <manifest.json> observe --seconds 605 --output <normal.jsonl>
python tools/dual_can_bench/faults.py --manifest <manifest.json> --output <faults.jsonl>
```

正常观察不执行 halt、reset 或断点。ABI1/2连续读取两遍相同统计；ABI3核对复制前后偶数发布号并检查整块末尾版本一致，诊断发布降至4Hz；JSONL 保留原始 Tcl 命令和响应。检查双向接收、回显、分包发布、错误增量和启动编号。两板统计发布时间不同，首尾计数允许少量边界差；逐帧丢失另由接收序号统计发现。

`faults.py` 会实际停发、复位及短暂停核，但只改变裸板测试程序。故障统计单独保存，不计入正常性能。物理 CAN 断开与恢复必须由现场人员完成，软件停发不等同于拔线。

诊断邮箱写入顺序：先 opcode、argument，再递增 request；等 command_ack 后再下一个请求。opcode 1 暂停/恢复发送；2 改变非零模拟使能编号；3 注入一次旧来源时刻、原包重复、逆序分片、坏 CRC 或丢中间片。`permission` 是诊断值，没有任何执行器接口。

## 恢复原固件

`restore.py` 默认只检查两份原始备份及固定 SHA256，不连接硬件。`--test-copy <新文件>` 仅验证额外文件副本；同时传入 `--current-image <完整回读BIN>` 时，先复制当前镜像，再在额外副本内恢复原字节。`--restore` 才实际擦写，并要求明确板型、OpenOCD、带序号/UID 检查的配置和匹配的 `--confirm-serial`。恢复会覆盖当前通信测试固件。原固件行为未知，恢复时仍须保持无执行器。

恢复脚本不执行读保护解除、选项字节修改或 mass erase。硬件恢复未实际执行时，只能声明备份和文件副本验证通过，不能称为已完成上板恢复验证。

## 当前跨平台范围

共享纯 C 测试队列、分派、线协议、CRC 和时间映射。有效入站消息再经过原 `CanTopicBridgePublish`、`CanTopicBridgeCheckSync` 和真实 `MessageReadSnapshot`，记录桥接发布与订阅序号。正常发送内容由裸板核心生成，经真实消息中心、生产发送桥、PlatformCan及共享生产批量队列送出；故障注入包仍从诊断暂存路径产生。

轮询单循环替代 RTOS。消息中心只在主循环访问，其临界区实现只提供内存顺序；不能把这份同步后端链接进多任务工程。生产优先级、期限、结果回收和完成转换规则已从旧H723实现提取共用；F407与H723真实完成轮询分别读取TXOK/TXBTO，批量结果只在全部帧真实完成后成功。旧周期流预算保留在原服务，本轮没有启用电机周期发送。RTOS资源注册和完整 `can_time_sync` 服务仍待接入，不能据此声称整个框架已跨平台。
