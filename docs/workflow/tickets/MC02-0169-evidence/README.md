# MC02-0169 板上USB与探针验证

初版使用MC02-0168已交付的隔离bench_safe固件fc921b61978a8710c3b089b09b9493467f2070e8；定位并修正USB空闲回包问题后，最终固件为ad10dbedf51b490988e8aee4c71d8576c47defea。仅发送mode=0全零中立帧，不启动相机、跟踪或执行器。原始记录放build/MC02-0168/hil。

## 连接记录

首轮DAPLink识别出DPIDR 0x6ba02477与Cortex-M7 r1p2，随后报cannot read IDR，读取工具发现核心状态unknown后退出。没有有效内存记录、没有烧录、没有串口发送。关闭本轮OpenOCD进程并保留inspection-before与state-before日志；根因尚未确定。

用户明确要求尝试重试后，重新建立只读连接，读取身份5ba74ea2116812f72be4059061382c6bc0c4aa2d成功。遥控双下、functions=0、fault_flags=0，九台DJI的stop_flag均为0且参考为0；motor_def.h定义MOTOR_STOP=0。DM running、protocol_enabled与reference_available均为0。临时检查曾把停止枚举误写为1，已依据源码用保存记录纠正，没有为此重复读取主控。

烧录前状态记录：disabled-before.stdout.log及disabled-check.json。其余参数、烧录、USB和探针结果在对应操作完成后记录，不将文件准备当作硬件通过。

## 初版烧录与链路定位

用户要求重试后，256KiB参数备份完成，SHA256为413f4da1afa9483a6bf156cb7124f05276927eb843ce5d040c85725257120de4。复核双下且functions=0后，fc921b61映像通过program verify reset。COM14枚举为STM32 VCP，VID:PID=0483:5740；COM9为DAPLink，不用于业务协议。

首次仅发送10份固定mode0全零中立帧：主机没有状态回包，observer接收计数仍为0。保存serial-neutral及observer-after-neutral记录后停止重复发送。USB一致发布记录usb-recovery-check.json显示phase=exhausted、attempts=3、restarts=3、timeouts=4、accepted=4、completed=0、rx_blocks=0、rx_dropped=10；初始化failed=0，任务调用计数仍增长。首次包含附加运行字段的USB记录在读取期间发生更新，解码已拒绝；随后使用独立USB记录核对，未用混合记录替代一致结果。

由原逻辑和记录可见：无主机读取时主动发送触发100ms超时并耗尽三次恢复，随后收到的字节被丢弃。修正仅在MC02_BENCH_PROTOCOL_OBSERVER中将回包限制到有效帧的原50ms期限内；不改USB恢复限额，不增加执行器入口。新增生产回归检查未收帧不发送、有效时可发送以及期限后不再发送。初版原始ELF／BIN／HEX保留在hil/initial-image。

## 修正版板上结果

修正版Build ID：ad10dbedf51b490988e8aee4c71d8576c47defea，BIN为247960字节。ARM构建、bench_safe源码／符号隔离检查通过；WSL Debug、Release完整回归各939/939。对应记录为hil/arm-0.log、profile-0.log、debug-2.log、release-2.log。

烧录program verify reset通过。启动后尚未打开业务串口，在tick=23876ms观察USB为ready：accepted=0、timeouts=0、attempts=0、buffer_held=0，证明空闲启动没有再耗尽恢复。记录见usb-idle-revised.json。

| 项目 | 观测值 |
| --- | --- |
| PC串口 | COM14，921600，MCU VID:PID=0483:5740 |
| 下发 | 10帧，全零mode=0，每帧29字节 |
| PC有效状态回包 | 100帧，每帧43字节，mode=0 |
| PC回包CRC错误 | 0 |
| MCU accepted_count | 0→10 |
| MCU rejected_count／crc_error_count | 0／0 |
| MCU expired_count | 10 |
| 停止发送后 | fresh=0、sample的29字节全零 |
| 历史last_frame | 5350000000000000000000000000000000000000000000000000009971 |
| USB接收／派发／丢弃 | 10／10／0 |
| USB提交／完成／超时 | 100／100／0 |
| USB恢复尝试／重建／耗尽 | 0／0／0 |
| 安全状态 | enable_requested=0，estop_latched=1，fault_flags=0，IWDG=0 |

中立帧历史字节与主机固定帧逐字节相等。超时后有效数据已清空，历史与计数保留；这次用停止发送后的记录验证清理，没有对板上50ms边界做高精度计时。50／51ms边界由生产主机回归覆盖。观察器基线与结果分别见observer-baseline-revised.json、observer-after-revised.json；PC记录见serial-neutral-revised.json。

没有发送mode1／mode2、非零目标或发射请求，没有运行相机或执行器。状态回报仍为空闲，只是本诊断版改为先收帧再回报，不将此板上测试解释为上位机完整运行入口或机械控制验收。

## 参数与收尾

烧录前后参数区0x080C0000起262144字节逐字节一致，四个64KiB块分别相等。前后SHA256均为413f4da1afa9483a6bf156cb7124f05276927eb843ce5d040c85725257120de4。对应parameter-backup.json、parameter-compare.json和parameters-before／after的分块原始文件。

最后一次只读确认tick=247396ms，Build ID为ad10dbedf51b490988e8aee4c71d8576c47defea，enable_requested=0、estop_latched=1、fault_flags=0、IWDG=0；accepted_count保持10、CRC和字段拒绝均为0、fresh=0。USB持续ready、completed=100、timeouts=0、attempts=0；最后接收时间43017ms后没有继续发送。结果见final-result.json及observer-final.json。

本轮全部串口发送均为mode0全零帧，串口已关闭；只读检查和参数读取的OpenOCD进程均已退出。没有任何执行器使能操作。实际交付身份以修正版ad10dbed为准，首次软件交付的fc921b61仅保留作历史证据。
