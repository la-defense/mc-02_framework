# MC02-0178：DM8009逐实例量程适配

> 以下记录来自原独立工程。本文所述旧入口量程为当时的 12.5/30/10；本次保留底盘分支原有的 12.5/45/18。四髋读值均为 12.5/45/54。本分支核对结果见[合入验证](../MC02-0178-chassis-evidence/README.md)。

本文记录提交6738cfa7的软件适配；后续四台版本和LB写参报告见[版本补充](../MC02-0178-motor-versions-evidence/README.md)，不改变本轮未连接电机的验证范围。

本轮基线为`5147d94c89247a0d480b7e995e38101f459405c3`，继续使用双板隔离工作树，不修改D盘原工作文件。范围是用户要求的逐电机量程软件适配，不包括电机改参、烧录或运动验证；[TODO](../../../../.Doc/TODO.md)仍维护MC02-0178整体进度。

## 代码与配置

- 新增纯C的`dm_protocol.h/c`：对称P/V/T检查、MIT直接力矩编码及8字节反馈解码。三项必须有限、为正且在float换算可表达范围内，失败不改输出；只生成字节，不提供参数寄存器写入或MIT位置/速度闭环。
- `DMMotorInitWithProfile`复制单台量程和访问方式，编码、解码、协议端点限幅及排队停止帧使用本实例配置；查询只返回副本，没有运行期修改接口。反馈测量和状态在同一临界区发布。
- 旧`DMMotorInit`保留P±12.5/V±30/T±10及原控制流程；DM8009误走旧入口直接拒绝，不套用旧力矩量程。兼容宏不改，新增型号枚举位于末尾，不改变既有编号；统一输出轴能力查询仍拒绝DM8009，不宣称完成SI标定。
- `WheelLegHipBuildDmConfig`逐项读取四髋表，构造MC-02 CAN1的ID/Master ID=LF1/RF2/RB3/LB4，P/V/T各12.5/45/54。函数不注册硬件，不设置总线速率；LF速率保留1000000，其余仍未知。限速、速度环增益、KT_OUT、超时、内部减速比及电机零位不进入运行控制，也不向电机写入。
- 四台配置固定RX_ONLY。Enable/SetRef/CaliEncoder/Disable均返回OUTPUT_INHIBITED；Stop只清本地状态，任务不生成命令或周期帧。收到外部已使能反馈也不能打开本地running，修改输入变量或查询副本不能解除限制。
- RX_ONLY仅表示应用层不发帧，不是物理CAN静默或电调失能证明，不能代替现场卸力。生产车型仍未开放轮腿，原启动路径不自动登记这四台；记录中的运行绑定、输出和实帧兼容验收标记均保持false。

截图来源摘要及数值见[此前归档](../MC02-0178-evidence/README.md)。本轮只更新记录的代码适配说明，没有改动任何截图读值和原图。用户要求任何后续电机参数修改须先告知，本轮没有连接电机、探针或DM工具。

## 已执行的针对性验证

1. 改动前原DM生产接口回归16/16通过，日志`baseline-dm.log`。
2. 新纯协议测试先只有公开声明，链接因缺失实现失败，记录于`red-protocol.log`；加入实现后固定字节用例通过，见`green-protocol.log`。
3. 初次集成编译发现测试帮助函数定义顺序错误，日志`integration-first.log`；移动定义后，旧16项加新4项共20/20通过，见`integration-fixed.log`。该错误只发生在主机测试编译，未产生或烧录板卡镜像。
4. 新用例通过生产CAN队列/DM公开接口核对：三套混合量程不串用、同一个5单位力矩目标得到0xBFF/0x8BD/0xFFF、各台反馈端点使用自己的P/V/T；非法配置在资源申请前拒绝，调用者配置不被修改且外部改值不影响实例。
5. 四台只接收实例反复接收“已使能”模拟反馈、调用所有发帧接口并运行任务，保持running/参考/命令序号为0，生产队列提交和HAL发帧均为0。所有反馈均由主机替身提供，不是电机实测。

## 完整软件检查

- `python3 tools/workflow/verify.py --fast --host --firmware --presets bench-debug --build-root build/dual-can/regression`返回0：Debug/Release各911/911通过；工具214项、跳过4项；TODO/文档检查通过；bench_safe/single ARM构建及固件身份/源码隔离检查通过，完整输出见`full-validation.log`。
- `python3 tools/wheel_leg/generate_motor_readback.py --check`通过。与基线比较，JSON仅一条代码适配说明变化，原始参数、null项、三个false标记和原图SHA256均保留。
- Cortex-M4/fpv4-sp-d16及Cortex-M7/fpv5-d16分别以ARM GCC编译`dm_protocol.c`和`hip_dm_config.c`，共4个对象均通过；没有HAL或RTOS头路径。
- H723的`dmmotor.c`复用原工程编译数据库中的真实板级HAL/RTOS参数并以`-Wall -Wextra -Werror`编译通过，与协议/适配对象可重定位链接后DMProtocol符号全部解析，见`arm-compile.log`。该对象不是可烧录固件；未证明F407的DM后端或整车轮腿启动已完成。
- bench_safe不选择DM控制或轮腿注册。没有为通过构建而把哨兵/轮腿的实物确认标记改成true，也没有构建冒充实物验收的运动固件。

原始日志在`build/dual-can/dm8009-range/`及本轮交付包。源码基线摘要、差异和新建额外副本的反向/正向恢复输出随交付提供；恢复不触及当前开发工作树或硬件。

## 下一次实物核对需要的资料

先补齐四台FW REV/可见子版本，以及RF/RB/LB实际CAN波特率；截图中921600仅为USB串口速率。当前KP_MAX/KD_MAX为空不阻碍KP=KD=0的直接力矩编解码，但不能据此开放MIT闭环。

后续只读上板须先确认接线、供电及目标固件，备份后才考虑专用接收固件；若电机失能时不主动发反馈，不为凑数据而使能。真实反馈ID、量程/方向/参考轴、Timeout零值和KT_OUT语义、机械零点/行程及安全力矩仍需各自验证，现阶段没有提出任何电机改前/改后值。

教学解释见[轮腿电机参数记录与协议量程](../../../学习笔记/轮腿电机参数记录与协议量程.md)，配置入口见[轮腿配置说明](../../../../application/config/wheel_leg_robot/README.md)。
