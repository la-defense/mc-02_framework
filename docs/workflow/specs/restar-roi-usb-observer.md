# ROI USB协议只读验证

关联MC02-0168。用户确认本轮仅完成与执行器隔离的协议验证。交付独立bench_safe固件，不接管原整车控制，不改变三轴控制器，不运行目标跟踪或自动发射。原整车基线保留在50946cfb；本任务撤回此前未完成的integrated_aim接管修改。

## 字节来源

上位机为[Ze-CHEN1/restar-25 ROI分支](https://github.com/Ze-CHEN1/restar-25/tree/ROI)，冻结提交e67c4d28ced2387d9db215ea675f19cf4fec67bd。协议依据io/gimbal/gimbal.hpp、gimbal.cpp及tools/crc.cpp；上位机源码保持不变。

下行29字节：SP头、mode、yaw／yaw_vel／yaw_acc／pitch／pitch_vel／pitch_acc六个float32和CRC16。角度rad、速度rad/s、加速度rad/s²；紧密排列、小端，CRC多项式反射形式0x8408、初值0xFFFF，无末尾异或，校验值低字节先传。上行43字节，含mode、wxyz四元数、yaw／yaw_vel／pitch／pitch_vel、弹速、累计计数和CRC。诊断版回传状态保持空闲，不向上位机宣告可执行瞄准。MC02-0169补充：先收到新鲜有效帧才发送状态，超过50ms停止回包；启动后无人打开串口时不主动提交IN发送。MC02-0185 暂时取消了 USBTransport 的发送超时和自动重建，观察器这条先收帧门控仍保留；等待完成的行为见[MC02-0185 记录](../tickets/MC02-0185-evidence/README.md)。实际串口验证使用先发送中立帧的专用工具，不用等待首份姿态才发送的上位机构造入口。

Windows克隆在D:/RoboMasterRelated/OpenSourseProject/restar-25-roi，WSL源码在/home/mc02/src/restar-25-roi。WSL构建目录/home/mc02/build/restar-25-roi-baseline位于源码树外。现成gimbal_test用于Linux伪终端协议核对；不带-f，不连接实体串口。standard_mpc已完成原样构建，但本任务不启动其相机或控制循环。

## 诊断行为

保留生产SP流解析器的分包、粘包、错位重同步、来源接收时间及USB连接检查。CRC正确帧进入只读观察器；mode仅记录0／1／2，不赋予其使能、跟踪或发射行为。非法模式、非有限数、超过诊断范围或原数据超过50ms均不刷新有效数据。坏CRC也不续期。

诊断范围：yaw绝对值不超过1000rad，pitch不超过π/2，角速度不超过100rad/s，角加速度不超过10000rad/s²。这些值用于发现错误字段和单位，不是机械限位或运动能力参数。数值不转换为电机目标。

接收时刻为首字节原接收时间，50ms边界仍有效；超过50ms或连接代号失效，sample清零，fresh变0。last_frame保留最近CRC正确帧的历史字段，接受／拒绝／CRC／超时／断链计数分别可查。拒绝新帧不会替上一次有效数据续期。

vision_protocol_observer是探针可读的112字节记录，magic为0x4F425331，版本1。更新前后维护奇偶序号，读取前后序号不一致或为奇数时本次结果无效；工具不自动重试。停止发送、等待至少50ms后记录不再周期改写，便于只读核对历史。

## 构建与交付

新增protocol-observer-rel预设，只允许bench_safe／single／usb／sp、禁热且无其他诊断组合。编译和链接检查排除云台、底盘、发射与电机驱动控制入口；生成ELF／BIN／HEX及只读回读工具。

软件验收覆盖字段、期限边界、uint32回绕、非有限数、范围、坏CRC、分包、重连、生产USB接收钩子、回读序号和固件源码隔离。未修改上位机的伪终端记录用于核对实际线上字段。首次软件交付不烧录、不启动执行器。后续MC02-0169已完成修正版的中立帧USB收发、只读探针核对及参数保留验证，见[板上证据](../tickets/MC02-0169-evidence/README.md)；仍不接入执行器。
