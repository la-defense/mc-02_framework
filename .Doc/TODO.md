# MC-02 待办清单

本文件是本仓库唯一维护任务状态的清单。每个未完成项应有稳定编号、类别、分诊状态和可观察的验收条件；审查报告、规格、票据、路线说明和学习资料只记录背景与证据，并链接到这里，不再维护第二份待办状态。

- **待完成**：不完成可能导致整车功能不完整
- **待优化**：对已有的功能进行性能提高/模块解耦/可维护性增强
- **待添加**：不紧急的/锦上添花的功能

**==标为黄色高亮的代表紧急程度高。==**

## 五线框架整理

[设计与依赖](../docs/workflow/specs/framework-layout.md) · [职责与合入](../docs/workflow/specs/branch-layout.md)

- [x] **FW-0001** [enhancement] 统一五条线的职责、编号与产品校验，验收见[五线记录](../docs/workflow/tickets/FW-0001-evidence/README.md)。
- [x] **FW-0002** [enhancement] 保留通用监测、双 SPI 隔离与启动标定，退出面板及手动标定入口。见[回归对照](../docs/workflow/tickets/FW-0002-evidence/README.md)。
- [x] **FW-0003** [enhancement] 隔离手写启动和外设生成。两线各两次干净恢复并核查历史与新 ELF，见[生成对照](../docs/workflow/tickets/FW-0003-evidence/README.md)。
- [x] **FW-0004** [enhancement] 把应用和车型并列，分开提供方与校验，按编译命令核实实际入口和配置。见[配置核查](../docs/workflow/tickets/FW-0004-evidence/README.md)。
- [x] **FW-0005** [enhancement] 隔离两种板型的公共编译和 MC-02 生成区，核对实际对象、依赖和四份新目录生成结果。见[验收记录](../docs/workflow/tickets/FW-0005-evidence/README.md)。
- [x] **FW-0006** [enhancement] 核对五份分支快照、测试名单与产品来源，拆分工具和测试入口，保留历史交付及可恢复原件。见[五线复核](../docs/workflow/tickets/FW-0006-evidence/README.md)。
- [x] **FW-0007** [enhancement] 统一五线的 Agent 开发指引，公共修复在主线提交，按实际影响同步，车型适配单独提交。见[分流核对](../docs/workflow/tickets/FW-0007-evidence/README.md)。
- [x] **FW-0008** [enhancement] 在五线首页提供[新手问答](../docs/学习笔记/00-第一次改配置与编译固件.md)，实测改参数、回退和台架预设，说明产品登记与软件验收。见[练习复查](../docs/workflow/tickets/FW-0008-evidence/README.md)。
- [x] **FW-0009** [bug] 修复 BMI088 读出标定值却未扣除的问题。重标定后保留姿态、清除旧残差，见[固定输入与恢复测试](../docs/workflow/tickets/FW-0009-evidence/README.md)。关联哨兵视觉 SV-0001。

## 板载 LCD 决定

2026-12-27：此前冻结阻碍框架迁移，允许移除板载 LCD 并处理相关依赖。取消运行中手动标定入口，不新增替代入口；保留开机标定、通用统计与共享硬件。原 LCD 专项不续跑，历史未验收部分不标为通过。以下为旧决定。

### 2026-11-22 的暂停范围（历史）

2026-11-22 用户决定：暂停所有板载 LCD 相关工作，仅在用户明确恢复后继续。范围包括驱动、绘图与刷新、页面与冻结、故障和标定界面、LCD 按键、字模、性能优化、LCD 专项测试及板上验收。该决定也适用于其他任务中的 LCD 部分、后续提出的 LCD 工作和自动续跑。

当时要求 LCD 专项保持未完成，原验收条件和历史记录保留。混合任务可推进与 LCD 无关且能独立交付的部分；若某项验收需要 LCD，等待恢复后再验收该部分。

## 哨兵近期软件交付

- [ ] **SV-0003** [enhancement] [ready-for-human] 现场核对视觉 A/B，已完成 [B 版裸板烧录和启动核对](../docs/workflow/tickets/SV-0003-evidence/README.md)。验收：按[上车手册](../docs/development/哨兵实车上车调试.md)确认隔离、授权和旧版备份，核对两版身份；同工况比较保持、跟踪、峰值、行程、限幅和独立录像，异常则停止并记录原因。
- [x] **SV-0002** [enhancement] 完成[视觉跟踪候选 B 与对照 A](../docs/workflow/tickets/SV-0002-evidence/README.md)的保持、跟踪、饱和、切源和停止测试，核对两套 ARM 镜像的身份和加载内容。实车另验。

- [x] **SV-0001** [enhancement] 合入 FW-0009 后完成[禁发射视觉对照 A](../docs/workflow/tickets/SV-0001-evidence/README.md)，分离轮速与末端角速度，验证编码器取整、空转、行程余量、失效停止和板内统计。

- [x] **MC02-0215** [enhancement] 离线核对[三轴定点纠偏与回正阻尼](../docs/workflow/tickets/MC02-0215-evidence/README.md)，区分位置死区、速度反馈、限幅与电调取整。复算旧记录并给出保持、跟踪分开验证的方案。未改固件或连接设备。
- [x] **MC02-0213** [enhancement] [烧录 MC02-0212 并核对启动](../docs/workflow/tickets/MC02-0213-evidence/README.md)。重插后写入一次，校验通过；复位后三次版本相同，遥控双下、零许可，动态跟随另测。
- [ ] **MC02-0214** [enhancement] [needs-info] [MC02-0212 专用只读工具已离线验证，两次待命均在首行停止](../docs/workflow/tickets/MC02-0214-evidence/README.md)，现场处置优先，未确认停机不再接入。验收：保留旧路径及告警，核对同版双下零输出，按 120 秒连续记录和同次 TX/RX 区分模式 2 请求、实际反馈和力矩，样本不足时说明缺项。
- [x] **MC02-0212** [enhancement] [综合视觉版模式 1、2 均只跟踪](../docs/workflow/tickets/MC02-0212-evidence/README.md)。两轴速度和加速度经三轴云台任务改变对应驱动参考。已构建无发射驱动的整车镜像，后由 MC02-0213 烧录。
- [x] **MC02-0211** [enhancement] [新增只收不发的 SP 滑模试算版](../docs/workflow/tickets/MC02-0211-evidence/README.md)，模式 2 的两轴速度和加速度参与虚拟轴计算，未编入执行器、未烧录；当时的 MC02-0207 综合版模式 2 仍请求发射。
- [x] **MC02-0210** [bug] [对照上位机日志中的请求、回传和角差](../docs/workflow/tickets/MC02-0210-evidence/README.md)，7,414 条非零请求全为模式 2，17:33:51～56 的下降请求与回传不同向；缺少同期板内记录，不能判断实际出力。
- [x] **MC02-0209** [enhancement] [哨兵只读采集先保存整块数据再判定](../docs/workflow/tickets/MC02-0209-evidence/README.md)，双下停发时可独立记录 SAFE 与 READY 变化，离线回放 12,309 行一致；未改变运动和发射许可。
- [x] **MC02-0208** [enhancement] [烧录 MC02-0207 并对照双下记录](../docs/workflow/tickets/MC02-0208-evidence/README.md)：6,011 行连续，已核对 VIS25-0208 安装矩阵；实车未收控制帧，运动验收仍见 MC02-0186。
- [x] **MC02-0207** [enhancement] [综合版只跟踪帧的速度、加速度接入滑模](../docs/workflow/tickets/MC02-0207-evidence/README.md)，上行按同帧姿态回传角度变化率和接管许可；构建通过，后由 MC02-0208 烧录，动态验收仍见 MC02-0186。
- [x] **MC02-0206** [enhancement] [只跟踪副本支持 120 秒窗口](../docs/workflow/tickets/MC02-0206-evidence/README.md)（VIS25-0206），空闲替身实跑 120.004 秒；没有合格的严格 SAFE 记录，未做闭环实测，跟随验收仍见 MC02-0186。
- [x] **MC02-0205** [bug] [区分双下软件卸力和全程 SAFE](../docs/workflow/tickets/MC02-0205-evidence/README.md)，回放 6,020 行通过卸力检查，本机偏置读回 −10°、0°（VIS25-0205）；未做运动实测，跟随验收仍见 MC02-0186。
- [x] **MC02-0204** [enhancement] [烧录 MC02-0203 并完成 DAPLink 双下待命记录](../docs/workflow/tickets/MC02-0204-evidence/README.md)，120.38 秒、6,020 行连续。未取得运动记录，视觉上偏和跟随验收仍见 MC02-0186。
- [x] **MC02-0203** [bug] [综合视觉跟踪禁用发射并防止切回误启动](../docs/workflow/tickets/MC02-0203-evidence/README.md)，底盘保留遥控档，跟踪副本与下位机解析器已离线核对，未烧录。
- [x] **MC02-0202** [enhancement] [烧录并复核阶梯目标修复版](../docs/workflow/tickets/MC02-0202-evidence/README.md)，双下待命因下垂中止，独立识别两次均无框，未发送控制指令。视觉跟随仍由 MC02-0186 跟踪。
- [x] **MC02-0201** [bug] 移动红板只读观察后，修复综合视觉版 pitch 阶梯目标引起的反向校正；主机对照和固件构建通过，随后由 MC02-0202 烧录，见[实测与重算](../docs/workflow/tickets/MC02-0201-evidence/README.md)。
- [x] **MC02-0200** [enhancement] 烧录并校验哨兵整车视觉版，双下待命 120 秒通过，核对 1,100 组姿态并单独观察红板 8 秒，未发控制帧；见[波形和离线对照](../docs/workflow/tickets/MC02-0200-evidence/README.md)。
- [x] **MC02-0199** [bug] 整车版双下卸力，左下右中仅遥控云台；两种预设离线通过九档与 81 种切档回归，整车视觉版随后由 MC02-0200 烧录。见[开关表与候选校验](../docs/workflow/tickets/MC02-0199-evidence/README.md)。
- [x] **MC02-0198** [enhancement] 仅检测副本对照 pitch −10°、yaw 0°：1,248 对同帧无差异，独立相机 763 张均有红框；未改默认配置，未发控制指令。见[现场图与录像核对](../docs/workflow/tickets/MC02-0198-evidence/README.md)。
- [x] **MC02-0197** [bug] 核对[联调日志和手动停稳记录](../docs/workflow/tickets/MC02-0197-evidence/README.md)，区分卸力下垂、下放提前回升与主机请求突变，给出[单轴建模方案](../docs/workflow/tickets/MC02-0197-evidence/model.md)。未改控制或固件，实车根因仍由 MC02-0186 跟踪。
- [x] **MC02-0196** [enhancement] 完成[本机相机与 COM14 只读记录、绘图开销对照](../docs/workflow/tickets/MC02-0196-evidence/README.md)。首包单列，现场有人扶动，两路时钟不一致，不作跟随验收。
- [x] **MC02-0195** [enhancement] 核对哨兵上位机 YAML 的 73 个字段及参考入口，按现象整理[只读参数表与记录要求](../docs/workflow/tickets/MC02-0195-evidence/README.md)。保留现场 −5° 作对照，未改运行配置。
- [x] **MC02-0194** [bug] 核对 PitchTest 启动日志：首两条回传相差 41.149°，后续跨度 0.211°；无有效视觉请求，不能判断 −5° 的跟踪效果。见[波形与交叉核对](../docs/workflow/tickets/MC02-0194-evidence/README.md)。
- [x] **MC02-0193** [bug] 修正实测 pitch 超过 +25° 时合法向下目标被拒绝的问题。离线核对上位机请求与阶梯目标，加入同周期记录、逐帧配对和停试尾段核验。主机回归、模拟内存回读和交叉编译通过，未烧录。见[对照与验证](../docs/workflow/tickets/MC02-0193-evidence/README.md)。
- [x] **MC02-0192** [bug] 核对 338 行 DAP 读数和本轮上位机日志：离线验证高位切源与连续释放，无法对齐两段记录；禁火未通过。见[三段波形和验证结果](../docs/workflow/tickets/MC02-0192-evidence/README.md)。
- [x] **MC02-0191** [bug] 核对同轮主机日志和 438 行只读数据，离线复现实测越界时未采用较低请求；禁火立即告警，记录器保留告警后读数，探针异常不重试。见[时序、仲裁与离线验证](../docs/workflow/tickets/MC02-0191-evidence/README.md)。
- [x] **MC02-0190** [bug] 核对本机 pitch 记录：120 秒采集因接收缓存出现 `mode=2` 于 34.513 秒停止，收帧前固定目标平均上偏 2.247°，视觉动态验收仍由 MC02-0186 跟踪。见[波形与时序](../docs/workflow/tickets/MC02-0190-evidence/README.md)。
- [x] **MC02-0189** [bug] 修正哨兵上位机配置副本的 IMU 安装矩阵，38 段峰谷变化全部同向，210 个姿态用例通过；未部署，实车往返仍由 MC02-0186 跟踪。见[离线验证](../docs/workflow/tickets/MC02-0189-evidence/README.md)。
- [x] **MC02-0188** [bug] 对照 X 轴回传后的 pitch 波形、启停事件和本机视觉姿态换算：速度与角度差分一致，仍有约 1.70 Hz 往返；动态段无同步力矩，根因和修复由 MC02-0186 跟踪。见[坐标与波形](../docs/workflow/tickets/MC02-0188-evidence/README.md)。
- [x] **MC02-0187** [bug] 哨兵上行 `pitch_vel` 改取 IMU X 轴，方向、单位和控制参数不变。两种姿态后端通过测试，烧录、校验和复位成功。USB 单独供电时 3 次失能检查均匹配新版，故障和输出参考均为零。闭环抖动另见 MC02-0186。详见[取轴验证](../docs/workflow/tickets/MC02-0187-evidence/README.md)。
- [ ] **MC02-0186** [bug] [needs-info] 哨兵 pitch 接入视觉后大幅往返或上偏，现场反馈已换[安装矩阵](../docs/workflow/tickets/MC02-0189-evidence/README.md)，[复测](../docs/workflow/tickets/MC02-0190-evidence/README.md)在接管前已有上偏，[同轮上位机日志](../docs/workflow/tickets/MC02-0191-evidence/README.md)显示高位未随请求降低；[新日志](../docs/workflow/tickets/MC02-0192-evidence/README.md)还出现范围内反向运动。[离线对照](../docs/workflow/tickets/MC02-0193-evidence/README.md)复现画面偏下而规划角偏高、阶梯目标引起反向参考。[现场补记](../docs/workflow/tickets/MC02-0186-evidence/README.md#2026-12-20-现场补记)：用户将上位机 `pitch_offset` 改为 −5° 后，异常抬头明显改善；[06:09 联调](../docs/workflow/tickets/MC02-0197-evidence/README.md)显示范围内双向越过，卸力才下垂。[MC02-0200](../docs/workflow/tickets/MC02-0200-evidence/README.md) 已核对双通道静态回读。[MC02-0201](../docs/workflow/tickets/MC02-0201-evidence/README.md) 验证了离散目标修复的计算结果。[MC02-0202](../docs/workflow/tickets/MC02-0202-evidence/README.md) 已烧录新版，待命时无视觉输入，独立识别未检出目标。[MC02-0203](../docs/workflow/tickets/MC02-0203-evidence/README.md) 核对了离线输出与许可。[MC02-0204](../docs/workflow/tickets/MC02-0204-evidence/README.md) 已烧录，双下仅通过待命检查，未取得严格 SAFE 记录。[MC02-0208](../docs/workflow/tickets/MC02-0208-evidence/README.md) 已核对新固件双下记录和本机安装矩阵，未采到视觉接管。仍缺实际运行的视觉配置与同次目标、来源、姿态及力矩。验收：用同次动作的控制来源、板内目标、姿态和力矩定位异常，修复后验证不再持续往返且失能卸力。见[旧日志](../docs/workflow/tickets/MC02-0186-evidence/README.md)和[波形对照](../docs/workflow/tickets/MC02-0188-evidence/README.md)。
- [ ] **MC02-0185** [enhancement] [ready-for-human] 哨兵视觉上行等待主机读取：暂时取消 `USBTransport` 的 100 ms 发送超时和 USB 自动重建。已烧录并校验复位，复位后 3 个失能只读样本匹配新 Build ID；无上位机读取时 `usb_phase=ready`、`usb_accepted=1`、`usb_timeouts=0`、`usb_restart_attempts=0`、`usb_exhausted=0`、`tx_buffer_held=1`，超过 105 s 仍保持 `vision_tx_count=1`。但复位后 Windows 没出现 ST VCP 端口，主机读取后的完成和 200 Hz 连续到达仍未验证。验收：重新枚举 USB 后打开 COM 读取，应见 `usb_completed` 增加且下一帧继续提交；真实 reset／disconnect／configured 与 host 回归已通过。见[证据](../docs/workflow/tickets/MC02-0185-evidence/README.md)。

- [ ] **MC02-0184** [enhancement] [ready-for-human] 哨兵综合视觉的 SP 状态上行改为 200 Hz 自动发送：视觉模块启动且 USB 配置后，每个 5 ms RobotTask 都调用 `VisionSend()`，不再等待上位机先发合法帧。已烧录并校验复位，复位后 3 个失能样本匹配新 Build ID；但无上位机读取时自动上行 4 次提交后出现 4 次超时、3 次重建并进入 USB exhausted，200 Hz 自动上行尚未现场确认。验收：`rx_count=0`、`has_valid_frame=0` 时仍提交 43 字节 CRC 正确状态帧；主机和 ARM 检查通过，视觉控制、50 ms 期限与失能规则不变；上位机读取并重新枚举 USB 后确认 `standard_mpc` 构造可收到首帧及 USB 超时计数。见[自动上行证据](../docs/workflow/tickets/MC02-0184-evidence/README.md)。

- [x] **MC02-0183** [enhancement] 离线核对哨兵 pitch 往复计时。确认旧轮询跨拍、板内短窗没有目标换向，列出两路收帧时间、记录容量和开销证据的缺口；未改固件或上车。见[第一阶段核查](../docs/workflow/tickets/MC02-0183-evidence/README.md)。

- [ ] **MC02-0182** [enhancement] [ready-for-human] 哨兵综合视觉的 pitch 输入已接入共享软件限位 −35°～+25°，视觉与手动走同一个 1.2 配平、3.6 总上限的控制器；旧视觉专用 −25°～+10° 限位已移除。已烧录并校验复位，复位后 3 个失能样本匹配新 Build ID，`vision_limits` 读回 −25°～+35°（SP/IMU 方向）。验收：物理抬头 +11°、低头 26° 可接管，边界端点允许、越界整帧拒绝并回手动，接管起点和旧帧不续期；主机与 ARM 检查通过，视觉闭环、端点和温升仍待现场。见[视觉限位接入证据](../docs/workflow/tickets/MC02-0182-evidence/README.md)。

- [ ] **MC02-0181** [enhancement] [ready-for-human] 哨兵 pitch 配平 1.2 已烧录，操作者反馈更跟手、未见明显抖动；下放停稳平均上偏减小，上抬一次偏低 3.85°。验收：同条件对比上抬、下放后的实际角与目标角，下放上偏减小，上抬无明显欠跟随或持续振荡，失能即卸力。见[两版实测](../docs/workflow/tickets/MC02-0181-evidence/comparison.md)。

- [ ] **MC02-0180** [bug] [ready-for-human] 哨兵综合版遥控 pitch 已能越过水平并反向下放；本轮实测仍有上偏，操作者反馈跟随不佳。验收：无视觉帧时由操作者确认低幅上抬可越过水平，反向可下放，失能即卸力。见[修复前后波形和失能记录](../docs/workflow/tickets/MC02-0180-evidence/README.md)。

- [x] **MC02-0178** [enhancement] 烧录 sentry 最新综合候选并核对失能启动。已匹配旧 Build ID、在本机归档旧 ELF/map 和有效参数备份；OpenOCD 一次写入、verify、reset 退出0，擦除止于0x0805FFFF且未触及参数区。复位后新 Build ID 与清单一致，三个只读样本为 SAFE、故障0、功能许可0、云台和发射参考0；未发视觉命令、未执行运动或带弹测试。证据见[烧录记录](../docs/workflow/tickets/MC02-0178-evidence/README.md)；MC02-0176 现场联动验收仍未完成。

- [x] **MC02-0177** [enhancement] 收敛本地和 GitHub 为 main、sentry、infantry-gimbal、infantry-chassis 四条长期分支。已将旧版本保存为32个远程归档标签；3个脏工作树28文件完成本机备份和额外副本恢复校验。main无活动车型，两步兵分支明确未配置并拒绝固件；sentry保留最新源码与带清单候选ELF/BIN。四分支fast通过，框架Debug/Release各944项通过，哨兵ARM和profile检查通过；未烧录或验收带弹。规则见[规格](../docs/workflow/specs/branch-layout.md)，记录见[证据](../docs/workflow/tickets/MC02-0177-evidence/README.md)与[迁移记录](../docs/workflow/tickets/MC02-0177-evidence/repository-migration.md)。

- [ ] **MC02-0176** [enhancement] [ready-for-human] 建立整车、三轴滑模、USB/SP 自瞄和发射机构的独立综合调试固件。验收：保持原九档与双下准备；新鲜合法 `mode=1/2` 只在云台运动档接管，1 启动摩擦轮、2 在双轮稳定后空仓拨弹，`mode=0`／断线回遥控；失能、反馈和来源过期撤销输出；主机、ARM、ELF 检查通过。上板先验禁火、失能与通信，再由现场人员分阶段确认无弹运动和空仓发射；正式带弹、热量及持续负载另待验收。本机候选版见[规格](../docs/workflow/specs/commissioning-integrated-vision.md)与[证据](../docs/workflow/tickets/MC02-0176-evidence/README.md)。

- [ ] **MC02-0171** [enhancement] [ready-for-human] 将整车调试的大 yaw 与 DM pitch 接入小 yaw 已用的边界层滑模。验收：三轴均采用同一滑模计算，大 yaw 保留世界系跟随与底盘反馈期限，pitch 保留机械限位、重力补偿、DM 力矩上限及失效归零；主机与 ARM 检查通过；现场由用户先失能核对方向，再低幅确认三轴保持、往返和停止，记录响应与抖动。软件实现及未完成的现场整定见[证据](../docs/workflow/tickets/MC02-0171-evidence/README.md)。

- [x] **MC02-0172** [enhancement] 常规烧录改为先在本机保存匹配的旧 ELF 和有效参数备份；旧固件、参数状态或擦除范围不明时仍按范围读取板上数据并校验。验收：上车手册、开发流程与学习笔记说明两条路径及恢复边界，文档与 TODO 检查通过；本次不操作硬件。见[证据](../docs/workflow/tickets/MC02-0172-evidence/README.md)。

- [ ] **MC02-0173** [bug] [ready-for-human] 定位并抑制整车滑模版 pitch 一使能就上下抖动。验收：取得与板上 Build ID 匹配的控制拍内目标、IMU 反馈、滑模项与最终力矩记录，区分参数、符号／时序及重力配平影响；每轮只改一个控制参数并通过主机及 ARM 检查，现场由用户在失能与机械安全条件下确认保持、低幅移动、停止且无大幅抖动。0.2 版 12 月 18 日复位后低幅点动取得新 2 ms 波形，用户确认轻微抖动或稍慢但可接受；pitch 长时保持、停止和端部仍待现场检查，见[证据](../docs/workflow/tickets/MC02-0173-evidence/README.md)。

- [ ] **MC02-0174** [enhancement] [ready-for-human] 测量当前 `restar-25-roi/standard_mpc` 自瞄链路的性能限制。验收：固定录像重复回放并绘制检测、跟踪、规划耗时及输入间隔；现场在禁火、失能条件下分别观察真正静止和速度受控的低速目标，并记录命令与 DAP 云台反馈，区分离线计算、相机识别与真实闭环限制。12 月 18 日只读相机 498 帧及 DAP 失能基线已绘图，但用户确认目标或相机当时移动。专用禁火云台视觉固件已烧录并通过失能下的 CDC 中立帧收发；静止与低速运动闭环尚未执行，按用户要求暂停，见[证据](../docs/workflow/tickets/MC02-0174-evidence/README.md)和[固件记录](../docs/workflow/tickets/MC02-0175-evidence/README.md)。

- [x] **MC02-0175** [enhancement] 建立独立、仅云台的禁火视觉联调固件。验收：保留现有整车人工调试入口不变；专用身份只编入云台、遥控、视觉与必要安全依赖，不编入底盘和发射动作；遥控显式使能后仅接受新鲜、有限幅的视觉目标，反馈或链路失效立即撤销并卸力；主机回归、ARM 构建、ELF 模块检查及现场失能预检通过后才可用于 MC02-0174 闭环采集。专用版一次烧录校验通过，COM14 中立帧 10 发、98 个 CRC 正确回包，探针确认云台命令和 pitch 力矩为零；使能后的真实闭环仍属 MC02-0174，见[证据](../docs/workflow/tickets/MC02-0175-evidence/README.md)。

- [x] **MC02-0169** [enhancement] 烧录隔离USB诊断版并完成中立帧收发与探针回读。验收：修复诊断版无人读串口时主动发送耗尽USB恢复的问题，ad10dbed烧录校验通过；COM14下发10份mode0帧，MCU接收增加10，PC收到100份CRC正确状态，超时清sample并保留历史。256KiB参数前后逐字节一致，最终全部失能、故障0，USB超时／恢复次数0，串口和探针均关闭；Debug／Release各939项及ARM／隔离检查通过。见[证据](../docs/workflow/tickets/MC02-0169-evidence/README.md)。

- [x] **MC02-0168** [enhancement] 制作ROI USB协议只读验证固件。验收：上位机e67c4d28源码不变，SP字段／CRC／单位可核对；50ms原接收期限、坏帧不续期、断链清有效数据和只读历史记录已实现。Debug／Release各939项、ARM和无执行器检查通过，附回读及固定mode0测试工具；独立外部referee_sim_app依赖仍使快速工具集合报1项导入错误。首次仅交付固件产物；后续烧录及板上USB／探针验证见MC02-0169。见[规格](../docs/workflow/specs/restar-roi-usb-observer.md)、[证据](../docs/workflow/tickets/MC02-0168-evidence/README.md)。

按[近期／中期路线](../docs/workflow/specs/sentinel-software-delivery.md)依赖推进本机软件切片，原任务的硬件条件仍保留；本段不复制各任务状态。

- [ ] **MC02-0144** [enhancement] [ready-for-agent] 建立独立受限上车调试配置的软件入口。验收：与 bench_safe 及 robot 区分构建身份，按确认模块选择依赖，默认失能、仅人工新鲜输入显式使能、发射关闭。缺少机械参数、输出限制或运动变化率时拒绝运动配置，主机故障及 ARM 构建验证通过。单板受限底盘已接入人工命令、轮组许可、CAN 撤销、报文限幅和平移与转动变化率限制。CMake 一次报告缺少的轮组供电和人工输入确认。观察配置可由本机预设构建并复核身份和执行器隔离。启动检查人工映射、变化率及输入期限与命令周期是否匹配，并检查已分配底盘轴在摇杆和键盘输入边界的速度换算。命令任务漏拍、超期或计时失败时，先撤销运行许可并清除旧底盘话题，再报告故障。哨兵底盘参数仍待确认，其他受限运动入口及现场验收继续按[交付路线](../docs/workflow/specs/sentinel-software-delivery.md)与[实施记录](../docs/workflow/tickets/MC02-0144.md)推进。构建入口与现场流程见 [MC02-0146](../docs/workflow/tickets/MC02-0146.md)。

- [ ] **MC02-0146** [enhancement] [ready-for-human] 提供受限底盘上车构建入口与现场起步手册。验收：本地预设可直接配置受限底盘固件，两项确认未填时一次列出缺项并拒绝配置；手册按关卡给出入口条件、判据、回退与证据去向，参数缺项逐项对齐配置字段；未确认参数的固件不进入 CI 清单。本机验证通过，现场关卡由用户执行后补证据。详见[实施记录](../docs/workflow/tickets/MC02-0146.md)与[上车调试手册](../docs/development/哨兵实车上车调试.md)。 2026-11-28 首次实车 G1：整片与参数区已备份并校验，观察固件烧录 verify 通过，加热与三路受控电源确认关闭，60 秒无复位；遥控项未测，旧固件身份未知，板上遗留 RESET_LOCKOUT 需冷上电清除。同日回填实测几何（前后 314.32 mm、左右 349.65 mm、辊子外缘直径 152.2 mm、减速比 19）、保守限值、人工映射与任务时序，集中到 `sentinel_chassis_config.c`；推车实测四轮滚动方向并填入，主机回归要求方向清零时拒绝、实测方向下准备成功且轮速符号与推车一致。现场确认三路受控电源空置，声明为 `OFF`。首次架空运动未完成：CAN 命令帧在电调上电前发出会被判无应答并锁存故障，已加"本组收到反馈才发命令帧"的门控并补宿主回归；之后修掉非 POR 复位后 UART5 接收 DMA 仍忙导致 REMOTE 注册失败（MC02-0149）和电机派发在 1 ms 刻度边界被判超预算的重启循环（MC02-0150）。真 POR 后完成摇杆符号与使能验证（`safety_state=READY`、`fault_flags=0`）。四轮编号第二次更正为左前 3、右前 2、右后 1、左后 4；按新编号重做手转方向并重建驱动向量后，前进、左移、自转三个动作在架空条件下全部正确（MC02-0151）。剩余：起步、转速与停车偏慢（MC02-0152），以及落地低速运动验证。现场记录见[验证记录](../docs/workflow/tickets/MC02-0146-evidence/README.md#2026-11-27-首次实车-g1)。

- [ ] **MC02-0147** [enhancement] [ready-for-human] 提供只读电机识别入口，补上没有 CAN 分析仪时的 G2 手段。验收：在受限调试配置下登记 DJI 电机反馈但永不使能输出，也不取得运动许可；可导出每台电机的总线、设备编号、型号、反馈周期与安装方向符号；主机回归覆盖未登记、反馈中断与导出失败，隔离 ARM 构建通过。现场首次识别与方向核对仍需人工配合。 第一步已实现 bench_safe 只读识别固件 `identdiag-debug` 与只读档案 `--motor-ident`：六台已知电机按 CAN1 编号 4／1／2／3、5 和 CAN2 编号 6 登记，角色为未声明机构，运行期通过轮廓检查确认不含控制入口。2026-11-27 上板读取到记录，六台 `enabled=0`，但没有收到任何反馈帧，FDCAN 两条总线空闲无错误、接收计数为 0；现场确认 CAN 线尚未接好。2026-11-28 两次接线后 CAN1 与 CAN2 全部上线，六台电机都有反馈；连续采样按速度符号测出四轮方向并回填 `sentinel_config.c`，两条 yaw 轴手转主导段也均为正向、与配置一致。虚拟串口能枚举但固件侧发送被拒，待重新插拔 USB 复查。pitch 型号与车型配置不一致，留给 MC02-0148。见[实施记录](../docs/workflow/tickets/MC02-0147.md)。

- [ ] **MC02-0148** [enhancement] [needs-triage] 接入达妙 4310 的只读反馈，补齐 pitch 方向测量。验收：在不使能、不下发力矩的前提下登记 DM4310 并导出角度与速度，复用现有 DM 协议的接收路径；主机回归覆盖未登记与反馈中断，隔离 ARM 构建通过；现有 DM 扭矩路径保持原行为。pitch 当前在车型配置里写成 GM6020，与实物不一致，需同次修正。

- [x] **MC02-0149** [bug] 非 POR 复位后 UART5 接收 DMA 仍处于 BUSY，REMOTE 注册失败并让受限底盘启动失败。插桩证据：`g_rc_init_trace[0]=5`、`g_usart_trace[4]=5`，进入注册时 `huart5.RxState=0x20`、`hdmarx->State=1`，失败时 DMA 句柄为 BUSY，队列需求 144 字节、`idx=2`。已完成：`USARTStartRx` 首次失败时先 `HAL_UART_AbortReceive` 再重试一次，停止或重试失败才返回；新增主机用例 `production_uart_start_retry` 覆盖"首次启动失败、停止后重试成功"，并更新仲裁与回滚用例的计数。插桩构建上连续 5 次 halt 触发的看门狗复位，每轮都读回注册成功与重试标记，两个注册指针非空；`--host`、`--firmware` 通过。证据见[G3 插桩定位](../docs/workflow/tickets/MC02-0146-evidence/README.md#插桩定位uart5-接收-dma-仍是-busy)。

- [x] **MC02-0150** [bug] 受限底盘启动后不久，电机派发任务报 `WORK_DEADLINE`，任务监控关断输出并由看门狗复位；多次复位把 `RESET_LOCKOUT` 额度耗光。采样证据：第一个故障任务是 `MOTOR`、原因 `WORK_DEADLINE`、监控期限 5 ms、第一次有效进度在启动后 507 ms、begin/complete 为 31/30；之后每次启动在 begin 计到 31 或 51 时重复，`attempts` 从 3 涨到 13。机制：派发周期、预算和 RTOS 刻度都是 1 ms，开始检查在唤醒落到下一刻度时就判超预算，属于刻度边界抖动而非持续超载。已完成：受限底盘的通信派发周期改为 2 ms，电机计算和发送同步改为 2 ms，硬期限保留；同一固件连续运行 116 秒无故障，`reset run` 后电调已上电的新启动段跑满 129 秒无 `MOTOR` 违约。`--fast`、`--host`、`--firmware` 通过。证据见[核心任务违约定位](../docs/workflow/tickets/MC02-0146-evidence/README.md#核心任务违约定位motor-的执行预算)。

- [x] **MC02-0151** 已完成：四轮编号第二次更正为左前 3、右前 2、右后 1、左后 4；按新编号重做手转方向，左后结合动作复测改为 `NORMAL`；驱动向量按物理前进统一为输出正方向重建，主机符号断言同步。架空复测前进、左移、自转三个动作全部正确，证据见[编号第二次更正与方向/几何重建](../docs/workflow/tickets/MC02-0146-evidence/README.md#编号第二次更正与方向几何重建2026-11-28-晚)。

- [ ] **MC02-0152** [bug] [needs-triage] 受限底盘首次架空运动时，起步反应、稳态转速和松手后的停车都偏慢；从摇杆回中到四轮低于 20 deg/s 约 2～3 秒，前约 1.5 秒速度仍接近命令值。可能原因包括人工命令变化率限制、底盘/电机周期、速度环增益，以及停止发帧后电调按失效保护滑行。已完成第一轮实测（2026-11-28）：电机转速上限 1000 deg/s 让目标只有指令的约 1/6，提到 6000 后目标到 5.5 rad/s；随后输出限幅 4000 成为制动瓶颈，停车 5～9 秒，提到 8000 后饱和消失、停车降到 1～2 秒。上升时间仍约 1 秒，主要受变化率 0.5 m/s² 限制。验收：决定是否提高变化率或转速上限并复测，横移、自转与落地负载下同样记录上升和停车时延，停车目标按实测重新约定；证据见[MC02-0152 记录](../docs/workflow/tickets/MC02-0152-evidence/README.md)。

- [ ] **MC02-0153** [enhancement] [needs-triage] 建立底盘功率观测与限幅，并在 100 W 规则下把速度与变化率抬到实测允许值。规则依据：2027 高校联盟赛 3V3 手册第 20～21 页，哨兵底盘功率上限 100 W；24 V 下约 4.17 A，按 90 W 留余量。已完成：功率观测/限幅（四轮电流绝对值求和、ADC 母线电压回退、30 ms 平滑、最小缩放 0.2）与 100 ms 平均功率只读诊断；架空复测在变化率 1.5 m/s²、转速上限 10000 deg/s 时，满摇杆稳态约 8500 deg/s、100 ms 平均峰值 85.9 W、100% 阶跃 0→90% 约 0.58 秒、回中停止约 0.5 秒。质量模型：实测整车 14.3 kg，新增质量/阻力模型参数与功率、加速度上限函数及主机回归，阻力系数和效率仍是占位值，未接入控制。验收：落地后用裁判数据或外部功率计复核 10 Hz 平均功率，辨识滚动阻力/风阻/效率，质量增加后重测；落地条件复测停止距离；此前不宣称比赛功率合规。证据见[MC02-0153 记录](../docs/workflow/tickets/MC02-0153-evidence/README.md)。

- [ ] **MC02-0154** [bug] [ready-for-human] 修复受限云台使能后 DM pitch 周期帧被小 yaw 持续挤占的问题，并在 DM 反馈过期时改发零力矩。验收：共用 CAN2 的小 yaw 与 DM 在各自 2 ms 周期均得到发送机会，第二帧仍受任务预算检查；主机回归、固件构建和上板身份核对通过，现场确认遥控上下均能控制 pitch 且失能停止。主机 Debug／Release 各 898/898，受限云台构建、烧录 verify、参数区逐字节保留及运行态身份核对通过；现场使能后 DM 反馈恢复，但 pitch 剧烈抖动，已失能，方向问题由 MC02-0155 继续处理。记录见[定位与验证](../docs/workflow/tickets/MC02-0154-evidence/README.md)，关联 MC02-0058。

- [ ] **MC02-0155** [bug] [ready-for-human] 修正受限云台 pitch 力矩方向并复测稳定性。验收：手推确认物理抬头与 DM 正位置同向，正负位置误差分别产生抬头／低头力矩；反馈过期仍清零；恢复原提交的 2.0 力矩上限，在软件范围内从静止使能，现场上下点动无剧烈抖动、方向正确且失能停止。手推相关性 0.9997，方向断言先失败后通过，Debug／Release 各 898/898、快速检查、受限固件构建及烧录 verify 通过。现场静止可保持，但向下点动持续抖动，已失能；增加受限配置内的循环记录定位控制撤销及饱和过程，尚未通过动作验收。记录见[现场方向诊断](../docs/workflow/tickets/MC02-0154-evidence/README.md#使能瞬间抖动与手推方向诊断mc02-0155)。

- [ ] **MC02-0156** [bug] [ready-for-human] 云台拨上失能后 DM 电机仍有保持力矩。验收：启动未使能及人工失能显式发 DM 退出命令，撤销待发非零力矩，重复请求不取消退出；主机回归及板上发送结果通过，现场确认电机卸力，再恢复运动调试。DM＋CAN Debug／Release 各 901/901。提交 `6c4ddb12` 的隔离产物现已烧录，verify、完整参数区保留、板上身份匹配与启动检查通过；当前遥控失能、SAFE、无故障。此前旧版本的静态往返未通过；新版静态复测仍红灯、无保持；506 个样本中使能请求出现，但始终 SAFE，DM 使能尝试零，云台反馈许可无效，未进入驱动使能路径。当前已拨上、无故障；进一步只读确认CAN1/2均隔离、yaw停更。独立工作树首次原因记录已提交为 `e391b970`，host Debug/Release各901项通过。诊断版已烧录并verify、完整参数区比对通过；重插后首次记录确认两条CAN均因发送槽关联失败隔离、BusOff计数零。已修正硬件完成/取消先于回调时的旧槽收尾，新增回归先失败后通过；最终host Debug/Release各902项和快速检查通过；修复提交 `1d7e685b` 已烧录校验、参数完整保留。运行超过145秒CAN未再隔离，yaw反馈持续、云台反馈许可恢复；现场已确认绿灯保持、红灯正常卸力，静态往返恢复；摇杆仍不响应，重启后又停在SAFE；只读确认CAN和yaw反馈正常，但姿态话题有效区间频繁变化。已将受限云台业务移至1ms通信拍点，调度回归先失败后通过，host Debug/Release各903项通过，待上板验证连续许可与摇杆响应。记录见[烧录与静态复测](../docs/workflow/tickets/MC02-0154-evidence/README.md#反馈确认版烧录与静态复测)。

- [ ] **MC02-0167** [bug] [ready-for-human] 修复整车模式退出并提升底盘响应。验收：保留2ms及反馈保护，持续移动时不因历史多圈标志卡死，跟随、小陀螺和发射联动长期复测通过。指令缓存、180°/s手动自转、4m/s²平移加速度、6rad/s²角加速度和150W调试功率已上板；第二修正版以有界单圈角驱动小yaw滑模、清反馈间断历史并补齐旧开环电流撤销依据。Debug／Release各937项及ARM／隔离检查通过，5ba74ea2已烧录、参数完整保留；用户下班暂停实测，最后双下全失能无故障，新版运动验收留下一轮。见[证据](../docs/workflow/tickets/MC02-0167-evidence/README.md)。
- [ ] **MC02-0166** [enhancement] [ready-for-human] 整合底盘、云台与发射。验收：按九组合遥控矩阵运行，完成落地整车稳定性与持续负载检查。软件及产物交付完成，MC02-0167已修复现场模式退出，架空空仓的手动底盘、跟随、云台、小陀螺和右上叠加发射复测正常；小yaw反馈已恢复。仍待落地小陀螺真实世界稳定性、坐标方向、实际转速及持续功率／温升等整车验收，不把架空轮速补偿当作落地稳定性结论。见[规格](../docs/workflow/specs/integrated-vehicle-remote.md)、[整合证据](../docs/workflow/tickets/MC02-0166-evidence/README.md)与[本轮修复证据](../docs/workflow/tickets/MC02-0167-evidence/README.md)。
- [x] **MC02-0165** [enhancement] 空仓发射联动与摩擦轮辅助减速。验收：右手势控制6000rpm双轮，转速稳定且拨轮回中后接受±6rad/s拨弹、上限12000；正常关轮立即停拨弹并在4秒内停稳，总失能或故障立即撤销驱动且不自启。联动版已烧录，用户确认拨弹正常、回中立即停止、轮速稳定；三次制动退出3.252／3.222／3.299秒、无超时无故障，结束双上失能。仅空仓验收，带弹和8000rpm未测试；见[规格](../docs/workflow/specs/shooter-empty-commissioning.md)与[证据](../docs/workflow/tickets/MC02-0165-evidence/README.md)。
- [x] **MC02-0164** [enhancement] 反转拨弹拨轮并将摩擦轮改为右开关手势启停。验收：拨弹保留6rad/s、12000及速度闭环、输入反向；摩擦轮仅CAN2 ID8/4直驱，右中上中切换当前固定档位的等幅反向双轮，左总失能、右下、失联和许可失效均停且恢复不自启；两组帧每拍均有带期限检查的发送机会。手势版600rpm现场确认双轮方向及关闭正常、右轮恢复；用户给定4000／6000／8000三档，4000直接启动已现场确认平稳、正常关闭；按用户要求无启动斜坡，第二档6000采样约5983／5993rpm、正常关闭归零且无故障，用户确认启动平稳、声音接近、正常关闭；8000未试转；见[规格](../docs/workflow/specs/friction-wheel-commissioning.md)和[证据](../docs/workflow/tickets/MC02-0164-evidence/README.md)。
- [ ] **MC02-0162** [enhancement] [ready-for-human] 提高底盘大yaw跟随响应、反转左摇杆yaw方向并将小yaw改为边界层滑模控制。验收：保持原反馈与停止保护，滑模输入输出有单位、变化率与幅值限制，主机及ARM检查通过，现场低幅移动不剧抖；参考用户给出的两套开源并保留出处。低幅静态／左右移动已由用户确认平稳、方向正确、无自动失能，跟随提速落地效果与长时间／端部仍待复测；见[证据](../docs/workflow/tickets/MC02-0162-evidence/README.md)。
- [ ] **MC02-0163** [enhancement] [ready-for-human] 按CAN2 ID8／4摩擦轮、ID7 M3508拨弹盘准备空仓方向测试。验收：拨弹比例19、暂按8槽，自动方向未确认；独立测试版拨轮正反低速、回中停、开关离开使能立即停、失联停，摩擦轮无输出，用户确认后才填自动方向。已确认B侧协议负转为送料，回填REVERSE并保持摩擦轮方向未确认；最终按用户要求速度闭环上限6rad/s、原始输出上限12000，已烧录并失能回读；3rad/s前版空仓采样无故障，最终上限运动与带载能力待验，见[证据](../docs/workflow/tickets/MC02-0163-evidence/README.md)。
- [ ] **MC02-0161** [bug] [ready-for-human] 整车固件双下使能后失能并出现粉色恢复锁定。验收：记录首次故障的任务／时限或CPU异常，修正直接原因，水平静态使能可保持，限位范围内不再使能即停；保留失联、急停、真实超期与原始反馈期限，范围外最低点先失能扶回；用匹配固件和现场采样验证。已定位旧Debug使能任务2608μs超2ms，采用O2且保持原期限，新版低幅使能实测峰值1382μs、用户确认无自动失能；更广运动仍随整车复测。证据见[使能故障](../docs/workflow/tickets/MC02-0161-evidence/README.md)。
- [ ] **MC02-0160** [enhancement] [ready-for-human] 合并底盘与三轴云台受限整车固件。验收：统一遥控来源／使能／许可，右摇杆本体平移、左摇杆云台、底盘跟随大yaw；发射保持关闭，保留故障停止和新鲜度检查；生成可校验整车产物并完成主机与ARM检查，下次现场验收整体运动。软件与证据见[MC02-0160](../docs/workflow/tickets/MC02-0160-evidence/README.md)。
- [ ] **MC02-0159** [bug] [ready-for-human] 小yaw运动时残余抖动。用户2026-12-02恢复排查并要求更换算法，转MC02-0162处理，仍需排除线束牵扯。验收：用户要求恢复排查后，确认线束余量并区分机械干涉与闭环问题，右端运动复测平稳。
- [ ] **MC02-0158** [enhancement] [ready-for-human] 提高双yaw及pitch移动速度并处理移动抖动和卡顿。验收：yaw命令速度至少翻倍且大yaw追中匹配，小yaw跨圈参考连续且保留端点余量（右端残余抖动按用户要求转MC02-0159暂缓），pitch上下更快连贯，软件限位−35°至+25°，失能及故障停止保持有效；完成主机／固件检查和用户现场复测。提速及同毫秒力矩修正已实现，下放现场效果待下次核验，见[证据](../docs/workflow/tickets/MC02-0158-evidence/README.md)。
- [x] **MC02-0157** [bug] 修复云台扰动连续失能并增强pitch及大yaw保持。验收：已在受控失能及使能扰动中无姿态失效、无红绿快闪或保持力丢失；用户确认pitch抬住无明显抖动、大yaw抖动明显改善且保持力足够、失能正常卸力。新鲜方向拒绝继续预测，四元数联合方差避免旋转分量误停，真实缺样／数值／方差故障仍撤销；pitch命令上限3.6、速度上限1.0rad/s，大yaw修正参考系和PID单位并去角度微分。665f296c已烧录verify，参数完整保留，核心host Debug／Release各902/902；最终SAFE、无故障、DM关闭、累计无效0，探针已释放。见[执行记录](../docs/workflow/tickets/MC02-0157-evidence/README.md)。

## 2026-11-15：WSL 会话僵死与验证入口超时

- [x] **MC02-0145** [bug] 给本地验证入口的 WSL 调用加会话探测与超时，避免整批挂死。
  验收完成：查清 11-15 20:00 起的六条 `wsl.exe` 停在会话建立阶段，虚拟机负载 0.02、内存 539 MB／7943 MB、swap 未使用，构建目录最新文件停在 19:58，那批命令一条都没有执行；用 `wsl --system -u root` 在同一个内核里看到八个 `Relay` 卡在 `unix_stream_read` 等待 `/run/WSL/<N>_interop`，Windows 侧对应的 `wslhost` 进程存在但不推进。`tools/workflow/verify.py` 增加转发前的 `/bin/true` 会话探测（60 秒）、`--command-timeout`（默认 1800 秒）和 `--wsl-timeout`（默认 7200 秒），超时都给出可执行的下一步；`tests/tools/test_verify.py` 用注入的 runner 覆盖探测与超时两个分支。
  验证：`test_verify.py` 12 项通过；工具回归 187 项通过（1 项跳过）；`python tools/workflow/verify.py --fast` 端到端通过，探测和转交正常，用时 25.0 秒，退出码 0；TODO 与文档链接检查通过。证据摘要见 [MC02-0145 记录](../docs/workflow/tickets/MC02-0145-evidence/README.md)。
  局限：僵死时进不去发行版，guest 内只能靠系统发行版旁路观察；探测只覆盖 `verify.py` 这一条入口，直接敲 `wsl.exe` 仍会无限等待；`subprocess` 超时只终止 Windows 侧进程，虚拟机里的命令可能还在跑。
  教学资料：[第21篇](../docs/学习笔记/21-从TODO到可重复验证的工程闭环.md#验证入口怎样避免一起挂死mc02-0145)。

## 2026-11-14：分支成果选择性整合

- [ ] **MC02-0142** [bug] [needs-triage] 修复 FreeRTOS 运行时统计计时源的 DWT 回绕处理。验收：任务切换时间差不受 `DWT->CYCCNT` 约 8.94 秒回绕影响；主机测试覆盖跨回绕增量和计时源异常，目标验证确认统计连续。范围只限 FreeRTOS 运行时统计，不扩展通用时基接口或其他暂缓主题。
- [x] **MC02-0139** [enhancement] 建立文档链接和 TODO 条目的自动检查。验收：检查器校验相对链接、稳定编号、未完成项状态及验收条件，并报告可处理的提醒；独立仓库和厂商资料有说明清单；历史文件删除后其报告不再伪装为有效链接。整合后链接检查及工具回归通过；历史清单引用已删除文件改成说明文字。
- [x] **MC02-0140** [enhancement] 提供可复用的本地验证入口与固件预设清单。验收：统一脚本按阶段运行 TODO、文档、工具、主机、固件和归档检查；Windows 可转交 WSL；清单核对 CMake 中纳入 CI 的十种配置；测试覆盖参数、命令和阶段选择。整合后 WSL 快速检查、Debug／Release 主机回归及所选 ARM 配置通过。
- [ ] **MC02-0141** [enhancement] [ready-for-human] 收敛 CI 重复构建并启用可选编译缓存。验收：同一分支新提交会取消过期运行，缓存配置不改变编译结果，GitHub Actions 在本次推送的提交上完成 TODO、链接、工具、主机和固件检查，并成功发布构建产物。详见[工作流票据](../docs/workflow/tickets/WORKFLOW-20261028.md)。
- [ ] **MC02-0001** [enhancement] [ready-for-human] 为 BSP I²C 增加 10 位地址支持。验收：以地址宽度显式区分 7／10 位地址，校验地址范围及 HAL 句柄模式；主机回归覆盖送入 HAL 的地址编码、重叠数值、越界、重复登记和 7 位兼容；ARM 固件构建通过。板上 10 位从机波形与 ACK 尚未验证，首次接入实物设备时补验。详见[任务记录](../docs/workflow/tickets/MC02-0001.md)。
- [ ] **MC02-0143** [enhancement] [needs-triage] 补齐 CAN 分片／对时和哨兵配置的中文说明。验收：按 student-code-comments 为 can_topic_wire.c、can_time_sync.c 的复杂编解码与状态处理逐句说明，为 sentinel_config.c 的长参数表逐项解释对象、用途、单位及未确认状态；保持非注释代码一致并更新对应教学文章。

## 2026-11-08：可移植性能模板

- 调研文档：[MC-02 可移植性能模板调研](../docs/workflow/specs/performance-portability-research.md)

以下 8 项来自该文档，已于 2026-11-08 审核通过，依赖满足后启动。原始测量来自 2026-11-06 的旧固件状态，不作为当前性能基线；MC02-0130 先按匹配 Build ID 复测。MC02-0129 已被文档审查任务占用，故从 0130 开始编号。

- [ ] **MC02-0130** [enhancement] [ready-for-agent] 性能基线与可移植内存区域描述。验收：按匹配 Build ID 的 `bench_safe` Debug/RelWithDebInfo 固件复测 Flash/RAM 分区、链接预留、任务栈、任务周期与抖动；先核对 STM32H723 实际内存区、总线和 DMA 可达性，再提出各段放置方案。平台/板级描述内存区域能力，生成配置头，保留板级 linker 为布局单一来源，并用链接符号核对；经约束检查后再迁移段，加入预算与 CI 报告。现有测试和 ARM 构建通过，控制行为不变。依赖 MC02-0087。CAN 软件接收索引已迁入既有 RAM_D2 工作区，保留 LCD 和裁判 UI 的隔离单板 Debug 链接通过，主 RAM 留 1040 B。见[链接记录](../docs/workflow/tickets/MC02-0130-evidence/README.md)与[调研文档第 4 节](../docs/workflow/specs/performance-portability-research.md)。 LCD 专项刷新与性能测量无限期暂停。
- [ ] **MC02-0131** [enhancement] [ready-for-agent] 启用 I-Cache 并测量收益。验收：启动阶段使能 I-Cache；在相同构建标识和负载下对比开/关时的函数耗时及任务指标；DMA 数据路径保持一致；记录 ITCM 候选函数但不迁移。先通过主机测试和 ARM 构建，再按裸板只读流程测量。依赖 MC02-0130。详见[调研文档第 5 节](../docs/workflow/specs/performance-portability-research.md)。
- [ ] **MC02-0132** [enhancement] [ready-for-agent] D-Cache、MPU 与 DMA 缓冲审计。验收：按确认的芯片内存图和外设访问能力建立静态 MPU 区域表；逐个核对固定及调用者 DMA 缓冲的可达性、对齐、Cache API 或 bounce buffer 生命周期。裸板压力覆盖只包含实际接入的设备；检查 CRC、丢帧、复位和任务耗时。D-Cache 默认关闭，仅在配置允许且主机、构建和裸板验证通过后开启。依赖 MC02-0131。详见[调研文档第 5 节](../docs/workflow/specs/performance-portability-research.md)。
- [ ] **MC02-0133** [enhancement] [ready-for-agent] 验收已配置任务周期与超时行为。验收：复用 MC02-0055／0088 提供的固定周期、任务唤醒和超期处理接口，不新增重复调度接口；按车型配置测量实际周期、抖动、执行耗时及超期计数，核对跳拍与 TaskMonitor 行为。周期值来自已确认的车型配置，不在本项另设通用频率。依赖 MC02-0055／0088／0130。详见[调研文档第 6 节](../docs/workflow/specs/performance-portability-research.md)。
- [ ] **MC02-0134** [enhancement] [ready-for-agent] 任务静态分配与堆使用审计。验收：按每个固件实际启用的任务和注册容量，逐项核对栈/TCB 分配、回调容量和失败处理；只迁移已实现且启用的模块，不为 XM／DM 占位驱动创建任务或固定池。明确 FreeRTOS 与 newlib 的堆所有权、锁保护和禁用条件；栈水位、容量边界、主机回归及 ARM 构建通过。依赖 MC02-0133。详见[调研文档第 6 节](../docs/workflow/specs/performance-portability-research.md)。
- [ ] **MC02-0135** [enhancement] [ready-for-agent] 测量后优化浮点热路径并评估 opt-in LTO。验收：先以实际配置和测量确定热点，再选择可迁移的浮点路径；与 double 参考对照最大绝对/相对误差并记录阈值。F407 仅按其硬件能力选择浮点类型；增加 opt-in LTO 预设并记录 Flash/RAM、耗时、调试与崩溃解析影响，默认优化等级保持 `-O2`。依赖 MC02-0131／0133。详见[调研文档第 7 节](../docs/workflow/specs/performance-portability-research.md)。
- [ ] **MC02-0136** [enhancement] [ready-for-agent] F407 C 型平台描述与 compile-only 验证。验收：新增 `stm32f407/rm-c` 平台/板级描述并声明 CPU/FPU/Cache/SRAM/CCM 与编译参数；先完成所选业务的 compile-only 检查，不连接 H723 HAL。只有模拟器存在匹配的 MCU／外设模型时才做启动冒烟，并明确模拟器不能证明实时性能。依赖 MC02-0130／0134。详见[调研文档第 3、9 节](../docs/workflow/specs/performance-portability-research.md)。
- [ ] **MC02-0137** [enhancement] [ready-for-agent] `bsp/param` 受限 C++17 试点。验收：限定 C++17 子集，以 RAII 封装参数事务并保留 C API；容器、异常、RTTI、动态分配及全局构造策略均经用户确认后再选型。使用当前完整主机回归与新增 C++ 行为用例；Flash/RAM/任务耗时变化满足实施前确定的预算。依赖 MC02-0134／0135。详见[调研文档第 8 节](../docs/workflow/specs/performance-portability-research.md)。

## 2026-11-06：文档写作审查规则

- [x] **MC02-0129** [enhancement] 把文档写作审查定为常驻规则并接入技能路由。验收：`AGENTS.md` 要求任何新增或修改文档的工作在交付前调用写作技能；`docs/agents/skills.md` 给出按文体选择技能的对照表与审查边界；第27篇说明规则来源、覆盖范围与「只改表达不改事实」的边界。
  验证：本次新增的中文段落按规则执行 `humanizer-zh` 审查，删去一处无信息铺垫；`tools/workflow/check_todo.py` 通过，改动文件的相对链接逐个核对存在；只改文档，未触及源码、构建配置和 `skills-lock.json`。说明见[第27篇](../docs/学习笔记/27-技能按需加载与路由.md#文档交付前的写作审查)。

## 2026-11-05：技能路由接线

- [x] **MC02-0127** [enhancement] 把技能路由收成单一入口，并接通四个流程技能。验收：`AGENTS.md` 的「本地适配规则」改为分别链接路由与适配文档；新建 `docs/agents/skills.md` 作为唯一路由表；`issue-tracker.md` 与 `skill-overrides.md` 不再重复任务清单；`wayfinder`／`to-spec`／`to-tickets`／`triage` 可由模型目录触发；`research` 与 `diagnosing-bugs` 写明触发条件；同步技能说明与学习笔记索引。
  验证：会话技能目录在删除 `disable-model-invocation` 后立即出现这四个技能，扫描与解析正常；`tools/workflow/check_todo.py` 通过；改动文件内的相对链接逐个核对存在；差异只涉及文档和四个 `SKILL.md` 的文件头，未改源码或构建配置。未运行固件编译与主机回归，因为不涉及代码。`skills-lock.json` 保持上游哈希不变，与本地改写不匹配属于预期。说明见[第27篇](../docs/学习笔记/27-技能按需加载与路由.md)。

## 2026-11-04：WSL 主机测试整机卡死

- [x] **MC02-0126** [bug] 排查并修复 WSL 主机测试长时间不返回，补齐两个缺失超时的用例。
  验收完成：确认 18:00 起五条 `ctest -R production_*` 卡住源于 WSL 虚拟机整体僵死——guest 在 10 秒内只消耗 0.05 秒 CPU、无磁盘写入，`wsl --version` 与 `wsl -l -v` 秒回但任何进入发行版的会话（`-e /bin/sh -c "echo OK"`、`--cd /`、重定向到文件）都不返回；排除了宿主内存（剩 5.1 GB）、guest 内存（459 MB／7943 MB）、磁盘队列和测试代码四个方向。根因改动在 `%USERPROFILE%\.wslconfig`：注释掉指向自编译 Android 内核的 `kernel=`，由构建签名 `#4 … Thu Oct 29 00:54:29 CST 2026`、gcc 11.4.0 换回官方 `#1 … Tue Oct 6 19:13:07 UTC 2026`、gcc 13.2.0。仓库内为 `production_kalman_workspace_and_results` 和 `production_dsp_matrix_and_trigonometry` 补 `TIMEOUT 10`，此前它们只落到默认 1500 秒。
  验证：`wsl --shutdown` 重启后 8 个 `production_(dsp|kalman|quaternion|rls|attitude)` 用例全部通过（0.12 秒，回归日志 `build/wsl/ctest_after_kernel_switch.log`）；重新配置后 `CTestTestfile.cmake` 中两条 `TIMEOUT "10"` 已生效；新内核 `lsmod` 无树外模块，本次启动 `dmesg` 无 panic／oops；残留 `wsl.exe` 客户端归零。证据局限：僵死状态下进不去 guest，没有内核栈；`%LOCALAPPDATA%\Temp\wsl-crashes` 中 2026-10-29 的 panic 记录含 `ashmem_linux(O)` 与 `memcpy` 页错误，只能说明该内核崩过，把内核认定为根因仍是相关性推断，需观察是否复发。补超时不影响本次事件，那批 `ctest` 根本没开始执行。
  教学资料：[第21篇](../docs/学习笔记/21-从TODO到可重复验证的工程闭环.md#wsl-里的-ctest-一直不返回时先看虚拟机mc02-0126)。

## 2026-10-17：分批补充业务文件注释

- [x] **MC02-0123** [enhancement] 按用户授权完成本轮业务文件注释补充。逐项整理清单剩余137份文件，参考已认可的写法说明文件用途、接口、单位、失败处理以及重要判断和循环；保留作者与许可信息，未更改函数签名或运行步骤。
  验收：137份目标文件的非注释内容与基线 `02b8e91` 一致，bench_safe 与 robot 两种编译配置下各80个已启用业务编译单元的编译器输出一致；学习笔记和索引已同步更新。
  验证：主机 Debug／Release 各102/102通过；bench_safe 与 robot Debug 禁热固件编译、ELF 配置检查、本地链接检查、注释缩进检查及差异检查通过。未连接硬件。记录见 `build/mc02-0123/`。学习说明见[第08篇](../docs/学习笔记/08-内部Flash参数存储与A-B提交.md#462-bmi088-完整采样与静止标定mc02-0123)、[第17篇](../docs/学习笔记/17-LCD刷新的性能账.md#82-oled-的页缓冲和坐标mc02-0123)、[第20篇](../docs/学习笔记/20-SP固定帧与CRC校验.md#6-裁判系统-crc-和图形发送mc02-0123)、[第23篇](../docs/学习笔记/23-Ozone辅助PID调参.md#pid-调用间隔死区和输出mc02-0015bspmisc-02)和[第24篇](../docs/学习笔记/24-嵌入式固件问题定位.md#滤波器的输入和结果由谁保存mc02-0078mc02-0099)。
- [x] **MC02-0122** [enhancement] 按用户许可补充第十五批 lcd.h/.c 的学生向中文注释（检查清单106、107）。验收：恢复乱码注释，集中说明初始化、绘图区和面板坐标、颜色字节、字号、背景模式、数字位数及图片入口；函数体补发送、绘图和字模循环说明，改正反色、填充末端和查字退出等原有说明，同步原学习笔记和索引。验证：两个文件非注释代码及 ARM GCC 处理结果与 5edf3e1 一致，WSL Debug／Release 现有 LCD 初始化发送及按键回归各3/3通过，bench_safe／robot Debug 禁热固件编译及 ELF 配置检查通过；本地链接、TODO 和差异检查通过，其余业务文件未变。现有测试未逐项覆盖绘图、字体和数字结果，未连接硬件或检查实际屏幕显示；原有算法保持不变。比较结果和验证日志见 build/mc02-0122/；[学习笔记](../docs/学习笔记/17-LCD刷新的性能账.md#8-读懂直接绘图接口mc02-0122)。本批交用户审查；其余文件逐批询问后再改。
- [x] **MC02-0121** [enhancement] 按用户许可补充第十四批 ist8310.h/.c 的学生向中文注释（检查清单104、105）。验收：说明可选模块用途、三轴磁场单位、配置改写与调用条件；区分 ID 不符返回 NULL、配置不符停留日志循环及 IIC 读取没有返回状态，改正 RAM 清零、读回配置和日志编号说明，解释三轴换算与配置检查循环，同步原学习笔记和索引。验证：两个文件非注释代码及 ARM GCC 处理结果与 3b58877 一致，bench_safe／robot Debug 禁热固件编译及 ELF 配置检查通过；本地链接、TODO 和差异检查通过，其余业务文件未变。当前应用未调用此模块，也无专门主机回归，本轮未新增或运行相关行为回归，未启用模块、连接硬件或验证实际采样频率；后续启用范围仍归 MC02-0051。比较结果和验证日志见 build/mc02-0121/；[学习笔记](../docs/学习笔记/03-非阻塞通信与CAN收发技术细节.md#61-ist8310-回调中的等待和失败处理mc02-0121)。本批交用户审查；其余文件逐批询问后再改。
- [x] **MC02-0120** [enhancement] 按用户许可补充第十三批 imu_heater.h/.c 的学生向中文注释（检查清单100、101）。验收：说明文件用途、温度和输出单位、默认禁热、耗时操作接口及关闭和恢复条件；函数体解释重复数据、故障保留、等待新数据、功率计算和连续加热到时优先处理，校正旧注释中“未达目标才超时”的含义，同步原学习笔记及索引。验证：两个文件非注释代码及启热/禁热两种 ARM GCC 处理结果均与 a9d6e13 一致，WSL Debug／Release 现有采样使用及两种配置的加热器恢复回归各35/35通过，bench_safe／robot Debug 禁热固件编译及 ELF 配置检查通过；本地链接、TODO 和差异检查通过，其余业务文件未变，未连接硬件。比较结果和验证日志见 build/mc02-0120/；[学习笔记](../docs/学习笔记/07-看门狗与复位系统入门.md#1141-几个关闭和恢复接口怎样配合mc02-0120)。本批交用户审查；其余文件逐批询问后再改。
- [x] **MC02-0119** [enhancement] 按用户许可补充第十二批 bmi088_temperature.h 的学生向中文注释（检查清单068）。验收：说明文件用途、两个寄存器字节和摄氏度返回值；对照仓库内 Bosch 数据手册第28页，解释11位拼接、大于1023时减2048、乘0.125再加23及调用方另行检查读取和温度状态，精简原学习笔记中的术语和例子并更新索引。验证：该文件非注释代码及 ARM GCC 处理结果与 0f9adf2 一致，WSL Debug／Release 现有温度换算和标定回归各2/2通过，bench_safe／robot Debug 禁热固件编译及 ELF 配置检查通过；本地链接、TODO 和差异检查通过，其余业务文件未变，未连接硬件。比较结果和验证日志见 build/mc02-0119/；[学习笔记](../docs/学习笔记/08-内部Flash参数存储与A-B提交.md#451-温度字节怎样换成摄氏度mc02-0119)。本批交用户审查；其余文件逐批询问后再改。
- [x] **MC02-0118** [enhancement] 按用户许可补充第十一批 bmi088_data.h 的学生向中文注释（检查清单066）。验收：说明文件用途、采样字段的单位与轴顺序、序号和时间含义；解释空指针、有效标记、非零序号、等于5ms仍可使用及返回值，说明不比较上次序号、不检查数值范围，函数体解释先检查指针和毫秒计数从0继续时的计算；同步原学习笔记与索引。验证：该文件非注释代码及 ARM GCC 处理结果与 0389d57 一致，WSL Debug／Release 现有采样和加热器相关回归各6/6通过，bench_safe／robot Debug 禁热固件编译及 ELF 配置检查通过；本地链接、TODO 和差异检查通过，其余业务文件未变，未连接硬件。比较结果和验证日志见 build/mc02-0118/；[学习笔记](../docs/学习笔记/08-内部Flash参数存储与A-B提交.md#461-读懂字段和使用前检查mc02-0118)。本批交用户审查；其余文件逐批询问后再改。
- [x] **MC02-0117** [enhancement] 按用户许可补充第十批 bsp_param.h/.c 的学生向中文注释（检查清单047、048）。验收：说明 RAM 暂存与 Flash 保存、接口参数和字节长度、回调顺序、失败后的数据及计数含义；函数体补查找、逐块写入和重要判断的简短说明，同步原学习笔记中的回调顺序和重复初始化返回值。验证：两个文件非注释代码及 ARM GCC 处理结果与 bad5969 一致，WSL Debug／Release 现有参数擦写回归各1/1通过，bench_safe／robot Debug 禁热固件编译及 ELF 配置检查通过；学习笔记、索引、本地链接、TODO 和差异检查通过，其余业务文件未变，未连接硬件。现有主机回归未逐一覆盖所有读取、长度和容量情况。比较结果和验证日志见 build/mc02-0117/；[学习笔记](../docs/学习笔记/08-内部Flash参数存储与A-B提交.md#73-接口失败后哪些数据还在mc02-0117)。本批交用户审查；其余文件逐批询问后再改。
- [x] **MC02-0116** [enhancement] 按用户许可补充第九批 bsp_watchdog.h/.c 的学生向中文注释（检查清单060、061）。验收：文件用途、请求时限单位及原值保存、启动和喂狗顺序、复位来源查询及软件状态含义已说明；函数体解释分频选择、每次20ms等待所需的 DWT 条件、超时后继续配置及未初始化时的处理，学习笔记同步校正配置顺序。验证：两个文件非注释代码及 ARM GCC 处理结果与 9594088 一致，WSL Debug／Release 现有看门狗回归各1/1通过，bench_safe／robot Debug 禁热固件编译及 ELF 配置检查通过；学习笔记、索引、本地链接、TODO 和差异检查通过，其余业务文件未变，未连接硬件。比较结果和验证日志见 build/mc02-0116/；[学习笔记](../docs/学习笔记/07-看门狗与复位系统入门.md#读懂看门狗接口和等待循环mc02-0116)。本批交用户审查；其余文件逐批询问后再改。
- [x] **MC02-0115** [enhancement] 按用户许可补充第八批 bsp_safety_error.c 的学生向中文注释（检查清单053）。验收：文件用途、Error_Handler 的调用关系、先关闭普通中断及已知输出的原因已说明；函数体解释定义 MC02_HOST_TEST 时返回，以及固件留在循环中避免继续执行出错流程的原因。验证：该文件非注释代码及 ARM GCC 处理结果与 7c99655 一致，WSL Debug／Release 现有错误入口回归各1/1通过，bench_safe／robot Debug 禁热固件编译及 ELF 配置检查通过；学习笔记、索引、本地链接、TODO 和差异检查通过，其余业务文件未变，未连接硬件或在板上触发错误。比较结果和验证日志见 build/mc02-0115/；[学习笔记](../docs/学习笔记/13-崩溃现场与异常处理入门.md#error_handler-为什么关断后等待mc02-0115)。本批交用户审查；其余文件逐批询问后再改。
- [x] **MC02-0114** [enhancement] 按用户许可补充第七批 bsp_safety.h/.c 的学生向中文注释（检查清单051、052）。验收：文件用途、处理的引脚与定时器、两个入口对普通中断状态的不同处理已说明；函数体解释先设置低输出值再切换引脚用途、关闭三路电源使能引脚后停止 TIM3、时钟读回及测试分支，学习笔记同步校正执行顺序。验证：两个文件非注释代码及 ARM GCC 处理结果与 28a7955 一致，WSL Debug／Release 现有关断和错误入口回归各2/2通过，bench_safe／robot Debug 禁热固件编译及 ELF 配置检查通过；学习笔记、索引、本地链接、TODO 和差异检查通过，其余业务文件未变，未连接硬件。比较结果和验证日志见 build/mc02-0114/；[学习笔记](../docs/学习笔记/13-崩溃现场与异常处理入门.md#关闭输出的两个入口和执行顺序mc02-0114)。本批交用户审查；其余文件逐批询问后再改。
- [x] **MC02-0113** [enhancement] 按用户许可补充第六批 bsp_crash.h/.c 的学生向中文注释（检查清单031、032）。验收：文件用途、记录字段、接口参数及失败输出已说明，按代码校正 BUSY 记录的接受条件、编译编号及清除行为；函数体解释记录、读取的重要判断和循环，精简排错历史，两文件合计减少26行。验证：两个文件非注释代码及当前禁热配置的 ARM GCC 处理结果与 33343dd 一致（比较时统一日期和时间），WSL Debug／Release 现有地址检查及重复进入回归各2/2通过，bench_safe／robot Debug 禁热固件编译及 ELF 配置检查通过；学习笔记、索引、本地链接、TODO 和差异检查通过，其余业务文件未变，未连接硬件或启用故障自测。现有主机回归未直接运行整份记录的保存和查询流程。比较结果和验证日志见 build/mc02-0113/；[学习笔记](../docs/学习笔记/13-崩溃现场与异常处理入门.md#最后写-magic-后读取时还要检查什么mc02-0113)。本批交用户审查；其余文件逐批询问后再改。
- [x] **MC02-0112** [enhancement] 按用户许可补充第五批 bsp_crash_guard.h/.c 的学生向中文注释（检查清单035、036）。验收：文件用途、共用 active 标志的初值及保持时间、首次进入后返回、空指针或重复进入时请求复位且不返回已说明；函数体解释复位分支和复位函数意外返回时的等待循环。验证：两个文件非注释代码及 ARM GCC 处理结果与 67fa980 一致，WSL Debug／Release 现有重复进入回归各1/1通过，bench_safe／robot Debug 禁热固件编译及 ELF 配置检查通过；学习笔记、索引、本地链接、TODO 和差异检查通过，其余业务文件未变，未连接硬件。比较结果和验证日志见 build/mc02-0112/；[学习笔记](../docs/学习笔记/13-崩溃现场与异常处理入门.md#再次进入记录时为什么直接复位mc02-0112)。本批交用户审查；其余文件逐批询问后再改。
- [x] **MC02-0111** [enhancement] 按用户许可补充第四批 bsp_crash_frame.h/.c 的学生向中文注释（检查清单033、034）。验收：文件用途、地址及数据个数的单位、返回值、空参数和失败清零已说明；函数体解释四段 RAM、异常返回标记、浮点相关区域与完整长度检查，说明两个入口的地址要求和计数起点。验证：两个文件非注释代码及 ARM GCC 处理结果与 27a68c3 一致，WSL Debug／Release 现有异常栈检查回归各1/1通过，bench_safe／robot Debug 禁热固件编译及 ELF 配置检查通过；学习笔记、索引、本地链接、TODO 和差异检查通过，其余业务文件未变，未连接硬件。比较结果和验证日志见 build/mc02-0111/；[学习笔记](../docs/学习笔记/13-崩溃现场与异常处理入门.md#读取前检查地址和长度mc02-0111)。本批交用户审查；其余文件逐批询问后再改。
- [x] **MC02-0110** [enhancement] 按用户许可补充第三批 bsp_adc.h/.c 的学生向中文注释（检查清单024、025）。验收：文件用途、采样及电压单位、初始化顺序、20ms 时限、返回状态、空参数及错误后仍填入最近数据的行为已说明；函数体解释已完成半段、缓存处理、平均计算循环与数据失效的选择，改正 PA5 的按键用途。验证：两个文件非注释代码及 ARM GCC 处理结果与 2235dad 一致，WSL Debug／Release 现有 ADC 回归各2/2通过，bench_safe／robot Debug 禁热固件编译及 ELF 配置检查通过；学习笔记、索引、本地链接、TODO 和差异检查通过，其余业务文件未变，未连接硬件。比较结果和验证日志见 build/mc02-0110/；[学习笔记](../docs/学习笔记/11-电阻分压摇杆按键.md#71-按接口状态使用采样结果mc02-0110)。本批交用户审查；其余文件逐批询问后再改。
- [x] **MC02-0109** [enhancement] 按用户许可补充第二批 init_diagnostic.h/.c 的学生向中文注释（检查清单015、016）。验收：文件用途、阶段与原因编号、各入口用法、首次失败保留和两种计数已说明，函数体解释重要判断、复制记录时暂时关闭中断及恢复原中断状态的原因。验证：两个文件非注释代码及 ARM GCC 处理结果与 f8938ee 一致，WSL Debug／Release 启动诊断回归各1/1通过，bench_safe／robot Debug 禁热固件编译及 ELF 配置检查通过；学习笔记、索引、本地链接、TODO 和差异检查通过，其余业务文件未变，未连接硬件。比较结果和验证日志见 build/mc02-0109/；[学习笔记](../docs/学习笔记/07-看门狗与复位系统入门.md#121-读懂启动诊断的记录和计数mc02-0109)。本批交用户审查；其余文件逐批询问后再改。
- [x] **MC02-0108** [enhancement] 按用户许可补充第一批 chassis_motion.h/.c 的学生向中文注释（检查清单004、005）。验收：文件用途、参数单位及条件、返回值、失败清零和输出轮序已说明，函数体用单行注释解释模式选择、坐标和单位换算、四轮共同降速与最多4次重算。验证：两个文件非注释代码及 ARM GCC 处理结果与 7db5322 一致，WSL Debug／Release 底盘相关测试各3/3通过，bench_safe／robot Debug 禁热固件编译通过；学习笔记、索引、本地链接、TODO 和差异检查通过，其余业务文件未变，未连接硬件。比较结果和验证日志见 build/mc02-0108/；[学习笔记](../docs/学习笔记/22-失联安全与有界等待.md#读懂四轮计算的接口和循环mc02-0108)。本批交用户审查；其余文件逐批询问后再改。

## 2026-10-16：固件注释样例

- [x] **MC02-0107** [enhancement] 按 student-code-comments 完成 178 份业务源码与头文件的注释检查。验收：application 23 份、bsp 40 份、modules 115 份均有结论；164 份有明确问题（96 份重点、68 份一般），9 份空文件用途待确认，5 份暂未发现问题。每份问题文件给出位置、Git 来源依据及建议范围，无法确认 AI 来源的明确说明；学习笔记和索引同步。验证：178/178 文件覆盖、无重复、位置与本地链接、TODO 及差异检查通过，178 份业务文件与检查起点 8111ccf 内容一致；未运行编译、回归或上板。交付见[注释清单](../docs/workflow/maps/comment-style-audit-20261016.md)及[学习笔记](../docs/学习笔记/22-失联安全与有界等待.md#先检查注释再决定修改范围mc02-0107)；补注释等待用户选定文件。
- [x] **MC02-0105** [enhancement] 完善 vision_control.h/.c 的学生向中文注释，已获用户认可。验收：保留简明的文件用途、参数单位、返回值和失败处理；函数体用单行注释解释重要判断及档位选择，不添加简单例子或逐行复述。交付：头文件 d8df1ff，函数体 9bbb1ab；非注释代码和 GCC 处理结果一致，WSL Debug／Release 相关测试各 13/13，两种 Debug 禁热固件编译通过；未连接硬件。用户于 2026-10-16 认可样例，要求形成 skill，后续规范维护归 MC02-0106。说明见[学习笔记](../docs/学习笔记/22-失联安全与有界等待.md#从函数注释判断失效后的输出mc02-0105)。
- [x] **MC02-0106** [enhancement] 将已认可的注释规范整理为 student-code-comments skill，并接入后续编写流程。验收：仓库内 skill 覆盖通俗中文、文件用途、接口说明和函数体重要判断／循环注释；允许自动使用，AGENTS.md 明确新增／修改时读取，保留认可样例；学习笔记和索引同步。验证：skill-creator 的 quick_validate 通过，UI 元数据、自动使用设置、本地链接、TODO 与差异检查通过；本轮未改源码。规范入口见[skill](../.agents/skills/student-code-comments/SKILL.md)，使用说明见[学习笔记](../docs/学习笔记/22-失联安全与有界等待.md#让规范在后续编写中持续使用mc02-0106)。

## 2026-10-15：通用框架逐文件讨论登记

用户已批准 R01–R08、R13–R21、R23–R26、R28–R29，共 23 个审阅主题。R09（SPI／I²C 事务）、R10（全板资源与 PWM）、R11（统一时基／时序观测）、R12（ADC 通用化与标定）、R22（舵机／机械回零）、R27（多 BMI088／异步采样／标定扩展）本次不新增；历史相关任务保留，不代表永久取消。

[文件讨论记录](../docs/workflow/maps/framework-file-discussion-20261015.md)保留用途和讨论依据，[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)给出主题与稳定编号映射、依赖和验收约定。两份资料不维护任务状态。R29 追加：safety 故障映射 RGB 颜色／闪烁频率并与蜂鸣器配合；第140–145项告警结论经用户批准，合并 MC02-0084／MC02-0085。已有编号更新见原位置，已完成验收记录保持原状。

以下是功能实施任务，本次登记不代表固件已实现。依赖暂缓主题的内容先适配现有接口；能力或参数不足时保持待补信息，不把暂缓模块暗中加入实施范围。

- [ ] **MC02-0054** [enhancement] [ready-for-human] 建立车型配置、功能依赖与编译选择（R01）。验收：每兵种一套当前配置，首台单板哨兵四轮全向轮；声明五种底盘并按配置筛选源码。未实现车型／DR／步进／半舵选用时明确报错，无默认车型回退；核心失败失能，辅助按依赖降级，非法配置和编译组合回归通过。软件检查通过，裸板验收仍待探针恢复。追加 B2／B6／S1：平台／板卡／RTOS 与车型分离；Seasky 退出构建并保留参考，删除旧 BMI088Middleware.c/.h、BMI088reg.h 及引用，保留现行 BMI088 和 Git 来源；接口解耦关联0086／0087，不恢复 R27。 详见[任务记录](../docs/workflow/tickets/MC02-0054.md)与[历史证据](../docs/workflow/tickets/MC02-0054-evidence/README.md)。
- [ ] **MC02-0055** [enhancement] [ready-for-agent] 配置独立任务及分阶段启动（R02）。验收：底盘、云台、发射独立任务，电机计算／发送周期分别配置，启动读取、运行固定、修改重启；初始化按依赖及 IRQ／DMA／等待条件分阶段，逐项反馈。创建失败、非法周期、带宽和端到端时限有检查，关联 R25-12。 详见[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)。 追加 S2：框架 OS 接口支持平台定时唤醒亚毫秒任务，计算留在任务中，不静默取整；分辨率与预算启动校验，关联0087／0088，不新增 R11。 正式固件按配置独立创建底盘、云台和发射任务，联合校验 RTOS／TIM5 容量。正式常驻任务在业务设备启动前检查 RTOS 周期，放行后按固定拍点运行。各独立任务漏拍或超期时停止输出。正式 DJI 配置分别检查计算和发送拍点；独立电机派发漏拍或超预算立即撤销许可。接收与离线事件处理结束后，在闭环计算前复核本轮时限。此处超期即跳过计算和发送，撤销许可并上报。进入发送及每帧交给 CAN HAL 前继续复核本轮时限。预算耗尽或到绝对截止点即拒绝后续帧，退出队列保护后撤销许可并报告超期。硬期限任务获得监控许可后、执行业务前按原拍点复核时限。计时失效或已无剩余时间时撤销输出，不启动业务或上报正常完成；恰好完成时仍按原拍点等待。受限人工命令漏拍时停止发布。受限底盘启动时校验人工发布、轮速计算及电机发送的名义等待和预算能否满足输入及话题期限，另以命令周期加预算检查相邻发布是否超出变化率的最大计算间隔或话题期限。哨兵的周期、预算和实际总线时序仍待确认。默认单板的隔离链接已恢复，实际栈余量和板上时序仍待验证，见 MC02-0130。见[本机验证](../docs/workflow/tickets/MC02-0055-evidence/README.md)。
- [ ] **MC02-0056** [enhancement] [ready-for-agent] 统一整车模式、分功能许可与立即禁止通道（R03）。验收：单一管理者发布一致许可；手动／视觉辅助／全自主来源明确，辅助模式人工击发，健康切换保持使能并平滑接管。调试遥控离线急停，配置启用的正式自主无需逐场预授权但要求新鲜裁判阶段及核心正常；视觉／USB 失效按规格撤销旧命令并降级，恢复只用新输入。 详见[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)。 追加 B2／B5／B6：瞄准与移动独立有效；人工急停未明确解除始终禁止，持续供电复位不得绕过，正式自主明确解除后有效条件自动恢复、调试仅 SAFE。合法拨轮急停帧在接收时锁存并保存跨复位标志。拨轮保持急停时取消双开关计时，释放后重新保持满一秒才允许解除，旧的居中计时不能清除新急停。首台姿态／标定可信且无温控故障时，未温稳只提示，等待温稳可配置；USB 无强制握手不替代许可。遥控接收处理切档或当前键鼠授权撤销时，立即作废人工许可和待发旧代次，恢复需新输入。许可查询已检查实时禁止条件；Sentinel 底盘板已合并云台侧新鲜许可、本地核心状态和轮电机反馈，故障解除后要求新序号命令接管；单板 DJI 已复核整车许可及安全代际，并在新策略启用时按机构过滤共享帧。云台反馈已保留姿态与 yaw 编码器的原始期限，任一路无效即撤销；V2 本地保持沿用最早到期时间。单板启动与命令周期已接入 DJI 分功能反馈采集，主机验证局部撤销和恢复后新来源。发布反馈前复核原姿态序号及连续区间，撤销或短暂中断时先收回云台许可，底盘继续按自身反馈判断；未配置来源策略时保持失能。车型来源策略、单板／云台侧模式仲裁、击发级许可、其他电机驱动及全任务验收仍待完成，见[实施计划](../docs/workflow/tickets/MC02-0056.md)。
- [ ] **MC02-0057** [enhancement] [needs-info] 统一底盘运动接口、参考系和反馈（R04）。验收：运动使用 m/s、rad/s、前左上坐标并显式转换旧单位；配置允许底盘／大 yaw／枪口／场地参考系，缺姿态撤销依赖命令。输出实际速度与可选本地里程计，场地导航在上位机；电容及额外传感器可选，电容故障按普通供电限制。实车几何、反馈来源和其他构型实施范围补齐后验证，关联 APP-10。 详见[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)。 追加 B4：缓冲数据过期而裁判上限／供电许可有效时只用配置保守余量，停用缓冲额外功率；上限／许可过期不得沿用该降级授权。 麦轮和四轮全向轮已提供速度反馈，四轮全向轮另可启用里程计，轮速投影和估速系数均由启动几何生成，里程计等齐新反馈后再积分，轮速间断后等四轮达到重建时刻才开启新段，发布和读出速度、位姿前复核四轮连续性及期限，估速期间出现断流时丢弃本轮积分，旧样本和段号不推进；统一底盘坐标旋转，修正 V2 本体方向，轮速计算后复核命令期限。单板在同一临界区复核命令并提交或撤销四轮目标。电机任务逐轮读取时发现参考版本变化，会将本轮底盘输出清零。大 yaw 方向按输入与反馈中较早的期限发布，单板底盘、电机计算和软件 CAN 发送前均拒绝已撤销的方向。短暂过期也中断连续方向，命令任务确认恢复后须收到更晚的原始人工输入。枪口和场地参照仍待可信来源与接线。见[本机验证](../docs/workflow/tickets/MC02-0057-evidence/README.md)。 受限底盘可经 USART10 按需只读查询速度与可选里程计，两项各自核对期限和有效位。主机工具支持限时单次查询和离线校验应答。LCD 速度显示部分无限期暂停。
- [ ] **MC02-0058** [enhancement] [needs-info] 实现哨兵自旋与三轴云台协同（R05）。验收：按配置支持同向偏置正弦自旋、移动减自旋优先平移；大 yaw 补偿实际底盘转速并扫描，小 yaw 左右扫、pitch 点头；锁定后持续回中，丢目标先局部重捕获再全局扫描，饱和可请求降自旋且哨兵默认启用。补齐机械范围／参考变换／速率来源／扫描参数后验证状态切换和能力不足路径。 详见[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)。 第一步已接入大 yaw、小 yaw、pitch 三台电机的登记与回滚、pitch 限位钳位、非有限目标停止和单板安全代际；小 yaw 暂只保持配置偏置角，受限云台构建目标、自旋协调、扫描与重捕获仍未接线。2026-11-30 已把三轴 pitch 接入 DM：车型配置 CAN2 `0x01/0x11`、`OPEN_LOOP`，`gimbal.c` 三轴路径用外部 IMU 闭环输出 DM 力矩，两轴路径保留 DJI；构建驱动列表加入 `dm`，DM 源码进入可移植框架，主机回归覆盖三轴登记、DM 停止和力矩限幅。受限云台命令入口、`commissioning gimbal` 构建目标仍未完成。物理限位已改为抬头 10°、低头 25°；新增 `yaw_sign`/`pitch_sign`/`directions_confirmed`，方向未实测时 pitch 闭环不使能。实物零位与限位确认见 [MC02-0058 记录](../docs/workflow/tickets/MC02-0058.md)。
- [ ] **MC02-0059** [enhancement] [needs-info] 建立配置化发射机构与摩擦轮就绪门槛（R06）。验收：一套发射机构的摩擦轮数量、型号、目标转速和稳定时间可配置；所有启用轮反馈有效且稳定到速才供弹。未就绪单发／三连发拒绝并反馈原因，需新请求；连续发射只使用当前授权，不重放旧请求。视觉决定自动击发时机，下位机检查基础许可、核心反馈、裁判与机构约束，关联 R25-15、MC02-0027。 详见[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)。
- [x] **MC02-0060** [enhancement] 实现经典 CAN 分用途发送调度（R07）。标准／扩展 ID及0～8字节经典帧；周期流只保留最新目标，一次性请求按总线配置的容量、优先级与期限排队，初次未被 HAL 接受时最多重试3次，HAL接受后失败不重发。所有生产调用方迁移到复制接口并由电机任务推进，固定CAN工作区置于RAM_D2。WSL Debug／Release全量各380/380，CAN ASan／UBSan 7/7；10种禁热固件、角色／链接隔离、非法角色拒绝及CMake增量源清单回归通过。未连接硬件，未验证物理CAN、ACK或对端执行。见[实施与验证](../docs/workflow/tickets/MC02-0060.md)、[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)。
- [x] **MC02-0061** [enhancement] 实现每串口有界复制发送队列（R08）。每路4条、1～128字节复制，普通任务通知一次并自动回收；总期限、取消、TX停止确认、隔离及tick lease覆盖，迁移裁判／备用UART视觉／舵机／HC05。新增1ms发送任务与30ms监控，UI保留一条未完成帧、115ms实际启动节奏及版本合并，身份失效和失败需显式初始化。WSL Debug／Release各262/262，ASan／UBSan及浮点转整数检查54/54；六种禁热固件、UI关闭、备用UART视觉、ELF隔离／非法配置／CMake增量检查通过，无硬件连接。MC02-0095仅完成异步部分，REF-03预算保持原范围。见[实施与验证](../docs/workflow/tickets/MC02-0061.md)、[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)。
- [ ] **MC02-0062** [enhancement] [ready-for-agent] 整理 USB 传输、生命周期与重新生成保护。验收：USB 专用于上下位机，ST／HAL 类型只在后端；本轮诊断复用 RTT／只读记录，独立诊断串口由0004接入。保留 ISR 复制、任务解析、原接收时间和持久 TX 缓冲；8项接收队列、每块128字节、每轮4块，发送单份在途且忙时拒绝，容量／丢块／完成／错误可验证。发送100ms超时后最多3次重建，连续60秒双向通信正常才补额度；耗尽停止主动重启，主机重新配置可恢复但不清次数，停止失败保持隔离。失联撤销旧队列／拼帧／命令和 USB 击发授权；首份合法未过期新命令恢复对应业务，无预先握手，仍受模式／safety 约束。业务格式归0089、对时归0090；CubeMX 人工核对，保留 R25-09。详见[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)及[实施记录](../docs/workflow/tickets/MC02-0062.md)。
- [x] **MC02-0063** [enhancement] [ready-for-agent] 重写 H723 分区 Flash 驱动并统一维护准入（R13）。验收完成：按分区及字节偏移读写，运行时校验链接布局、范围和粒度；应用区只读，A/B 参数分区由 `bsp_param` 使用。写入必须通过 MC02-0036 失能／TaskMonitor 准入和共享8秒授权，ISR、缺失／拒绝回调、期限到达及 HAL 错误／忙／超时均拒绝后续操作并保留具体状态。WSL Debug／Release 全量各389/389，Flash 专项 ASan／UBSan 4/4；五类角色×Debug／RelWithDebInfo 十种 ARM 固件构建、链接分区检查通过。未连接开发板，未对真实 Flash 擦写。见[任务记录](../docs/workflow/tickets/MC02-0063.md)、[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)。
- [x] **MC02-0064** [enhancement] 建立参数描述、约束及参数组事务（R13）。验收完成：BMI088 标定字段有类型、单位、范围、默认值、逻辑版本和生效方式描述；组事务先暂存与校验，再一次接受到 RAM，失败保留原组，Flash 提交单独执行。旧 A/B 容器记录按逻辑 v1 显式兼容；新组用逻辑 v2，较新的语义无效记录会回退另一有效区。WSL Debug／Release 全量各395/395；参数组和 BMI088 标定定向 ASan／UBSan 10/10；五类角色×Debug／RelWithDebInfo 十种 ARM 构建通过。未连接开发板、未擦写真实 Flash。审计结论与代码／参数范围冲突见[任务记录](../docs/workflow/tickets/MC02-0064-PARAM-03.md)，教学入口见[学习笔记08](../docs/学习笔记/08-内部Flash参数存储与A-B提交.md#452-参数描述组事务和旧记录兼容mc02-0064)。
- [x] **MC02-0065** [enhancement] [ready-for-agent] 发布统一整车健康与初始化事件快照（R14）。完成：普通RobotTask每50ms复制发布一致健康快照，16项初始化事件环支持无消费复制查询；覆盖板卡角色、启用／可用／降级、启动与安全、IMU／标定、裁判／通信源时间、USB恢复额度及温控状态。USART10通过既有D3 6C／CRC请求按需返回固定118字节快照，带状态和schema后为120字节负载／128字节完整帧；不周期推送、不镜像日志，日志仍仅走RTT。WSL Debug／Release全量各400/400，健康及诊断ASan／UBSan 7/7；五种板卡角色×Debug／RelWithDebInfo十种ARM构建、ELF源码选择隔离和浮点ABI检查通过。与基线bench_debug比较，FLASH增加5436字节、RAM增加424字节，DTCM及RAM_D2不变。未连接硬件，系统复位额度与温稳仍标未知，LCD相关任务保持暂缓。见[任务记录](../docs/workflow/tickets/MC02-0065.md)和[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)。
- [x] **MC02-0066** [enhancement] [ready-for-agent] 实现固定目录类型化异步日志与关键记录保留（R14）。验收：工程诊断只提交固定类型事件，普通任务日志任务格式化；32项队列、普通事件上限24、单项数据96字节／文本48字节、DTCM工作区总量不超过16KiB；关键故障独立保留首次记录并保存最近16条，关键状态变化可入队／合并，普通事件默认关闭且受20条/秒、突发8条限制。事件提交不格式化、不分配、不阻塞；日志任务每5ms推进、每轮最多处理2项，启动失败循环每轮最多处理1项；RTT整条非阻塞尝试一次，失败计数，不自动补发。ISR提交拒绝，NMI／HardFault沿独立崩溃记录路径；标准输入输出关闭，`_read`返回不支持，正长度`_write`及`fputc`返回失败。仅WSL主机测试和ARM固件构建，不连接硬件。调整决策及证据见[任务记录](../docs/workflow/tickets/MC02-0066.md)和[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)；可调模块等级及独立诊断串口仍由MC02-0004跟踪。
- [ ] **MC02-0067** [enhancement] [needs-info] 统一静态关断、看门狗窗口与有限复位恢复（R15）。验收：核心任务期限、CPU异常、断言、栈溢出、致命入口及 IWDG／WWDG／非POR欠压可安全计入恢复额度，最多三次后仍允许检查启动，第4次锁定；READY且全部核心任务健康连续30秒清额度，普通软件／NRST不单独计数。锁定不能经清诊断解除，冷POR重新建立NOLOAD RAM周期；该RAM不保证断电留存。软件接口与主机回归见[任务记录](../docs/workflow/tickets/MC02-0067.md)。仍需补齐车型静态关断清单、实际看门狗窗口、复位期间实体输出状态、AXI SRAM/ECC板测及正式自主裁判检查，故保持开放。B5：人工急停持续供电期间跨MCU复位保留，未明确解除不可恢复；冷断电不保证留存，不在急停路径写Flash。
- [x] **MC02-0068** [enhancement] [ready-for-agent] 统一崩溃布局、构建身份与现场解析（R15）。验收：可读内存边界由链接布局提供并验证一致性；解析报告失败原因和实际长度。记录整固件构建标识、车型／配置版本并归档匹配 ELF／map，用原产物解析旧现场；异常读取有界，关联 LOG-06，保留已完成重入和 RAM 记录保护。 详见[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)。 追加 S6：CI 可下载和本地同格式包由0103提供，VSCode／OpenOCD／可选 Ozone 匹配构建产物，个人会话／路径／探针配置分离。
- [x] **MC02-0069** [enhancement] 扩展启用任务监控、完成进度与有界等待（R16）。验收完成：周期／事件任务、核心／辅助、期限与启动宽限、开始／完成／等待原因和总期限均由生产接口覆盖；事件空闲不误报，重复续期不掩盖卡死，来源离线与任务推进分开。核心超期先关断再等待有限复位，辅助按依赖降级；恢复额度清零按当前期限检查全部核心任务，不沿用 Daemon 最近一次健康快照。WSL Debug／Release 全量 CTest 各404/404，复位恢复与任务期限专项 ASan／UBSan 4/4；bench_safe、rcdiag、robot-single 的 Debug／RelWithDebInfo 六种 ARM 固件构建及增量复核通过。MC02-0067 的硬件关断、看门狗窗口和 AXI SRAM/ECC 实测仍开放，未以主机测试代替板级验收。详见[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)、[任务记录](../docs/workflow/tickets/MC02-0069.md)和[恢复策略记录](../docs/workflow/tickets/MC02-0067.md)。
- [x] **MC02-0070** [enhancement] [ready-for-agent] 统一类型话题、最新快照与事件 FIFO（R17）。验收完成：固定目录启动校验类型、大小和发布／订阅关系；话题容量、期限、溢出规则，以及来源／接收／发布时间区分由生产接口测试覆盖。快照读取不消费、不续期；事件FIFO按序丢弃过期队头。跨任务访问由短临界区保护，并通过真实线程一致性测试。远端原始时钟不与本机时钟直接比较，映射时钟通过显式时钟域交付；CAN桥接和对时仍由0092／0093跟踪。消息统计API已提供，诊断导出和队列余量扩展仍由MC02-0012跟踪；仓库级并发审计仍由R25-14跟踪。V2业务只有连续快照、没有操作事件字段，因此FIFO由独立契约测试覆盖。WSL Debug／Release各359/359、专项ASan／UBSan 6/6通过；见[任务记录](../docs/workflow/tickets/MC02-0070-0089.md)及[学习笔记20](../docs/学习笔记/20-SP固定帧与CRC校验.md)。
- [x] **MC02-0071** [enhancement] [ready-for-agent] 统一任务事件与来源在线／有效／恢复验证（R17）。验收完成：来源期限按HAL毫秒时差检查，分开通信在线和关键数据有效；状态变化只入每来源有界队列，由绑定任务或独立事件任务消费，溢出、过期和任务创建失败均可查询。WSL Debug／Release全量各413/413，专项ASan／UBSan 11/11；bench_safe、rcdiag、robot-single六种ARM禁热固件和ELF源码隔离通过；CMake增量检查10阶段通过。来源接收回绕、消费者路由及实例注销边界有生产测试。未连接USB-only开发板，未据软件验证声称实物通信或设备恢复通过。见[任务记录](../docs/workflow/tickets/MC02-0071.md)、[学习笔记22](../docs/学习笔记/22-失联安全与有界等待.md)和[Daemon说明](../framework/runtime/monitoring/daemon.md)。
- [x] **MC02-0072** [enhancement] [ready-for-agent] 统一电机输出轴单位与可信反馈快照、DJI 多圈可信度。验收完成：角度／速度闭环参考、反馈及 PID 输入统一输出轴 rad／rad/s，按减速比／方向换算；外部信号使用带单位、参考、时间、序号和有效性的只读快照；DJI 首帧建基准、可信度丢失后拒绝多圈控制并需显式重建。默认逐帧滤波保留速度 alpha=0.85、电流 alpha=0.9。WSL Debug／Release 各354/354、ASan／UBSan相关51/51、十种ARM禁热构建及ELF隔离通过。仅USB供电且无电机，未做硬件整定；见[任务记录](../docs/workflow/tickets/MC02-0072.md)和[学习笔记23](../docs/学习笔记/23-Ozone辅助PID调参.md#电机参考值和反馈量要按驱动分别看mc02-0123)。
- [ ] **MC02-0073** [enhancement] [needs-info] 扩展 DM／HT 控制模式并共用 MIT 编解码（R19）。验收：参数化共用位打包／量化／数值校验，保留型号范围、格式、物理量与特殊命令。DM 注册失能、显式使能、写零独立标定，支持完整 MIT／位置＋速度／速度；HT 支持 MCU 闭环与完整 MIT，同一环唯一计算者。确认型号／固件及电流或力矩量纲后验证，关联 MOTOR-02、MOTOR-03。详见[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)。配套资料电流／力矩表述有冲突，须匹配真实型号／固件，不能据截图默认前馈量纲。本轮仅完成 DM 直接力矩编码与失能初始化部分；MIT 模式和物理量纲待确认，任务继续开放，见 [MOTOR-03 记录](../docs/workflow/tickets/MOTOR-03.md)。
- [ ] **MC02-0074** [enhancement] [needs-info] 实现 LK 协议模式、原生闭环与设备参数管理（R20）。验收：配置选择单电机或每总线多电机组，同一电机不混用；MCU 电流目标或驱动器速度／位置闭环唯一归属。设备参数只读核对及失能维护写入，临时／保存结果分开且读回验证；明确型号／固件／编码器量程后验证，复用 MOTOR-01、MOTOR-04、MOTOR-05、MC02-0018。 详见[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)。 附带 V2.3 文档／截图仅作核对依据，实际型号／固件、编码器和电流量程确认后使用。
- [ ] **MC02-0075** [enhancement] [needs-info] 补齐 Xiaomi CyberGear 的 H723 驱动（R21）。验收：先确认具体型号／固件及官方协议范围，完成经典 CAN 扩展帧、反馈／故障解析、模式命令与统一电机接口；编解码边界、无效反馈和发送结果可验证，未实现骨架不得伪注册成功。 详见[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)。
- [x] **MC02-0076** [enhancement] 重构纯数值工具的分类接口与错误结果（R23）。验收完成：标量／角度、向量和平均返回明确状态及独立结果；无HAL／RTOS／动态分配，范围／非有限值／容量／重叠检查、失败保留和多实例并发通过。INS／BMI088／HT04迁移真实计算，矩阵复用既有求逆适配。WSL Debug／Release各140/140、Windows子集各39/39、六种禁热固件及ELF／非法配置／增量检查通过。本轮仅本机，无开发板；见[实施证据](../docs/workflow/tickets/MC02-0076.md)、[教学24](../docs/学习笔记/24-嵌入式固件问题定位.md#纯数值入口的范围重叠和失败输出mc02-0076bspmisc-03)。
- [x] **MC02-0077** [enhancement] 建立独立状态的公共滤波库（R24）。已交付四类独立实例、显式dt、常值历史重建及旧平均兼容；WSL Debug／Release各144/144、Windows各43/43、六种禁热构建及隔离／非法配置／增量检查通过，响应图表可重复生成。纯本机验收，不改实际控制环参数；DJI接入后续由MC02-0017完成，姿态参数仍由原任务跟踪。详见[实现与验证证据](../docs/workflow/tickets/MC02-0077.md)及[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)。
- [x] **MC02-0078** [enhancement] 改造 KF 工作区与有限预测结果（R24）。验收：调用者提供工作区，返回所需大小并检查维度／容量／对齐；启动固定状态维度和最大量测容量，运行不分配。预测合法而校正失败时按配置有限预测，保留最后量测时间并标记未校正；超过时间／不确定度或预测失败即无效，矩阵失败不发布部分结果。 详见[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)、[本轮详情](../docs/workflow/tickets/MC02-0099.md)。 验收完成：软件提交`6b84cca`；WSL Debug／Release各123/123、Windows子集各25/25、六种禁热固件及ELF／非法配置／增量检查通过。裸板verify、参数逐字节保留及60.33秒被动观察通过，12064帧CRC正确且四元数有限，滤波有效、IMU递增、禁热／输出隔离、无新增复位迹象；发送0帧。
- [x] **MC02-0079** [enhancement] 统一软件 CRC-8／16／32 接口和兼容验证（R25）。验收：完整算法参数明确，只读查表和独立逐位对照，提供整块／独立上下文增量接口，状态与数值分开。校验向量、分块等价和既有协议／参数／崩溃记录结果兼容；异常入口独立有界，硬件 CRC 加速不在本轮范围。 详见[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)。 实施与验证见[任务记录](../docs/workflow/tickets/MC02-0079.md)。 验收完成：软件提交 `fa154cb`；WSL Debug／Release各119/119、Windows子集各21/21、六种禁热构建及ELF／非法配置检查通过。裸板verify及参数逐字节保留通过，60.18秒被动收到12034帧，CRC正确且四元数有限，发送0帧，禁热／输出隔离与无新增复位迹象检查通过。
- [x] **MC02-0080** [enhancement] 修复 RLS 数学实现与失败处理（R26）。验收：初始化／重置／工作区和数值状态明确，失败保留已提交结果；固定参考及加权批量最小二乘对照覆盖增益、协方差、遗忘因子、非有限输入和容量失败，作为在线功率辨识的独立前置。完成：调用者工作区、状态接口、正定检查和错误恢复通过生产 CMSIS-DSP 主机回归；WSL Debug／Release各127/127、Windows子集各29/29，六种禁热固件及ELF/profile、非法配置检查通过，Flash／RAM与MC02-0099基线相同。未连接开发板，实际模型应用继续由 MC02-0081 跟踪。见[任务记录](../docs/workflow/tickets/MC02-0080.md)和[学习笔记24](../docs/学习笔记/24-嵌入式固件问题定位.md#rls-参数估计的工作区与失败处理mc02-0080)。
- [ ] **MC02-0081** [enhancement] [needs-info] 接入可配置功率模型在线辨识（R26）。验收：取得可信实际功率测量、特征模型和输入时间匹配；按配置约束参数及质量，候选与生效模型分别查询，质量通过后限速渐进应用，异常／缺条件回退已验证固定模型。Flash 保存遵守维护准入，复用 MC02-0080，测量来源未定前不认定模型可用。 详见[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)。
- [x] **MC02-0082** [enhancement] [done] 适配 Fusion 为可配置姿态算法后端（R28）。完成：固定官方 Fusion 提交并保留 MIT 许可；统一实例接口和工作区支持 QuaternionEKF／Fusion 编译选择，完成单位／坐标转换、样本时间与质量门控、有限预测、参考版本及显式重建。WSL Debug／Release全量各373/373，ASan／UBSan定向15/15；QuaternionEKF与Fusion ARM Debug构建、后端源码及ELF隔离、非法配置拒绝通过。按ARM ELF的text+data统计，Fusion比默认后端增加Flash映像13,352字节；`.data`、`.bss`与DTCM段相同。未连接开发板，未测目标CPU执行耗时、姿态精度或动态表现；多BMI088实例、异步采样、外部姿态源和跨来源参考对齐仍由MC02-0005跟踪。见[任务记录](../docs/workflow/tickets/MC02-0082.md)及[学习笔记24](../docs/学习笔记/24-嵌入式固件问题定位.md)。
- [ ] **MC02-0083** [enhancement] [needs-info] 实现姿态量测质量与运动加速度补偿（R28）。验收：QuaternionEKF 完善质量门控、拒绝和有限预测；按安装几何及可信运动反馈补偿平移／旋转加速度，明确坐标和时间对齐。缺条件回退门控／有限预测，最后有效量测时间保留；补齐几何／来源／误差预算后验证，Fusion 接收同一公共预处理契约。 详见[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)。
- [x] **MC02-0084** [enhancement] 将 RGB 与蜂鸣器接入统一 safety 告警（R29，第140–144项）。完成：只读安全快照按优先级选取故障或车型状态，支持有界灯声节奏、实际时间推进和有限静音，通道故障只降级辅助输出；SPI6／BDMA 以 SRAM4 固定缓冲异步发送，SPI完成后才确认，超时分轮停止，无法确认则隔离。WSL Debug／Release各452/452、ASan／UBSan专项47/47，十种禁热ARM固件、角色隔离及SRAM4／中断向量检查通过。未连接硬件；灯珠、物理波形及实际时序继续由MC02-0025跟踪。见[任务记录](../docs/workflow/tickets/MC02-0084.md)及[学习笔记22](../docs/学习笔记/22-失联安全与有界等待.md)。
- [ ] **MC02-0085** [enhancement] [ready-for-agent] 同步已选模块、平台接入及工程支撑说明（R29、B2–B9、S1–S8）。验收：配置／单位／时间／有效性／数据归属／错误／任务接入与相应实现一致，保留全部告警约定。README 聚焦当前架构／入口，上游长教程留来源移历史；同步图示、资料索引、未接入说明、退役工具及教学链接。提供 Core／RTOS／USB／链接布局／CMake 的人工 CubeMX 核对流程，新增自动化后置；本次登记不冒称功能／实物验收。 详见[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)。


## 2026-10-16：剩余业务与工程支撑讨论登记

第146–218项及 B2–B9、S1–S8 结论均经用户批准。本次只更新 TODO 与配套文档，不修改固件、脚本、测试、构建或 CI 代码；以下仍是未来实施任务，登记不代表功能完成。业务目录6份配套资源及独立资料／模拟器按用途补记，论坛收藏页未读取。

已有任务在原位置更新，新增 MC02-0086–MC02-0104。R09、R10、R11、R12、R22、R27 继续暂缓；平台解耦、对时或高频唤醒不恢复这些平台扩展，原完成记录及设备／机械／介质待补项保留。

- [x] **MC02-0086** [enhancement] [done] 自有C平台接口与逻辑资源绑定。验收完成：已选业务通过自有任务、同步、时间、总线及数值接口与 H723／FreeRTOS 分离；逻辑资源、能力失败传播和直接关断路径已检查。WSL Debug／Release 全量各551/551，相关失败、缓冲和并发路径通过 ASan／UBSan；普通禁热及裁判诊断固件完成实际源码、头依赖和链接检查，机器人角色及 SP／V2 测试配置通过独立 C11 检查。迁移前后数值轨迹361行一致，同配置内存及函数栈对照见[实施记录](../docs/workflow/tickets/MC02-0086.md)。未接入平台的 DM 选择被明确拒绝，后续由 MC02-0051／0073 跟踪；生产哨兵、启动重组、亚毫秒唤醒及实板行为分别由既有任务跟踪。详见[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)。
- [x] **MC02-0087** [enhancement] [done] STM32H723平台后端与分阶段初始化。验收完成：按车型准备外设，由调度器中的单一协调者完成业务／INS／诊断及任务放行；固定期限、核心关断与有限复位恢复、辅助降级及启动资源清理经生产接口回归。三路电源按车型声明并默认关闭，未确认生产配置拒绝；经典 CAN 标准／扩展 ID、EXTI 逐引脚派发、IRQ／DMA 退出及共享时钟已核对。WSL Debug／Release 各739项通过，相关 ASan／UBSan 通过；六种常规禁热及 UART／Fusion／关闭 LCD 三种补充构建的源码、依赖和链接检查通过，ARM业务角色检查通过。CubeMX人工核对及内存／函数栈变化见[实施记录](../docs/workflow/tickets/MC02-0087.md)；不接入 OSPI 器件驱动，不宣称板上验收。0054／0055／0088范围保持，真实上电及CAN过滤等由0128跟踪。详见[实施规格](../docs/workflow/specs/h723-staged-startup.md)。
- [ ] **MC02-0128** [enhancement] [ready-for-human] H723分阶段启动裸板验收。验收：在已确认的裸板供电、探针及匹配固件下，备份并校验 Flash 和参数区，验证真实上电、时基、中断／DMA、复位期间受控输出及经典 CAN 过滤行为；执行器不连接，禁热、禁火。记录设备、固件、条件和结果，可复用0054证据但分别验收；依赖0087软件实现及实际电源连接信息。
- [ ] **MC02-0088** [enhancement] [ready-for-agent] FreeRTOS适配与亚毫秒任务唤醒。验收：业务经自有任务／等待／通知／同步／临界区接口，先适配 FreeRTOS。周期启动读取后固定，亚毫秒由平台定时唤醒任务，启动校验实际分辨率、预算及资源；不把控制计算放 ISR 或默默取整。创建失败、非法周期、进度和时限有验证，已有统计只读适配，依赖0086／0087，关联0055／0069，不新增 R11。FreeRTOS 毫秒等待已用于固定拍点诊断；TIM5 后端已验证四个独立比较通道共享计数器，底盘、云台和发射独立任务已接入 TIM5 唤醒及完成检查，启动时核对联合通道容量。正式、受限调试和禁热配置的常驻任务共用启动周期校验，放行后按固定拍点运行；TIM5 运行中丢失计数或中断时拒绝领取及报告完成，并能释放通道。可选 TIM5 裸板自测继续保留。车型周期、实际通道占用和板上时序仍待验收。见[实施记录](../docs/workflow/tickets/MC02-0088.md)、[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)。
- [x] **MC02-0089** [enhancement] [ready-for-agent] 新版上下位机业务协议与分组状态。验收完成：默认SP固定帧保持兼容，robot/single可选择版本化V2；有界拼帧／拆帧／多帧、生产CRC、独立固定向量、各业务独立期限、许可检查和新USB代际恢复均通过生产接口测试。V2明确单位、坐标参考、远端来源时刻和有效位，不含开火字段；上位机生产适配及硬件链路未纳入本轮。WSL Debug／Release各359/359、专项ASan／UBSan 6/6；SP和V2的Debug／RelWithDebInfo ARM固件及ELF隔离通过。资源数据和边界见[任务记录](../docs/workflow/tickets/MC02-0070-0089.md)，教学入口见[学习笔记20](../docs/学习笔记/20-SP固定帧与CRC校验.md)。
- [x] **MC02-0090** [enhancement] [ready-for-agent] 上下位机对时与时间映射。验收完成：V2下位机主动探测、单请求500ms节奏、100ms期限、50ms RTT、三样本映射、2s失效、回绕与恢复主机测试通过；WSL Debug／Release各360/360，ASan／UBSan 3/3；SP／V2 USB及V2 UART六种ARM固件构建、ABI与ELF隔离检查通过。上位机生产实现、实物链路精度和CAN板间对时不在本轮；详见[任务记录](../docs/workflow/tickets/MC02-0090.md)及[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)。
- [ ] **MC02-0091** [enhancement] [ready-for-agent] 视觉前馈与有界延迟补偿。验收：角速度／角加速度前馈分别配置启用、系数及限幅，匹配轴系和实际电机物理量，不能直接把角加速度当电流／力矩。同步有效、参考时刻明确且未过期才有限外推，补偿上限可配置，不续期、不代替视觉弹道／击发时机；启停、失同步及越界有验证，关联0058／0072／0089／0090。 详见[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)。
- [x] **MC02-0092** [enhancement] [ready-for-agent] 新版 CAN 分片与话题桥接的软件验收已完成，支持底盘命令与反馈、来源期限及发送撤销；真实总线、设备和任务耗时仍待实测。 详见[任务记录](../docs/workflow/tickets/MC02-0092.md)与[历史证据](../docs/workflow/tickets/MC02-0092-evidence/README.md)。
- [x] **MC02-0093** [enhancement] [ready-for-agent] CAN板间对时与同步状态。软件验收：双向探测、三样本映射、状态副本与来源期限通过回绕、过期、异常帧、时钟跳变及恢复回归；WSL Debug／Release各480／480、相关ASan／UBSan 6／6，十种ARM固件构建及角色隔离通过。误差界依赖时基持续运行及相对频差不超过0.2%，真实硬件未验证；见[任务记录](../docs/workflow/tickets/MC02-0093.md)和[学习笔记03](../docs/学习笔记/03-非阻塞通信与CAN收发技术细节.md)。
- [x] **MC02-0094** [enhancement] 裁判接收与一致分组快照。验收：唯一基线为2026 V2.0.0（2026-06-26），核对命令／长度／字段／位域，合法帧才更新相应组期限；跨块拼帧并发布一致只读分组快照。接收与可选UI分开；坏帧、分组过期及恢复通过生产UART／CRC主机回归。WSL Debug／Release各158/158、Windows支持子集各69/69、ASan／UBSan 30/30；六种禁热固件及ELF隔离、非法配置、robot禁用UI符号检查、CMake增量检查通过。未连接硬件；限制及内存变化见[实施记录](../docs/workflow/tickets/MC02-0094.md)，教学入口见[学习笔记20](../docs/学习笔记/20-SP固定帧与CRC校验.md)和[学习笔记22](../docs/学习笔记/22-失联安全与有界等待.md)。
- [x] **MC02-0095** [enhancement] [ready-for-agent] 配置化裁判UI与分批重绘。已实现哨兵静态布局与真实裁判来源（阶段／时间、血量、功率上限、缓冲能量、17mm热量），来源过期显示`--`；每轮最多提交一帧，合并最新字段，身份恢复／变化后有限重绘并保留`MyUIInit()`人工入口，失败不影响裁判接收。WSL Debug／Release全量CTest各486/486，ASan／UBSan专项31/31；UI开启的哨兵固件Debug／RelWithDebInfo均构建通过。主RAM占用99.80%／99.77%（仅余256／296字节），后续新增静态数据前需复查；无真实裁判波形或客户端显示证据。详见[任务记录](../docs/workflow/tickets/MC02-0095.md)、[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)及[学习笔记20](../docs/学习笔记/20-SP固定帧与CRC校验.md)。
- [ ] **MC02-0096** [enhancement] [ready-for-agent] 配置化遥控手感与有期限操作事件。验收：配置摇杆中位／端点／死区／可选曲线并校验，默认线性，标定不放宽非法协议帧；连续快照与有期限事件分开，不重发续期或依赖 uint8 次数取模。保留键鼠租约、两帧全松开及统一安全手势，裸板观察原始／处理后输入，关联0003／0064／0070、MSG-05／06，不新增遥控协议。 详见[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)。
- [ ] **MC02-0097** [enhancement] [needs-triage] 有界LCD绘图与刷新结果。验收：保留单显示任务和静态行缓冲，初始化、字符串、字模、坐标、数值及发送有界校验并反馈结果，绘图成功才确认缓存，失败辅助降级；按任务预算验证。保留 LCD-06／07 实物待验和0046历史，不新增趋势、GUI、全屏缓存、多屏或全局 SPI 平台。详见[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)及[实施记录](../docs/workflow/tickets/MC02-0097.md)。 无限期暂停，等待用户明确恢复。
- [ ] **MC02-0098** [enhancement] [needs-triage] LCD只读故障页面与标定确认。验收：复用健康／姿态／裁判只读快照及有效性，单一所有者管理页面／冻结，新严重故障解除冻结并跳故障页。运行可进入标定确认页，确认后框架失能并检查既定静止／关热／维护条件，由 IMU 任务执行，分别反馈请求／执行／结果；不自行授权，参数编辑仍诊断串口。关联0065、LCD-14、0097。 详见[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)。 无限期暂停，等待用户明确恢复。
- [x] **MC02-0099** [enhancement] 同源CMSIS-DSP最小源码构建。验收：固定 CMSIS_5 5.7.0 commit a65b7c9a3e6502127fdb80eb288d8cbdf251a6f4 的 DSP1.7.0，同源头、所用9个 C 文件及必要表替代实际构建的不明 .a／重复头。固件浮点 ABI 匹配、无 fast-math，DSP 目标启用矩阵检查；Linux／WSL 真实运算验证矩阵／三角函数，求逆独立工作区、成功提交，失败不改旧结果。关联0020／0076／0078／0080，非整体系统库升级。 详见[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)、[本轮详情](../docs/workflow/tickets/MC02-0099.md)。 验收完成：软件提交`6b84cca`；WSL Debug／Release各123/123、Windows子集各25/25、六种禁热固件及ELF／非法配置／增量检查通过。裸板verify、参数逐字节保留及60.33秒被动观察通过，12064帧CRC正确且四元数有限，滤波有效、IMU递增、禁热／输出隔离、无新增复位迹象；发送0帧。
- [x] **MC02-0100** [enhancement] 只读观测整合与旧探针脚本退役。验收：完成运行中有限只读观测、Build ID与固件身份核验、报告生成、旧入口退役及文档迁移，并通过WSL主机、ARM构建和禁热裸板回归。软件工具最终修复后WSL Debug／Release各292/292；10种固件构建和隔离检查通过。匹配ELF烧录verify通过，整片Flash备份及参数区前后逐字节一致；24V/0.5A配置下连续只读85秒，SP状态帧17,035个、CRC及四元数检查通过，2份30秒性能报告共60样本且可从JSONL重算，错误ELF在业务字段读取前拒绝。启动日志含一条无时间戳历史HardFault记录；观测期间无新增复位迹象，未发送控制帧，未测物理输出引脚。详见[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)与[任务记录](../docs/workflow/tickets/MC02-0100.md)。
- [x] **MC02-0101** [enhancement] 双协议禁火测试帧与输入工具对齐。验收：vision_sim.py支持SP/V2最小瞄准帧，显式端口、度到弧度转换和有限写期限；mode 2拒绝，串口忙／短写／超时／错误均停止且不重试。DT7设备身份、输入租约、两帧全松开保持；窗口显示实际端口，180秒仅约束回放。WSL Debug／Release全量CTest各362/362，专项工具测试10/10与16/16，SP及V2 ARM固件构建通过；未连接硬件。详见[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)、[教学笔记](../docs/学习笔记/20-SP固定帧与CRC校验.md)及[任务记录](../docs/workflow/tickets/MC02-0101.md)。
- [ ] **MC02-0102** [enhancement] [ready-for-agent] 设备监听与字模生成工具维护。验收：USB-CAN 监听仅维护已核对私有格式，校验类型／长度／DLC／ID，读取有界、异常有结果，不冒称通用 CAN 或主动收发。字模工具支持明确字体／输出路径，先校验再交付整组，字符／枚举／字节可重复核对并保留来源；不扩无用字库，保留 LCD-10，关联0026／0085／0097。 详见[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)。 LCD 字模工具部分无限期暂停。
- [ ] **MC02-0103** [enhancement] [ready-for-agent] CI及本地同格式构建归档。验收：CI 可下载与本地同格式构建包，含 ELF／HEX／BIN／map、构建／车型／平台／配置身份、工具链和校验信息，可匹配旧现场；保留 Debug／Release、非法配置及禁热隔离检查。VSCode／OpenOCD／可选 Ozone 指向匹配产物，个人路径／探针／会话分离，失败不伪装成功，不自动上硬件。关联0020／0068、BUILD-02。 详见[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)和[实施记录](../docs/workflow/tickets/MC02-0103.md)。
- [ ] **MC02-0104** [enhancement] [ready-for-agent] 独立裁判模拟器的固件对齐验证。验收：与独立 tools/referee_sim 的 [REFSIM-0001](../tools/referee_sim/TODO.md) 关联，各仓库自管状态；锁定2026 V2.0.0，修正文档旧固件描述，建立已核对字节向量、错误帧、分组失联／恢复、功率／热量及 UI 场景与裸板流程；模拟器修复必要串口写时限／短写结果，两端按 SHA 关联。只登记不运行串口／GUI／MQTT，不新增 GUI／CLI／MQTT 功能，关联0022／0026／0079／0094／0095。 详见[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)。
- [ ] **MC02-0124** [enhancement] [needs-triage] 评估并接入 H723 CORDIC 数学加速。验收：先与用户确定适用函数、精度、耗时和多任务共享策略；比较现有 CMSIS-DSP 三角函数与定点输入转换的结果、范围和性能，明确忙、超时及失败处理。通过本机回归及对应裸板测量后再决定是否在控制中启用；关联 MC02-0086、MC02-0099。
- [ ] **MC02-0125** [enhancement] [needs-triage] 评估并接入 H723 FMAC 滤波加速。验收：先与用户确定适用滤波器、精度、耗时和多任务共享策略；对照现有浮点滤波验证定点系数量化、溢出、输出误差和稳定性。通过本机回归及对应裸板测量后再决定是否在控制中启用；关联 MC02-0086、MC02-0077。

## 2026-10-04：TB47S／6S 裸板供电安全审查

证据与测试边界见 [6S 上电安全审查](../docs/history/reviews/6S上电安全审查_2026-10-04.md)，规格见 [供电审查规格](../docs/workflow/specs/6s-power-on-safety-audit.md)。当前没有外部可控限流，不进行电池直连验收。以下软件缺口并不意味着此次已经发生起火、回灌或硬件损坏；硬件条件仍需验证。

- [x] **MC02-0033** [enhancement] 完成 TB47S、LCD、USB、调试器接线范围下的整工程供电安全审查。验收：报告包含源码基线、官方硬件依据、跨模块证据、阻断条件和验证边界，问题纳入本 TODO，学习资料更新并提交 Git。验证：现有 SP 协议与控制主机 CTest 1/1 通过；本次不改运行固件，不上电、烧录或停核。
  交付追踪：[审查提交 4fb5f48](https://github.com/la-defense/mc-02_framework/commit/4fb5f48)、[中文提交约定 f2e005d](https://github.com/la-defense/mc-02_framework/commit/f2e005d)、[供电审查 PR #2](https://github.com/la-defense/mc-02_framework/pull/2)。2026-10-05 已提交差异的 Standards／Spec 两轴复核均为 0 项发现；PR 基于 `workflow/adopt-engineering-learning`，依赖工作流 PR #1，尚未合并。安全结论和修复验收仍分别见报告及下列任务。
- [ ] **MC02-0034** [bug] [ready-for-human] 加热非零时调试 halt 会暂停温控，原固件还会冻结 IWDG，缺少同步加热关闭保证。验收：调试／供电测试配置从启动阶段禁止加热；不把 TIM3 freeze 当成关断；无加热能量的模拟与受控台架证明停核／探针错误后 PB1 不维持有效输出，并记录配置与固件 SHA。软件部分已移除固件 IWDG 调试冻结，改用 DWT 周期计数限制寄存器更新等待；bench_safe 始终禁热。主机覆盖 Debug/Release，但当前无仪表，halt 后电平及探针故障的物理行为待受限台架验收。
- [x] **MC02-0035** [bug] SPI HAL 错误未传播至 BMI088 阻塞采样，加热有效性没有成功采样时间与年龄判定。验收完成：生产路径覆盖 HAL_ERROR、BUSY、超时、部分读取、NaN/Inf 和旧样本；非有限或过期样本立即关热，重复序号不续期；INS 只使用完整、有限且新鲜的样本；HAL tick 暂停由租约保护 SPI 超时。提交：`4a289b0`、`afe436e`、`2307c79`、`f3aff33`、`e423ab4`、`f3ed99a`。Debug/Release 主机 CTest 各 13/13；SPI 并发回归各 54/54；`bench_safe` 与 `robot` 构建通过。未做实体板测试。
- [x] **MC02-0036** [bug] 按需标定与 Flash 长操作跳过温控、放宽看门狗，入口未确保先关闭加热。验收完成：模拟非零 PWM 下标定和参数提交／重置都先关闭并锁定加热；标定仅豁免 INS 最长 15s，Flash 全任务窗口最长 8s 且不能延长外层标定期限；长操作期间发现任务超时后，即使恢复喂狗也保持故障锁存并拒绝结束；保护未注册、操作失败、超时或任务不健康均拒绝旧 PWM 恢复；`ParamReset()` 在擦除成功但保护结束失败时仍返回失败并保留 RAM 缓存；正常结束要求操作后的新鲜 IMU 样本。生产主机 CTest Debug／Release 各 14/14；`bench_safe` 与 `robot` 的 Debug／RelWithDebInfo 固件均构建成功。未烧录或连接实体板。验收细节：[MC02-0036 票据](../docs/workflow/tickets/MC02-0036.md)。提交：`80cf6a3`、`91bc7f9`、`3df7159`；[PR #4](https://github.com/la-defense/mc-02_framework/pull/4)。
- [ ] **MC02-0037** [bug] [ready-for-human] ADC VIN getter 只看 DMA 启动标志，采样停更或 ADC／DMA 故障后仍可能使用旧电压限制加热功率。验收：只发布完整且不超 20ms 的 VIN／按键成对样本；样本未就绪、过期、ADC／DMA 错误或换算配置无效时，加热 PWM 为零且 LCD 不产生伪按键事件；Debug／Release 主机回归通过；按实物修订核实分压、参考和 ADC 适用最大误差后，以有准确度依据的仪表覆盖确认范围并记录误差。软件验收通过；主机 Debug／Release 各216/216，Windows支持子集各154/154，ADC ASan／UBSan 3/3，六种禁热固件、ELF隔离、非法配置及CMake增量检查通过。2026-10-20 裸板基线：烧录前备份整片Flash（SHA-256 `f1c29e0f121723492d642a6c6b7c1a4327b75cd02c13ef1d79669644b5b39b09`），参数区烧录前后逐字节一致（两次 SHA-256 均为 `413f4da1afa9483a6bf156cb7124f05276927eb843ce5d040c85725257120de4`）；匹配 `bench_safe Debug` ELF SHA `beeaa77be1d271b0e04061a62e4069b123eae294a71699f8b8ab5d1363f911cb` 的 OpenOCD verify 成功。COM14 被动观察65.309秒，12999帧CRC正确、CRC错误0、四元数全有限、加热占空比0、无新增复位迹象；没有发送控制帧。12.5V／2A基线下用户报告板端表显12.4V，最终复采30份ADC记录原始值22188–22198、平均换算12.292592V（12.289989–12.295527V，标准差0.001319V）；结果仅属探索数据，DLX890D+准确度／校准、实物修订与电阻参数、ADC最大误差和参考实测仍缺，电流读数也未记录，报告为not-qualified，未升压、不扫点，任务保持开放。详见[任务票据](../docs/workflow/tickets/MC02-0037.md)、[基线数据与误差图](../docs/workflow/tickets/MC02-0037-evidence/README.md)和[学习笔记11](../docs/学习笔记/11-电阻分压摇杆按键.md#73-125v-裸板基线2026-10-20探索性)。 LCD 按键专项验收无限期暂停。
- [ ] **MC02-0038** [bug] [ready-for-human] Error_Handler 与崩溃记录入口缺少独立于 HAL tick／任务／日志的输出先关闭路径，未初始化 ForceOff 也不直接清硬件。验收：初始化中途、关中断、HardFault／二次异常，以及守护任务仍可调度时检测到的任务失活，均在记录／复位前执行有界关断；调度器整体停摆时由 IWDG 复位，重启后 `main()` 的首个用户初始化步骤在 HAL／模块初始化前再次关断。核实主供与外部输出可被关闭的实际边界。软件部分已加入寄存器级关断与写入顺序回归、`main()` 首步启动兜底、异常栈范围校验、Error_Handler 关断顺序及异常重入复位回归；Debug／Release 主机测试通过。本机尚无仪表，PB1 波形和主供实际边界待后续台架验证。初始化分配失败仍由 **R25-10** 跟踪。
- [x] **MC02-0039** [bug] 修复加热故障锁存、恢复门槛和计时边界。验收：50°C 及以上、500ms 温度失效、连续非零 PWM 达 300000ms 均锁存；清故障须通过新鲜 IMU/ADC、温度低于 42°C、VIN 10–30V、序号与长操作状态检查，成功后等待清除后的新样本才可能输出。软件回归：生产温控与 PID 主机 Debug/Release 各 54/54；bench_safe／robot Debug 与 RelWithDebInfo 均以 MC02_ENABLE_HEATER=OFF 构建通过，bench_safe 拒绝启热配置；CI 新增 Release 测试。2026-10-08 裸板回归通过：12.5V、2A 限流、约 0.1A、CV；bench_safe Debug 固件 SHA `1a97492bdc2b83e534c5fa087f80572d0d1df65c`，ELF SHA-256 `F1C62147EA5874A7C1933CC60EF734CA1D0232AF6F90436DF5B943FCDE68352F`。参数区烧录前后逐字节一致；60 秒 COM14 被动采集 12,016 个 CRC 正确的 43 字节帧，CRC 错误 0，四元数全有限且范数 `0.99831349–0.99831375`；三阶段快照均 READY、ID `0x1e/0x0f`、样本有效递增、heater duty=0、IWDG 复位标志与 CRC 错误计数为 0。全程未发送串口数据。烧录及采集证据见 [MC02-0039 票据](../docs/workflow/tickets/MC02-0039.md)，教学见[学习笔记 07](../docs/学习笔记/07-看门狗与复位系统入门.md#114-加热故障为什么需要锁存和新样本恢复)。VIN 精度、PB1 实际电平、温升及加热性能仍由 LCD-09 物理验收跟踪。
- [x] **MC02-0040** [bug] BMI088 温度 11 位二补码没有符号扩展，低于 23°C 的正常样本解码成高温。验收：按 Bosch §5.3.7 统一各采样路径；覆盖原始值 0、1023、1024、2047 及规格端点，2047 得到 22.875°C；标定温度保存不重复缩放。验证：生产解码函数主机回归覆盖四个边界和 `-40°C`／`85°C` 端点；生产标定路径测试通过 `BMI088Register` 运行启动标定和参数提交，验证实例、发布状态及参数元数据均保留 `22.875°C`；分别在标定保存和参数持久化处恢复旧二次换算后测试均失败；host Debug/Release CTest 各 9/9 通过，bench_safe 与 robot 固件构建成功；学习笔记 08 已更新。提交：[3b2c781](https://github.com/la-defense/mc-02_framework/commit/3b2c781e9e4fc7747d992feb70d6b33c4262c2f0)、[ab850c1](https://github.com/la-defense/mc-02_framework/commit/ab850c1)、[029983d](https://github.com/la-defense/mc-02_framework/commit/029983d)。
- [x] **MC02-0041** [enhancement] 完善裸板配置并验收初始化后的引脚与通信隔离。验收：软件回归、禁热固件构建及全部裸板检查通过，LCD 刷新与电机隔离获得人工确认。软件提交 `88ea0e5` 修复禁热 TIM3 初始化将 PB1 切回复用模式的缺口；主机 Debug/Release 各 59/59、工具 17/17、四种禁热固件构建与 ELF 隔离检查均通过。2026-10-09 裸板烧录 verify 与参数逐字节保留通过；60.306 秒收到 12060 个 CRC 正确且四元数有限的状态帧，IMU READY/有效递增、加热 duty=0、无新增复位迹象；五阶段 PB1 推挽低锁存、TIM3 CCR4/CC4E/CEN=0，PC13/14/15 输出低；准确发送 1000 帧中性指令，RX 增量 1000、CRC 错误不增长、停发后全部旧帧及时间清零。用户最终确认电流已回落至约 0.09A 并稳定，C.V 正常亮，LCD 正常刷新且电机全部为 0；软件与本轮裸板验收均通过，任务关闭。曾短时升至 0.115A 的原因未确定，不作为物理精度或温升验收结论。证据及 ELF 哈希见 [MC02-0041 票据](../docs/workflow/tickets/MC02-0041.md)。模拟应用需求由 **MC02-0026** 跟踪，PB1 波形、VIN 精度、温升及主供切换仍由 **LCD-09** 物理验收跟踪。
  - [x] **MC02-0042** [bug] BMI088 启动失败时 INS_Init 在高优先级任务中无限自旋，导致 daemon 失去调度并触发 IWDG 复位。验收完成：生产主机 CTest Debug／Release 各 18/18，bench_safe Debug／RelWithDebInfo 构建通过；USB 裸板烧录校验成功并连续运行 10 分钟，60/60 个被动 SWD 样本的任务监控计数递增、IWDG 标志为 0；加热占空比、TIM3 CCR4／通道使能为 0，PB1 及 PC13/14/15 输出锁存为低，IMU／标定状态无效；COM14 收到 1,015 个 CRC 正确的 43 字节状态帧，坏 CRC 为 0；下行发送 1,000 个 `mode=0` 全零中性帧后 RX 增至 1,000、CRC 保持 0，停发后旧命令按离线超时清零。BMI088 加速度计仍未响应，传感器正常初始化及自瞄另行验收；未接电池，未测量物理电平或输入电压。提交：`2c6abb4`；PR：[MC02-0042 #6](https://github.com/la-defense/mc-02_framework/pull/6)。详见[MC02-0042 票据](../docs/workflow/tickets/MC02-0042.md)。
  - [x] **MC02-0045** [bug] BMI088 加速度计软复位后立即读取 ID，缺少首次 dummy read；初始化寄存器写入未检查 HAL 状态。验收完成：生产 BMI088Register() 路径覆盖复位后 dummy read、两侧 ID、probe/复位/dummy 读写的 HAL_ERROR/BUSY/TIMEOUT 有界重试、失败样本不发布及 --imu 只读快照；bench_safe 与 robot 的 Debug/RelWithDebInfo 构建、主机 Debug/Release 回归通过，代码提交 `ab8fd5f5144eb442a5231adeff38543cbb88e84b`。板上四次 MCU 启动、一次 USB 与主输入均断开的冷启动及 601 秒连续运行均通过，参数区烧录前后逐字节一致。2026-10-08 受控姿态验收通过：静置／倾斜保持／放回各 5 秒、各 1,000 帧，重力方向相对基线变化 `21.154°`，放回误差 `0.253°`；全程 12,775 个 CRC 正确的 43 字节帧，四元数全部有限，范数 `0.998310–0.998318`。前后快照均为 READY、ID `0x1e/0x0f`、样本有效且递增、heater duty=0；IWDG 标志和 CRC 错误计数均为 0。本轮仅被动接收，未烧录、停核或复位；供电轨、SPI 波形及角度精度未测，不代替 LCD-09 的物理供电验收。关联 MC02-0042、HIL-10；细节与证据见 [票据](../docs/workflow/tickets/MC02-0045.md)，教学见[学习笔记 24](../docs/学习笔记/24-嵌入式固件问题定位.md)。
- [ ] **LCD-09** [enhancement] [needs-triage] TB47S／6S 主输入、LCD、USB、板向调试器供电的联合受控上电验收，沿用历史 LCD-09 编号。验收：先核对实物板修订、XT30 输入极性、电池实测电压、调试器供电针序及实际固件 SHA；取得适合板卡的外部能量限制后记录各轨电压、输入电流、元件温升、加热 PWM 低电平和 USB 并供切换；仅裸板且禁止开火，不用现有 halt 快照工具。官方依据见 [硬件核验](../docs/hardware/mc02/MC02-6S供电依据.md)。 无限期暂停，等待用户明确恢复。

## 2026-09-30 复审新增待办

详细证据、影响和验收方法见 [工程复审_2026-09-30](../docs/history/reviews/工程复审_2026-09-30.md)。以下编号只记录本轮新发现；既有问题继续在 [代码审查报告第 16 节](../docs/history/reviews/代码审查报告_MC-02.md#16-任务状态迁移说明) 跟踪。

### P1：上车前关闭

- [x] **R25-01** USB CDC 发送入口检查 class 指针与设备配置态；上电不接 USB、延迟枚举、拔插均不得崩溃。已加入判空/配置态检查并完成固件构建、烧录验证。
- [ ] **R25-02** [bug] [ready-for-human] 补齐视觉接管范围与撤销保护。验收：在线、50ms 年龄、六个字段有限及转换后机械范围共同决定云台/发射接管；缺有效限位配置默认拒绝，越界不钳位；视觉失效清除旧前馈，以本周期取得的有限姿态反馈交接当前有效手动输入，无来源或反馈不可用时中立，非 READY 状态覆盖控制。软件提交 `59f6b4d`：主机 Debug/Release 各 62/62、工具 17/17、四种禁热构建及 ELF 隔离检查通过。2026-10-09 裸板烧录 verify 与参数逐字节保留通过，60.189 秒收到 12036 个 CRC 正确且四元数有限的状态帧；准确发送中性帧 1000 个、RX 增量 1000、CRC 不增长、停发后旧帧/时间清零，IMU READY/有效递增、加热为零、寄存器隔离通过。人工 LCD 验收发现启动黑屏及恢复后异常，由 MC02-0046 跟踪，本轮不能称全部裸板验收通过；电流短时约 0.11A 后回落至约 0.09A、CV。真实机械范围及台架输出失能仍待验收。实施与证据见 [R25-02 票据](../docs/workflow/tickets/R25-02.md)，教学见[学习笔记 22](../docs/学习笔记/22-失联安全与有界等待.md)。关联 R25-06、R25-08、R25-13。
- [x] **R25-03** [bug] 校验遥控完整帧并保护在线恢复。验收完成：仅合法 18 字节帧更新输入、按键历史及 daemon 租约；短帧、超长帧、非法通道/开关/鼠标按键丢弃且不续期；首帧前离线，超时清空并锁存急停，合法帧恢复在线后仍需双开关居中一秒解除；裸板遥控诊断不能 READY。软件提交 `0951f81aa9b546524737df0e52ce08350ab7686a`，主机 Debug/Release 各 73/73、工具 19/19，六种禁热固件构建、ELF 隔离及两个非法配置拒绝检查通过。2026-10-10 首次探针 CMD_INFO 失败记录保留；用户要求继续后整片/参数备份、诊断固件烧录 verify 与参数逐字节保留通过。DT7 关闭启动在线 0、合法计数 0、急停锁存；受控 60.422 秒接收合法计数增加 4302、在线稳定且急停保持。三轮关/开离线延迟 105/109/101ms，重连不自动解除急停，居中后仅 SAFE，双下保持仍禁止使能。最终采集会话接收 202088 个 CRC 正确且四元数有限的 SP 状态帧、发送 0 帧；IMU 有效递增、禁热及寄存器输出隔离正常，无新增复位迹象。首轮拨杆实际居中导致的采集断言失败如实保留，不用于重连急停保持验收。DBUS 无独立 CRC，本项字段检查不称 CRC 校验；电平/波形与整机执行器行为不在此次验收范围。关联 BSPUART-03U1、MSG-05、MSG-06、R25-13；[票据与证据](../docs/workflow/tickets/R25-03.md)，[教学 22](../docs/学习笔记/22-失联安全与有界等待.md)。
- [ ] **R25-04** [bug] [ready-for-human] 关键电机反馈超时后停止相关输出并上报故障。验收：逐路断开关键 CAN 反馈，相关输出在规定超时内停止且故障可读取。
- [x] **R25-05** [bug] 补齐已上报故障位的 READY/失能决策。验收完成：七个定义位均阻止 READY；电机离线/CAN BusOff/倾斜进入 FAULT 并保留使能请求，全部清除后重新计算当前命令；任务超时取消请求，遥控离线/人工急停仍需人工恢复；CALIB 可在前三类故障下进行且输出失能。软件提交 `61b177f91593ed60b0f36911bb783a6c218967e1`，生产 RobotSafety、命令发布及诊断隔离回归通过，主机 Debug/Release 各 77/77、工具 19/19，六种禁热构建与隔离、两个非法配置拒绝检查通过。2026-10-10 整片/参数备份、诊断固件烧录 verify、参数逐字节保留通过；DT7 关闭启动在线 0、急停 1、故障字 1，居中恢复仅 SAFE；双下保持观测 60.176 秒，合法遥控计数增 4285、快照均 SAFE/使能请求 0。全会话 52527 个 SP 状态帧、CRC 错误 0、四元数有限，发送 0 帧；IMU 有效递增、禁热和输出寄存器隔离正常，无新增复位迹象。仅关闭判定范围，真实来源分别由 R25-04、MC02-0047、MC02-0048 跟踪；实车失能与物理电平未验收。见 [R25-05 票据](../docs/workflow/tickets/R25-05.md)、[教学 22](../docs/学习笔记/22-失联安全与有界等待.md)；关联 R25-13、R25-14。
- [ ] **MC02-0047** [bug] [ready-for-agent] 接入 CAN 健康状态及有证据的自动恢复。验收：错误／BusOff 撤销输出和旧控制帧；通信恢复且必需反馈连续有效、当前使能或自主资格及核心条件成立后才恢复，判据／等待时长配置。单板人工恢复已接入。摇杆和键鼠分别使用车型与协议中较短的期限，尝试清除前再次按原始输入时刻核对。最终清除被拒绝时重新等待反馈稳定和之后的新人工输入。云台反馈即使在两轮检查之间中断又恢复，也会重新等待稳定反馈和新指令，解除故障前复核原反馈。单板底盘在软件 CAN 发送前复核停止代次、反馈间断、方向来源和最早截止点。底盘重新启用后，停止前排队的旧目标仍保持撤销。已绑定整车反馈时，驱动发现单轮反馈失效即撤销整组底盘许可，其他 CAN 分组的旧帧也判失效。底盘 DJI 接收拒绝迟到旧帧和出队时已过期的积压，保留原轮速与在线期限，并记录恢复前的反馈间断。哨兵 100 ms 为待实测候选值且尚未启用；正式自主来源待接入，硬件发送结果不明确时仍隔离至重启。生产错误注入覆盖关断／新命令／恢复，实际总线验证另提供证据；关联 MC02-0056、MC02-0060，范围见 [范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)、[实施记录](../docs/workflow/tickets/MC02-0047.md)和[本机验证](../docs/workflow/tickets/MC02-0047-evidence/README.md)。
- [ ] **MC02-0048** [bug] [needs-triage] 建立倾斜阈值配置与可信姿态故障来源。验收：明确坐标系、阈值、回差及采样新鲜度，缺失/非法配置保守处理；生产测试与实车台架证明倾斜故障上报/恢复符合配置。判定规则由 R25-05 提供；本轮不使用模拟阈值替代真实参数。
- [ ] **R25-06** [bug] [ready-for-human] 每周期明确选择发射命令来源，覆盖遥控器、键鼠、视觉切换及撤销。验收：mode 2→1 保留摩擦轮但停止装填；撤销、过期、断连及非法视觉数据采用当前有效手动输入，无来源或非 READY 时中立；真实发射台架最终确认。软件提交 `5c64ed0ea8639012fd51ea468e4ca195545370aa` 补齐生产任务/策略/安全/消息发布回归，新场景通过，未改生产控制规则；主机 Debug/Release 各 79/79、工具 21/21，六种禁热构建、ELF 隔离及两个非法配置拒绝检查通过。2026-10-10 裸板烧录 verify、参数逐字节保留通过；DT7 关闭启动离线/ESTOP，居中仅 SAFE，双下 60.274 秒始终使能 0，合法帧增 4289；全会话 68684 个 SP 状态帧、CRC 错误 0、四元数有限、发送 0 帧，IMU/禁热/寄存器隔离正常，无新增复位迹象。实际执行器未验收，不提前关闭；见 [R25-06 票据](../docs/workflow/tickets/R25-06.md)、[教学 22](../docs/学习笔记/22-失联安全与有界等待.md)。关联 R25-02、R25-13、MC02-0049、VIS25-0005。
- [x] **MC02-0049** [enhancement] 完成独立 DT7 自动键鼠转发与输入租约保护。验收完成：list/replay/live、固定设备身份、180 秒上限、失焦/退出释放、错误停止；仅授权输入用于命令选择，150ms 租约、重复/回退不续期、两份递增全松开心跳恢复、撤销清除 E/F 边沿，保留有效遥控/视觉。软件提交 `5d0e6968a84a5330c5d3ac3f0c15de68a97a8586`；WSL Debug/Release 各 87/87、工具 37/37、六种禁热构建及隔离/非法配置检查通过。2026-10-11 Z 透传、租约诊断固件烧录 verify、参数逐字节保留通过；首帧前离线/急停，居中仅 SAFE，双下 60.263 秒禁止 READY。固定回放与实时输入、253 份失焦暂停清零观测、显式重启和退出通过；三轮实际拔 DT7 USB 后无线仍在线，最后有效心跳至撤销为 154/151/153ms，授权键鼠和 E/F 清零，人工接回后全松开握手接受新操作。两段 HIL 共 300746 个有效 SP 状态帧、CRC 错误 0、四元数有限、COM14 发送 0；IMU/禁热/输出寄存器隔离正常。最终 DT7 关闭后 106ms 离线清零并锁存急停，采集与工具已结束。保留旧残留失败证据，不将本轮外推为执行器、输入精度或物理测量验收；R25-06 仍待台架。见 [票据](../docs/workflow/tickets/MC02-0049.md)、[协议调查](../docs/workflow/tickets/MC02-0049-协议调查.md)、[教学 22](../docs/学习笔记/22-失联安全与有界等待.md)，关联 MSG-05、R25-06。
  2026-10-11 MC02-0049 第一阶段：提交 `2d59b085284c67d3720884c29abd091fe79ba9b9` 增加最后合法 DBUS 的原始 Z 诊断、固定只读观测和有限 Z 编码；WSL 主机 Debug/Release 各 81/81、工具 34/34、六种禁热构建及隔离/非法配置检查通过。已新备份整片及参数，烧录 Z 观测诊断固件并 verify，参数逐字节保留；首帧前离线/急停、居中仅 SAFE、IMU/禁热/输出隔离及 SP 检查通过。等待期间一次遥控超时使急停重新锁存，阶段中止且未发送；用户重新居中后新只读轮次通过，六组 Z 及重复值保真，停止发送一秒 Z 自动归零；13770 个 SP 帧 CRC 正确、四元数有限。透传门槛通过，开始第二阶段租约实现；板上仍仅观测固件。用户已选择仅撤销键鼠来源和两份递增全松开心跳恢复，细节见票据。
  第二阶段软件提交 `5d0e6968a84a5330c5d3ac3f0c15de68a97a8586` 实现独立 150ms 键鼠租约、两帧递增全松开恢复、每周期原子授权快照和到期清除边沿；保留有效遥控/视觉，不新增急停。工具 33ms 心跳、跳零回绕、握手丢弃旧操作及正常退出零心跳；WSL Debug/Release 各 87/87、工具 37/37、六种禁热构建和隔离/非法配置检查通过。2026-10-11 新备份整片/参数，租约诊断固件烧录 verify 和参数逐字节保留通过，板上已为 `5d0e696`，ELF SHA256 `d018185b101c6b28308b264994d6d2e7532a0ff51c3c9724a5de6f8f338fdc3a`。首帧前离线/急停、使能零、IMU/禁热/输出隔离及 659 个 SP 状态帧检查通过。后续回放/live、失焦/退出和三轮真实 USB 断连均通过，离线汇总 `mc02-0049-lease-acceptance-20261011.json` 校验日志、握手、时限和参数一致；部署阶段记录提交 `1c5a5c7`，完整验收见票据。证据前缀 `build/flash-tools/mc02-0049-lease-*`。
- [x] **MC02-0050** [enhancement] 完成 DT7 键鼠客户端独立私有 GitHub 仓库发布。验收完成：从 `5efa845` 提取明确文件清单，运行逻辑 AST 不变，测试只调整导入路径；全新虚拟环境安装、15/15 独立测试、示例 dry-run 和 12 个本地文档链接检查通过。独立代码提交 `6dc0388cbac1007fcc36761064d263823b9c3059` 已上传，GitHub API 与 Git 远端 SHA 核对一致、private=true；Windows/Ubuntu × Python 3.11/3.13 四组 CI 成功。客户端包含中文说明、协议/固件对接及教学资料、示例、MIT 许可和测试；没有上传固件、参数备份或板上原始日志。客户端仓库为 [la-defense/dt7-keymouse-client](https://github.com/la-defense/dt7-keymouse-client)，关联其 DT7-0001；现有 tools 快照保留兼容，不推送固件仓库。记录见 [票据](../docs/workflow/tickets/MC02-0050.md)、[教学 22](../docs/学习笔记/22-失联安全与有界等待.md)。
- [x] **R25-07** [bug] 修复底盘跟随计算与速度限幅。验收完成：跟随使用浮点绝对值，显式配置的底盘角速度与四轮电机轴转速限幅通过生产计算和任务测试；配置缺失、非法模式/参数及非有限数据均停止四轮并清零目标。WSL 主机 Debug/Release 各 90/90；bench_safe、robot、rcdiag 的 Debug/RelWithDebInfo 六种禁热固件构建和 ELF 隔离检查通过；两种非法配置均拒绝。未烧录。真实底盘模型、几何和速度参数确认转 APP-10。实施与教学见 [R25-07 票据](../docs/workflow/tickets/R25-07.md) 和 [学习笔记 22](../docs/学习笔记/22-失联安全与有界等待.md)；关联 R25-11、R25-15、APP-10。 代码提交：6896a520a63fdb8520b0a42050aa4eba890f7527。
- [ ] **R25-08** [bug] [ready-for-human] 从实车配置加载俯仰机械限位并执行钳位，拒绝非法视觉角度（与既有 APP-10 合并）。验收：配置边界、超界、缺失配置均有测试，台架角度不越机械限位。三轴构型的软件部分已落地：限位非法时不登记电机，pitch 越界钳到配置上下限，非有限目标停止整组；两轴构型尚未迁移，实车限位数值与台架角度仍待现场确认，见 [MC02-0058 记录](../docs/workflow/tickets/MC02-0058.md)。
- [ ] **R25-15** [bug] [needs-info] 接入裁判功率、热量、冷却及弹速限制。验收：保持请求射速，热量不足／机构未就绪暂停供弹；缓冲失效但上限／供电许可有效时只用配置保守余量且无缓冲额外功率，上限／许可过期不得沿用该降级授权。失联／故障／恢复覆盖生产回归，限值／机构／模型待补，保留 APP-07 归并，关联0059／0081／0094。V2 导航继承功率上限／供电许可及缓冲的独立期限，并分别复核普通供电和两组共同恢复的时刻。缓冲失效不刷新普通供电恢复记录。新鲜的 0 J 立即撤销缓冲授权，保留仍有效的普通供电上限与许可。上限下调会撤销旧编号，两类功率报文均拒绝迟到的同类旧帧。裁判供电中断后，底盘、电机计算和软件 CAN 提交前均拒绝旧供电区间。供电区间复核使用进入裁判临界区后确认的时间，避免误撤销新帧或延用已过期授权。实际普通供电限功率仍待可信模型、保守余量和实测参数。见[本机验证](../docs/workflow/tickets/MC02-0057-evidence/README.md)和[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)。

### P2：稳定性与结构

- [x] **R25-09** USB 异步发送使用完成回调或双缓冲，检查 `USBD_BUSY` 并统计丢帧；发送期间不得改写正在使用的缓冲（与既有 VISION-07 合并）。CDC 忙时拒绝提交，改用 CDC 持久缓冲，并增加成功/丢帧计数；已构建、烧录验证。
- [x] **R25-10** [bug] 修复实际启动链路中的注册容量、分配、底层启动与任务创建失败传播；失败时锁存初始化故障并保持失能。原始验收记录所列 Debug/Release 94/94 保留为历史，但 Release 中使用 `assert` 的检查会被 `NDEBUG` 移除，不能据此证明相应行为执行。2026-10-12 经 R25-13 将检查改为始终生效的 `TEST_CHECK` 后，当前全量主机 Debug/Release 各 102/102；其中包含 R25-10 生产注册和初始化失败回归。其余原裸板验收、参数区保留、BMI088/禁热/任务监控及中性指令结果仍有效。详细证据见 [R25-10 票据](../docs/workflow/tickets/R25-10.md) 与 [R25-13 票据](../docs/workflow/tickets/R25-13.md)。未覆盖的可选驱动继续由 MC02-0051 跟踪；远端 Actions 未作为本轮验收门槛。
- [x] **R25-11** [bug] 控制消息采用 50ms 新鲜度快照；CAN/UART/VCP 保留入队时间，CANComm 校验完整帧及 CRC8，视觉和底盘/云台/发射/命令路径过期时撤销控制；单发/三连发等待新 `LOAD_STOP` 后才能恢复。原始验收记录的 Debug/Release 99/99 保留为历史，但 Release 中部分 `assert` 检查受 `NDEBUG` 影响而未执行。2026-10-12 经 R25-13 修复后，当前全量生产主机 Debug/Release 各 102/102，包含消息新鲜度、CANComm、控制过期及发射恢复回归。六种禁热构建与 ELF 隔离、非法配置检查仍通过；未烧录，实际执行器失能留待台架验收。见 [R25-11 票据](../docs/workflow/tickets/R25-11.md)、[R25-13 票据](../docs/workflow/tickets/R25-13.md) 与 [学习笔记 22](../docs/学习笔记/22-失联安全与有界等待.md)。
- [x] **MC02-0052** [bug] 删除未定义零长度 `shoot_feed` 话题注册、订阅和发布，恢复生产 `RobotCMDInit()`/`ShootInit()` 初始化；回归包含在 R25-11 主机 Debug/Release 与六种禁热固件验证中。见 [MC02-0052 票据](../docs/workflow/tickets/MC02-0052.md) 与 [学习笔记 18](../docs/学习笔记/18-一条日志的旅程.md)。
- [x] **R25-12** [enhancement] 复核静态缓冲、各任务栈余量和已测场景最大耗时，并检查是否需要拆分电机协议解析；合并旧 CORE-10。两个32KiB W25Qxx测试缓冲当前由链接器回收，未计入RAM。验收完成：WSL Debug/Release各291/291、探针工具30/30、CAN/DJI ASan/UBSan 2/2；10种ARM禁热配置及ELF隔离通过。bench_safe裸板连续被动观察65.245秒，10/10任务表未截断，最小历史剩余栈为defaultTask 48/128 word（192B）；各指定任务最大主体耗时及调用数已记录。13,047个43字节SP状态帧CRC全部正确、视觉模式均为0、四元数有限、加热关闭、急停锁存且未请求使能、无看门狗复位迹象。烧录后参数区逐字节保留。详见 [R25-12票据](../docs/workflow/tickets/R25-12.md)；测量值是本场景最大观测值，不是WCET或通用栈安全阈值。
- [x] **R25-13** [enhancement] 修复 Release 主机回归检查并清理本轮项目告警。已将机械角度、发射切换、底盘运动学测试和遥控/注册/消息新鲜度等回归纳入 CTest；全量 Debug 与 Release 各 102/102，含检查器负向控制；Python 工具 40/40，课程练习 4/4。修复 `DWT_ProbeDone` volatile 类型、LCD 字模层级（字节对照不变）、有界文本复制、未使用变量及 EKF 快速反平方根严格别名/主机越界读取；主机 Flash 地址转换显式使用 `uintptr_t`。Windows bench_safe/robot Debug/RelWithDebInfo 4 种构建无项目告警，WSL 三配置六种禁热固件构建与 ELF/非法配置检查通过；Windows/WSL Ninja CMake 自动更新回归通过，TODO 与练习检查通过。按用户选择取消远端 CI 验收，不烧录；详细命令与日志见 [R25-13 票据](../docs/workflow/tickets/R25-13.md)。关联 MC02-0053；教学见学习笔记 01、21。
- [x] **MC02-0053** [bug] 修复 `NDEBUG` 移除标准 `assert` 导致 Release 回归假通过，以及检查表达式中的副作用调用随断言被删除。主机测试统一使用始终执行的 `TEST_CHECK`，注册、快照、队列和初始化接口先调用再检查；正向/负向控制验证检查器行为，故障注入同时拦截 `malloc`/`calloc`。全量 Debug/Release 各 102/102，通过。见 [MC02-0053 票据](../docs/workflow/tickets/MC02-0053.md) 与 [R25-13 票据](../docs/workflow/tickets/R25-13.md)。
  2026-10-04 供电审查补充验收范围：CI 还需使用生产逻辑验证 MC02-0034～0040 的加热关断、BMI088 成功／新鲜度、ADC 停更、CALIB／Flash 入口、异常出口和锁存恢复；课程模拟与现有 SP 主机测试不能代替这些回归。证据见 [6S 审查](../docs/history/reviews/6S上电安全审查_2026-10-04.md)。
- [x] **R25-14** [bug] 审核跨任务共享的命令、传感器状态和消息中心队列，按生产者/消费者选择临界区、队列或双缓冲。已记录共享数据清单及同步策略；Safety、遥控器／Daemon、消息中心事件FIFO及DWT时间轴通过真实 pthread 并发测试，WSL Debug／Release 全量各365/365、ASan／UBSan并发专项4/4；bench、rcdiag及三种robot角色 Debug／RelWithDebInfo 共10种ARM禁热固件构建通过。本轮仅主机和固件编译验证，不连接硬件；遗留指针及诊断字段限制已记录。见 [R25-14票据](../docs/workflow/tickets/R25-14.md) 与 [学习笔记14](../docs/学习笔记/14-原子操作与临界区入门.md)。
- [ ] **MC02-0032** [enhancement] [ready-for-human] 修复 CMake 源文件和头文件目录 glob 在已有 Ninja 构建目录中漏检变化的问题。验收：Windows/WSL 增量回归、主机 Debug/Release、六种禁热固件及 ELF 检查通过；GitHub Actions 在新提交上通过后关闭。本机证据见 [MC02-0032 票据](../docs/workflow/tickets/MC02-0032.md)，远端 CI 尚未触发。
- [ ] **MC02-0051** [bug] [needs-triage] 审查 R25-10 未覆盖的可选/未启用驱动初始化路径：IIC、GPIO 中断型 BMI088、TFmini、IST8310、LED、Servo、LK/HT/DM/XM 电机、PowerManager 与 RLS。验收：逐项确认当前是否进入任一固件配置；实际启用项补参数、容量、分配、底层启动和组合回滚检查及主机故障注入；确认未使用项后记录移除或未来启用前置条件。关联 R25-10。本轮实际选中项按对应任务推进；IST8310、TFminiPlus、OLED、HC05 等仅保留未验证和启用前置条件，暂缓主题不因审查而恢复。本轮 MOTOR-03 已覆盖 DM 注册回退和任务创建回收；DM 尚未接入平台源码清单及任务派发，车型选用时明确拒绝，启用前需完成平台适配及相关验证，关联 MC02-0073。其余可选驱动仍待逐项审查，见 [实施记录](../docs/workflow/tickets/MOTOR-03.md)。

## 2026-10-08：旧代码审查清单归并

旧代码审查报告的未关闭项目已逐条对照本清单。明确重复项映射为：`CORE-10` → `R25-12`；`CORE-04` → `R25-12`（仅在大缓冲重新进入链接产物时处理）；`APP-07` → `R25-15`；`APP-08` → `R25-07`；`VISION-07` → `R25-09`。其余旧项保留原编号并标记 `needs-triage`，先核验当前源码和硬件条件，再决定实施或关闭。

- [x] **MOTOR-01** [bug] 修复 LK9025 闭环反馈源和 PID 选择错误。验收完成：角度环读取 `total_angle`，速度环使用独立 `speed_PID` 和 `speed_feedback_source`；固定数值、CAN 小端帧、失败零输出／恢复、ASan／UBSan、六种禁热固件及 ELF 隔离检查通过。见[实现与验证记录](../docs/workflow/tickets/MOTOR-01-02.md)。
- [x] **MOTOR-02** [bug] 修复 HT04 速度环误用角度反馈源的问题。验收完成：速度反馈独立由 `speed_feedback_source` 选择，角度与速度来源的四种组合、单位换算、前馈、失败零力矩／恢复及本机回归通过。见[实现与验证记录](../docs/workflow/tickets/MOTOR-01-02.md)。
- [x] **MOTOR-03** [bug] 修复 DM 力矩反向／限幅未作用于编码值的问题，并整理失能初始化与失败回退。验收完成：生产任务在反向和限幅后才编码；协议边界、完整零力矩帧、注册与任务创建失败回退、停止／命令交错及多实例均有回归；WSL Debug／Release、ASan／UBSan、六种禁热固件、ELF隔离、非法配置及CMake增量检查通过。Windows原生构建不属于本仓库验收要求。无开发板或电机测试；详见 [MOTOR-03 记录](../docs/workflow/tickets/MOTOR-03.md)。
- [x] **BSPUART-03U1** [enhancement] 统一 UART 只读接收块与协议分帧接口。验收：回调交付实际长度、原RxEvent时间、连续性编号及context，队列直接借用到回调返回；裁判/SP支持跨块、多帧、CRC失败后继续找头，丢块/错误/重启清残帧，坏帧不发布、不续期；DR16保持独立18字节要求及原安全恢复规则。WSL Debug/Release各156/156、Windows支持子集各67/67、地址/未定义行为检查28/28；六种禁热构建、ELF隔离、非法配置拒绝、UART编译选择及CMake增量检查通过，未连接硬件。MC02-0061、MC02-0062、MC02-0094及舵机实际接入保持原范围；[规格](../docs/workflow/specs/robomaster-framework-evolution.md)、[实施与验证](../docs/workflow/tickets/BSPUART-03U1.md)。
- [x] **BSPSPI-03** [bug] 统一三个 SPI 收发入口的总线占用、片选及错误释放。验收完成：阻塞等总线1000μs／HAL 2ms，异步遇忙拒绝；总计4个设备、回调按使用者和类型派发、20ms默认期限及10ms协作检查，停止确认后释放，停止失败隔离。WSL Debug／Release各200/200、Windows支持子集各136/136、SPI ASan／UBSan 14/14、六种禁热固件及ELF／非法配置／增量检查通过；仅本机，无板上波形或DMA物理时序结论。见[实施证据](../docs/workflow/tickets/BSPSPI-03.md)、[教学03](../docs/学习笔记/03-非阻塞通信与CAN收发技术细节.md#13-spi-超时后为什么不能立即交给下一个设备bspspi-03)。
- [x] **BSPIIC-01** [bug] 修复 I²C 注册重复分配、配置校验及注册表容量不一致，并让 TFmini/IST8310 在登记失败时回滚候选对象。验收完成：分配计数确认成功登记仅分配一个实例；空参数、空句柄、非法地址/模式、重复、分配失败及第9项拒绝均不覆盖旧对象或消耗槽位；同句柄不同地址、不同句柄同地址和0x00/0x7F边界通过；两个调用方覆盖外层分配、I²C 分配/重复/容量失败，并确认失败不延时、不登记GPIO、不访问设备。WSL Debug/Release 各161/161，Windows支持子集各72/72，ASan/UBSan 33/33；六种禁热固件、ELF配置、非法选项拒绝及CMake增量检查通过。按 `arm-none-eabi-size` 比较 e9 基线，六种配置的 text+data 变化为−128～−136 B，data+bss 不变；本轮未连接开发板。见 [BSPIIC-01任务记录](../docs/workflow/tickets/BSPIIC-01.md) 和 [学习笔记03](../docs/学习笔记/03-非阻塞通信与CAN收发技术细节.md)。
- [x] **BSPMISC-02** [bug] 核查 PID 积分限幅辅助函数中的静态临时状态。验收：多个 PID 实例交错调用时互不影响，生产函数回归覆盖调用顺序变化。 验收完成：软件提交 `1b10845`，WSL Debug／Release 各112/112、Windows 可移植子集各14/14、六种禁热固件及 ELF／非法配置检查通过；裸板烧录 verify 与参数逐字节保留通过，60.22秒被动收到12042个 CRC 正确且四元数有限的状态帧，发送0帧，IMU递增、禁热／输出隔离及无新增复位迹象检查通过。见[实施与证据](../docs/workflow/tickets/MC02-0015.md)和[教学23](../docs/学习笔记/23-Ozone辅助PID调参.md)。真实闭环及加热性能不在本轮验收范围。
- [x] **BSPMISC-03** [bug] 修复旧float_rounding的负数、半数边界和静态临时状态。验收完成：MathRoundI32取最近整数、半数远离0，检查int32_t范围后转换，无共享临时状态；正负边界／非有限值／交错及Linux并发回归通过，Debug／Release检查均生效。与MC02-0076共用[实施证据](../docs/workflow/tickets/MC02-0076.md)和[教学24](../docs/学习笔记/24-嵌入式固件问题定位.md#纯数值入口的范围重叠和失败输出mc02-0076bspmisc-03)，本轮仅本机验收。
- [x] **BSPMISC-06** [bug] 修复 WS2812 初始化占用 ADC 按键的 PA5。验收完成：ADC1 通道19继续使用 PA5；WS2812 只将 PA7配置为 SPI6 MOSI，SPI6 SCK不映射到 GPIO。生产初始化主机测试修改前失败、修改后通过；WSL Debug／Release全量各419/419及10种 ARM 固件构建通过。未验证实际灯珠波形，详见[任务记录](../docs/workflow/tickets/BSPMISC-06.md)和[学习笔记25](../docs/学习笔记/25-引脚与外设资源冲突.md)。
- [ ] **BSPMISC-07** [enhancement] [needs-triage] 核查历史报告提出的 SPI 时序问题是否仍可复现。验收：记录当前配置、目标外设规格及逻辑分析仪波形；确认满足时序，或提交修复和复测结果。
- [x] **BUILD-02** [enhancement] [ready-for-agent] 统一为唯一 CMake 构建入口，替代双入口维护方案。验收完成：删除根 Makefile 和对应编辑器任务，按平台／车型显式选择源码及头依赖；干净／增量构建选择一致，非法组合和缺失依赖明确拒绝，未选模块不进入编译及链接。WSL 主机测试、10种主固件、附加配置、角色／ELF隔离和10种增量变化场景均通过。保留 MC02-0032 的远端 CI 待验状态。详见[任务记录](../docs/workflow/tickets/BUILD-02.md)及[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)。
- [x] **CORE-03** [bug] [ready-for-agent] 将 `BSPInit()` 实现移出公共头，消除多源文件链接时的多重定义。验收：公共头只声明接口、单个源文件提供定义；两个独立调用源文件共同链接生产实现，启动顺序及参数回归通过。详见[验收记录](../docs/workflow/tickets/CORE-03.md)。
- [x] **BSPMISC-08** [bug] 修复 `Float2Str` 舍入、进位及数组容量检查。验收完成：固定三位小数、最近千分之一且半数远离0，零统一为0.000；检查输入及结果范围，任何失败保留数组原字节。生产接口覆盖正负数、半数两侧、进位、极值、容量及独立数组交错／并发，27035个binary32位形与独立Decimal参考相符。WSL Debug／Release各173/173、Windows支持子集各109/109、ASan／UBSan 4/4通过；六种禁热固件、ELF隔离、非法配置拒绝及CMake增量检查通过，Flash／RAM变化均为0。本轮仅本机验收，见[任务记录](../docs/workflow/tickets/BSPMISC-08.md)和[学习笔记18](../docs/学习笔记/18-一条日志的旅程.md#10-把浮点数写成三位小数文字bspmisc-08)。
- [x] **MOTOR-04** [bug] 修复 LK9025 注册重复分配与失败资源清理。验收完成：输入配置保持不变；每个 LK 实例只分配一次；PID、Daemon、CAN 按顺序准备，后续失败逐级回滚；每总线最多4个、总计最多12个，重复编号不占资源。WSL Debug／Release 各169/169，ASan／UBSan 注册与回退场景通过。见[任务记录](../docs/workflow/tickets/MOTOR-04-05.md)。
- [x] **MOTOR-05** [bug] 修复 LK9025 跨 CAN 总线发送归属和编号槽位。验收完成：每条已注册总线独立用 `0x280` 提交一帧；反馈 ID 按编号设置，1～4号固定映射四个小端槽；稀疏／乱序注册、停止、数值失败、忙和 HAL 错误均有主机回归。Windows Debug／Release 支持子集各105/105通过；六种禁热固件、ELF隔离、非法配置拒绝及 CMake 增量检查通过。未连接硬件，实际电机行为未验证。见[任务记录](../docs/workflow/tickets/MOTOR-04-05.md)。
- [x] **MOTOR-06** [bug] 修复舵机实例注册索引及 DMA 发送缓冲区共享问题。验收：稀疏 ID 注册不会解引用空槽，多舵机并发发送不会改写传输中的缓冲区。
- [x] **MISC-03** [bug] 修复 TFmini 接收请求超过数组容量的问题。验收完成：按 TFmini Plus 用户手册表 8，将毫米响应长度统一定义为 9 字节并用于成员缓冲区和 `IICReceive()`；生产接口回归覆盖 3 字节短响应、完整 9 字节响应及 11 字节可用源数据，确认 HAL 请求长度固定为 9、字段偏移兼容且数组后哨兵不变。WSL Debug/Release 与 10 种禁热 ARM 固件构建通过。本轮未连接 TFmini 硬件；`IICReceive()` 不报告实际长度，短帧有效性仍未验证。见 [MISC-03 任务记录](../docs/workflow/tickets/MISC-03.md)、[学习笔记03](../docs/学习笔记/03-非阻塞通信与CAN收发技术细节.md)；TFmini 驱动仍属可选未验证模块，详见 MC02-0051。
- [ ] **MISC-04** [bug] [needs-info] 核对现有电容容量、状态与未选型边界。验收：回调已有 CAN owner，不按已证伪的全局回调问题修复；核对单例限制、接收长度、发送长度／空参数／结果和在线新鲜度，修正文档2字节变量传固定8字节复制接口示例。已完成接口边界与主机验证，短帧不发布、记录原接收时间并按显式期限读取，发送显式检查8字节；设备型号、协议及物理单位仍未确认。32位时间停更跨完整周期后可能误判新鲜，长期失效保持仍待补齐；`PowerManager` 尚未实现可信普通供电功率限制，不能证明电容不可用后的回退，原底盘启动检查保留；本项继续开放，关联0057／0085。详见[记录](../docs/workflow/tickets/MISC-04.md)。
- [x] **MISC-06** [bug] 修复 OLED 斜线端点、字符索引和格式化输出边界。验收完成：生产绘图接口验证八方向／反向一致线段、屏幕边缘、非法坐标／画笔保持显存不变；95个ASCII字形、屏幕末格、跨行及长字符串通过固定答案，超出屏幕的内容不继续读取；`OLED_printf()`按本行剩余容量使用22字节局部缓冲，超长显示可容纳前缀，格式失败不改显存。WSL Debug／Release各280/280，ASan／UBSan及浮点转换检查新增用例5/5通过；六种禁热固件、ELF隔离、非法配置及CMake增量构建通过。六个固件ELF的text／data／bss与基线一致，OLED未进入活动固件。未连接硬件，I2C时序及面板显示未验收。见[任务记录](../docs/workflow/tickets/MISC-06.md)与[学习笔记17](../docs/学习笔记/17-LCD刷新的性能账.md#83-oled-边界检查misc-06)。
- [ ] **MSG-05** [bug] [needs-triage] 核查遥控器报文布局、位域解释和字段单位是否与接收协议一致。验收：每个字段有偏移、宽度和单位说明；合法帧及边界帧解析结果由固定测试向量验证。MC02-0049 已确认当前 DT7 链路 A=bit2、D=bit3，修正固件反置宏/位域，生产解析回归先失败后通过；其余字段/单位仍待核对，见 [MC02-0049 票据](../docs/workflow/tickets/MC02-0049.md)。 本轮同步 remote.md 鼠标／键盘偏移和旧映射，标定不放宽非法帧，关联0096。
- [x] **MSG-06** [bug] 遥控器接收与任务间共享数据并发已在 R25-14 验收：生产 DBUS 解码、Daemon 在线计数和 RobotSafety 与两个 pthread 读写线程交错运行50,000帧，快照保持互补通道关系、诊断计数单调且在线状态配套；遥控输入和诊断均通过复制接口读取。DBUS无帧CRC，测试只证明软件同步与数据一致性，不称协议校验；见 [R25-14票据](../docs/workflow/tickets/R25-14.md)。键鼠租约、来源接收时间与恢复规则保持不变。
- [x] **REF-03** [enhancement] 实现裁判发送共享预算与裸板回归。统一身份／长度、CRC和序号，严格FIFO复用UART四条复制队列，全部0x0301共用34ms启动间隔及目标滚动1000ms字节额度；UI未启动超期保留刷新内容，实际错误仍显式恢复。WSL Debug／Release各275/275、消毒器66/66，六种禁热固件及附加配置／隔离／非法配置／增量检查通过。MC02禁热诊断固件源ad41d32：两轮分别67.4／66.9秒被动观察、2171／2174份正确负载帧，最小启动34ms、滚动最大3683字节，身份取消及队列回收正常；参数逐字节保留，加热与输出隔离、无新增复位。补齐真实启动PRIMASK／BASEPRI回归。只证明本机与裸板串口，不冒称对端显示或精确波形；0022／0095仍开放，见[实施与证据](../docs/workflow/tickets/REF-03.md)。
- [x] **REF-04** [bug] 完善裁判UI字符串与绘图边界。已实现30字节文字整条检查、候选对象失败保留、数组式图形刷新、显式字节编码及本机发送启动结果；持久缓冲在途不覆盖，接受后才递增序号并清刷新标记。WSL Debug／Release各150/150、Windows各50/50，地址／未定义行为检查、六种禁热构建、隔离／非法配置／增量检查通过；纯本机验收，不冒称真实显示或链路吞吐。预算、队列及重绘仍归REF-03、MC02-0061、MC02-0095。见[实现与验证证据](../docs/workflow/tickets/REF-04.md)及[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)。
- [x] **APP-09** [enhancement] 核对并修正云台模式说明。GYRO／FREE 的生产调用和 ZERO_FORCE／未知／失效命令路径已有主机状态转换测试；WSL Debug／Release 各420项、10种 ARM 禁热配置通过。见 [验收记录](../docs/workflow/tickets/APP-09.md)、[模块说明](../application/gimbal/gimbal.md) 和 [学习笔记23](../docs/学习笔记/23-Ozone辅助PID调参.md#云台模式的实际行为app-09)。仅验证软件状态调用，不代表真实电机停止或转向。
- [ ] **APP-10** [enhancement] [needs-info] 落实唯一车型配置来源及首台四轮全向轮机械参数。验收：确认真实轴距／轮距／轮径／安装角／减速比、云台偏置和机械限位，配置实际进入实例，消除旧底盘路径与 sentinel_config 参数差异。缺失／非法配置失能，单位转换及加载回归通过。底盘已统一 SI 几何和减速比来源，四轮编号及安装方向按轮位配置，哨兵方向仍待实测。开启受控电源前联合校验轮组几何、减速比和转速上限，并拒绝配置限速范围内的底盘反馈无法用 float 表示的组合。正式和受限底盘均检查轮轴速度目标与控制环组合，启用的 PID 复用驱动初始化的参数检查。车型预检和 DJI 登记共用反馈及前馈的来源检查，拒绝缺少回调、单位或参考系错误及旧反转标志。正式单板在开启受控电源前校验同总线反馈 ID 和 CAN 恢复配置，见[启动验证](../docs/workflow/tickets/MC02-0047-evidence/README.md#单板在受控电源开启前核对电机身份)。关联 R25-07、R25-08、PARAM-03、MC02-0054、MC02-0057，见[本机验证](../docs/workflow/tickets/MC02-0057-evidence/README.md)及[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)。 轮组启用独立电机计算任务时，上电前核对名义计算周期是否落在所有启用 PID 环的时间范围内。
- [ ] **CAN-05** [enhancement] [needs-triage] 评估是否需要把关键电机分配到 CAN3 以降低 CAN1/CAN2 负载。验收：基于当前实物拓扑和实测帧率计算各总线余量，并提交保留现状或调整拓扑的依据；未验证前不更改实车分配。
- [ ] **CAN-06** [enhancement] [needs-triage] 评估将支持的大数据通信迁移到 CAN FD 的可行性。验收：确认所有对端、收发器和线路均支持目标 FD 模式，以兼容性与吞吐测量形成采用或不采用的决策。
- [ ] **CAN-07** [bug] [needs-triage] 核查 CAN 接收 FIFO 在目标负载下的 `MESSAGE_LOST` 风险。验收：在覆盖目标峰值帧率的回放或台架测试中记录丢帧计数；若有丢失，调整队列深度/消费时限并复测为零。
- [ ] **LCD-06** [enhancement] [needs-triage] 根据当前 LCD 实物确认画面边缘内缩量。验收：用实物照片或测量记录确认圆角无裁切且内容留白符合布局要求，并同步记录最终配置。 无限期暂停，等待用户明确恢复。
- [ ] **LCD-07** [enhancement] [needs-triage] 确认 LCD 实物显示方向与页面布局一致。验收：记录最终方向和分辨率，四页布局均无旋转错误或越界绘制。 无限期暂停，等待用户明确恢复。
- [x] **LCD-10** [enhancement] [wontfix] 不预先扩充未使用的中文字库；当新增 UI 标签确实需要新字符时，随该 UI 任务生成并验证字模。
- [ ] **PARAM-03** [enhancement] [needs-info] 将保留参数与唯一车型配置、统一参数描述对齐。验收：逐项记录旧 CAN／底盘参数段的保留、接入或废弃理由。保留值经版本／单位／范围及关联约束验证，失败保留旧值，加载／保存／回退与重启生效可验证。`0x0200`～`0x02FF`、`0x0300`～`0x03FF` 继续预留，通用参数接口拒绝读写，旧记录中的原始条目随 A/B 保存保留。见[本机验证](../docs/workflow/tickets/PARAM-03-evidence/README.md)。底盘轮组尺寸、减速比及四轮 CAN ID 从车型配置读取，实车值待 APP-10 确认。关联 APP-10、MC02-0054、MC02-0064，详见[审计记录](../docs/workflow/tickets/MC02-0064-PARAM-03.md)与[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)。
- [ ] **PARAM-04** [enhancement] [needs-triage] 评估在 SAFE 状态预擦除非活动 Flash 参数区是否有实际收益。验收：测量提交耗时和擦写风险；若实施，证明掉电回退和写入时限不退化，否则记录不实施理由并关闭。
- [x] **LOG-04** [enhancement] 强化格式串与文字长度编译检查。验收完成：自有C源码及主机测试启用选定格式告警并作为错误，第三方策略保持原样；PrintLog／UICharDraw／OLED_printf补齐格式属性，关闭彩色宏仍检查类型且不求值参数、不保留发送引用。ARM GCC 10.3.1、WSL GCC 11.4、MinGW GCC 11.5通过正反例核对；MinGW三个长度诊断缺口如实记录，以必要ARM／WSL检查补充。WSL Debug／Release各187/187、Windows支持子集各123/123、日志ASan／UBSan 5/5通过；实际编译命令、旧Makefile、六种禁热固件、LOG_TEST=1、ELF隔离、非法配置及增量检查通过，常规固件Flash／RAM变化均为0。仅本机验收，见[任务记录](../docs/workflow/tickets/LOG-04.md)、[教学10](../docs/学习笔记/10-可变参数与格式串安全.md#11-让编译器检查可变参数log-04)和[教学18](../docs/学习笔记/18-一条日志的旅程.md#11-编译通过与文字完整是两件事log-04)。
- [ ] **LOG-06** [enhancement] [needs-info] 实现有限持久崩溃归档，需求已确认。验收：先落实介质、分区和容量，异常仅记录 RAM，重启后在维护授权与总期限内归档；掉电／CRC／擦写失败有回退和诊断，失败不阻止核心恢复，旧记录使用匹配构建 ELF／map 解析。关联 MC02-0063、MC02-0067、MC02-0068，范围见 [范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)。
- [ ] **LCD-14** [bug] [needs-triage] 统一 LCD 页面和冻结状态所有者。验收：lcd_task／lcd_ui 不维护冲突副本，页面／冻结／重绘一致；新严重故障解除冻结并跳故障页，优先级取自 safety／健康状态；清提示不改许可或触发维护，关联0098。 详见[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)。 无限期暂停，等待用户明确恢复。
- [ ] **LCD-15** [bug] [needs-triage] 核查 LCD 连接和 ADC 按键采样抖动的物理根因。验收：记录接线、供电和 ADC 原始值；根因修复后空闲值波动达到项目定义阈值，且按键不会误触发。 无限期暂停，等待用户明确恢复。
- [x] **MC02-0046** [bug] [wontfix] LCD 启动黑屏及恢复后显示异常：2026-10-10 按用户要求结束软件排查，后续由用户更换硬件查证，硬件根因尚未确认。`1b668dd` IO 保持候选已完成整片备份、烧录 verify 及参数逐字节保留；主机 Debug/Release 各 64/64、四种禁热构建与隔离检查通过。烧录启动和三次 MCU 复位均获人工确认无需按键正常显示；60.442 秒回归收到 12087 个正确状态帧，准确发送并解析 1000 个中性帧，停发后旧指令清零。600.451 秒被动观察收到 120085 个状态帧，CRC 错误为零、四元数有限、IMU 有效递增、加热及输出隔离正常；用户完成二十次短按翻页并确认显示正常，但恢复计数增长 21，未满足“普通翻页不增加恢复计数”的验收条件。冷启动和单独长按恢复未执行，不记为完整修复验收通过；未验证的在位判定试改已撤回，停止后续烧录、复位及采集。unknown、备份超时及各轮原始证据保留在 [MC02-0046 票据](../docs/workflow/tickets/MC02-0046.md)，教学见[学习笔记 24](../docs/学习笔记/24-嵌入式固件问题定位.md)。关联 LCD-07、LCD-14、LCD-15 的物理验收范围保持原样。

## 按模块维护的历史待办

并发核对条目已合并到 R25-14；完成判据与该任务共用。

**并发说明修正**：普通 `bool` 的“检查再赋值”不是原子操作，不能作为互斥锁。任务间按需求使用 FreeRTOS 互斥量/队列或短临界区；中断与任务间使用中断安全 API、受控临界区或单生产者单消费者缓冲，并明确内存可见性与队列满时的策略。中断中不能等待互斥量。

目前，我们在bsp_dwt中添加了一个位锁，防止中断中调用DWTGetDeltaT或DWTGetTimeline函数更新DWT维护的时间时打断任务中的相同函数导致计数被重复更新，或引起错误的DWT溢出检测。

## BSP

### 待完成



### 待优化

#### bsp_pwm

- [x] 是否允许修改预分频计数器？

### 待添加

#### bsp_iic

10 位地址支持任务已归并到本文件开头的 **MC02-0001**。

#### bsp_blueteetch

- [x] 增加蓝牙功能，方便调试和测试

#### bsp_wifi

- [ ] **MC02-0002** [enhancement] [needs-triage] 增加无线局域网功能，方便调试和测试。验收：先确定模块、协议和调试场景，再提交连通测试及断连恢复验证。

---

## Module

### 待完成

Unicom

- [ ] **MC02-0003** [enhancement] [ready-for-agent] 建立 standard_cmd 输入适配与三种模式来源接口。验收：来源模块解析合法输入后按车型映射 SI 单位、明确参考系与源期限的控制意图，连续目标与离散事件分开，不重发续期；robot_cmd 唯一仲裁模式／来源，safety 唯一计算许可。安全手势统一，其余按车型配置，辅助人工击发，健康切换平滑接管。关联0054／0056／0070，不新增其他输入设备。鼠标位移已使用有界事件队列，迟到的无线离线已按模式处理。DBUS 帧提交时重新检查原始接收期限；任一开关在两次命令读取间拨出又拨回，或无线断线重连时，统一安全手势重新计时。生成配置命令路径已接入人工映射与实际间隔积分。键鼠和摇杆每轮明确选择底盘模式，未分配底盘动作的摇杆档位发布零速度停止。哨兵参数待确认，完整模式许可、枪口／场地参照及跨板期限仍待接线。详见[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)与[实施记录](../docs/workflow/tickets/MC02-0003.md)。

- [x] **MC02-0004** [enhancement] [ready-for-agent] 统一编译日志上限与模块运行等级。验收：来源默认STATUS、普通事件过滤先于渲染，等级不超过`MC02_LOG_COMPILED_MAX_LEVEL`；USART10用CRC保护命令临时设置／查询来源等级，并支持MC02-0065按需健康快照；日志只走RTT，不作串口镜像；状态可查询串口及命令错误。异步管线复用MC02-0066，范围与验证边界见[任务记录](../docs/workflow/tickets/MC02-0004.md)和[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)。

#### ==referee==

- [x] 裁判协议适配官方《RoboMaster 2026 机甲大师高校系列赛通信协议 V2.0.0（20260626）》。
  当前 `modules/referee/referee_protocol.h` 仍为旧版结构体，需同步更新：
  - 0x0003：32B → 20B（双方血量改为己方/对方前哨站与基地）
  - 0x0201：13B → 17B（新增 bullet_speed_limit float 及电源输出位域后移）
  - 0x0202：16B → 14B（移除一路 17mm 热量）
  - 0x0203：16B → 12B（x/y/angle，无 z/yaw）
  - 0x0204：6B → 8B（新增 remaining_energy）
  - 删除已废弃的 0x0102 场地补给站动作标识
  并补上 0x0104/0x0105 与 0x0208~0x020E、0x0303 的解析；
  同步修改 `rm_referee.c` 解析长度与 `referee_UI.c` 使用到的字段；
  协议实现可参考 `tools/referee_sim`（独立仓库）中的官方字段定义与测试。
  （2026-08-09：结构体/解析/编译已完成，静态断言核对 21 个结构体长度通过；
  已烧录并用模拟器 + GDB 上电验收：18 条官方命令全字段核对一致，CFSR=0）

#### ==servo_motor==

舵机模块，需要预先定义90/180/360连续旋转的电机类型，并且能够设定max和min位置。

- [x] 编写舵机模块（待测试和优化）
- [x] 可能需要串口舵机的支持？

#### imu

- [ ] **MC02-0005** [enhancement] [needs-info] 建立多实例姿态模块与可选 QuaternionEKF／Fusion 接口，替代原 IEKF 候选方案。验收：实例状态／工作区独立，已有完整样本按源时间有界顺序消费且仅融合一次；发布一致只读姿态／参考版本，重建或换源撤销旧基准命令并重新对齐，外置合格姿态可直接适配。关联 MC02-0078、MC02-0082、MC02-0083；补齐时间来源和恢复参数；BMI088 驱动扩展 R27 暂缓，范围见 [范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)。

> 历史设想曾包括 S3／ESKF／IEKF；2026-10-15 本轮选择为 QuaternionEKF 与 Fusion 可配置后端，范围以 MC02-0005 和范围规格为准，不自动加入其他算法或暂缓的 BMI088 异步路径。

#### ==master_machine==

- [x] **MC02-0006** [enhancement] [done] 为 master_machine IMU 数据增加采样时间戳。完成：V2帧头source_time_ms使用BMI088样本时刻，序号可供消费者检测重复／乱序，发送前检查5ms源年龄；样本时刻与消息读取时刻分开保存，SP 29/43字节兼容。WSL Debug／Release各365项及新增ASan／UBSan测试通过；SP与V2 USB／UART六种禁热ARM构建通过。详见[任务记录](../docs/workflow/tickets/MC02-0006-0007.md)和[学习笔记20](../docs/学习笔记/20-SP固定帧与CRC校验.md)。
- [x] **MC02-0007** [enhancement] [done] 将加速度计数据纳入 master_machine 数据结构与传输。完成：V2类型0x84以17字节发送BMI088传感器x/y/z轴原始加速度，单位m/s²、包含重力；无效样本、5ms超龄或本地快照过期会发送全零无效状态。生产INS—消息中心—V2路径及固定字节／CRC向量通过主机验证；未实现生产上位机消费，也未做实体精度验证。详见[任务记录](../docs/workflow/tickets/MC02-0006-0007.md)。
- [x] **MC02-0008** [enhancement] [done] 保留 SeaSky 参考并移出活动构建，替代原接口重构方案。验收：保留源码／头文件、作者署名及旧格式文档；活动模块不依赖该头，固件不编入；只维护已选 SP 与新版业务协议，不实现第三种兼容路线。WSL Debug／Release各280项通过，六种禁热 ARM 固件及构建隔离检查通过；归档 SHA-256、CMake增量与资源数据见[任务记录](../docs/workflow/tickets/MC02-0008.md)，教学说明见[学习笔记20](../docs/学习笔记/20-SP固定帧与CRC校验.md)。关联0054／0085仍开放。详见[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)。
- [x] **MC02-0009** [bug] [done] 处理上下位机分组未更新及恢复。验收完成：瞄准／导航按50／100ms本机接收年龄独立失效；坏CRC、NaN及超龄帧不发布、不续期；USB代际改变后撤销两组旧值，首个任意序号的新合法命令恢复对应分组，不需握手。瞄准过期时新鲜导航仍可按许可移动且发射关闭；导航、许可或链路失效时移动清零，恢复在线不重用旧命令。SP兼容回归保留。WSL Debug／Release各386/386、ASan／UBSan专项4/4及ARM SP／V2 Debug／RelWithDebInfo构建通过；见[任务记录](../docs/workflow/tickets/MC02-0009.md)。

需要一个更简单的协议以加快速度。若有必要，可能需要重新编写一个简单的调试上位机UI。


### 待优化

#### buzzer

> 是否需要在module层就和**daemon**模块配合？

当前实现为buzzer是单独的module，若需要蜂鸣器警报的module可以自行包含buzzer.h以创建不同情况下的警报，如电机离线、堵转、遥控器离线等。

也许还有其他方式提醒离线和异常。

目前急需一个无线遥控继电器，防止机器人的急停模式失效。

#### BMI088

- [ ] **MC02-0010** [enhancement] [needs-triage] 完善 SO(3) IEKF 与 INS 任务交互，评估由 IMU 中断唤醒异步任务的数据路径。验收：任务时序图和队列策略经审查，台架测得样本时间与处理时间一致。

根据BMI088的datasheet在初始标定完成后将gyro和acc都设置为中断触发，当数据准备好时传感器会在对应的引脚输出跳变，通过EXTI捕获跳变并触发中断，在回调函数中启动SPI DMA传输。陀螺仪数据来到时进行姿态的预测即propagation，加速度计数据到来时进行量测更新（correct）。

也许需要找到一种更好的方式构建INS任务以方便和其他模块、应用的交互。

另外，若要进一步提升自瞄效果，在姿态得到更新时（陀螺仪和imu的数据到来时），需要额外的引脚连接到相机上完成硬触发采集，以获得更好的时间对齐效果，防止视觉得到的姿态数据发生漂移。目前视觉端假设姿态更新的频率是1khz（当前每次完成姿态解算都会向上位机发送当前的姿态）

#### remote_control

- [ ] **MC02-0011** [enhancement] [needs-triage] 评估并实现遥控器按键长按、短按检测。验收：先确定实际控制用例，再以边界时长测试区分点击与长按。

#### message_center

- [x] **MC02-0012** [enhancement] 提供只读话题关系、队列余量和有界统计。验收完成：生产接口覆盖快照／FIFO发布、覆盖、拒绝、过期及多订阅者积压；机器人话题显式开放诊断，USART10固定帧查询不消费队列，跨任务复制一致。WSL Debug／Release全量417/417、专项ASan／UBSan 3/3及十种ARM禁热构建通过；未做物理USART10回归。见[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)、[任务记录](../docs/workflow/tickets/MC02-0012.md)和[学习笔记20](../docs/学习笔记/20-SP固定帧与CRC校验.md)。
- [x] [wontfix] **MC02-0013** [enhancement] 评估 message_center 直接传递指针的接口。完成评估后决定不实现：当前RobotCMD热路径每轮仅复制42字节；只读租约模型省去该复制但WSL读取耗时中位数由21ns增至32ns，当前负载不足以抵消租约与额外槽位管理。所有权、生命周期、容量及并发规则和测量限制见[任务记录](../docs/workflow/tickets/MC02-0013.md)与[学习笔记20](../docs/学习笔记/20-SP固定帧与CRC校验.md)。

#### can_comm

- [ ] **MC02-0014** [bug] [ready-for-agent] 处理 CANComm 未更新与跨板新鲜度。验收：完整合法消息才更新相应话题，坏帧／丢片／重复／过期不续期，重组／转发不延长源期限；失效撤销依赖命令，恢复用新有效输入及当前许可。关联0092／0093，保留 R25-11 已完成记录。 详见[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)。新版桥接、对时、底盘目标过期及底盘板本地许可／新序号恢复已有主机联测；旧格式不参与固件构建。完整整体验收及审查状态见[实施计划](../docs/workflow/tickets/MC02-0014.md)。

#### controller

- [x] **MC02-0015** [enhancement] 改造 PID 为调用者存储与显式实测 dt 接口，替代原统一分配方案。验收：调用模块提供实例，算法纯计算，dt 以秒输入并检查范围／数值；初始化／重置有结果和只读状态，运行期不分配，多实例交错／异常间隔／失败不覆盖有效结果回归通过。关联 BSPMISC-02、MC02-0076，范围见 [范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)。 验收完成：软件提交 `1b10845`，WSL Debug／Release 各112/112、Windows 可移植子集各14/14、六种禁热固件及 ELF／非法配置检查通过；裸板烧录 verify 与参数逐字节保留通过，60.22秒被动收到12042个 CRC 正确且四元数有限的状态帧，发送0帧，IMU递增、禁热／输出隔离及无新增复位迹象检查通过。见[实施与证据](../docs/workflow/tickets/MC02-0015.md)和[教学23](../docs/学习笔记/23-Ozone辅助PID调参.md)。真实闭环及加热性能不在本轮验收范围。

#### dji_motor

- [ ] **MC02-0016** [enhancement] [needs-triage] 增加 3508 和 2006 电机开环零位校准函数。验收：校准流程记录零位结果，方向和重复性在台架上通过验证。
- [x] **MC02-0017** [enhancement] 配置 DJI 电机实例截止频率／时间常数及真实采样间隔滤波。已交付逐通道配置、原始反馈、CAN接收时刻真实dt、异常间隔失效与样本重建；速度／电流兼容默认及多实例回归通过。WSL Debug／Release全量各355/355，ASan／UBSan滤波用例9/9；十种ARM禁热固件、ELF隔离及浮点ABI检查通过。无开发板与真实电机验证；资源变化和适用边界见[任务记录](../docs/workflow/tickets/MC02-0017.md)，教学入口见[学习笔记24](../docs/学习笔记/24-嵌入式固件问题定位.md#dji-电机反馈滤波接入mc02-0017)。关联MC02-0072、MC02-0077。

#### LKmotor

- [x] **MC02-0018** [enhancement] 为 LK 电机增加正反转标志并统一反馈量与 PID 方向。验收：正转、反转和零速软件回归方向正确，既有默认方向兼容。WSL Debug／Release 全量 CTest 各346/346通过；十种 ARM 禁热固件构建及 ELF 配置检查通过。未连接或驱动电机，物理旋向未验。详见[共同记录](../docs/workflow/tickets/MC02-0018-0019.md)。

#### HTmotor

- [x] **MC02-0019** [enhancement] 为 HT 电机增加正反转标志并统一反馈量与 PID 方向。验收：正转、反转和零速软件回归方向正确，既有默认方向兼容。WSL Debug／Release 全量 CTest 各346/346通过；十种 ARM 禁热固件构建及 ELF 配置检查通过。未连接或驱动电机，物理旋向未验。详见[共同记录](../docs/workflow/tickets/MC02-0018-0019.md)。

### 待添加

#### 构建基线（原 unicomm 占位条目）

- [x] **MC02-0020** [enhancement] 建立 CMake、依赖与主机验证基线。验收：独立干净 worktree 在10种禁热 ARM 配置下生成 ELF／HEX／BIN／map并通过角色检查；第三方版本与逐文件 SHA 记录在基线 JSON。WSL Debug／Release CTest 均386/386通过，Python工具测试运行125项、124项通过且1项因板上身份条件不满足而跳过；学习文档离线链接检查4/4通过。Windows原生构建不属于验收。关联 BUILD-02、0099／0103保持原状态，不将 unicomm 占位设想混入此项。详见[范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)及[任务记录](../docs/workflow/tickets/MC02-0020.md)。

#### step_motor

- [ ] **MC02-0021** [enhancement] [needs-triage] 增加步进电机模块。验收：明确驱动器接口、步进速率、加减速和急停约束后，模块仿真及板级脉冲测试通过。

#### referee_communication

- [ ] **MC02-0022** [enhancement] [ready-for-agent] 裁判通道机器人间通用收发接口。验收：锁定2026 V2.0.0，内容 ID／对端可配置且符合官方身份／长度／频率约束，报告接受、本机完成、失败／超时；与 UI 共用 REF-03 预算，模拟器覆盖合法／异常帧。接收已支持0～112字节和完整记录复制读取；WSL Debug／Release各454/454，ASan／UBSan 14/14及十种禁热固件通过。审查发现仅检查同队不足以证明赛规允许的收发组合：历史 RMUC 规则对哨兵和雷达有接收来源限制，须核对锁定赛段的官方规则并在收发两侧落实，完成之前不可称全部验收通过。对端 ACK／重试和实际链路后置；详见[任务记录](../docs/workflow/tickets/MC02-0022.md)及[学习笔记20](../docs/学习笔记/20-SP固定帧与CRC校验.md)。

#### controller

- [ ] **MC02-0023** [enhancement] [needs-triage] 评估扰动观测器控制器及其模块边界。验收：仿真数据证明相较现有控制器的收益，噪声和饱和工况无不稳定输出。
- [ ] **MC02-0024** [enhancement] [needs-triage] 评估基于模型的控制器及其模块边界。验收：模型假设、算力预算和仿真性能对比经审查后再确定实现范围。

#### 板载 RGB

- [ ] **MC02-0025** [enhancement] [needs-info] 修复现有 SPI 板载单灯 RGB，替代原 PWM WS2816 候选路线。验收：确认实际灯珠及波形；PA5 与 ADC 按键的源码配置冲突已由 BSPMISC-06 修复，仍须用实物测量确认 LED 数据时序；初始化、提交、完成、错误和超时有结果，有界异步刷新且失败辅助降级。单灯实测波形与裸板验证可复现，不扩展多灯或 R10 的全板资源系统；关联 BSPMISC-06、MC02-0084，范围见 [范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)。

---

## APP

### 待完成

#### all app

- [ ] **MC02-0026** [enhancement] [ready-for-agent] 建立裸板模块独立调试配置和接入说明。验收：按模块选择真实依赖及必要的受控输入，调试配置与正式构建分开；执行器不连接、禁热和生成视觉禁火，生产接口结果／故障可观察。通用主机模拟／回放平台后续补充，关联 MC02-0085，范围见 [范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)。 追加 B5／S5／S8：裸板入口禁止 READY，观察原始／归一化输入及租约；0101提供双协议禁火测试帧，0104关联独立裁判模拟器，不授予执行器运行许可。

#### ==shoot==

- [ ] **MC02-0027** [enhancement] [needs-info] 实现有限卡弹解堵及间隔试运行恢复。验收：明确有效反馈、检测阈值、反转时长／输出上限／次数和禁止条件；解堵失败停用发射但保留底盘／云台，按配置间隔和有限额度自动试运行，正常证据后恢复，旧开火请求不重放。生产接口故障注入验证许可、限额和输出目标，关联 MC02-0059，参数未定前不启用实际执行器，范围见 [范围规格](../docs/workflow/specs/robomaster-framework-evolution.md)。

### 待优化

#### robot_cmd

- [x] **MC02-0028** [enhancement] 移除 RobotCMD 中未使用的底盘反馈读取，减少每周期复制和临界区工作。生产路径基线对比脚本记录每轮复制量由51 B降到42 B；五次交错运行中，100组×50,000次调用的最大批均值中位数由101 ns降到83 ns。批均值不代表H723单轮WCET。单板／双板、旧版／V2及无效输入路径回归通过；WSL Debug／Release各415/415、相关ASan／UBSan 8/8、10种ARM禁热构建通过。未连接硬件。见[MC02-0028任务记录](../docs/workflow/tickets/MC02-0028.md)及[学习笔记21](../docs/学习笔记/21-从TODO到可重复验证的工程闭环.md#怎样验证-robotcmd-每轮确实少做了工作-mc02-0028)。

#### gimbal

- [x] 增加底盘速度前馈控制

#### chassis

- [x] 根据电机的实际速度计算底盘的真实运动（轮式里程计）
- [ ] **MC02-0029** [enhancement] [needs-info] 若采用双板架构，根据 IMU 数据融合电机实际速度。验收：确认板间数据来源、时钟同步和融合算法后，以回放数据验证误差和延迟。

## 2026-10-01 本机 WSL 自瞄联调新增待办

- [x] **HIL-01 / P0** BIOS VT-x 已启用（HypervisorPresent=True）；WSL 已更新并设默认版本 2，Ubuntu 22.04.5 LTS 已安装并以 WSL 2 运行。
- [x] **HIL-02 / P0** 官方仓库已克隆到 WSL Linux 文件系统 /home/mc02/src/sp_vision_25，commit bd9f5e798fa3c6dd3b483ae6627796afb41c608d；联调 overlay 已应用，个人 fork 未修改。
- [x] **HIL-03 / P0** OpenVINO 路径支持 CMake cache 配置，WSL CPU preset 已成功构建 standard_mpc、auto_aim_test、bareboard_hil。
- [x] **HIL-04 / P0** 裸板联调入口已支持 demo/camera/bridge、空闲模式、演示四元数/MC-02 四元数；瞄准帧固定 fire=false，无目标、失联、退出发中立帧。demo 实测 300 帧、268 帧目标/瞄准输出。
- [x] **HIL-05 / P0** MC-02 CDC 已 USB/IP 直通 WSL 并解析到持续有效状态帧；工业相机直通时 Linux MVS 枚举报 0x80000006，改用 Windows MVS 桥向 WSL 识别程序传入 100 帧，约 29 fps。
- [x] **HIL-06 / P0** demo HIL 实测 300 帧，其中 268 帧有目标、268 次有限瞄准规划输出；相机桥 100 帧进入识别程序，现场无装甲板时持续撤销控制。
- [x] **HIL-07 / P0** 重插 CMSIS-DAP 后经 OpenOCD/SWD 读取 HIL 前后固件计数：RX 1243→1545（+302），CRC 错误维持 0；增加量与 268 个瞄准帧、32 个中立帧及退出中立帧一致，证明下位机解析成功。断链后视觉超时清零已由固件验证。
- [x] **HIL-08 / P1** 已记录 WSL 依赖、CMake 构建、demo/相机运行、USB/IP 与 MVS 桥命令及测试结果；遗留 CMSIS-DAP 计数复核已记录在部署文档。
- [x] **HIL-09 / P1** Windows COM14 连续监听 5.027 秒收到 1004 个 CRC 正确的 43 字节状态帧（199.73 Hz），同期固件状态帧提交 +1006、USB busy 丢帧不变。WSL HIL 活跃中段 SWD 采样约 200 Hz，busy 计数保持不变；程序退出且无读取者后 busy 计数继续增长，已记录为无人读取时的待优化现象。
- [x] **HIL-10** [bug] 运行态 SWD 快照已改为离线 GDB 解析 ELF 符号、本机 OpenOCD Telnet 白名单读取；地址限于链接脚本 RAM，命令与符号地址及读取宽度精确匹配；GDB/Tcl 端口禁用，STM32H7 examine-end 回调清空，SWD 400 kHz。验收：主机回归 14/14 通过；CMSIS-DAP 首轮 5 次、加固后 3 次快照，每次内存读取前后检查 mc02.cpu0 为 running，uwTick 递增，IWDG=0、视觉 CRC 计数保持 8；同期 COM14 被动收到 1000 个 43 字节 SP 状态帧，CRC 全部通过，mode=0。没有发送串口帧、复位或烧录。历史长时 USB I/O 错误缺原始日志，未归因。详见[HIL-10 票据](../docs/workflow/tickets/HIL-10.md)。
2026-10-07 实机验证及原因：旧 GDB extended-remote 路径即使配置空的 gdb-attach/gdb-detach 回调，也曾使核心报告 halted；未执行恢复命令，随后查询为 running。新路径在 CMSIS-DAP 上实测 5 次快照，每次读前后均为 running；同期 COM14 收到 1000 个 CRC 正确的状态帧。历史 USB I/O 错误仍需原始日志才能归因。

2026-10-07 安全加固复测：工具现拒绝链接脚本 RAM 区域以外的地址，并将 Telnet 读取限制到 ELF 符号清单中的准确地址／宽度组合；14 项工具回归全部通过。CMSIS-DAP 新增 3 次快照，`uwTick` 从 1434371 连续增至 1435020，IWDG=0、视觉 CRC=8，每个 RAM 读取前后目标均为 running。未执行烧录、停核、复位、写 RAM 或串口发送。

## 工程与教学工作流

- [x] **MC02-0179** [enhancement] 明确 bug 修复直接使用四条长期开发分支，不新建 `fix/*` 或临时分支。验收：现行开发流程写明通用修复进入 `main`、兵种专用修复进入对应兵种分支；学习笔记与索引同步，快速验证通过。见[证据](../docs/workflow/tickets/MC02-0179-evidence/README.md)。

2026-10-04 对 **HIL-10** 的补充证据：旧 `tools/probe_snapshot.py` 明确使用 `halt`，且探针进程无超时／恢复兜底；它不能作为不停车观察工具。

2026-10-05 软件补充：新增 `tools/probe_snapshot_live.py` 和 `tools/openocd_running_inspection.cfg`，由 `gdb-attach`／`gdb-detach` 空处理器及关闭 GDB memory map 支持运行态 RAM 读取；GDB 只发起 extended-remote 与只读表达式，无 halt/reset/resume/写寄存器命令。样本数、间隔及单次 GDB 进程均设上限；快照包含 `uwTick`、视觉模式与 RX/TX/CRC 计数、IWDG 复位标志。IWDG 标志从 0 新置为 1 或 tick 回退时报告目标复位；视觉计数回退而没有复位证据时报告原因未明，不擅自断言计数器被清零。Python 主机回归覆盖命令、超时和计数变化分类。此工具尚未接探针实测；OpenOCD 的不停车内存检查还要求目标支持运行态后台内存访问。历史 USB I/O 错误与 RX／TX 清零原因仍需原始日志，不能认定已复现。关联 **MC02-0034** 和 [6S 审查](../docs/history/reviews/6S上电安全审查_2026-10-04.md)。

规格：[工程与教学工作流](../docs/workflow/specs/engineering-learning-workflow.md)。

- [x] **MC02-0043** [enhancement] 按用户 2026-10-08 决策简化开发流程。验收完成：相关改动共用分支；测试、构建、回归与必要的上板调试合并验证；每次改动提交教学文档且 teach 按需使用；Git 类型前缀保留原文，摘要和正文用中文；实现、路由及复盘入口取消自动审查、推送和 PR。验证：TODO 约定通过，4 组课程结构及离线链接有效，本次修改中的 59 条本地链接和 11 份 skill frontmatter 检查通过，差异空白检查通过。教学资料：[第 21 篇](../docs/学习笔记/21-从TODO到可重复验证的工程闭环.md)；分支：`workflow/simplify-development`。
- [x] **MC02-0044** [enhancement] 整理工程文档并归并旧待办。验收完成：`.Doc/TODO.md` 是唯一任务状态清单；旧代码审查未关闭项已映射或迁入；学习、工作流、硬件和联调资料归入 `docs/`；重复导出、旧模板和过期计划已清理；README 与本地文档链接同步。教学资料：[第 21 篇](../docs/学习笔记/21-从TODO到可重复验证的工程闭环.md)。

- [x] **MC02-0030** [enhancement] 把本地 skills、TODO、教学工作区及 C/C++ 练习统一到可验证流程。验收：skill 指引不再写入 `.scratch`，TODO 为唯一状态源，四组离线练习、链接检查和 CMake/CTest 均通过；视觉侧对应 **VIS25-0013**（[视觉工作流 PR #1](https://github.com/la-defense/sp_vision_25/pull/1)）。验证：TODO contract、课程离线链接和四组 CMake/CTest 主机练习通过；完整实现见[固件 PR #1](https://github.com/la-defense/mc-02_framework/pull/1)。
- [ ] **MC02-0031** [enhancement] [ready-for-human] 建立公开视觉 fork、私有 HIL 仓库和受限 Windows runner，并配置手动双 SHA 联调。验收：runner 只运行仓库内受信任工作流，报告记录固件/视觉 SHA、构建烧录结果、禁止开火帧、RX/CRC 计数和复位状态；视觉侧对应 **VIS25-0014**（[视觉 HIL PR #1](https://github.com/la-defense/sp_vision_25/pull/1)）。已创建 [公开视觉 fork](https://github.com/la-defense/sp_vision_25) 和 [私有 HIL 仓库](https://github.com/la-defense/mc-02-hil)；runner、手动工作流与报告尚待配置。固件侧实施追踪：[固件 PR #1](https://github.com/la-defense/mc-02_framework/pull/1)。

