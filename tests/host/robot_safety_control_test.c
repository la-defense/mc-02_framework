/** @file robot_safety_control_test.c
 * @brief 使用真实安全管理验证来源接管、立即禁止和正式自主的遥控条件。
 */
#include "robot_safety.h"
#include <stdio.h>

#define CHECK(c) do { if (!(c)) { fprintf(stderr, "line %d: %s\n", __LINE__, #c); return 1; } } while (0)
static uint32_t now;
uint32_t HAL_GetTick(void) { return now; }

// 准备核心事实；遥控是否有效由各场景决定，不直接伪造READY。
static void Healthy(uint8_t remote)
{
    RobotSafetyInit();
    RobotSafetySetRcOnline(remote);
    RobotSafetySetImuValid(1u);
    RobotSafetySetCalibValid(1u);
    RobotSafetySetTaskHealthy(1u);
}

static RobotSafetyControlInputs_t Inputs(RobotControlMode_t mode)
{
    const RobotSafetyControlInputs_t inputs = {
        .mode = mode, // 场景显式选择模式，不推断遥控开关含义。
        .manual = {now, 100u, 1u}, // 本时刻产生的新人工来源。
        .aim = {now, 20u, 1u}, // 瞄准期限独立于人工和导航。
        .navigation = {now, 50u, 1u}, // 导航期限独立。
        .match = {now, 100u, 1u}, // 本时刻报告比赛运行阶段。
        .feedback = {{now, 5000u, 1u}, {now, 5000u, 1u}, {now, 5000u, 1u}}, // 测试中三组反馈分别有效。
        .feedback_valid_functions = ROBOT_CONTROL_ALL, // 本场景全部反馈已检查。
        .match_running = 1u, // 比赛运行事实仍受match期限检查。
        .manual_fire_requested = 1u, // 用于验证辅助人工击发。
        .vision_fire_requested = 1u, // 用于验证自主视觉击发。
    };
    return inputs;
}

static int ManualAndPulses(void)
{
    now = 100u; Healthy(1u);
    const RobotControlPolicy_t policy = {ROBOT_CONTROL_ALL, 1u, 0u, 0u};
    CHECK(RobotSafetyConfigureControl(&policy));
    CHECK(!RobotSafetyConfigureControl(&policy)); // 配置不能在运行途中再次改写。
    RobotSafetyRequestEnable(); RobotSafetyUpdate(); // 使能本身不让旧来源取得许可。
    CHECK(!RobotSafetyIsReady());
    now = 101u; RobotSafetyControlInputs_t inputs = Inputs(ROBOT_CONTROL_MANUAL);
    CHECK(RobotSafetyPublishControlInputs(&inputs)); RobotSafetyUpdate();
    CHECK(RobotSafetyIsReady());
    RobotControlPermits_t permits;
    CHECK(RobotSafetyGetFunctionPermitsAt(now, &permits));
    CHECK(permits.fire_source == ROBOT_CONTROL_SOURCE_MANUAL);
    RobotSafetySnapshot_t before, after;
    CHECK(RobotSafetyGetSnapshot(&before));
    now = 102u; RobotFaultReport(ROBOT_FAULT_CAN_BUSOFF); // 在两个控制周期之间制造短暂禁止。
    CHECK(!RobotSafetyIsReady());
    RobotFaultClear(ROBOT_FAULT_CAN_BUSOFF);
    CHECK(!RobotSafetyIsReady()); // 即使核心恢复，旧来源仍不能重新接管。
    CHECK(RobotSafetyGetSnapshot(&after) && after.control_generation != before.control_generation);
    CHECK(RobotSafetyPublishControlInputs(&inputs)); RobotSafetyUpdate(); // 再次提交同一旧来源不能续期。
    CHECK(!RobotSafetyIsReady());
    now = 103u; inputs = Inputs(ROBOT_CONTROL_ASSIST);
    CHECK(RobotSafetyPublishControlInputs(&inputs)); RobotSafetyUpdate();
    CHECK(RobotSafetyGetFunctionPermitsAt(now, &permits));
    CHECK(permits.gimbal_source == ROBOT_CONTROL_SOURCE_VISION && permits.fire_source == ROBOT_CONTROL_SOURCE_MANUAL);
    now = 104u; inputs.feedback_valid_functions &= ~(uint32_t)ROBOT_CONTROL_CHASSIS; // 局部底盘反馈失效。
    CHECK(RobotSafetyPublishControlInputs(&inputs)); RobotSafetyUpdate();
    CHECK(RobotSafetyGetFunctionPermitsAt(now, &permits));
    CHECK(!(permits.functions & ROBOT_CONTROL_CHASSIS) && (permits.functions & ROBOT_CONTROL_GIMBAL));
    now = 105u; inputs.feedback_valid_functions |= ROBOT_CONTROL_CHASSIS; // 恢复反馈，但目标仍来自103ms。
    CHECK(RobotSafetyPublishControlInputs(&inputs)); RobotSafetyUpdate();
    CHECK(RobotSafetyGetFunctionPermitsAt(now, &permits));
    CHECK(!(permits.functions & ROBOT_CONTROL_CHASSIS) && (permits.functions & ROBOT_CONTROL_GIMBAL));
    now = 106u; inputs = Inputs(ROBOT_CONTROL_MANUAL); // 新人工输入只在恢复之后产生。
    CHECK(RobotSafetyPublishControlInputs(&inputs)); RobotSafetyUpdate(); CHECK(RobotSafetyIsReady());
    CHECK(RobotSafetyGetFunctionPermitsAt(now, &permits) && (permits.functions & ROBOT_CONTROL_CHASSIS));
    now = 107u; inputs.blocked_functions = ROBOT_CONTROL_SHOOTER; // 局部卡弹只停止发射。
    CHECK(RobotSafetyPublishControlInputs(&inputs)); RobotSafetyUpdate();
    CHECK(RobotSafetyGetFunctionPermitsAt(now, &permits) && !permits.fire_allowed && (permits.functions & ROBOT_CONTROL_CHASSIS));
    now = 108u; inputs.blocked_functions = 0u; // 旧请求不能随着卡弹解除重新执行。
    CHECK(RobotSafetyPublishControlInputs(&inputs)); RobotSafetyUpdate();
    CHECK(RobotSafetyGetFunctionPermitsAt(now, &permits) && !(permits.functions & ROBOT_CONTROL_SHOOTER) && (permits.functions & ROBOT_CONTROL_GIMBAL));
    now = 207u; CHECK(!RobotSafetyIsReady()); // 106ms的新人工来源超过100ms后，查询时即撤销。
    CHECK(RobotSafetyGetFunctionPermitsAt(now, &permits) && permits.functions == 0u);
    now = 208u; inputs = Inputs(ROBOT_CONTROL_MANUAL);
    CHECK(RobotSafetyPublishControlInputs(&inputs)); RobotSafetyUpdate();
    CHECK(RobotSafetyIsReady());
    CHECK(!RobotSafetyPublishControlInputs(NULL)); // 错误提交必须撤销旧事实。
    CHECK(!RobotSafetyIsReady());
    return 0;
}

static int FeedbackExpiry(void)
{
    now = 1000u; Healthy(1u); // 从新的安全管理状态开始。
    const RobotControlPolicy_t policy = {ROBOT_CONTROL_ALL, 1u, 0u, 0u};
    CHECK(RobotSafetyConfigureControl(&policy));
    RobotSafetyRequestEnable(); RobotSafetyUpdate();
    now = 1001u; RobotSafetyControlInputs_t inputs = Inputs(ROBOT_CONTROL_MANUAL);
    inputs.feedback[0] = (RobotControlLease_t){1001u, 5u, 1u}; // 只有底盘采用较短的测试期限。
    CHECK(RobotSafetyPublishControlInputs(&inputs)); RobotSafetyUpdate();
    RobotControlPermits_t permits;
    now = 1006u; CHECK(RobotSafetyGetFunctionPermitsAt(now, &permits)); // 恰好达到期限仍有效。
    CHECK((permits.functions & ROBOT_CONTROL_CHASSIS) != 0u);
    RobotSafetySnapshot_t before, after;
    CHECK(RobotSafetyGetSnapshot(&before));
    now = 1007u; CHECK(RobotSafetyGetFunctionPermitsAt(now, &permits)); // 超期后只撤销底盘。
    CHECK((permits.functions & ROBOT_CONTROL_CHASSIS) == 0u && (permits.functions & ROBOT_CONTROL_GIMBAL) != 0u);
    CHECK(RobotSafetyGetSnapshot(&after) && before.control_generation != after.control_generation);
    now = 1008u; inputs.feedback[0] = (RobotControlLease_t){1008u, 5u, 1u}; // 新反馈不复用恢复前命令。
    inputs.manual.source_time_ms = 1007u;
    CHECK(RobotSafetyPublishControlInputs(&inputs)); RobotSafetyUpdate();
    CHECK(RobotSafetyGetFunctionPermitsAt(now, &permits) && !(permits.functions & ROBOT_CONTROL_CHASSIS));
    now = 1009u; inputs.manual.source_time_ms = now; // 恢复后的新命令才可接管。
    CHECK(RobotSafetyPublishControlInputs(&inputs)); RobotSafetyUpdate();
    CHECK(RobotSafetyGetFunctionPermitsAt(now, &permits) && (permits.functions & ROBOT_CONTROL_CHASSIS));
    now = 1016u; inputs.feedback[0] = (RobotControlLease_t){1016u, 5u, 1u}; // 中间没有查询，也必须识别过期。
    inputs.manual.source_time_ms = now;
    CHECK(RobotSafetyPublishControlInputs(&inputs)); RobotSafetyUpdate();
    CHECK(RobotSafetyGetFunctionPermitsAt(now, &permits) && !(permits.functions & ROBOT_CONTROL_CHASSIS));
    now = 1017u; inputs.manual.source_time_ms = now;
    CHECK(RobotSafetyPublishControlInputs(&inputs)); RobotSafetyUpdate();
    CHECK(RobotSafetyGetFunctionPermitsAt(now, &permits) && (permits.functions & ROBOT_CONTROL_CHASSIS));
    CHECK(RobotSafetyGetFunctionPermitsAt(1015u, &permits) && (permits.functions & ROBOT_CONTROL_CHASSIS)); // 调用方先取时、后收到新反馈时不能误报过期。
    inputs.feedback[0].max_age_ms = 5000u; // 相同原样本不能通过扩大期限续命。
    CHECK(!RobotSafetyPublishControlInputs(&inputs));
    CHECK(!RobotSafetyIsReady());
    return 0;
}

static int FeedbackWrap(void)
{
    now = UINT32_MAX - 5u; Healthy(1u); // 在本机计时回绕前建立状态。
    const RobotControlPolicy_t policy = {ROBOT_CONTROL_ALL, 1u, 0u, 0u};
    CHECK(RobotSafetyConfigureControl(&policy));
    RobotSafetyRequestEnable(); RobotSafetyUpdate();
    now = UINT32_MAX - 4u; RobotSafetyControlInputs_t inputs = Inputs(ROBOT_CONTROL_MANUAL);
    inputs.feedback[0] = (RobotControlLease_t){now, 10u, 1u}; // 回绕后仍按真实经过时间计算。
    CHECK(RobotSafetyPublishControlInputs(&inputs)); RobotSafetyUpdate();
    RobotControlPermits_t permits;
    now = 4u; CHECK(RobotSafetyGetFunctionPermitsAt(now, &permits));
    CHECK(permits.functions & ROBOT_CONTROL_CHASSIS); // 原始样本经过九毫秒。
    now = 6u; CHECK(RobotSafetyGetFunctionPermitsAt(now, &permits));
    CHECK(!(permits.functions & ROBOT_CONTROL_CHASSIS)); // 十一毫秒时已经过期。
    now = 7u; inputs.feedback[0] = (RobotControlLease_t){now, 10u, 1u};
    CHECK(RobotSafetyPublishControlInputs(&inputs)); RobotSafetyUpdate();
    now = 8u; inputs.manual.source_time_ms = now; // 回绕后的新来源可以通过恢复屏障。
    CHECK(RobotSafetyPublishControlInputs(&inputs)); RobotSafetyUpdate();
    CHECK(RobotSafetyGetFunctionPermitsAt(now, &permits) && (permits.functions & ROBOT_CONTROL_CHASSIS));
    return 0;
}

static int InvalidFeedbackLease(void)
{
    for (unsigned variant = 0u; variant < 4u; ++variant)
    {
        now = 50u; Healthy(1u); // 每种非法时间都从独立启动开始。
        const RobotControlPolicy_t policy = {ROBOT_CONTROL_ALL, 1u, 0u, 0u};
        CHECK(RobotSafetyConfigureControl(&policy));
        RobotSafetyRequestEnable(); RobotSafetyUpdate();
        now = 51u; RobotSafetyControlInputs_t inputs = Inputs(ROBOT_CONTROL_MANUAL);
        if (variant == 0u) inputs.feedback[0].valid = 0u; // 有效位缺少对应有效时间。
        if (variant == 1u) inputs.feedback[0].max_age_ms = 0u; // 零期限不构成有效反馈。
        if (variant == 2u) inputs.feedback[0].source_time_ms = 52u; // 将来时间不可接受。
        if (variant == 3u) inputs.feedback[0].max_age_ms = UINT32_MAX; // 半区间外无法区分回绕。
        CHECK(!RobotSafetyPublishControlInputs(&inputs));
        RobotSafetyUpdate(); CHECK(!RobotSafetyIsReady()); // 拒绝后不能取得运行许可。
    }
    now = 200u; Healthy(1u);
    const RobotControlPolicy_t policy = {ROBOT_CONTROL_ALL, 1u, 0u, 0u};
    CHECK(RobotSafetyConfigureControl(&policy));
    RobotSafetyRequestEnable(); RobotSafetyUpdate();
    now = 201u; RobotSafetyControlInputs_t inputs = Inputs(ROBOT_CONTROL_MANUAL);
    CHECK(RobotSafetyPublishControlInputs(&inputs)); RobotSafetyUpdate();
    now = 202u; inputs.feedback[0].source_time_ms = 200u; // 较早反馈即使尚在期限内也不能替换新样本。
    CHECK(!RobotSafetyPublishControlInputs(&inputs));
    CHECK(!RobotSafetyIsReady());
    return 0;
}

static int Autonomous(void)
{
    now = 300u; Healthy(0u); // 正式自主没有遥控在线条件。
    const RobotControlPolicy_t policy = {ROBOT_CONTROL_ALL, 1u, 1u, 0u};
    CHECK(RobotSafetyConfigureControl(&policy)); RobotSafetyUpdate();
    CHECK(!EstopIsLatched() && !RobotSafetyIsReady()); // 缺少比赛阶段时只等待，不凭资格启动。
    now = 301u; RobotSafetyControlInputs_t inputs = Inputs(ROBOT_CONTROL_AUTONOMOUS);
    inputs.manual.valid = 0u;
    CHECK(RobotSafetyPublishControlInputs(&inputs)); RobotSafetyUpdate();
    CHECK(RobotSafetyIsReady() && RobotSafetyIsFormalAutonomous());
    RobotControlPermits_t permits;
    CHECK(RobotSafetyGetFunctionPermitsAt(now, &permits) && permits.fire_source == ROBOT_CONTROL_SOURCE_VISION);
    RobotSafetySetRcOnline(0u); RobotSafetyUpdate(); // 重复遥控离线不能撤销正式自主来源。
    CHECK(!EstopIsLatched() && RobotSafetyIsReady());
    now = 322u; CHECK(RobotSafetyGetFunctionPermitsAt(now, &permits));
    CHECK(permits.chassis_source == ROBOT_CONTROL_SOURCE_NAVIGATION && permits.gimbal_source == ROBOT_CONTROL_SOURCE_LOCAL && !permits.fire_allowed);
    EstopRequest(ESTOP_REASON_MANUAL); RobotSafetyUpdate();
    CHECK(!RobotSafetyIsReady());
    CHECK(EstopClear()); // 正式自主可以在没有遥控时明确解除人工急停。
    RobotSafetyUpdate();
    CHECK(RobotSafetyIsReady()); // 仍须比赛与核心有效；恢复后只能采用本地策略等待新目标。
    CHECK(RobotSafetyGetFunctionPermitsAt(now, &permits) && permits.chassis_source == ROBOT_CONTROL_SOURCE_LOCAL && !permits.fire_allowed);
    RobotSafetyRequestDisable(); RobotSafetyUpdate();
    CHECK(!RobotSafetyIsReady()); // 人工显式失能不能被自主资格绕过。
    now = 323u; inputs = Inputs(ROBOT_CONTROL_AUTONOMOUS);
    CHECK(RobotSafetyPublishControlInputs(&inputs)); RobotSafetyUpdate(); CHECK(!RobotSafetyIsReady());
    RobotSafetyRequestEnable(); RobotSafetyUpdate();
    CHECK(RobotSafetyIsReady());
    now = 424u; CHECK(!RobotSafetyIsReady()); // 比赛阶段到期撤销全部功能。
    return 0;
}

// 直接查询安全管理，验证两个运动功能独立撤销。即使上游误报发射请求，也不能出现第三项许可。
static int TrackingDropsShooter(void)
{
    now = 4000u;
    Healthy(1u);
    const RobotControlPolicy_t policy = {ROBOT_CONTROL_CHASSIS | ROBOT_CONTROL_GIMBAL, 1u, 0u, 7u};
    CHECK(RobotSafetyConfigureControl(&policy));
    RobotSafetyRequestEnable();
    RobotSafetyUpdate();
    ++now;
    RobotSafetyControlInputs_t inputs = Inputs(ROBOT_CONTROL_ASSIST);
    inputs.vision_fire_requested = 0u; // 故意保留人工请求且漏掉局部禁止，模拟调用者遗漏。
    CHECK(RobotSafetyPublishControlInputs(&inputs));
    RobotSafetyUpdate();
    RobotControlPermits_t permits = {0};
    const uint32_t motion = ROBOT_CONTROL_CHASSIS | ROBOT_CONTROL_GIMBAL;
    CHECK(RobotSafetyGetFunctionPermitsAt(now, &permits) && permits.functions == motion);
    CHECK(permits.gimbal_source == ROBOT_CONTROL_SOURCE_VISION && !permits.fire_allowed);
    ++now;
    inputs = Inputs(ROBOT_CONTROL_ASSIST);
    CHECK(RobotSafetyPublishControlInputs(&inputs));
    RobotSafetyUpdate();
    CHECK(RobotSafetyGetFunctionPermitsAt(now, &permits) && permits.functions == motion);
    CHECK(!permits.fire_allowed && !permits.friction_test_only && !permits.loader_test_only);
    ++now;
    inputs.feedback_valid_functions &= ~(uint32_t)ROBOT_CONTROL_GIMBAL;
    CHECK(RobotSafetyPublishControlInputs(&inputs)); // 模拟仅丢失云台反馈，底盘反馈仍在。
    CHECK(RobotSafetyGetFunctionPermitsAt(now, &permits) && permits.functions == ROBOT_CONTROL_CHASSIS);
    ++now;
    inputs = Inputs(ROBOT_CONTROL_ASSIST);
    CHECK(RobotSafetyPublishControlInputs(&inputs)); // 本拍刚恢复，视觉目标还不晚于恢复时刻。
    CHECK(RobotSafetyGetFunctionPermitsAt(now, &permits) && permits.functions == ROBOT_CONTROL_CHASSIS);
    ++now;
    inputs = Inputs(ROBOT_CONTROL_ASSIST);
    CHECK(RobotSafetyPublishControlInputs(&inputs));
    RobotSafetySnapshot_t previous = {0};
    CHECK(RobotSafetyGetSnapshot(&previous)); // 仅比较下方跟踪切换前后的代次。
    now += 21u; // 这个测试中视觉期限为 20 ms，无线期限为 100 ms。
    CHECK(RobotSafetyGetFunctionPermitsAt(now, &permits) && permits.functions == motion);
    CHECK(permits.gimbal_source == ROBOT_CONTROL_SOURCE_MANUAL && !permits.fire_allowed);
    inputs = Inputs(ROBOT_CONTROL_ASSIST);
    inputs.vision_fire_requested = 0u;
    inputs.blocked_functions = ROBOT_CONTROL_SHOOTER; // 跟踪策略本来就没有发射，重复禁止不应打断运动。
    CHECK(RobotSafetyPublishControlInputs(&inputs));
    RobotSafetyUpdate();
    RobotSafetySnapshot_t current = {0};
    CHECK(RobotSafetyGetSnapshot(&current) && current.control_generation == previous.control_generation);
    CHECK(RobotSafetyGetFunctionPermitsAt(now, &permits) && permits.functions == motion);
    CHECK(permits.gimbal_source == ROBOT_CONTROL_SOURCE_VISION && !permits.fire_allowed);
    ++now;
    inputs.blocked_functions |= ROBOT_CONTROL_GIMBAL; // 实际撤销云台时，排队的旧运动目标必须失效。
    CHECK(RobotSafetyPublishControlInputs(&inputs));
    CHECK(RobotSafetyGetSnapshot(&current) && current.control_generation != previous.control_generation);
    CHECK(RobotSafetyGetFunctionPermitsAt(now, &permits) && permits.functions == ROBOT_CONTROL_CHASSIS);
    uint8_t active = 0u;
    CHECK(!RobotSafetyGetOutputPermitsForGeneration(now, previous.control_generation, &permits, &active));
    return 0;
}

static int VisionGimbalIdleAndAim(void)
{
    now = 3000u;
    Healthy(1u);
    const RobotControlPolicy_t policy = {ROBOT_CONTROL_GIMBAL, 1u, 0u, 6u};
    CHECK(RobotSafetyConfigureControl(&policy));
    RobotSafetyRequestEnable(); RobotSafetyUpdate();
    CHECK(RobotSafetyGetState() == ROBOT_SAFE);
    now = 3001u;
    RobotSafetyControlInputs_t inputs = Inputs(ROBOT_CONTROL_ASSIST);
    inputs.feedback_valid_functions = ROBOT_CONTROL_GIMBAL;
    inputs.aim.valid = 0u; // 只有 mode 0 握手，允许状态准备但不授权电机。
    CHECK(RobotSafetyPublishControlInputs(&inputs)); RobotSafetyUpdate();
    CHECK(RobotSafetyGetState() == ROBOT_READY && !RobotSafetyIsReady());
    RobotControlPermits_t permits = {0};
    CHECK(RobotSafetyGetFunctionPermitsAt(now, &permits) && permits.functions == 0u && !permits.fire_allowed);
    now = 3002u;
    inputs.manual.source_time_ms = now;
    inputs.aim = (RobotControlLease_t){now, 20u, 1u};
    CHECK(RobotSafetyPublishControlInputs(&inputs)); RobotSafetyUpdate();
    CHECK(RobotSafetyIsReady());
    CHECK(RobotSafetyGetFunctionPermitsAt(now, &permits) &&
          permits.functions == ROBOT_CONTROL_GIMBAL &&
          permits.gimbal_source == ROBOT_CONTROL_SOURCE_VISION && !permits.fire_allowed);
    inputs.aim.valid = 0u;
    CHECK(RobotSafetyPublishControlInputs(&inputs)); RobotSafetyUpdate();
    CHECK(RobotSafetyGetState() == ROBOT_READY && !RobotSafetyIsReady());
    CHECK(RobotSafetyGetFunctionPermitsAt(now, &permits) && permits.functions == 0u);
    RobotSafetyRequestDisable(); RobotSafetyUpdate();
    CHECK(RobotSafetyGetState() == ROBOT_SAFE);
    return 0;
}

int main(void)
{
    now=2000u;Healthy(1u);
    const RobotControlPolicy_t integrated={ROBOT_CONTROL_ALL,1u,0u,5u};
    CHECK(RobotSafetyConfigureControl(&integrated));RobotSafetyRequestEnable();
    now++;RobotSafetyControlInputs_t idle=Inputs(ROBOT_CONTROL_MANUAL);idle.blocked_functions=ROBOT_CONTROL_ALL;
    CHECK(RobotSafetyPublishControlInputs(&idle));RobotSafetyUpdate();
    CHECK(RobotSafetyGetState()==ROBOT_READY && !RobotSafetyIsReady());
    RobotControlPermits_t ip;CHECK(RobotSafetyGetFunctionPermitsAt(now,&ip) && ip.functions==0u && !ip.fire_allowed);
    now++;idle.manual.source_time_ms=now;idle.blocked_functions=0u;
    CHECK(RobotSafetyPublishControlInputs(&idle));RobotSafetyUpdate();
    CHECK(RobotSafetyGetFunctionPermitsAt(now,&ip) && ip.functions==ROBOT_CONTROL_ALL && ip.loader_test_only && ip.friction_test_only && !ip.fire_allowed);
    RobotSafetySetRcOnline(0u);RobotSafetyUpdate();CHECK(RobotSafetyGetState()==ROBOT_ESTOP);
    RobotSafetySetRcOnline(1u);CHECK(EstopClear());RobotSafetyUpdate();CHECK(RobotSafetyGetState()==ROBOT_SAFE);
    now++;idle.manual.source_time_ms=now;CHECK(RobotSafetyPublishControlInputs(&idle));RobotSafetyUpdate();
    CHECK(!RobotSafetyIsReady()); // 重连解除急停不能恢复旧使能请求。
    CHECK(ManualAndPulses() == 0);
    CHECK(FeedbackExpiry() == 0);
    CHECK(FeedbackWrap() == 0);
    CHECK(InvalidFeedbackLease() == 0);
    CHECK(Autonomous() == 0);
    CHECK(VisionGimbalIdleAndAim() == 0);
    CHECK(TrackingDropsShooter() == 0);
    return 0;
}
