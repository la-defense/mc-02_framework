/** @file robot_control_policy_test.c
 * @brief 验证纯C三模式许可和来源选择；不模拟电机实际运动。
 */
#include "robot_control_policy.h"
#include <limits.h>
#include <stdio.h>
#include <string.h>

#define CHECK(c) do { if (!(c)) { fprintf(stderr, "line %d: %s\n", __LINE__, #c); return 1; } } while (0)

static RobotControlFacts_t Facts(void)
{
    const RobotControlFacts_t facts = {
        .mode = ROBOT_CONTROL_MANUAL, // 默认纯手动，视觉不能主动接管。
        .manual = {1000u, 100u, 1u}, // 人工来源可用100ms。
        .aim = {1000u, 20u, 1u}, // 瞄准来源单独使用20ms。
        .navigation = {1000u, 50u, 1u}, // 导航来源单独使用50ms。
        .match = {1000u, 100u, 1u}, // 测试比赛阶段使用100ms。
        .feedback_valid_functions = ROBOT_CONTROL_ALL, // 测试各功能必需反馈均有效。
        .core_ready = 1u, // 已通过全局核心检查。
        .manual_enabled = 1u, // 人工已使能。
        .match_running = 1u, // 测试阶段允许运行。
        .manual_fire_requested = 1u, // 同时给出请求以验证各模式的击发来源。
        .vision_fire_requested = 1u, // 纯手动和辅助模式不能因此取得自动击发。
    };
    return facts;
}

static int Modes(void)
{
    const RobotControlPolicy_t policy = {ROBOT_CONTROL_ALL, 1u, 1u, 0u};
    RobotControlFacts_t facts = Facts();
    RobotControlPermits_t output;
    CHECK(RobotControlEvaluate(&policy, &facts, 1000u, &output) == ROBOT_CONTROL_OK);
    CHECK(output.functions == ROBOT_CONTROL_ALL && output.chassis_source == ROBOT_CONTROL_SOURCE_MANUAL);
    CHECK(output.gimbal_source == ROBOT_CONTROL_SOURCE_MANUAL && output.fire_source == ROBOT_CONTROL_SOURCE_MANUAL);
    facts.mode = ROBOT_CONTROL_ASSIST;
    CHECK(RobotControlEvaluate(&policy, &facts, 1020u, &output) == ROBOT_CONTROL_OK);
    CHECK(output.gimbal_source == ROBOT_CONTROL_SOURCE_VISION && output.fire_source == ROBOT_CONTROL_SOURCE_MANUAL);
    facts.manual_fire_requested = 0u; // 视觉允许击发也不能代替辅助模式中的人工请求。
    CHECK(RobotControlEvaluate(&policy, &facts, 1020u, &output) == ROBOT_CONTROL_OK && !output.fire_allowed);
    CHECK(RobotControlEvaluate(&policy, &facts, 1021u, &output) == ROBOT_CONTROL_OK);
    CHECK(output.gimbal_source == ROBOT_CONTROL_SOURCE_MANUAL && !output.fire_allowed);
    facts.manual.valid = 0u; // 辅助模式不能在人工来源失效后自行变成自主。
    CHECK(RobotControlEvaluate(&policy, &facts, 1000u, &output) == ROBOT_CONTROL_OK && output.functions == 0u);
    facts.mode = ROBOT_CONTROL_AUTONOMOUS;
    facts.manual_enabled = 0u; // 正式自主资格不依赖人工使能或遥控在线。
    CHECK(RobotControlEvaluate(&policy, &facts, 1000u, &output) == ROBOT_CONTROL_OK);
    CHECK(output.functions == ROBOT_CONTROL_ALL && output.chassis_source == ROBOT_CONTROL_SOURCE_NAVIGATION);
    CHECK(output.gimbal_source == ROBOT_CONTROL_SOURCE_VISION && output.fire_source == ROBOT_CONTROL_SOURCE_VISION);
    CHECK(RobotControlEvaluate(&policy, &facts, 1021u, &output) == ROBOT_CONTROL_OK);
    CHECK(output.chassis_source == ROBOT_CONTROL_SOURCE_NAVIGATION && output.gimbal_source == ROBOT_CONTROL_SOURCE_LOCAL && !output.fire_allowed);
    CHECK(RobotControlEvaluate(&policy, &facts, 1051u, &output) == ROBOT_CONTROL_OK);
    CHECK(output.chassis_source == ROBOT_CONTROL_SOURCE_LOCAL && output.gimbal_source == ROBOT_CONTROL_SOURCE_LOCAL && !output.fire_allowed);
    CHECK(RobotControlEvaluate(&policy, &facts, 1101u, &output) == ROBOT_CONTROL_OK && output.functions == 0u);
    facts.navigation.source_time_ms = 1101u; // 导航新数据不能替裁判阶段续期。
    CHECK(RobotControlEvaluate(&policy, &facts, 1101u, &output) == ROBOT_CONTROL_OK && output.functions == 0u);
    return 0;
}

static int InhibitAndFeedback(void)
{
    const RobotControlPolicy_t policy = {ROBOT_CONTROL_ALL, 1u, 1u, 0u};
    RobotControlFacts_t facts = Facts();
    RobotControlPermits_t output;
    for (unsigned mode = 0u; mode <= ROBOT_CONTROL_AUTONOMOUS; ++mode) {
        facts.mode = (RobotControlMode_t)mode; // 同一禁止事实必须覆盖三种模式。
        facts.core_ready = 0u;
        CHECK(RobotControlEvaluate(&policy, &facts, 1000u, &output) == ROBOT_CONTROL_OK && output.functions == 0u);
        facts.core_ready = 1u; facts.immediate_inhibit = 1u;
        CHECK(RobotControlEvaluate(&policy, &facts, 1000u, &output) == ROBOT_CONTROL_OK && !output.fire_allowed && output.functions == 0u);
        facts.immediate_inhibit = 0u;
    }
    facts.blocked_functions = ROBOT_CONTROL_SHOOTER; // 卡弹等局部故障不撤销底盘与云台。
    CHECK(RobotControlEvaluate(&policy, &facts, 1000u, &output) == ROBOT_CONTROL_OK);
    CHECK(output.functions == (ROBOT_CONTROL_CHASSIS | ROBOT_CONTROL_GIMBAL) && !output.fire_allowed);
    facts.blocked_functions = 0u;
    facts.feedback_valid_functions = ROBOT_CONTROL_CHASSIS | ROBOT_CONTROL_SHOOTER; // 云台核心反馈缺失时不允许击发。
    CHECK(RobotControlEvaluate(&policy, &facts, 1000u, &output) == ROBOT_CONTROL_OK);
    CHECK(output.gimbal_source == ROBOT_CONTROL_SOURCE_NONE && !output.fire_allowed);
    facts = Facts();
    facts.mode = ROBOT_CONTROL_AUTONOMOUS; facts.match = (RobotControlLease_t){UINT32_MAX - 4u, 10u, 1u};
    CHECK(RobotControlEvaluate(&policy, &facts, 5u, &output) == ROBOT_CONTROL_OK && output.functions != 0u);
    CHECK(RobotControlEvaluate(&policy, &facts, 6u, &output) == ROBOT_CONTROL_OK && output.functions == 0u);
    return 0;
}

static int CommissioningAndErrors(void)
{
    RobotControlPolicy_t policy = {ROBOT_CONTROL_CHASSIS | ROBOT_CONTROL_GIMBAL, 1u, 0u, 1u};
    RobotControlFacts_t facts = Facts();
    RobotControlPermits_t output;
    CHECK(RobotControlEvaluate(&policy, &facts, 1000u, &output) == ROBOT_CONTROL_OK);
    CHECK(output.functions == policy.enabled_functions && !output.fire_allowed);
    facts.mode = ROBOT_CONTROL_ASSIST; // 调试固件不能因新视觉帧切到辅助控制。
    CHECK(RobotControlEvaluate(&policy, &facts, 1000u, &output) == ROBOT_CONTROL_OK && output.functions == 0u);
    facts.mode = ROBOT_CONTROL_AUTONOMOUS;
    CHECK(RobotControlEvaluate(&policy, &facts, 1000u, &output) == ROBOT_CONTROL_OK && output.functions == 0u);
    memset(&output, 0xa5, sizeof(output));
    unsigned char previous[sizeof(output)];
    memcpy(previous, &output, sizeof(output)); // 配置错误不得交付部分新许可。
    policy.enabled_functions |= ROBOT_CONTROL_SHOOTER;
    CHECK(RobotControlEvaluate(&policy, &facts, 1000u, &output) == ROBOT_CONTROL_BAD_CONFIG);
    CHECK(memcmp(previous, &output, sizeof(output)) == 0);
    policy.enabled_functions = ROBOT_CONTROL_CHASSIS;
    facts.mode = (RobotControlMode_t)-1;
    CHECK(RobotControlEvaluate(&policy, &facts, 1000u, &output) == ROBOT_CONTROL_BAD_FACTS);
    facts = Facts(); facts.aim.max_age_ms = 0u;
    CHECK(RobotControlEvaluate(&policy, &facts, 1000u, &output) == ROBOT_CONTROL_BAD_FACTS);
    CHECK(memcmp(previous, &output, sizeof(output)) == 0);
    CHECK(RobotControlEvaluate(NULL, &facts, 1000u, &output) == ROBOT_CONTROL_BAD_ARGUMENT);
    CHECK(RobotControlEvaluate(&policy, NULL, 1000u, &output) == ROBOT_CONTROL_BAD_ARGUMENT);
    CHECK(RobotControlEvaluate(&policy, &facts, 1000u, NULL) == ROBOT_CONTROL_BAD_ARGUMENT);
    return 0;
}

static int LoaderTestPolicy(void)
{
    RobotControlPolicy_t p={ROBOT_CONTROL_SHOOTER,1u,0u,2u};
    RobotControlFacts_t f=Facts();RobotControlPermits_t out;
    CHECK(RobotControlEvaluate(&p,&f,1000u,&out)==ROBOT_CONTROL_OK);
    CHECK(out.functions==ROBOT_CONTROL_SHOOTER && out.loader_test_only && !out.fire_allowed);
    f.manual_fire_requested=1u;f.vision_fire_requested=1u;
    CHECK(RobotControlEvaluate(&p,&f,1000u,&out)==ROBOT_CONTROL_OK && !out.fire_allowed);
    f.manual_enabled=0u;
    CHECK(RobotControlEvaluate(&p,&f,1000u,&out)==ROBOT_CONTROL_OK && out.functions==0u);
    f=Facts();f.mode=ROBOT_CONTROL_ASSIST;
    CHECK(RobotControlEvaluate(&p,&f,1000u,&out)==ROBOT_CONTROL_OK && out.functions==0u);
    p.enabled_functions|=ROBOT_CONTROL_GIMBAL;
    CHECK(RobotControlEvaluate(&p,&f,1000u,&out)==ROBOT_CONTROL_BAD_CONFIG);
    p.enabled_functions=ROBOT_CONTROL_SHOOTER;p.commissioning=1u;
    CHECK(RobotControlEvaluate(&p,&f,1000u,&out)==ROBOT_CONTROL_BAD_CONFIG);
    return 0;
}

static int VisionGimbalDiagnosticPolicy(void)
{
    RobotControlPolicy_t policy = {ROBOT_CONTROL_GIMBAL, 1u, 0u, 6u};
    RobotControlFacts_t facts = Facts();
    RobotControlPermits_t output;
    facts.mode = ROBOT_CONTROL_ASSIST;
    // 即使上位机和遥控都请求发射，诊断模式也只选择云台视觉来源。
    CHECK(RobotControlEvaluate(&policy, &facts, 1000u, &output) == ROBOT_CONTROL_OK);
    CHECK(output.functions == ROBOT_CONTROL_GIMBAL &&
          output.gimbal_source == ROBOT_CONTROL_SOURCE_VISION &&
          !output.fire_allowed && !output.loader_test_only && !output.friction_test_only);
    facts.mode = ROBOT_CONTROL_MANUAL;
    CHECK(RobotControlEvaluate(&policy, &facts, 1000u, &output) == ROBOT_CONTROL_OK &&
          output.functions == 0u); // 人工模式不能接管此诊断命令。
    facts.mode = ROBOT_CONTROL_AUTONOMOUS;
    CHECK(RobotControlEvaluate(&policy, &facts, 1000u, &output) == ROBOT_CONTROL_OK &&
          output.functions == 0u); // 比赛阶段与视觉帧不能赋予自主资格。
    facts.mode = ROBOT_CONTROL_ASSIST;
    facts.manual_enabled = 0u;
    CHECK(RobotControlEvaluate(&policy, &facts, 1000u, &output) == ROBOT_CONTROL_OK &&
          output.functions == 0u);
    facts.manual_enabled = 1u;
    facts.aim.valid = 0u;
    CHECK(RobotControlEvaluate(&policy, &facts, 1000u, &output) == ROBOT_CONTROL_OK &&
          output.functions == 0u); // mode 0/2 应由命令入口将 aim 置无效。
    facts.aim.valid = 1u;
    CHECK(RobotControlEvaluate(&policy, &facts, 1021u, &output) == ROBOT_CONTROL_OK &&
          output.functions == 0u); // 视觉期限独立到期。
    facts.aim.source_time_ms = 1021u;
    facts.manual.valid = 0u;
    CHECK(RobotControlEvaluate(&policy, &facts, 1021u, &output) == ROBOT_CONTROL_OK &&
          output.functions == 0u); // 新视觉帧不能替遥控续期。
    facts.manual.valid = 1u;
    facts.feedback_valid_functions = 0u;
    CHECK(RobotControlEvaluate(&policy, &facts, 1021u, &output) == ROBOT_CONTROL_OK &&
          output.functions == 0u); // 电机反馈缺失也不能执行。
    facts = Facts(); facts.mode = ROBOT_CONTROL_ASSIST;
    facts.immediate_inhibit = 1u;
    CHECK(RobotControlEvaluate(&policy, &facts, 1000u, &output) == ROBOT_CONTROL_OK &&
          output.functions == 0u);
    policy.enabled_functions |= ROBOT_CONTROL_SHOOTER;
    CHECK(RobotControlEvaluate(&policy, &facts, 1000u, &output) == ROBOT_CONTROL_BAD_CONFIG);
    policy.enabled_functions = ROBOT_CONTROL_CHASSIS;
    CHECK(RobotControlEvaluate(&policy, &facts, 1000u, &output) == ROBOT_CONTROL_BAD_CONFIG);
    policy.enabled_functions = ROBOT_CONTROL_GIMBAL;
    policy.formal_autonomous = 1u;
    CHECK(RobotControlEvaluate(&policy, &facts, 1000u, &output) == ROBOT_CONTROL_BAD_CONFIG);
    return 0;
}

static int IntegratedVisionPolicy(void)
{
    const RobotControlPolicy_t policy={ROBOT_CONTROL_ALL,1u,0u,7u};
    RobotControlFacts_t facts=Facts();RobotControlPermits_t out={0};
    CHECK(RobotControlEvaluate(&policy,&facts,1000u,&out)==ROBOT_CONTROL_OK);
    CHECK(out.functions==ROBOT_CONTROL_ALL && out.gimbal_source==ROBOT_CONTROL_SOURCE_MANUAL &&
          out.loader_test_only && out.friction_test_only && !out.fire_allowed);
    facts.mode=ROBOT_CONTROL_ASSIST;
    CHECK(RobotControlEvaluate(&policy,&facts,1000u,&out)==ROBOT_CONTROL_OK);
    CHECK(out.chassis_source==ROBOT_CONTROL_SOURCE_MANUAL &&
          out.gimbal_source==ROBOT_CONTROL_SOURCE_VISION && !out.fire_allowed);
    CHECK(RobotControlEvaluate(&policy,&facts,1021u,&out)==ROBOT_CONTROL_OK &&
          out.gimbal_source==ROBOT_CONTROL_SOURCE_MANUAL && !out.fire_allowed);
    facts.manual.valid=0u;
    CHECK(RobotControlEvaluate(&policy,&facts,1000u,&out)==ROBOT_CONTROL_OK && out.functions==0u);
    facts=Facts();facts.mode=ROBOT_CONTROL_AUTONOMOUS;
    CHECK(RobotControlEvaluate(&policy,&facts,1000u,&out)==ROBOT_CONTROL_OK && out.functions==0u);
    return 0;
}

// 导航不能自行使能。两组来源、两组反馈或任一总禁止都能让两轴退出。
static int NavigationPolicy(void)
{
    const uint32_t both = ROBOT_CONTROL_CHASSIS | ROBOT_CONTROL_GIMBAL;
    RobotControlPolicy_t policy = {both, 1u, 0u, ROBOT_COMMISSIONING_NAVIGATION};
    RobotControlFacts_t f = Facts();
    RobotControlPermits_t p;
    CHECK(RobotControlEvaluate(&policy, &f, 1000u, &p) == ROBOT_CONTROL_OK && !p.functions);
    f.mode = ROBOT_CONTROL_ASSIST;
    CHECK(RobotControlEvaluate(&policy, &f, 1050u, &p) == ROBOT_CONTROL_OK && p.functions == both);
    CHECK(p.chassis_source == ROBOT_CONTROL_SOURCE_NAVIGATION && p.gimbal_source == ROBOT_CONTROL_SOURCE_MANUAL);
    CHECK(!p.fire_allowed && !p.friction_test_only && !p.loader_test_only);
    CHECK(RobotControlEvaluate(&policy, &f, 1051u, &p) == ROBOT_CONTROL_OK && !p.functions);
    f.manual_enabled = 0u;
    CHECK(RobotControlEvaluate(&policy, &f, 1000u, &p) == ROBOT_CONTROL_OK && !p.functions);
    f.manual_enabled = 1u;
    f.manual.valid = 0u;
    CHECK(RobotControlEvaluate(&policy, &f, 1000u, &p) == ROBOT_CONTROL_OK && !p.functions);
    f.manual.valid = 1u;
    f.feedback_valid_functions = ROBOT_CONTROL_CHASSIS;
    CHECK(RobotControlEvaluate(&policy, &f, 1000u, &p) == ROBOT_CONTROL_OK && !p.functions);
    policy.enabled_functions = ROBOT_CONTROL_ALL;
    CHECK(RobotControlEvaluate(&policy, &f, 1000u, &p) == ROBOT_CONTROL_BAD_CONFIG);
    return 0;
}

int main(void)
{
    CHECK(NavigationPolicy() == 0);
    RobotControlPolicy_t integrated={ROBOT_CONTROL_ALL,1u,0u,5u};
    RobotControlFacts_t i_facts=Facts();RobotControlPermits_t i_out;
    i_facts.manual_fire_requested=1u;i_facts.vision_fire_requested=1u;
    for(uint32_t mask=0u;mask<=ROBOT_CONTROL_ALL;++mask)
    {
        i_facts.blocked_functions=ROBOT_CONTROL_ALL&~mask;
        CHECK(RobotControlEvaluate(&integrated,&i_facts,1000u,&i_out)==ROBOT_CONTROL_OK);
        CHECK(i_out.functions==mask && !i_out.fire_allowed && i_out.loader_test_only && i_out.friction_test_only);
    }
    i_facts.mode=ROBOT_CONTROL_AUTONOMOUS;
    CHECK(RobotControlEvaluate(&integrated,&i_facts,1000u,&i_out)==ROBOT_CONTROL_OK && !i_out.functions);
    CHECK(LoaderTestPolicy() == 0);
    CHECK(VisionGimbalDiagnosticPolicy() == 0);
    CHECK(IntegratedVisionPolicy() == 0);
    RobotControlPolicy_t combined={ROBOT_CONTROL_SHOOTER,1u,0u,4u};
    RobotControlFacts_t combined_facts=Facts();RobotControlPermits_t combined_out;
    CHECK(RobotControlEvaluate(&combined,&combined_facts,1000u,&combined_out)==ROBOT_CONTROL_OK);
    CHECK(combined_out.functions==ROBOT_CONTROL_SHOOTER && combined_out.loader_test_only && combined_out.friction_test_only && !combined_out.fire_allowed);
    combined.enabled_functions|=ROBOT_CONTROL_GIMBAL;CHECK(RobotControlEvaluate(&combined,&combined_facts,1000u,&combined_out)==ROBOT_CONTROL_BAD_CONFIG);

    RobotControlPolicy_t p={ROBOT_CONTROL_SHOOTER,1u,0u,3u};
    RobotControlFacts_t f=Facts();RobotControlPermits_t o;
    CHECK(RobotControlEvaluate(&p,&f,1000u,&o)==ROBOT_CONTROL_OK);
    CHECK(o.functions==ROBOT_CONTROL_SHOOTER && o.friction_test_only && !o.loader_test_only && !o.fire_allowed);
    f.mode=ROBOT_CONTROL_ASSIST;CHECK(RobotControlEvaluate(&p,&f,1000u,&o)==ROBOT_CONTROL_OK && !o.functions);
    f=Facts();f.immediate_inhibit=1u;CHECK(RobotControlEvaluate(&p,&f,1000u,&o)==ROBOT_CONTROL_OK && !o.functions && !o.friction_test_only);
    p.enabled_functions|=ROBOT_CONTROL_GIMBAL;CHECK(RobotControlEvaluate(&p,&f,1000u,&o)==ROBOT_CONTROL_BAD_CONFIG);
    CHECK(Modes() == 0);
    CHECK(InhibitAndFeedback() == 0);
    CHECK(CommissioningAndErrors() == 0);
    return 0;
}
