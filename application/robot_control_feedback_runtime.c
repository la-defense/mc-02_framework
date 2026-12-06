/** @file robot_control_feedback_runtime.c
 * @brief 读取整车实际反馈，将分功能期限交给统一安全管理。
 */
#include "robot_control_feedback_runtime.h"
#include "robot_safety.h"
#include "message_center.h"
#include "topics/robot_topics.h"
#include "platform_irq.h"
#include "platform_sync.h"
#include <stddef.h>

static RobotControlFeedback_t collector; // 启动时固定，只由命令任务更新间断记录。
static uint32_t gimbal_pose_sequence; // 最近验证过的姿态序号，零表示没有可比较的发布区间。
volatile uint32_t gimbal_feedback_collect_diag; // DAP 只读：电机及姿态汇总后仍有效的功能位。
volatile uint32_t gimbal_feedback_final_diag; // DAP 只读：发布前复核后仍有效的功能位。
volatile uint32_t gimbal_feedback_pose_age_diag; // DAP 只读：本轮姿态来源距现在的毫秒数，UINT32_MAX 表示无姿态。

uint8_t RobotControlFeedbackStart(const RobotCanMotorPlan_t *plan)
{
    if (collector.initialized) return 0u; // 重复绑定不改变已运行的采集者。
    if (!RobotControlFeedbackInit(&collector, plan)) return 0u; // 缺少完整的电机身份时不能绑定。
    if (RobotSafetyBindVehicleFeedback()) return 1u; // 成功后命令不能再提供反馈事实。
    collector.initialized = 0u; // 绑定被拒绝，周期入口不能使用此次初始化结果。
    return 0u;
}

uint8_t RobotControlFeedbackPoll(const MessageFreshness_t *pose)
{
    if (!collector.initialized) return 0u; // 只允许启动已绑定的采集者执行。
    DJI_RecoveryFeedback_s samples = {0}; // 每个登记项携带自己的原始时间与有效标志。
    RobotControlFeedbackResult_t result = {0}; // 汇总失败时以全部无效提交。
    const uint32_t now_ms = PlatformTimeNowMs(); // 使用电机和消息通用的本机毫秒时钟。
    gimbal_feedback_pose_age_diag=pose ? now_ms-pose->source_time_ms : UINT32_MAX;
    if (DJIMotorGetRecoveryFeedback(now_ms, &samples))
        (void)RobotControlFeedbackCollect(&collector, &samples, pose,
            PlatformTimeNowMs(), &result); // 汇总时重新取时，避免把晚到的样本判成将来数据。
    gimbal_feedback_collect_diag=result.valid_functions; // 区分汇总本身失败与最终复核撤销。

    const PlatformIrqState_t previous = PlatformIrqSaveAndDisable(); // 最终检查和提交之间不让出执行权。
    const uint32_t publish_ms = PlatformTimeNowMs(); // 汇总结束后反馈仍必须在原期限内。
    for (unsigned group = 0u; group < 3u; ++group)
    {
        const uint32_t bit = UINT32_C(1) << group; // 分别复查三个已知功能。
        if (!(result.valid_functions & bit)) continue; // 已判无效的组无需重复查询电机。
        const RobotControlLease_t *lease = &result.feedback[group]; // 保留原始输入的截止时间。
        if ((uint32_t)(publish_ms - lease->source_time_ms) > lease->max_age_ms ||
            !DJIMotorRecoveryStillValid(&samples, result.registered_motor_mask[group], publish_ms))
            result.valid_functions &= ~bit; // 复查失败只撤销受影响的功能。
    }
    uint32_t current_pose_sequence = 0u; // 已检测到失效时，下轮无需再次报告同一处间断。
    if ((result.valid_functions & ROBOT_CONTROL_GIMBAL) != 0u)
    {
        if (MessageSnapshotSourceIsCurrent(ROBOT_TOPIC_GIMBAL_FEEDBACK, pose->sequence, publish_ms))
            current_pose_sequence = pose->sequence; // 只记仍属于当前有效区间的副本。
        if (current_pose_sequence == 0u || // 已撤销的副本即使未到期也不能维持许可。
            (gimbal_pose_sequence != 0u && gimbal_pose_sequence != current_pose_sequence &&
             !MessageSnapshotSourceIsCurrent(ROBOT_TOPIC_GIMBAL_FEEDBACK, gimbal_pose_sequence, publish_ms)))
            result.valid_functions &= ~ROBOT_CONTROL_GIMBAL; // 若两次检查间换过区间，先报告一次云台失效。
    }
    const uint8_t accepted = RobotSafetyPublishVehicleFeedback(result.valid_functions, result.feedback); // 只更新反馈，不改写来源选择。
    gimbal_feedback_final_diag=result.valid_functions; // 现场只读，不改写许可选择。
    gimbal_pose_sequence = accepted ? current_pose_sequence : 0u; // 成功发布后才比较下一次读取的区间。
    PlatformIrqRestore(previous); // 恢复调用前的中断屏蔽。
    return accepted;
}
