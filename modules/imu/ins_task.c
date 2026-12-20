/**
* @file ins_task.c
* @brief 读取 BMI088 样本，更新姿态估计，并向视觉链路提供有效数据。
* 启动协调任务初始化本模块；INS_Task 在专属任务中按1kHz运行。
* @author Wang Hongxi
* @author annotation and modificaiton by neozng
 * @version V2.0.0
* @date 2022/2/23
 */
#include "ins_task.h"
#include "platform_sync.h"
#include "platform_probe.h"
#include "bsp_log.h"
#include "controller.h"
#include "attitude_filter.h"
#include "vector3.h"
#include "../general_def.h"
#include "../../application/config/build_selection.h"
// 不含视觉功能的板卡仍运行姿态任务，但不依赖视觉链路发送模块。
#if MC02_FEATURE_VISION
#include "master_process.h"
#endif
#include "fast_trig.h"
#include "ins_sensor_port.h"
#include "robot_safety.h"
#if MC02_FEATURE_HEATER
#include "imu_heater.h"
#if defined(MC02_CONFIG_GENERATED)
#include "../../application/config/vehicle_selection.h"
#endif
#endif
#include "task_monitor.h"
#include <math.h>
#include <float.h>
#include <string.h>

#define DEG_2_RAD (1.0f / RAD_2_DEGREE) // 角度转弧度, sp_vision_25 协议为弧度制

static INS_t INS;
static IMU_Param_t IMU_Param;
static InsSensor *bmi088_ins;
static PlatformImuPort_t ins_sensor_port = PLATFORM_IMU_INVALID; // 启动前由车型选择。
static BMI088_Data_t bmi088_data;
static uint8_t ins_init_result;
static INS_Control_Snapshot_s ins_control_snapshot;
// 控制快照由任务读取和更新；任务临界区与原毫秒时基由平台提供。
static AttitudeFilter_t attitude_filter;
static _Alignas(ATTITUDE_FILTER_STORAGE_ALIGNMENT) uint8_t attitude_filter_workspace[ATTITUDE_FILTER_STORAGE_BYTES];
#ifndef MC02_IMU_BACKEND_FUSION
#define MC02_IMU_BACKEND_FUSION 0
#endif
static const AttitudeFilterConfig_t attitude_filter_config={
    .backend=MC02_IMU_BACKEND_FUSION ? ATTITUDE_BACKEND_FUSION : ATTITUDE_BACKEND_QUATERNION_EKF,
    .max_prediction_ms=20u,
    .max_measurement_age_ms=20u,
    .max_dt_s=FLT_MAX,
    #if defined(MC02_PROFILE_COMMISSIONING_GIMBAL) && MC02_PROFILE_COMMISSIONING_GIMBAL
    .qekf={10.0f,0.001f,1000000.0f,1.0f,0.0f,3.0f}, // 极快扰动实测先到2倍方差；本调试配置提高到3倍。
#else
    .qekf={10.0f,0.001f,1000000.0f,1.0f,0.0f,2.0f},
#endif
    .fusion={1000.0f,0.5f,2000.0f,10.0f,5.0f,7.0f,12.5f},
};
volatile uint32_t imu_filter_mode_diag=0u;
volatile uint32_t imu_filter_age_ms_diag=0u;
volatile int32_t imu_filter_cause_diag=0;

/* Fixed-width symbols used by the bounded, read-only SWD diagnostic tool. */
volatile uint32_t bmi088_sample_sequence_diag = 0u;
volatile uint32_t bmi088_sample_timestamp_ms_diag = 0u;
volatile uint32_t imu_sample_valid_diag = 0u;

#if defined(MC02_PROFILE_COMMISSIONING_GIMBAL) && MC02_PROFILE_COMMISSIONING_GIMBAL
#define INS_ATTITUDE_TRACE_MAGIC 0x49545243u
#define INS_ATTITUDE_TRACE_PRE_SAMPLES 47u
#define INS_ATTITUDE_TRACE_POST_SAMPLES 48u
#define INS_ATTITUDE_TRACE_SAMPLE_COUNT (INS_ATTITUDE_TRACE_PRE_SAMPLES + 1u + INS_ATTITUDE_TRACE_POST_SAMPLES)
#define INS_ATTITUDE_TRACE_SLOT_COUNT 2u
volatile uint32_t imu_invalid_samples_diag;
volatile uint32_t imu_extended_prediction_samples_diag;
volatile uint32_t imu_rejected_correction_samples_diag;

typedef struct
{
    uint32_t task_start_us;
    uint32_t acquisition_start_us;
    uint32_t acquisition_end_us;
    uint32_t acc_read_start_us;
    uint32_t acc_read_end_us;
    uint32_t gyro_read_start_us;
    uint32_t gyro_read_end_us;
    uint32_t filter_start_us;
    uint32_t filter_end_us;
    uint32_t sample_sequence;
    uint32_t sample_timestamp_ms;
    float raw_acc[3];
    float raw_gyro[3];
    float corrected_acc[3];
    float corrected_gyro[3];
    float quaternion[4];
    float gyro_norm;
    float acceleration_norm;
    float innovation_score;
    float innovation_threshold;
    float state_variance[6];
    float corrected_variance[6];
    uint32_t acquisition_ok;
    uint32_t sample_valid;
    uint32_t filter_status;
    uint32_t filter_cause;
    uint32_t filter_mode;
    uint32_t filter_valid;
    uint32_t prediction_age_ms;
    uint32_t imu_valid;
    uint32_t safety_state;
    uint32_t safety_faults;
    uint32_t safety_generation;
    uint32_t enable_requested;
} INSAttitudeTraceSample_t;

typedef struct
{
    volatile uint32_t state; /**< 0等待、1正在捕获、2已冻结。 */
    uint32_t record_count;
    uint32_t write_index;
    uint32_t first_index;
    uint32_t trigger_sequence;
    uint32_t trigger_reason;
    uint32_t post_remaining;
    INSAttitudeTraceSample_t sample[INS_ATTITUDE_TRACE_SAMPLE_COUNT];
} INSAttitudeTraceSlot_t;

typedef struct
{
    uint32_t magic;
    uint32_t format_version;
    uint32_t active_slot;
    uint32_t capture_count;
    uint32_t max_prediction_ms;
    float prediction_variance_ratio;
    uint32_t sample_count;
    uint32_t trigger_policy; /**< 0为旧版校正拒绝触发，2为失效或运行许可变化触发。 */
    INSAttitudeTraceSlot_t slot[INS_ATTITUDE_TRACE_SLOT_COUNT];
} INSAttitudeTraceStore_t;

_Static_assert(sizeof(INSAttitudeTraceSample_t) == 220u, "IMU trace sample layout changed");
_Static_assert(sizeof(INSAttitudeTraceStore_t) <= 44u * 1024u, "IMU trace exceeds its DTCM budget");

INSAttitudeTraceStore_t imu_attitude_trace_diag __attribute__((section(".imu_trace"), aligned(32)));
static uint8_t trace_previous_invalid;
static uint8_t trace_previous_enable;
static uint32_t trace_previous_safety_generation;

static void INSAttitudeTraceInit(void)
{
    imu_invalid_samples_diag = 0u;
    imu_extended_prediction_samples_diag = 0u;
    imu_rejected_correction_samples_diag = 0u;
    imu_attitude_trace_diag.magic = INS_ATTITUDE_TRACE_MAGIC;
    imu_attitude_trace_diag.format_version = 1u;
    imu_attitude_trace_diag.active_slot = 0u;
    imu_attitude_trace_diag.capture_count = 0u;
    imu_attitude_trace_diag.max_prediction_ms = attitude_filter_config.max_prediction_ms;
    imu_attitude_trace_diag.prediction_variance_ratio = attitude_filter_config.qekf.variance_ratio;
    imu_attitude_trace_diag.sample_count = INS_ATTITUDE_TRACE_SAMPLE_COUNT;
    imu_attitude_trace_diag.trigger_policy = 2u;
    trace_previous_invalid = 0u;
    trace_previous_enable = 0u;
    trace_previous_safety_generation = 0u;
    for (uint32_t i = 0u; i < INS_ATTITUDE_TRACE_SLOT_COUNT; ++i)
    {
        INSAttitudeTraceSlot_t *slot = &imu_attitude_trace_diag.slot[i];
        slot->state = 0u;
        slot->record_count = 0u;
        slot->write_index = 0u;
        slot->first_index = 0u;
        slot->trigger_sequence = 0u;
        slot->trigger_reason = 0u;
        slot->post_remaining = 0u;
    }
    PlatformMemoryBarrier();
}

static void INSAttitudeTraceAppend(uint32_t task_start_us, uint32_t acquisition_start_us,
    uint32_t acquisition_end_us, uint32_t filter_start_us, uint32_t filter_end_us,
    uint8_t acquisition_ok, uint8_t sample_valid, KFStatus_t filter_status,
    const AttitudeFilterState_t *filter_state)
{
    // 即使环形槽已经冻结，也持续计数，避免漏过后续扰动的失效。
    if (!imu_sample_valid_diag) imu_invalid_samples_diag++;
    if (filter_state->filter.cause == KF_CORRECTION_REJECTED) imu_rejected_correction_samples_diag++;
    if (filter_state->filter.valid && filter_state->filter.prediction_age_ms > attitude_filter_config.max_prediction_ms)
        imu_extended_prediction_samples_diag++;
    if (imu_attitude_trace_diag.magic != INS_ATTITUDE_TRACE_MAGIC ||
        imu_attitude_trace_diag.active_slot >= INS_ATTITUDE_TRACE_SLOT_COUNT)
        return;

    const uint32_t active = imu_attitude_trace_diag.active_slot;
    INSAttitudeTraceSlot_t *slot = &imu_attitude_trace_diag.slot[active];
    const uint32_t index = slot->write_index;
    const uint32_t history_before = slot->record_count;
    INSAttitudeTraceSample_t *sample = &slot->sample[index];
    sample->task_start_us = task_start_us;
    sample->acquisition_start_us = acquisition_start_us;
    sample->acquisition_end_us = acquisition_end_us;
    sample->acc_read_start_us = bmi088_data.acc_read_start_us;
    sample->acc_read_end_us = bmi088_data.acc_read_end_us;
    sample->gyro_read_start_us = bmi088_data.gyro_read_start_us;
    sample->gyro_read_end_us = bmi088_data.gyro_read_end_us;
    sample->filter_start_us = filter_start_us;
    sample->filter_end_us = filter_end_us;
    sample->sample_sequence = bmi088_data.sequence;
    sample->sample_timestamp_ms = bmi088_data.timestamp_ms;
    memcpy(sample->raw_acc, bmi088_data.acc, sizeof(sample->raw_acc));
    memcpy(sample->raw_gyro, bmi088_data.gyro, sizeof(sample->raw_gyro));
    memcpy(sample->corrected_acc, INS.Accel, sizeof(sample->corrected_acc));
    memcpy(sample->corrected_gyro, INS.Gyro, sizeof(sample->corrected_gyro));
    sample->filter_status = (uint32_t)(int32_t)filter_status;
    sample->filter_cause = (uint32_t)(int32_t)filter_state->filter.cause;
    sample->filter_mode = (uint32_t)filter_state->filter.mode;
    sample->filter_valid = filter_state->filter.valid;
    sample->prediction_age_ms = filter_state->filter.prediction_age_ms;
    sample->acquisition_ok = acquisition_ok;
    sample->sample_valid = sample_valid;
    sample->imu_valid = imu_sample_valid_diag;
    RobotSafetySnapshot_t safety = {0};
    const uint8_t safety_available = RobotSafetyGetSnapshot(&safety);
    if (safety_available != 0u)
    {
        sample->safety_state = (uint32_t)safety.state;
        sample->safety_faults = safety.fault_flags;
        sample->safety_generation = safety.control_generation;
        sample->enable_requested = safety.enable_requested;
    }
    AttitudeFilterDebugSnapshot_t filter_debug = {0};
    if (AttitudeFilterGetDebugSnapshot(&attitude_filter, &filter_debug) == KF_OK)
    {
        memcpy(sample->quaternion, filter_debug.quaternion, sizeof(sample->quaternion));
        sample->gyro_norm = filter_debug.gyro_norm;
        sample->acceleration_norm = filter_debug.acceleration_norm;
        sample->innovation_score = filter_debug.innovation_score;
        sample->innovation_threshold = filter_debug.innovation_threshold;
        memcpy(sample->state_variance, filter_debug.state_variance, sizeof(sample->state_variance));
        memcpy(sample->corrected_variance, filter_debug.corrected_variance, sizeof(sample->corrected_variance));
    }

    const uint32_t invalid_reason = !acquisition_ok ? 1u : !sample_valid ? 2u :
        filter_status == KF_PREDICTION_LIMIT ? 3u :
        !filter_state->filter.valid ? 5u : 0u;
    // 仅在新失效的首轮触发；仍有效的校正拒绝继续留在触发前47行中。
    uint32_t trigger_reason = invalid_reason != 0u && !trace_previous_invalid ? invalid_reason : 0u;
    // 人工使能一直保持时，许可代次变化也要留证据，以覆盖IMU以外的撤销原因。
    if (trigger_reason == 0u && safety_available && safety.enable_requested && trace_previous_enable &&
        safety.control_generation != trace_previous_safety_generation)
        trigger_reason = 6u;
    trace_previous_invalid = invalid_reason != 0u; // 持续失效不能在下一槽重复占满记录。
    trace_previous_enable = safety_available && safety.enable_requested; // 初次人工使能不作为故障触发。
    trace_previous_safety_generation = safety.control_generation; // 只用于观察，不改动安全许可。
    PlatformMemoryBarrier();

    if (slot->state == 1u)
    {
        slot->write_index = (index + 1u) % INS_ATTITUDE_TRACE_SAMPLE_COUNT;
        slot->record_count++;
        if (slot->post_remaining > 0u)
            slot->post_remaining--;
        if (slot->post_remaining == 0u)
        {
            PlatformMemoryBarrier();
            slot->state = 2u;
            imu_attitude_trace_diag.capture_count++;
            imu_attitude_trace_diag.active_slot = active + 1u;
            if (active + 1u < INS_ATTITUDE_TRACE_SLOT_COUNT)
            {
                INSAttitudeTraceSlot_t *next = &imu_attitude_trace_diag.slot[active + 1u];
                next->state = 0u;
                next->record_count = 0u;
                next->write_index = 0u;
                next->first_index = 0u;
                next->trigger_sequence = 0u;
                next->trigger_reason = 0u;
                next->post_remaining = 0u;
            }
        }
        return;
    }

    slot->write_index = (index + 1u) % INS_ATTITUDE_TRACE_SAMPLE_COUNT;
    if (slot->record_count < INS_ATTITUDE_TRACE_PRE_SAMPLES)
        slot->record_count++;
    if (trigger_reason != 0u && history_before >= INS_ATTITUDE_TRACE_PRE_SAMPLES)
    {
        slot->first_index = (index + INS_ATTITUDE_TRACE_SAMPLE_COUNT - INS_ATTITUDE_TRACE_PRE_SAMPLES) %
                            INS_ATTITUDE_TRACE_SAMPLE_COUNT;
        slot->record_count = INS_ATTITUDE_TRACE_PRE_SAMPLES + 1u;
        slot->trigger_sequence = bmi088_data.sequence;
        slot->trigger_reason = trigger_reason;
        slot->post_remaining = INS_ATTITUDE_TRACE_POST_SAMPLES;
        PlatformMemoryBarrier();
        slot->state = 1u;
    }
}
#endif

const float xb[3] = {1, 0, 0};
const float yb[3] = {0, 1, 0};
const float zb[3] = {0, 0, 1};

// 用于获取两次采样之间的时间间隔
static uint32_t INS_DWT_Count = 0;
static float dt = 0, t = 0;

static void IMU_Param_Correction(IMU_Param_t *param, float gyro[3], float accel[3]);
static void INSInvalidateControlSnapshot(void);
static void INSPublishControlSnapshot(void);

#if MC02_FEATURE_HEATER
// 失效或依赖受阻的辅助温控不再初始化或周期更新。
static uint8_t INSHeaterAvailable(void)
{
#if defined(MC02_CONFIG_GENERATED)
    return RobotBuildModuleStarted(ROBOT_MODULE_HEATER); // 读取车型启动计划的当前结果。
#else
    return 1u; // 保持未生成车型配置的历史主机测试组合。
#endif
}
#endif

// 用初始加速度估计倾斜角；静止时加速度能表示重力方向，偏航角仍从0开始。
static MathStatus_t InitQuaternion(float *init_q4)
{
    float acc_init[3] = {0};
    float gravity_norm[3] = {0, 0, 1}; // 导航系重力方向；这里的向量长度为1
    float axis_rot[3] = {0};           // 旋转轴
    // 最多尝试200次，收集到100份有效样本后再求平均。
    uint8_t successful_samples = 0u;
    for (uint16_t attempt = 0; attempt < 200u && successful_samples < 100u; ++attempt)
    {
        if (!InsSensorAcquire(bmi088_ins, &bmi088_data) ||
            !BMI088SampleIsFresh(&bmi088_data, PlatformTimeNowMs()))
        {
            TaskMonitorDelayMs(TASK_MONITOR_INS, 1u);
            continue;
        }
        acc_init[X] += bmi088_data.acc[X];
        acc_init[Y] += bmi088_data.acc[Y];
        acc_init[Z] += bmi088_data.acc[Z];
        successful_samples++;
        TaskMonitorDelayMs(TASK_MONITOR_INS, 1u);
    }
    // 只有样本收齐才使用平均值；不足100份时使用水平姿态作为起点。
    if (successful_samples == 100u)
        for (uint8_t i = 0; i < 3; ++i)
            acc_init[i] /= successful_samples;
    else
    {
        acc_init[X] = 0.0f;
        acc_init[Y] = 0.0f;
        acc_init[Z] = 1.0f;
    }
    // 加速度长度接近0时改用向上的方向，避免后续除以0。
    float acc_length;
    MathStatus_t math_status = Vec3NormF32(acc_init, &acc_length);
    if (math_status != MATH_OK) return math_status;
    if (acc_length < 1e-6f)
    {
        acc_init[0] = 0.0f;
        acc_init[1] = 0.0f;
        acc_init[2] = 1.0f;
    }
    // 除以向量长度，把加速度方向的长度调整为1。
    math_status = Vec3NormalizeF32(acc_init, acc_init);
    if (math_status != MATH_OK) return math_status;
    // 计算原始加速度矢量和导航系重力加速度矢量的夹角
    float dot;
    math_status = Vec3DotF32(acc_init, gravity_norm, &dot);
    if (math_status != MATH_OK) return math_status;
    if (dot > 1.0f)
        dot = 1.0f;
    else if (dot < -1.0f)
        dot = -1.0f;
    float angle = acosf(dot);

    math_status = Vec3CrossF32(acc_init, gravity_norm, axis_rot);
    if (math_status != MATH_OK) return math_status;
    float axis_length;
    math_status = Vec3NormF32(axis_rot, &axis_length);
    if (math_status != MATH_OK) return math_status;
    if (axis_length < 1e-6f)
    {
        // 加速度与重力平行: 水平时为初始姿态(单位四元数), 倒置时绕 X 轴转 180°
        if (dot < 0.0f)
        {
            axis_rot[0] = 1.0f;
            axis_rot[1] = 0.0f;
            axis_rot[2] = 0.0f;
        }
        else
        {
            angle = 0.0f;
        }
    }
    else
    {
        // 旋转轴也要调整为长度1，才能用于四元数计算。
        math_status = Vec3NormalizeF32(axis_rot, axis_rot);
        if (math_status != MATH_OK) return math_status;
    }

    float candidate[4] = {cosf(angle / 2.0f), 0.0f, 0.0f, 0.0f};
    for (uint8_t i = 0; i < 2; ++i)
        candidate[i + 1] = axis_rot[i] * sinf(angle / 2.0f); // 轴角公式,第三轴为0(没有z轴分量)
    // 整份初值有限后才交给EKF，失败不发布部分姿态。
    for (uint8_t i = 0u; i < 4u; ++i)
        if (!isfinite(candidate[i])) return MATH_NONFINITE;
    memcpy(init_q4, candidate, sizeof(candidate));
    return MATH_OK;
}

uint8_t INS_ConfigureSensor(PlatformImuPort_t port)
{
    if (ins_init_result != 0u || !InsSensorIsBound(port)) return 0u; // 初始化后不切换，未绑定时保留旧选择。
    ins_sensor_port = port; // 只保存逻辑编号，不在此阶段访问硬件。
    return 1u;
}

attitude_t *INS_Init(void)
{
    INSInvalidateControlSnapshot();
    if (ins_init_result != 0u)
        return (ins_init_result == 3u) ? NULL : (attitude_t *)&INS.Gyro;
#if defined(MC02_PROFILE_COMMISSIONING_GIMBAL) && MC02_PROFILE_COMMISSIONING_GIMBAL
    INSAttitudeTraceInit();
#endif
    INS.init = 1u;
#if MC02_FEATURE_HEATER
    // 初始化传感器或读取参数前先关闭加热输出。
    IMUHeaterForceOff();
    if (INSHeaterAvailable()) IMUHeaterInit(); // 只有模块启动成功才申请温控资源。
#endif
    bmi088_sample_sequence_diag = 0u;
    bmi088_sample_timestamp_ms_diag = 0u;
    imu_sample_valid_diag = 0u;

    bmi088_ins = InsSensorRegister(ins_sensor_port); // 由板级后端绑定所选传感器和总线。
    if (bmi088_ins == NULL)
    {
#if MC02_FEATURE_HEATER
        IMUHeaterForceOff();
#endif
        RobotSafetySetImuValid(0u);
        RobotSafetySetCalibValid(0u);
        INS.q[0] = 1.0f;
        INS.q[1] = 0.0f;
        INS.q[2] = 0.0f;
        INS.q[3] = 0.0f;
        INS.AccelLPF = 0.0085f;
        PlatformProbeDeltaSeconds(&INS_DWT_Count);
        uint32_t error = 0u, retries = 0u;
        InsSensorGetInitDiagnostics(&error, &retries); // 失败日志保留原有诊断信息。
        BSP_LOG_EVENT_2(EV_MODULES_IMU_INS_TASK_C_01, BSP_LOG_FIELD_HEX32((unsigned)error), BSP_LOG_FIELD_U32((unsigned)retries));
        // 保留姿态存储供任务继续运行，但安全状态会记录传感器无效。
        ins_init_result = 3u;
        return NULL;
    }
    IMU_Param.scale[X] = 1;
    IMU_Param.scale[Y] = 1;
    IMU_Param.scale[Z] = 1;
    IMU_Param.Yaw = 0;
    IMU_Param.Pitch = 0;
    IMU_Param.Roll = 0;
    IMU_Param.flag = 1;

    float init_quaternion[4] = {0};
    if (InitQuaternion(init_quaternion) != MATH_OK ||
        AttitudeFilterInit(&attitude_filter,&attitude_filter_config,init_quaternion,
            attitude_filter_workspace,sizeof(attitude_filter_workspace)) != KF_OK)
    {
#if MC02_FEATURE_HEATER
        IMUHeaterForceOff();
#endif
        RobotSafetySetImuValid(0u);
        RobotSafetySetCalibValid(0u);
        ins_init_result = 3u;
        return NULL;
    }
    // 加速度读数波动较大，后续用低通滤波减小高频变化。
    INS.AccelLPF = 0.0085;
    PlatformProbeDeltaSeconds(&INS_DWT_Count);
    ins_init_result = 2u;
    return (attitude_t *)&INS.Gyro; // @todo: 这里偷懒了,不要这样做! 修改INT_t结构体可能会导致异常,待修复.
}

attitude_t *INS_GetAttitude(void)
{
    if (!INS.init)
        return NULL;
    return (attitude_t *)&INS.Gyro;
}

attitude_t *INS_GetStorage(void)
{
    return (attitude_t *)&INS.Gyro;
}

uint8_t INSGetControlSnapshot(INS_Control_Snapshot_s *snapshot)
{
    if (snapshot == NULL)
        return 0u;
    PlatformTaskCriticalEnter();
    *snapshot = ins_control_snapshot;
    PlatformTaskCriticalExit();
    return snapshot->valid;
}

static void INSInvalidateControlSnapshot(void)
{
    PlatformTaskCriticalEnter();
    ins_control_snapshot.valid = 0u;
    PlatformTaskCriticalExit();
}

static void INSPublishControlSnapshot(void)
{
    INS_Control_Snapshot_s candidate = {
        .yaw_rad = INS.Yaw * DEG_2_RAD, // 单圈偏航角换成弧度供外环读取。
        .yaw_total_rad = INS.YawTotalAngle * DEG_2_RAD, // 多圈偏航角换成弧度。
        .pitch_rad = INS.Pitch * DEG_2_RAD, // 俯仰角换成弧度。
        .gyro_rad_s = {INS.Gyro[X], INS.Gyro[Y], INS.Gyro[Z]}, // 三轴角速度已经是 rad/s。
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
        .q = {INS.q[0], INS.q[1], INS.q[2], INS.q[3]}, // 和角速度一起交给上行任务，不跨采样拍读取。
#endif
        .attitude = {
            .Gyro = {INS.Gyro[X], INS.Gyro[Y], INS.Gyro[Z]}, // 兼容消息的角速度仍用 rad/s。
            .Accel = {INS.Accel[X], INS.Accel[Y], INS.Accel[Z]}, // 原始三轴加速度，单位 m/s²。
            .Roll = INS.Roll, // 横滚角保留度。
            .Pitch = INS.Pitch, // 俯仰角保留度。
            .Yaw = INS.Yaw, // 单圈偏航角保留度。
            .YawTotalAngle = INS.YawTotalAngle, // 累计偏航角保留度。
        },
        .timestamp_ms = bmi088_data.timestamp_ms, // 记录采样时刻，后续读取不会延长期限。
        .sequence = bmi088_data.sequence, // 两种单位表示来自同一次采样。
        .valid = 1u, // 仅在有效性检查成功后发布。
    };
    PlatformTaskCriticalEnter();
    ins_control_snapshot = candidate;
    PlatformTaskCriticalExit();
}

   /* INS_Task 每1ms运行一次；这里的计数和温控间隔都按任务调用次数计算。 */
/* ---------------- 性能探针(2026-09, CPU 占用排查) ----------------
   ins_prof_all   : 单次 INS_Task 总耗时
   ins_prof_read  : InsSensorAcquire(传感器读取)
   ins_prof_ekf   : 四元数 EKF 更新
   ins_prof_temp  : 温控(每 2 个 tick 一次) */
volatile PlatformProbe_t ins_prof_all = {0};
volatile PlatformProbe_t ins_prof_read = {0};
volatile PlatformProbe_t ins_prof_ekf = {0};
volatile PlatformProbe_t ins_prof_temp = {0};

void INS_Task(void)
{
    static uint32_t count = 0;
    static float filter_elapsed_s=0.0f;
    const float gravity[3] = {0, 0, 9.81f};
    uint32_t probe_all = PlatformProbeStart();
    uint32_t probe_seg;

    /* 左键或右键长按会提出标定请求；由本任务执行，避免和采样同时占用 SPI。 */
    if (InsSensorCalibrationService())
    {
        INSInvalidateControlSnapshot();
        PlatformProbeDeltaSeconds(&INS_DWT_Count); /* 丢掉标定耗时, 否则 EKF 会拿到一个巨大的 dt */
        PlatformProbeDone(&ins_prof_all, probe_all);
        return;
    }

    dt = PlatformProbeDeltaSeconds(&INS_DWT_Count);
    filter_elapsed_s+=dt;
    t += dt;

    // ins update
    if ((count % 1) == 0)
    {
        AttitudeFilterState_t filter_state = {0};
        KFStatus_t filter_status = KF_NO_MEASUREMENT;
#if defined(MC02_PROFILE_COMMISSIONING_GIMBAL) && MC02_PROFILE_COMMISSIONING_GIMBAL
        const uint32_t task_start_us = (uint32_t)PlatformTimeNowUs();
        uint32_t acquisition_start_us = 0u, acquisition_end_us = 0u;
        uint32_t filter_start_us = 0u, filter_end_us = 0u;
#endif
        probe_seg = PlatformProbeStart();
#if defined(MC02_PROFILE_COMMISSIONING_GIMBAL) && MC02_PROFILE_COMMISSIONING_GIMBAL
        acquisition_start_us = (uint32_t)PlatformTimeNowUs();
#endif
        uint8_t acq_ok = InsSensorAcquire(bmi088_ins, &bmi088_data);
#if defined(MC02_PROFILE_COMMISSIONING_GIMBAL) && MC02_PROFILE_COMMISSIONING_GIMBAL
        acquisition_end_us = (uint32_t)PlatformTimeNowUs();
#endif
        PlatformProbeDone(&ins_prof_read, probe_seg);

        uint8_t sample_valid = (acq_ok != 0u) &&
                               BMI088SampleIsFresh(&bmi088_data, PlatformTimeNowMs());
        for (uint8_t axis = 0u; axis < 3u; ++axis)
            sample_valid = (uint8_t)(sample_valid && isfinite(bmi088_data.acc[axis]));

#if defined(MC02_VISION_PROTOCOL_V2) && MC02_FEATURE_VISION
        VisionIMUSample_t vision_imu_sample = {0};
        if (sample_valid != 0u)
        {
            vision_imu_sample.valid = 1u;
            vision_imu_sample.sample_sequence = bmi088_data.sequence;
            vision_imu_sample.sample_time_ms = bmi088_data.timestamp_ms;
            memcpy(vision_imu_sample.acceleration_m_s2, bmi088_data.acc,
                   sizeof(vision_imu_sample.acceleration_m_s2));
        }
        // 原始加速度状态独立于EKF结果；坏样本立即发布无效标记，避免远端沿用旧值。
        (void)VisionUpdateIMUSample(&vision_imu_sample);
#endif

        // 样本读取失败或已经过期时，清除有效标记、撤下旧姿态并关闭温控输入。
        if (!sample_valid)
        {
            INSInvalidateControlSnapshot();
            imu_sample_valid_diag = 0u;
            bmi088_data.valid = 0u;
            RobotSafetySetImuValid(0u);
#if MC02_FEATURE_VISION && !defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
            VisionUpdateTx(0u, 0.0f, 0.0f, 0.0f, 0.0f,
                           0.0f, 0.0f, 0.0f, 0.0f,
                           VISION_BULLET_SPEED_DEFAULT, 0u);
#endif
#if MC02_FEATURE_HEATER
            Robot_Status_e state = RobotSafetyGetState();
            uint8_t force_off = (state == ROBOT_ESTOP || state == ROBOT_FAULT) ? 1u : 0u;
            if (INSHeaterAvailable()) IMUHeaterUpdate(NULL, force_off); // 降级后不再周期调用温控。
#endif
#if defined(MC02_PROFILE_COMMISSIONING_GIMBAL) && MC02_PROFILE_COMMISSIONING_GIMBAL
            (void)AttitudeFilterGetState(&attitude_filter, &filter_state);
#endif
            goto ins_sample_processed;
        }
        bmi088_sample_sequence_diag = bmi088_data.sequence;
        bmi088_sample_timestamp_ms_diag = bmi088_data.timestamp_ms;
        INS.Accel[X] = bmi088_data.acc[X];
        INS.Accel[Y] = bmi088_data.acc[Y];
        INS.Accel[Z] = bmi088_data.acc[Z];
        INS.Gyro[X] = bmi088_data.gyro[X];
        INS.Gyro[Y] = bmi088_data.gyro[Y];
        INS.Gyro[Z] = bmi088_data.gyro[Z];

        // demo function,用于修正安装误差,可以不管,本demo暂时没用
        IMU_Param_Correction(&IMU_Param, INS.Gyro, INS.Accel);

        // 计算重力加速度矢量和b系的XY两轴的夹角,可用作功能扩展,本demo暂时没用
        // INS.atanxz = -atan2f(INS.Accel[X], INS.Accel[Z]) * 180 / PI;
        // INS.atanyz = atan2f(INS.Accel[Y], INS.Accel[Z]) * 180 / PI;

        // 完整BMI088样本通过同一入口交给所选后端。
        probe_seg = PlatformProbeStart();
        AttitudeFilterInput_t filter_input={
            .dt_s=filter_elapsed_s,
            .now_ms=PlatformTimeNowMs(),
            .sample_time_ms=bmi088_data.timestamp_ms,
            .sequence=bmi088_data.sequence,
            .accelerometer_valid=sample_valid,
        };
        memcpy(filter_input.gyroscope_rad_s,INS.Gyro,sizeof(filter_input.gyroscope_rad_s));
        memcpy(filter_input.accelerometer_m_s2,INS.Accel,sizeof(filter_input.accelerometer_m_s2));
#if defined(MC02_PROFILE_COMMISSIONING_GIMBAL) && MC02_PROFILE_COMMISSIONING_GIMBAL
        filter_start_us = (uint32_t)PlatformTimeNowUs();
#endif
        filter_status=AttitudeFilterUpdate(&attitude_filter,&filter_input,&filter_state);
#if defined(MC02_PROFILE_COMMISSIONING_GIMBAL) && MC02_PROFILE_COMMISSIONING_GIMBAL
        filter_end_us = (uint32_t)PlatformTimeNowUs();
#endif
        filter_elapsed_s=0.0f;
        imu_filter_mode_diag=filter_state.filter.mode;
        imu_filter_age_ms_diag=filter_state.filter.prediction_age_ms;
        imu_filter_cause_diag=filter_state.filter.cause;
        PlatformProbeDone(&ins_prof_ekf, probe_seg);

        // 滤波失效立即撤销许可；严重预测失败由显式重置恢复，不重建参考姿态。
        if ((filter_status!=KF_OK && filter_status!=KF_PREDICTED) || !filter_state.filter.valid)
        {
            INSInvalidateControlSnapshot();
            imu_sample_valid_diag=0u;
            RobotSafetySetImuValid(0u);
#if MC02_FEATURE_VISION && !defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
            VisionUpdateTx(0u,0,0,0,0,0,0,0,0,VISION_BULLET_SPEED_DEFAULT,0u);
#endif
#if MC02_FEATURE_HEATER
            if (INSHeaterAvailable()) IMUHeaterUpdate(NULL,1u); // 降级后不再更新失效模块。
#endif
            goto ins_sample_processed;
        }

        memcpy(INS.q,filter_state.quaternion,sizeof(INS.q));

        // 机体系基向量转换到导航坐标系，本例选取惯性系为导航系
        BodyFrameToEarthFrame(xb, INS.xn, INS.q);
        BodyFrameToEarthFrame(yb, INS.yn, INS.q);
        BodyFrameToEarthFrame(zb, INS.zn, INS.q);

        // 将重力从导航坐标系n转换到机体系b,随后根据加速度计数据计算运动加速度
        float gravity_b[3];
        EarthFrameToBodyFrame(gravity, gravity_b, INS.q);
        // 先减去当前姿态下的重力，再滤掉高频变化，得到机体运动加速度。
        for (uint8_t i = 0; i < 3; ++i)
        {
            INS.MotionAccel_b[i] = (INS.Accel[i] - gravity_b[i]) * dt / (INS.AccelLPF + dt) + INS.MotionAccel_b[i] * INS.AccelLPF / (INS.AccelLPF + dt);
        }
        BodyFrameToEarthFrame(INS.MotionAccel_b, INS.MotionAccel_n, INS.q); // 转换回导航系n

        INS.Yaw = filter_state.yaw_deg;
        INS.Pitch = filter_state.pitch_deg;
        INS.Roll = filter_state.roll_deg;
        INS.YawTotalAngle = filter_state.yaw_total_deg;

        // 任一姿态或角速度不是有效数值时，都不把这组结果送给视觉端。
        uint8_t imu_valid = sample_valid && isfinite(INS.q[0]) && isfinite(INS.q[1]) && isfinite(INS.q[2]) && isfinite(INS.q[3]) &&
                            isfinite(INS.Gyro[X]) && isfinite(INS.Gyro[Y]) && isfinite(INS.Gyro[Z]) &&
                            isfinite(INS.Yaw) && isfinite(INS.Pitch) && isfinite(INS.YawTotalAngle);
        RobotSafetySetImuValid(imu_valid);
        imu_sample_valid_diag = imu_valid;

        if (imu_valid)
        {
            /* 同一份姿态和陀螺快照供云台外环使用，并沿用 BMI088 来源时间。 */
            INSPublishControlSnapshot();
            // 综合视觉版由 RobotTask 复核接管条件后组帧，INS 不再同时写入发送缓存。
            // 其他构建沿用原约定：角度转 rad，角速度直接取机体轴 rad/s。
#if MC02_FEATURE_VISION && !defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
            VisionUpdateTx(
#if defined(MC02_PROFILE_COMMISSIONING_VISION_GIMBAL)
                           RobotSafetyGetState() == ROBOT_READY ? 1u : 0u,
                           // mode 1 只报告遥控和反馈已准备；电机仍须另获新视觉许可。
#else
                           RobotSafetyIsReady() ? 1u : 0u,
#endif
                           INS.q[0], INS.q[1], INS.q[2], INS.q[3],
                           INS.Yaw * DEG_2_RAD, INS.Gyro[Z],
                           INS.Pitch * DEG_2_RAD, INS.Gyro[X], // 哨兵俯仰绕 IMU 的 X 轴转动；上行保留 IMU 方向和 rad/s。
                           VISION_BULLET_SPEED_DEFAULT, 0);
#endif
        }
        else
            INSInvalidateControlSnapshot();
        ins_sample_processed:
#if defined(MC02_PROFILE_COMMISSIONING_GIMBAL) && MC02_PROFILE_COMMISSIONING_GIMBAL
        INSAttitudeTraceAppend(task_start_us, acquisition_start_us, acquisition_end_us,
            filter_start_us, filter_end_us, acq_ok, sample_valid, filter_status, &filter_state);
#endif
        ;
    }

#if MC02_FEATURE_HEATER
    // 每两次任务调用更新一次温控；急停或故障时强制关闭加热。
    if ((count % 2) == 0 && INSHeaterAvailable())
    {
        probe_seg = PlatformProbeStart();
        Robot_Status_e state = RobotSafetyGetState();
        uint8_t force_off = (state == ROBOT_ESTOP || state == ROBOT_FAULT || !imu_sample_valid_diag) ? 1 : 0;
        IMUHeaterUpdate(&bmi088_data, force_off);
        PlatformProbeDone(&ins_prof_temp, probe_seg);
    }
#endif

    if ((count++ % 1000) == 0)
    {
        // 1Hz 可以加入monitor函数,检查IMU是否正常运行/离线
    }
    PlatformProbeDone(&ins_prof_all, probe_all);
}


void BodyFrameToEarthFrame(const float *vecBF, float *vecEF, float *q)
{
    vecEF[0] = 2.0f * ((0.5f - q[2] * q[2] - q[3] * q[3]) * vecBF[0] +
                       (q[1] * q[2] - q[0] * q[3]) * vecBF[1] +
                       (q[1] * q[3] + q[0] * q[2]) * vecBF[2]);

    vecEF[1] = 2.0f * ((q[1] * q[2] + q[0] * q[3]) * vecBF[0] +
                       (0.5f - q[1] * q[1] - q[3] * q[3]) * vecBF[1] +
                       (q[2] * q[3] - q[0] * q[1]) * vecBF[2]);

    vecEF[2] = 2.0f * ((q[1] * q[3] - q[0] * q[2]) * vecBF[0] +
                       (q[2] * q[3] + q[0] * q[1]) * vecBF[1] +
                       (0.5f - q[1] * q[1] - q[2] * q[2]) * vecBF[2]);
}


void EarthFrameToBodyFrame(const float *vecEF, float *vecBF, float *q)
{
    vecBF[0] = 2.0f * ((0.5f - q[2] * q[2] - q[3] * q[3]) * vecEF[0] +
                       (q[1] * q[2] + q[0] * q[3]) * vecEF[1] +
                       (q[1] * q[3] - q[0] * q[2]) * vecEF[2]);

    vecBF[1] = 2.0f * ((q[1] * q[2] - q[0] * q[3]) * vecEF[0] +
                       (0.5f - q[1] * q[1] - q[3] * q[3]) * vecEF[1] +
                       (q[2] * q[3] + q[0] * q[1]) * vecEF[2]);

    vecBF[2] = 2.0f * ((q[1] * q[3] + q[0] * q[2]) * vecEF[0] +
                       (q[2] * q[3] - q[0] * q[1]) * vecEF[1] +
                       (0.5f - q[1] * q[1] - q[2] * q[2]) * vecEF[2]);
}

/**
 * @brief reserved.用于修正IMU安装误差与标度因数误差,即陀螺仪轴和云台轴的安装偏移
 *
 *
 * @param param IMU参数
 * @param gyro  角速度
 * @param accel 加速度
 */
static void IMU_Param_Correction(IMU_Param_t *param, float gyro[3], float accel[3])
{
    static float lastYawOffset, lastPitchOffset, lastRollOffset;
    static float c_11, c_12, c_13, c_21, c_22, c_23, c_31, c_32, c_33;
    float cosPitch, cosYaw, cosRoll, sinPitch, sinYaw, sinRoll;

    if (fabsf(param->Yaw - lastYawOffset) > 0.001f ||
        fabsf(param->Pitch - lastPitchOffset) > 0.001f ||
        fabsf(param->Roll - lastRollOffset) > 0.001f || param->flag)
    {
        cosYaw = FastTrigCosF32(param->Yaw / 57.295779513f); // yaw 偏角转弧度并求余弦。
        cosPitch = FastTrigCosF32(param->Pitch / 57.295779513f); // pitch 偏角转弧度并求余弦。
        cosRoll = FastTrigCosF32(param->Roll / 57.295779513f); // roll 偏角转弧度并求余弦。
        sinYaw = FastTrigSinF32(param->Yaw / 57.295779513f); // yaw 偏角转弧度并求正弦。
        sinPitch = FastTrigSinF32(param->Pitch / 57.295779513f); // pitch 偏角转弧度并求正弦。
        sinRoll = FastTrigSinF32(param->Roll / 57.295779513f); // roll 偏角转弧度并求正弦。

        // 1.yaw(alpha) 2.pitch(beta) 3.roll(gamma)
        c_11 = cosYaw * cosRoll + sinYaw * sinPitch * sinRoll; // 原 X 对目标 X 的系数。
        c_12 = cosPitch * sinYaw; // 原 Y 对目标 X 的系数。
        c_13 = cosYaw * sinRoll - cosRoll * sinYaw * sinPitch; // 原 Z 对目标 X 的系数。
        c_21 = cosYaw * sinPitch * sinRoll - cosRoll * sinYaw; // 原 X 对目标 Y 的系数。
        c_22 = cosYaw * cosPitch; // 原 Y 对目标 Y 的系数。
        c_23 = -sinYaw * sinRoll - cosYaw * cosRoll * sinPitch; // 原 Z 对目标 Y 的系数。
        c_31 = -cosPitch * sinRoll; // 原 X 对目标 Z 的系数。
        c_32 = sinPitch; // 原 Y 对目标 Z 的系数。
        c_33 = cosPitch * cosRoll; // 原 Z 对目标 Z 的系数。
        param->flag = 0; // 本次已应用强制更新请求。
    }
    float gyro_temp[3];
    for (uint8_t i = 0; i < 3; ++i) // 三轴先缩放并留存，避免原地写入覆盖后续输入。
        gyro_temp[i] = gyro[i] * param->scale[i]; // 应用该轴的陀螺仪比例系数。

    // 旋转矩阵第一行将原始三轴投影到目标 X 轴。
    gyro[X] = c_11 * gyro_temp[X] +
              c_12 * gyro_temp[Y] +
              c_13 * gyro_temp[Z];
    // 第二行将原始三轴投影到目标 Y 轴。
    gyro[Y] = c_21 * gyro_temp[X] +
              c_22 * gyro_temp[Y] +
              c_23 * gyro_temp[Z];
    // 第三行将原始三轴投影到目标 Z 轴。
    gyro[Z] = c_31 * gyro_temp[X] +
              c_32 * gyro_temp[Y] +
              c_33 * gyro_temp[Z];

    float accel_temp[3];
    for (uint8_t i = 0; i < 3; ++i) // 先复制三轴，后续原地写入不会破坏输入。
        accel_temp[i] = accel[i]; // 保存当前轴的加速度。

    // 第一行计算目标 X 轴加速度。
    accel[X] = c_11 * accel_temp[X] +
               c_12 * accel_temp[Y] +
               c_13 * accel_temp[Z];
    // 第二行计算目标 Y 轴加速度。
    accel[Y] = c_21 * accel_temp[X] +
               c_22 * accel_temp[Y] +
               c_23 * accel_temp[Z];
    // 第三行计算目标 Z 轴加速度。
    accel[Z] = c_31 * accel_temp[X] +
               c_32 * accel_temp[Y] +
               c_33 * accel_temp[Z];

    lastYawOffset = param->Yaw; // 保存本次 yaw 偏角，供下次判断是否重算矩阵。
    lastPitchOffset = param->Pitch; // 保存本次 pitch 偏角。
    lastRollOffset = param->Roll; // 保存本次 roll 偏角。
}

//------------------------------------functions below are not used in this demo-------------------------------------------------
//----------------------------------you can read them for learning or programming-----------------------------------------------
//----------------------------------they could also be helpful for further design-----------------------------------------------


void QuaternionUpdate(float *q, float gx, float gy, float gz, float dt)
{
    float qa, qb, qc;

    gx *= 0.5f * dt;
    gy *= 0.5f * dt;
    gz *= 0.5f * dt;
    qa = q[0];
    qb = q[1];
    qc = q[2];
    q[0] += (-qb * gx - qc * gy - q[3] * gz);
    q[1] += (qa * gx + qc * gz - q[3] * gy);
    q[2] += (qa * gy - qb * gz + q[3] * gx);
    q[3] += (qa * gz + qb * gy - qc * gx);
}


void QuaternionToEularAngle(float *q, float *Yaw, float *Pitch, float *Roll)
{
    *Yaw = atan2f(2.0f * (q[0] * q[3] + q[1] * q[2]), 2.0f * (q[0] * q[0] + q[1] * q[1]) - 1.0f) * 57.295779513f;
    *Pitch = atan2f(2.0f * (q[0] * q[1] + q[2] * q[3]), 2.0f * (q[0] * q[0] + q[3] * q[3]) - 1.0f) * 57.295779513f;
    *Roll = asinf(2.0f * (q[0] * q[2] - q[1] * q[3])) * 57.295779513f;
}


void EularAngleToQuaternion(float Yaw, float Pitch, float Roll, float *q)
{
    float cosPitch, cosYaw, cosRoll, sinPitch, sinYaw, sinRoll;
    Yaw /= 57.295779513f; // 偏航输入从度转换为弧度。
    Pitch /= 57.295779513f; // 俯仰输入从度转换为弧度。
    Roll /= 57.295779513f; // 横滚输入从度转换为弧度。
    cosPitch = FastTrigCosF32(Pitch / 2); // 俯仰半角余弦用于组合四元数。
    cosYaw = FastTrigCosF32(Yaw / 2); // 偏航半角余弦用于组合四元数。
    cosRoll = FastTrigCosF32(Roll / 2); // 横滚半角余弦用于组合四元数。
    sinPitch = FastTrigSinF32(Pitch / 2); // 俯仰半角正弦用于组合四元数。
    sinYaw = FastTrigSinF32(Yaw / 2); // 偏航半角正弦用于组合四元数。
    sinRoll = FastTrigSinF32(Roll / 2); // 横滚半角正弦用于组合四元数。
    q[0] = cosPitch * cosRoll * cosYaw + sinPitch * sinRoll * sinYaw; // 写入四元数 w 分量。
    q[1] = sinPitch * cosRoll * cosYaw - cosPitch * sinRoll * sinYaw; // 写入四元数 x 分量。
    q[2] = sinPitch * cosRoll * sinYaw + cosPitch * sinRoll * cosYaw; // 写入四元数 y 分量。
    q[3] = cosPitch * cosRoll * sinYaw - sinPitch * sinRoll * cosYaw; // 写入四元数 z 分量。
}
