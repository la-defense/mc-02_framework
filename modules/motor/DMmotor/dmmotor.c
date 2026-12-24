/**
 * @file dmmotor.c
 * @brief 注册 DM 直接力矩实例，并由每个电机任务独占处理命令和周期报文。
 * @note 注册与任务创建须在调度器启动前串行完成；不在初始化阶段驱动电机。
 */
#include "dmmotor.h"
#include "board_can_stm32.h"

#include "bsp_can.h"
#include "cmsis_os.h"
#include "daemon.h"
#include "memory.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define DM_ENABLE_RETRY_INTERVAL_MS 100u // 等待电调状态反馈后才重发使能命令。
#define DM_ENABLE_MAX_ATTEMPTS 3u // 超过重试次数后锁定本次使能失败。

typedef struct
{
    float velocity;
    float last_position;
    float position;
    float torque;
    float mos_temperature;
    float rotor_temperature;
    uint32_t update_ms;
} DM_Motor_Measure_t;

struct DMMotorInstance
{
    DM_Motor_Measure_t measure;
    Motor_Control_Setting_s setting;
    DMMotorProfile_t profile; // 登记时复制；收发换算只用本台量程，访问方式之后不可修改。
    float pid_ref;
    uint32_t tx_id;
    uint32_t rx_id;
    FDCAN_HandleTypeDef *can_handle;
    CANInstance *can_instance;
    DaemonInstance *daemon;
    uint32_t command_sequence;
    uint32_t command_tx_request_id;
    uint32_t periodic_tx_request_id; // 停止时撤销尚未交给硬件的旧力矩。
    DMMotorCommandType_t command_type;
    DMMotorCommandResult_t command_result;
    DMMotorCalculationStatus_t calculation_status;
    uint8_t task_ready;
    uint8_t running;
    uint8_t protocol_enabled;
    uint8_t reference_available;
    uint8_t command_processing;
    uint8_t enable_transition_pending;
    uint8_t enable_failed;
    uint8_t enable_attempts;
    uint8_t check_feedback_id; // DM8009 只读实例核对反馈编号；旧协议实例保持原有接收规则。
    uint32_t enable_last_tx_ms;
};

static DMMotorInstance *dm_instances[DM_MOTOR_CNT];
static osThreadId dm_task_handles[DM_MOTOR_CNT];
static uint8_t dm_instance_count;
static uint8_t dm_control_started;

#if defined(MC02_PROFILE_COMMISSIONING_GIMBAL) && MC02_PROFILE_COMMISSIONING_GIMBAL
#define DM_MODE_TRACE_CAPACITY 128u
typedef struct
{
    uint32_t time_ms;
    uint32_t event;
    uint32_t tx_id;
    uint32_t rx_id;
    uint32_t command_sequence;
    uint32_t command_type;
    uint32_t command_result;
    uint32_t running;
    uint32_t protocol_enabled;
    uint32_t enable_transition_pending;
} DMModeTraceEvent_t;

_Static_assert(sizeof(DMModeTraceEvent_t) == 40u, "DM trace event layout changed");
volatile uint32_t dm_mode_trace_head __attribute__((section(".imu_trace"), aligned(4)));
volatile uint32_t dm_mode_trace_count __attribute__((section(".imu_trace"), aligned(4)));
DMModeTraceEvent_t dm_mode_trace_diag[DM_MODE_TRACE_CAPACITY]
    __attribute__((section(".imu_trace"), aligned(32)));

/* 调用方须持有 DM 实例临界区；只记录状态变化，不参与命令仲裁。 */
static void DMMotorModeTraceRecordLocked(const DMMotorInstance *motor, uint32_t event)
{
    const uint32_t head = dm_mode_trace_head;
    const uint32_t index = head % DM_MODE_TRACE_CAPACITY;
    dm_mode_trace_diag[index] = (DMModeTraceEvent_t){
        .time_ms = HAL_GetTick(),
        .event = event,
        .tx_id = motor->tx_id,
        .rx_id = motor->rx_id,
        .command_sequence = motor->command_sequence,
        .command_type = (uint32_t)motor->command_type,
        .command_result = (uint32_t)motor->command_result,
        .running = motor->running,
        .protocol_enabled = motor->protocol_enabled,
        .enable_transition_pending = motor->enable_transition_pending,
    };
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    dm_mode_trace_head = head + 1u;
    if (dm_mode_trace_count < DM_MODE_TRACE_CAPACITY)
        dm_mode_trace_count++;
}
#endif
static uint8_t dm_registry_quarantined;

static void DMMotorTask(void const *argument);

/* CMSIS-RTOS v1 要求任务定义为编译期对象，名称固定且每个实例只建一次。 */
osThreadDef(dm_motor_0, DMMotorTask, osPriorityNormal, 0, 128);
osThreadDef(dm_motor_1, DMMotorTask, osPriorityNormal, 0, 128);
osThreadDef(dm_motor_2, DMMotorTask, osPriorityNormal, 0, 128);
osThreadDef(dm_motor_3, DMMotorTask, osPriorityNormal, 0, 128);

static const osThreadDef_t *const dm_task_definitions[DM_MOTOR_CNT] = {
    osThread(dm_motor_0), osThread(dm_motor_1), osThread(dm_motor_2), osThread(dm_motor_3)};

static uint8_t DMMotorIsRegistered(const DMMotorInstance *motor)
{
    if (motor == NULL)
        return 0u;
    // 只比较已发布的实例地址，避免查询接口解引用调用者传入的未知指针。
    for (uint8_t i = 0u; i < dm_instance_count; ++i)
    {
        if (dm_instances[i] == motor)
            return 1u;
    }
    return 0u;
}

static uint8_t DMMotorSupportedBus(FDCAN_HandleTypeDef *handle)
{
    return (uint8_t)(handle == &hfdcan1 || handle == &hfdcan2 || handle == &hfdcan3);
}

/* 反馈状态或发送失败后锁定本轮使能，等待明确的失能请求再重试。 */
static void DMMotorFailEnableLocked(DMMotorInstance *motor)
{
    motor->enable_failed = 1u;
    motor->enable_transition_pending = 0u;
    motor->protocol_enabled = 0u;
    motor->running = 0u;
    motor->reference_available = 0u;
    motor->pid_ref = 0.0f;
    if (motor->command_type == DMMOTOR_COMMAND_ENABLE)
        motor->command_result = DMMOTOR_COMMAND_REJECTED;
#if defined(MC02_PROFILE_COMMISSIONING_GIMBAL) && MC02_PROFILE_COMMISSIONING_GIMBAL
    DMMotorModeTraceRecordLocked(motor, 6u); // 使能等待或发送失败。
#endif
}

static void DMMotorDecode(CANInstance *can_instance)
{
    if (can_instance == NULL || can_instance->id == NULL || can_instance->rx_len < 8u)
        return;

    DMMotorInstance *motor = (DMMotorInstance *)can_instance->id;
    const uint8_t *data = can_instance->rx_buff;
    DMProtocolFeedback_t feedback;
    if (!DMProtocolDecodeFeedback(&motor->profile.range,data,can_instance->rx_len,&feedback)) return;
    // CAN 分发只识别总线和 Master ID（rx_id）。数据首字节低四位对应电机 CAN ID（tx_id），
    // 两者用途不同。串号时既不覆盖测量，也不向在线监测上报一次新的接收。
    if (motor->check_feedback_id != 0u && feedback.motor_id != (motor->tx_id & 0x0fu)) return;
    const uint8_t motor_state = feedback.state; // DM反馈高四位为实际状态，1为已使能。
    taskENTER_CRITICAL();
    if (motor->profile.access == DMMOTOR_ACCESS_RX_ONLY)
    {
        motor->protocol_enabled = 0u; // 外部工具使能反馈也不能打开本地只读实例。
        motor->running = 0u;
        motor->reference_available = 0u;
        motor->pid_ref = 0.0f;
    }
    else if (motor_state == 1u && motor->command_type == DMMOTOR_COMMAND_ENABLE &&
        motor->enable_transition_pending != 0u)
    {
        motor->protocol_enabled = 1u; // 只凭电调的使能状态开放力矩控制。
        motor->running = 1u;
        motor->enable_transition_pending = 0u;
        motor->enable_failed = 0u;
        motor->enable_attempts = 0u;
        motor->pid_ref = 0.0f;
        motor->reference_available = 0u;
#if defined(MC02_PROFILE_COMMISSIONING_GIMBAL) && MC02_PROFILE_COMMISSIONING_GIMBAL
        DMMotorModeTraceRecordLocked(motor, 4u); // 收到电调使能反馈。
#endif
    }
    else if (motor_state != 1u)
    {
        const uint8_t was_enabled = motor->protocol_enabled;
        motor->protocol_enabled = 0u; // 失能状态不能沿用本地使能标记。
        motor->running = 0u;
        motor->reference_available = 0u;
        motor->pid_ref = 0.0f;
        if ((was_enabled != 0u && motor->command_type != DMMOTOR_COMMAND_DISABLE) ||
            (motor_state > 1u && motor->enable_transition_pending != 0u))
            DMMotorFailEnableLocked(motor); // 电调撤销使能或报告故障后等人工重新失能。
#if defined(MC02_PROFILE_COMMISSIONING_GIMBAL) && MC02_PROFILE_COMMISSIONING_GIMBAL
        if (was_enabled != 0u)
            DMMotorModeTraceRecordLocked(motor, 5u); // 收到电调失能或故障反馈。
#endif
    }
    motor->measure.last_position = motor->measure.position;
    motor->measure.position = feedback.position; // 该帧的所有字段在同一临界区发布。
    motor->measure.velocity = feedback.velocity;
    motor->measure.torque = feedback.torque;
    motor->measure.mos_temperature = (float)feedback.mos_temperature;
    motor->measure.rotor_temperature = (float)feedback.rotor_temperature;
    motor->measure.update_ms = can_instance->rx_timestamp_ms; // 记录反馈接收时刻，供上层判断新鲜度。
    taskEXIT_CRITICAL();
    (void)DaemonReportAt(motor->daemon, can_instance->rx_timestamp_ms,
        DAEMON_REPORT_TRANSPORT_VALID | DAEMON_REPORT_DATA_PRESENT | DAEMON_REPORT_DATA_VALID);
}

static void DMMotorLostCallback(const DaemonEvent_t *event, void *owner)
{
    (void)event;
    (void)owner;
}

static void DMMotorWriteModeFrame(CANInstance *can_instance, DMMotor_Mode_e command)
{
    memset(can_instance->tx_buff, 0xff, 7u);
    can_instance->tx_buff[7] = (uint8_t)command;
}

static uint8_t DMMotorWriteControlFrame(DMMotorInstance *motor, float torque)
{
    return DMProtocolEncodeTorque(&motor->profile.range, torque, motor->can_instance->tx_buff);
}

static uint8_t DMMotorProcessCommand(DMMotorInstance *motor)
{
    if (motor->profile.access != DMMOTOR_ACCESS_CONTROL) return 0u; // 只读实例不向发送队列交付命令。
    DMMotorCommandType_t type = DMMOTOR_COMMAND_NONE;
    uint32_t sequence = 0u;
    uint32_t tx_request_id = 0u;

    taskENTER_CRITICAL();
    if (motor->command_result == DMMOTOR_COMMAND_PENDING && motor->command_processing == 0u)
    {
        // 排队后仍复查本地运行状态，避免活动期间执行编码器置零。
        if (motor->command_type == DMMOTOR_COMMAND_ZERO_POSITION && motor->running != 0u)
        {
            motor->command_result = DMMOTOR_COMMAND_REJECTED;
            taskEXIT_CRITICAL();
            return 1u;
        }
        motor->command_processing = 1u;
        type = motor->command_type;
        sequence = motor->command_sequence;
        tx_request_id = motor->command_tx_request_id;
    }
    taskEXIT_CRITICAL();

    if (type == DMMOTOR_COMMAND_NONE)
        return 0u;

    uint8_t accepted = 0u;
    if (tx_request_id != 0u)
    {
        CAN_TxResult_t tx_result;
        memset(&tx_result, 0, sizeof(tx_result));
        if (CANGetTxRequestState(tx_request_id, &tx_result) != 0u)
        {
            accepted = (uint8_t)(tx_result.state == CAN_TX_RESULT_COMPLETE);
            if (tx_result.state == CAN_TX_RESULT_QUEUED ||
                tx_result.state == CAN_TX_RESULT_ACTIVE ||
                tx_result.state == CAN_TX_RESULT_IN_FLIGHT)
            {
                taskENTER_CRITICAL();
                if (motor->command_sequence == sequence &&
                    motor->command_result == DMMOTOR_COMMAND_PENDING)
                    motor->command_processing = 0u;
                taskEXIT_CRITICAL();
                return 1u;
            }
            if (tx_result.state == CAN_TX_RESULT_FAILED ||
                tx_result.state == CAN_TX_RESULT_EXPIRED ||
                tx_result.state == CAN_TX_RESULT_CANCELLED ||
                tx_result.state == CAN_TX_RESULT_SUPERSEDED)
                accepted = 0u;
        }
    }
    else
    {
        // 任务在本地候选帧中准备命令；队列接收后即可复用实例缓冲。
        if (type == DMMOTOR_COMMAND_ENABLE)
            DMMotorWriteModeFrame(motor->can_instance, DM_CMD_MOTOR_MODE);
        else if (type == DMMOTOR_COMMAND_DISABLE)
            DMMotorWriteModeFrame(motor->can_instance, DM_CMD_RESET_MODE);
        else
            DMMotorWriteModeFrame(motor->can_instance, DM_CMD_ZERO_POSITION);
        const CAN_TxFrame_t frame = {
            .identifier = motor->tx_id,
            .identifier_type = CAN_TX_ID_STANDARD,
            .data = motor->can_instance->tx_buff,
            .length = 8u,
        };
        uint32_t request_id = 0u;
        const CAN_TxSubmitStatus_t submit_status = CANSubmitOneShot(
            motor->can_handle, motor->can_instance, &frame, CAN_TX_PRIORITY_URGENT,
            100u, &request_id);
        taskENTER_CRITICAL();
        if (motor->command_sequence == sequence &&
            motor->command_result == DMMOTOR_COMMAND_PENDING)
        {
            if (submit_status == CAN_TX_SUBMIT_ACCEPTED)
                motor->command_tx_request_id = request_id;
            else
            {
                motor->command_result = DMMOTOR_COMMAND_REJECTED;
                motor->enable_transition_pending = 0u;
                if (type == DMMOTOR_COMMAND_ENABLE)
                    DMMotorFailEnableLocked(motor);
            }
        }
        motor->command_processing = 0u;
        taskEXIT_CRITICAL();
        return 1u;
    }

    taskENTER_CRITICAL();
    if (motor->command_sequence == sequence && motor->command_result == DMMOTOR_COMMAND_PENDING)
    {
        motor->command_result = accepted != 0u ? DMMOTOR_COMMAND_ACCEPTED : DMMOTOR_COMMAND_REJECTED;
        motor->command_tx_request_id = 0u;
        if (type == DMMOTOR_COMMAND_ENABLE && accepted != 0u)
        {
            if (motor->enable_transition_pending != 0u)
            {
                motor->enable_attempts++;
                motor->enable_last_tx_ms = HAL_GetTick();
                motor->protocol_enabled = 0u;
                motor->running = 0u; // CAN 发送完成仍须等待电调回报使能。
                motor->pid_ref = 0.0f;
                motor->reference_available = 0u;
#if defined(MC02_PROFILE_COMMISSIONING_GIMBAL) && MC02_PROFILE_COMMISSIONING_GIMBAL
                DMMotorModeTraceRecordLocked(motor, 7u); // CAN接受使能帧，仍等待电调反馈。
#endif
            }
        }
        else if (type == DMMOTOR_COMMAND_DISABLE && accepted != 0u)
        {
            motor->protocol_enabled = 0u; // 退出命令被 CAN 接受后不再发送周期力矩帧。
            motor->running = 0u;
            motor->reference_available = 0u;
            motor->pid_ref = 0.0f;
#if defined(MC02_PROFILE_COMMISSIONING_GIMBAL) && MC02_PROFILE_COMMISSIONING_GIMBAL
            DMMotorModeTraceRecordLocked(motor, 8u); // CAN接受失能帧。
#endif
        }
        else if (type == DMMOTOR_COMMAND_ENABLE)
        {
            DMMotorFailEnableLocked(motor); // CAN 未完成时不能继续尝试出力。
        }
    }
    motor->command_processing = 0u;
    taskEXIT_CRITICAL();
    return 1u;
}

/* 以 100 ms 间隔重发未获电调确认的命令，最多尝试三次。 */
static void DMMotorProcessEnableRetry(DMMotorInstance *motor, uint32_t now_ms)
{
    taskENTER_CRITICAL();
    if (motor->enable_transition_pending == 0u ||
        motor->command_type != DMMOTOR_COMMAND_ENABLE ||
        motor->command_result != DMMOTOR_COMMAND_ACCEPTED ||
        motor->command_processing != 0u ||
        (uint32_t)(now_ms - motor->enable_last_tx_ms) < DM_ENABLE_RETRY_INTERVAL_MS)
    {
        taskEXIT_CRITICAL();
        return; // 请求仍在发送、尚未到重试时刻或已收到最终反馈。
    }
    if (motor->enable_attempts >= DM_ENABLE_MAX_ATTEMPTS)
    {
        DMMotorFailEnableLocked(motor); // 保持失能，直到外部明确请求退出再试。
        taskEXIT_CRITICAL();
        return;
    }
    if (++motor->command_sequence == 0u)
        motor->command_sequence = 1u;
    motor->command_tx_request_id = 0u;
    motor->command_type = DMMOTOR_COMMAND_ENABLE;
    motor->command_result = DMMOTOR_COMMAND_PENDING;
    taskEXIT_CRITICAL();
}

/* 最终交给 HAL 前撤销已停止实例的旧非零力矩，不依赖任务提交顺序。 */
static void DMMotorPrepareTorque(const void *source, uint32_t now_ms, uint8_t *payload, uint8_t length)
{
    (void)now_ms;
    const CANInstance *endpoint = source;
    const DMMotorInstance *motor = endpoint->id;
    if (length != 8u || payload == NULL) return;
    if (!motor->running || !motor->protocol_enabled || !motor->reference_available)
    {
        (void)DMProtocolEncodeTorque(&motor->profile.range,0.0f,payload); // 停止后的副本按本台量程重编码零力矩。
    }
}

static void DMMotorTask(void const *argument)
{
    DMMotorInstance *motor = (DMMotorInstance *)argument;
    // 每轮先处理显式命令；未被协议使能前不发送周期力矩帧。
    for (;;)
    {
        if (motor->profile.access != DMMOTOR_ACCESS_CONTROL)
        {
            osDelay(2u); // 只读实例即使收到使能反馈，也不重试命令或生成周期帧。
            continue;
        }
        DMMotorProcessEnableRetry(motor, HAL_GetTick()); // 未收到使能状态时按固定间隔重发。
        if (DMMotorProcessCommand(motor) == 0u)
        {
            uint8_t protocol_enabled;
            uint8_t running;
            uint8_t reference_available;
            float reference;
            Motor_Reverse_Flag_e direction;

            taskENTER_CRITICAL();
            protocol_enabled = motor->protocol_enabled;
            running = motor->running;
            reference_available = motor->reference_available;
            reference = motor->pid_ref;
            direction = motor->setting.motor_reverse_flag;
            taskEXIT_CRITICAL();

            if (protocol_enabled != 0u)
            {
                float torque = 0.0f;
                DMMotorCalculationStatus_t result = DMMOTOR_CALCULATION_NO_REFERENCE;
                if (running > 1u || (direction != MOTOR_DIRECTION_NORMAL && direction != MOTOR_DIRECTION_REVERSE))
                {
                    result = DMMOTOR_CALCULATION_INVALID_INPUT;
                }
                else if (running != 0u && reference_available != 0u)
                {
                    if (!isfinite(reference))
                    {
                        result = DMMOTOR_CALCULATION_INVALID_INPUT;
                    }
                    else
                    {
                        // 先按方向反转，再限幅，保证写入编码字段的数值在协议范围内。
                        torque = direction == MOTOR_DIRECTION_REVERSE ? -reference : reference;
                        if (torque < -motor->profile.range.torque_max)
                            torque = -motor->profile.range.torque_max;
                        else if (torque > motor->profile.range.torque_max)
                            torque = motor->profile.range.torque_max;
                        result = isfinite(torque) ? DMMOTOR_CALCULATION_OK : DMMOTOR_CALCULATION_INVALID_INPUT;
                        if (result != DMMOTOR_CALCULATION_OK)
                            torque = 0.0f;
                    }
                }

                const uint8_t encoded = DMMotorWriteControlFrame(motor, torque);
                const CAN_TxFrame_t frame = {
                    .identifier = motor->tx_id,
                    .identifier_type = CAN_TX_ID_STANDARD,
                    .data = motor->can_instance->tx_buff,
                    .length = 8u,
                };
                uint32_t request_id = 0u;
                if (encoded != 0u)
                    (void)CANSubmitPeriodicPrepared(motor->can_handle, motor->can_instance, 0u,
                                        &frame, CAN_TX_PRIORITY_CONTROL, 10u, 2000u,
                                        DMMotorPrepareTorque, &request_id);
                else
                    result = DMMOTOR_CALCULATION_INVALID_INPUT; // 编码失败不能把上次缓冲重新排队。
                taskENTER_CRITICAL();
                motor->periodic_tx_request_id = request_id;
                motor->calculation_status = result;
                if (result == DMMOTOR_CALCULATION_INVALID_INPUT)
                {
                    // 非法输入只影响本轮；清除旧参考后，后续合法参考仍可恢复。
                    motor->pid_ref = 0.0f;
                    motor->reference_available = 0u;
                }
                taskEXIT_CRITICAL();
            }
        }
        osDelay(2u);
    }
}

DMMotorInstance *DMMotorInit(const Motor_Init_Config_s *config)
{
    if (config != NULL && config->motor_type == DM8009) return NULL; // 已知新型号必须显式指定量程，不能误用旧兼容入口。
    const DMMotorProfile_t legacy = {
        .range = {DM_P_MAX,DM_V_MAX,DM_T_MAX},
        .access = DMMOTOR_ACCESS_CONTROL
    };
    return DMMotorInitWithProfile(config,&legacy); // 保留旧调用的量程，不因新增车型改变字节映射。
}

DMMotorInstance *DMMotorInitWithProfile(const Motor_Init_Config_s *config, const DMMotorProfile_t *profile)
{
    if (profile == NULL || !DMProtocolRangeIsValid(&profile->range) ||
        (profile->access != DMMOTOR_ACCESS_RX_ONLY && profile->access != DMMOTOR_ACCESS_CONTROL))
        return NULL; // 显式配置错误不回退默认值，也不申请任何资源。
    if (config == NULL || config->can_init_config.identifier_type != CAN_TX_ID_STANDARD ||
        dm_control_started != 0u || dm_registry_quarantined != 0u ||
        dm_instance_count >= DM_MOTOR_CNT)
        return NULL;

    CAN_Init_Config_s can_config; // 保存板级解析后的注册参数。
    if (!BoardCanPrepareEndpoint(&config->can_init_config, &can_config)) return NULL; // 未绑定时不申请资源。
    const Motor_Control_Setting_s *setting = &config->controller_setting_init_config;
    if (!DMMotorSupportedBus(can_config.can_handle) ||
        config->can_init_config.tx_id > 0x7ffu || config->can_init_config.rx_id > 0x7ffu ||
        (setting->close_loop_type != OPEN_LOOP) || setting->outer_loop_type != OPEN_LOOP ||
        setting->feedforward_flag != FEEDFORWARD_NONE ||
        (setting->motor_reverse_flag != MOTOR_DIRECTION_NORMAL &&
         setting->motor_reverse_flag != MOTOR_DIRECTION_REVERSE))
        return NULL;

    // 仅阻止同一总线上的发送号或接收号重复。
    for (uint8_t i = 0u; i < dm_instance_count; ++i)
    {
        if (dm_instances[i]->can_handle == can_config.can_handle &&
            (dm_instances[i]->tx_id == config->can_init_config.tx_id ||
             dm_instances[i]->rx_id == config->can_init_config.rx_id))
            return NULL;
    }

    DMMotorInstance *motor = (DMMotorInstance *)malloc(sizeof(*motor));
    if (motor == NULL)
        return NULL;
    memset(motor, 0, sizeof(*motor));
    motor->setting = *setting;
    motor->profile = *profile; // 不保留外部指针，后续修改调用者变量不会改变收发量程或只读限制。
    motor->can_handle = can_config.can_handle;
    motor->tx_id = config->can_init_config.tx_id;
    motor->rx_id = config->can_init_config.rx_id;
    motor->check_feedback_id = (uint8_t)(config->motor_type == DM8009 && profile->access == DMMOTOR_ACCESS_RX_ONLY);
    motor->calculation_status = DMMOTOR_CALCULATION_NO_REFERENCE;

    Daemon_Init_Config_s daemon_config = {
        .transport_timeout_ms = 100u,
        .data_timeout_ms = 100u,
        .startup_grace_ms = 1000u,
        .event_max_age_ms = 1000u,
        .source_id = (uint16_t)(0x3000u | (config->can_init_config.rx_id & 0x01ffu)),
        .event_capacity = 1u,
        .consumer_id = DAEMON_CONSUMER_MOTOR_TASK,
        .event_policy = DAEMON_EVENT_COALESCED_STATE,
        .consumer_mode = DAEMON_CONSUMER_BOUND_TASK,
        .event_handler = DMMotorLostCallback,
        .owner_id = motor,
    };
    motor->daemon = DaemonRegister(&daemon_config);
    if (motor->daemon == NULL)
    {
        // Daemon 未登记时只有候选电机对象需要释放。
        free(motor);
        return NULL;
    }

    can_config.can_module_callback = DMMotorDecode;
    can_config.id = motor;
    motor->can_instance = CANRegister(&can_config);
    if (motor->can_instance == NULL)
    {
        // CAN 失败时先撤销回调所需的 Daemon，再释放其 owner 对象。
        if (DaemonUnregister(motor->daemon) != 0u)
            free(motor);
        else
            dm_registry_quarantined = 1u;
        return NULL;
    }

    /* CAN 和 Daemon 均已成功；从此不再有需要回退的资源申请。 */
    dm_instances[dm_instance_count++] = motor;
    return motor;
}

DMMotorStatus_t DMMotorSetRef(DMMotorInstance *motor, float ref)
{
    if (motor == NULL)
        return DMMOTOR_STATUS_INVALID_PARAMETER;
    if (!DMMotorIsRegistered(motor))
        return DMMOTOR_STATUS_NOT_REGISTERED;

    if (motor->profile.access != DMMOTOR_ACCESS_CONTROL) return DMMOTOR_STATUS_OUTPUT_INHIBITED;

    taskENTER_CRITICAL();
    if (!isfinite(ref))
    {
        motor->pid_ref = 0.0f;
        motor->reference_available = 0u;
        motor->calculation_status = DMMOTOR_CALCULATION_INVALID_INPUT;
        taskEXIT_CRITICAL();
        return DMMOTOR_STATUS_INVALID_VALUE;
    }
    if (motor->running == 0u || motor->protocol_enabled == 0u)
    {
        motor->pid_ref = 0.0f;
        motor->reference_available = 0u;
        taskEXIT_CRITICAL();
        return DMMOTOR_STATUS_NOT_READY; // 电调未确认使能前不保存力矩。
    }
    motor->pid_ref = ref;
    motor->reference_available = 1u;
    taskEXIT_CRITICAL();
    return DMMOTOR_STATUS_OK;
}

DMMotorStatus_t DMMotorOuterLoop(DMMotorInstance *motor, Closeloop_Type_e type)
{
    if (motor == NULL)
        return DMMOTOR_STATUS_INVALID_PARAMETER;
    if (!DMMotorIsRegistered(motor))
        return DMMOTOR_STATUS_NOT_REGISTERED;
    return type == OPEN_LOOP ? DMMOTOR_STATUS_OK : DMMOTOR_STATUS_INVALID_CONFIG;
}

DMMotorStatus_t DMMotorEnable(DMMotorInstance *motor)
{
    if (motor == NULL)
        return DMMOTOR_STATUS_INVALID_PARAMETER;
    if (!DMMotorIsRegistered(motor))
        return DMMOTOR_STATUS_NOT_REGISTERED;

    if (motor->profile.access != DMMOTOR_ACCESS_CONTROL) return DMMOTOR_STATUS_OUTPUT_INHIBITED;

    taskENTER_CRITICAL();
    if (motor->task_ready == 0u || dm_registry_quarantined != 0u)
    {
        taskEXIT_CRITICAL();
        return DMMOTOR_STATUS_NOT_READY;
    }
    if (motor->running != 0u)
    {
        // 已在采用参考时重复使能不再提交模式命令。
        taskEXIT_CRITICAL();
        return DMMOTOR_STATUS_OK;
    }
    if (motor->enable_transition_pending != 0u)
    {
        taskEXIT_CRITICAL();
        return DMMOTOR_STATUS_BUSY; // 等待电调反馈或有限重试完成。
    }
    if (motor->enable_failed != 0u)
    {
        taskEXIT_CRITICAL();
        return DMMOTOR_STATUS_NOT_READY; // 必须先完成一次明确的失能命令。
    }
    if (motor->command_processing != 0u || motor->command_result == DMMOTOR_COMMAND_PENDING)
    {
        taskEXIT_CRITICAL();
        return DMMOTOR_STATUS_BUSY;
    }
    if (motor->protocol_enabled != 0u)
    {
        // Stop 保留协议使能；恢复本地控制前仍清除先前目标。
        motor->pid_ref = 0.0f;
        motor->reference_available = 0u;
        motor->running = 1u;
        motor->calculation_status = DMMOTOR_CALCULATION_NO_REFERENCE;
#if defined(MC02_PROFILE_COMMISSIONING_GIMBAL) && MC02_PROFILE_COMMISSIONING_GIMBAL
        DMMotorModeTraceRecordLocked(motor, 2u); // 恢复本地控制，不需重复发协议使能帧。
#endif
        taskEXIT_CRITICAL();
        return DMMOTOR_STATUS_OK;
    }

    motor->command_sequence++;
    if (motor->command_sequence == 0u)
        motor->command_sequence = 1u;
    motor->command_type = DMMOTOR_COMMAND_ENABLE;
    motor->command_result = DMMOTOR_COMMAND_PENDING;
    motor->enable_transition_pending = 1u;
    motor->enable_attempts = 0u;
    motor->enable_last_tx_ms = 0u;
#if defined(MC02_PROFILE_COMMISSIONING_GIMBAL) && MC02_PROFILE_COMMISSIONING_GIMBAL
    DMMotorModeTraceRecordLocked(motor, 1u); // 新使能模式命令已排队。
#endif
    taskEXIT_CRITICAL();
    return DMMOTOR_STATUS_QUEUED;
}

DMMotorStatus_t DMMotorStop(DMMotorInstance *motor)
{
    if (motor == NULL)
        return DMMOTOR_STATUS_INVALID_PARAMETER;
    if (!DMMotorIsRegistered(motor))
        return DMMOTOR_STATUS_NOT_REGISTERED;

    uint32_t cancel_request_id = 0u, periodic_request_id = 0u;
    taskENTER_CRITICAL();
#if defined(MC02_PROFILE_COMMISSIONING_GIMBAL) && MC02_PROFILE_COMMISSIONING_GIMBAL
    const uint8_t was_running = motor->running;
#endif
    periodic_request_id = motor->periodic_tx_request_id;
    motor->periodic_tx_request_id = 0u;
    motor->pid_ref = 0.0f;
    motor->reference_available = 0u;
    motor->running = 0u;
    motor->enable_transition_pending = 0u;
    DMMotorStatus_t status = DMMOTOR_STATUS_OK;
    if (motor->command_result == DMMOTOR_COMMAND_PENDING && motor->command_processing == 0u)
    {
        // 只有尚未被任务取走的请求可以取消；已经开始提交的 CAN 帧无法撤回。
        cancel_request_id = motor->command_tx_request_id;
        motor->command_tx_request_id = 0u;
        motor->command_result = DMMOTOR_COMMAND_CANCELLED;
        status = DMMOTOR_STATUS_CANCELLED;
    }
#if defined(MC02_PROFILE_COMMISSIONING_GIMBAL) && MC02_PROFILE_COMMISSIONING_GIMBAL
    if (was_running != 0u)
        DMMotorModeTraceRecordLocked(motor, 9u); // 本地闭环停止，协议保持状态另记。
#endif
    taskEXIT_CRITICAL();
    if (cancel_request_id != 0u)
        (void)CANCancelTxRequest(cancel_request_id);
    if (periodic_request_id != 0u)
        (void)CANCancelTxRequest(periodic_request_id);
    return status;
}

DMMotorStatus_t DMMotorDisable(DMMotorInstance *motor)
{
    if (!DMMotorIsRegistered(motor)) return DMMOTOR_STATUS_NOT_REGISTERED;
    if (motor->profile.access != DMMOTOR_ACCESS_CONTROL) return DMMOTOR_STATUS_OUTPUT_INHIBITED;
    taskENTER_CRITICAL();
    const uint8_t disabling = motor->command_type == DMMOTOR_COMMAND_DISABLE &&
        (motor->command_result == DMMOTOR_COMMAND_PENDING || motor->command_result == DMMOTOR_COMMAND_ACCEPTED);
    const DMMotorStatus_t existing = motor->command_result == DMMOTOR_COMMAND_PENDING
        ? DMMOTOR_STATUS_QUEUED : DMMOTOR_STATUS_OK;
    taskEXIT_CRITICAL();
    if (disabling) return existing; // 保留已排队的退出命令，重复停止不能把它取消。
    (void)DMMotorStop(motor); // 先撤销参考和待发力矩，再请求电调卸力。
    taskENTER_CRITICAL();
    if (!motor->task_ready || dm_registry_quarantined)
    { taskEXIT_CRITICAL(); return DMMOTOR_STATUS_NOT_READY; }
    if (motor->command_processing)
    { taskEXIT_CRITICAL(); return DMMOTOR_STATUS_BUSY; } // 正在提交旧模式命令时，下拍再发退出。
    if (++motor->command_sequence == 0u) motor->command_sequence = 1u;
    motor->command_tx_request_id = 0u;
    motor->command_type = DMMOTOR_COMMAND_DISABLE;
    motor->command_result = DMMOTOR_COMMAND_PENDING;
    motor->enable_failed = 0u; // 明确退出后允许下一次人工使能尝试。
    motor->enable_attempts = 0u;
#if defined(MC02_PROFILE_COMMISSIONING_GIMBAL) && MC02_PROFILE_COMMISSIONING_GIMBAL
    DMMotorModeTraceRecordLocked(motor, 3u); // 新失能模式命令已排队。
#endif
    taskEXIT_CRITICAL();
    return DMMOTOR_STATUS_QUEUED;
}

DMMotorStatus_t DMMotorCaliEncoder(DMMotorInstance *motor)
{
    if (motor == NULL)
        return DMMOTOR_STATUS_INVALID_PARAMETER;
    if (!DMMotorIsRegistered(motor))
        return DMMOTOR_STATUS_NOT_REGISTERED;

    if (motor->profile.access != DMMOTOR_ACCESS_CONTROL) return DMMOTOR_STATUS_OUTPUT_INHIBITED;

    taskENTER_CRITICAL();
    if (motor->task_ready == 0u || dm_registry_quarantined != 0u)
    {
        taskEXIT_CRITICAL();
        return DMMOTOR_STATUS_NOT_READY;
    }
    if (motor->running != 0u)
    {
        taskEXIT_CRITICAL();
        return DMMOTOR_STATUS_NOT_READY;
    }
    if (motor->command_processing != 0u || motor->command_result == DMMOTOR_COMMAND_PENDING)
    {
        taskEXIT_CRITICAL();
        return DMMOTOR_STATUS_BUSY;
    }
    motor->command_sequence++;
    if (motor->command_sequence == 0u)
        motor->command_sequence = 1u;
    motor->command_type = DMMOTOR_COMMAND_ZERO_POSITION;
    motor->command_result = DMMOTOR_COMMAND_PENDING;
    taskEXIT_CRITICAL();
    return DMMOTOR_STATUS_QUEUED;
}

DMMotorStatus_t DMMotorControlInit(void)
{
    if (dm_control_started != 0u)
        return DMMOTOR_STATUS_OK;
    if (dm_registry_quarantined != 0u)
        return DMMOTOR_STATUS_RESOURCE_ERROR;
    if (dm_instance_count == 0u)
        return DMMOTOR_STATUS_NOT_REGISTERED;

#if defined(MC02_PROFILE_COMMISSIONING_GIMBAL) && MC02_PROFILE_COMMISSIONING_GIMBAL
    dm_mode_trace_head = 0u;
    dm_mode_trace_count = 0u;
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
#endif

    // 调度器尚未启动，因此全部实例任务可逐个创建后统一就绪。
    uint8_t created = 0u;
    for (; created < dm_instance_count; ++created)
    {
        dm_task_handles[created] = osThreadCreate(dm_task_definitions[created], dm_instances[created]);
        if (dm_task_handles[created] == NULL)
            break;
    }
    if (created != dm_instance_count)
    {
        // 部分创建失败时反向回收；有线程无法确认结束就保持整组失能。
        while (created > 0u)
        {
            --created;
            if (osThreadTerminate(dm_task_handles[created]) != osOK)
            {
                dm_registry_quarantined = 1u;
                return DMMOTOR_STATUS_RESOURCE_ERROR;
            }
            dm_task_handles[created] = NULL;
        }
        return DMMOTOR_STATUS_RESOURCE_ERROR;
    }

    for (uint8_t i = 0u; i < dm_instance_count; ++i)
        dm_instances[i]->task_ready = 1u;
    dm_control_started = 1u;
    return DMMOTOR_STATUS_OK;
}

DMMotorStatus_t DMMotorGetProfile(const DMMotorInstance *motor, DMMotorProfile_t *profile)
{
    if (motor == NULL || profile == NULL) return DMMOTOR_STATUS_INVALID_PARAMETER;
    if (!DMMotorIsRegistered(motor)) return DMMOTOR_STATUS_NOT_REGISTERED;
    *profile = motor->profile; // 登记后不再修改，可以复制，不能经查询改写内部配置。
    return DMMOTOR_STATUS_OK;
}

DMMotorStatus_t DMMotorGetState(const DMMotorInstance *motor, DMMotorState_t *state)
{
    if (motor == NULL || state == NULL)
        return DMMOTOR_STATUS_INVALID_PARAMETER;
    if (!DMMotorIsRegistered(motor))
        return DMMOTOR_STATUS_NOT_REGISTERED;

    DMMotorState_t candidate;
    taskENTER_CRITICAL();
    candidate.task_ready = motor->task_ready;
    candidate.running = motor->running;
    candidate.protocol_enabled = motor->protocol_enabled;
    candidate.reference_available = motor->reference_available;
    candidate.command_sequence = motor->command_sequence;
    candidate.command_type = motor->command_type;
    candidate.command_result = motor->command_result;
    candidate.calculation_status = motor->calculation_status;
    taskEXIT_CRITICAL();
    *state = candidate;
    return DMMOTOR_STATUS_OK;
}

DMMotorStatus_t DMMotorGetMeasure(const DMMotorInstance *motor, DMMotorMeasure_t *measure)
{
    if (motor == NULL || measure == NULL)
        return DMMOTOR_STATUS_INVALID_PARAMETER;
    if (!DMMotorIsRegistered(motor))
        return DMMOTOR_STATUS_NOT_REGISTERED;

    DMMotorMeasure_t candidate;
    taskENTER_CRITICAL();
    candidate.position = motor->measure.position;
    candidate.velocity = motor->measure.velocity;
    candidate.torque = motor->measure.torque;
    candidate.mos_temperature = motor->measure.mos_temperature;
    candidate.rotor_temperature = motor->measure.rotor_temperature;
    candidate.update_ms = motor->measure.update_ms;
    taskEXIT_CRITICAL();
    *measure = candidate;
    return DMMOTOR_STATUS_OK;
}
