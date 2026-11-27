/**
 * @file motor_ident.c
 * @brief 按清单登记 DJI 电机，只把反馈公布到固定只读记录，不使能也不发送。
 * @author MC-02 contributors
 * @license BSD-3-Clause; see LICENSE.
 */
#include "motor_ident.h"
#include "sentinel_motor_ids.h"
#include "dji_motor.h"
#include "platform_can.h"
#include "platform_feature_startup.h"
#include "platform_sync.h"
#include <math.h>
#include <string.h>

/* 清单展开成常量表；标签只用于阅读，不进入记录。 */
typedef struct
{
    const char *label;
    PlatformCanBus_t bus;
    uint8_t device_id;
    Motor_Type_e motor_type;
} MotorIdentSpec_t;

#define MOTOR_IDENT_EXPAND(label, bus, id, type) {label, (bus), (uint8_t)(id), (type)},
static const MotorIdentSpec_t motor_ident_specs[] = {
    SENTINEL_IDENT_MOTOR_LIST(MOTOR_IDENT_EXPAND)
};
#undef MOTOR_IDENT_EXPAND

#define MOTOR_IDENT_COUNT ((uint32_t)(sizeof(motor_ident_specs) / sizeof(motor_ident_specs[0])))

volatile MotorIdentRecord_t motor_ident_record;

static DJIMotorInstance *motor_ident_instances[MOTOR_IDENT_MAX_MOTORS];
static uint32_t motor_ident_registered;

/* 检查一台电机型号是否受支持并带电流能力。 */
static uint8_t MotorIdentTypeValid(Motor_Type_e type)
{
    Motor_Capabilities_s capabilities;
    return (uint8_t)(MotorFeedbackGetCapabilities(type, &capabilities) == MOTOR_FEEDBACK_OK &&
                     (capabilities.measurement_mask & MOTOR_CAPABILITY_CURRENT) != 0u);
}

/* 检查清单：数量范围、设备编号、型号，以及同一总线上的重复编号。 */
static uint8_t MotorIdentSpecsValid(void)
{
    if (MOTOR_IDENT_COUNT == 0u || MOTOR_IDENT_COUNT > MOTOR_IDENT_MAX_MOTORS)
        return 0u;
    for (uint32_t outer = 0u; outer < MOTOR_IDENT_COUNT; ++outer)
    {
        const MotorIdentSpec_t *item = &motor_ident_specs[outer];
        if (item->label == NULL || item->bus < PLATFORM_CAN_BUS_1 || item->bus > PLATFORM_CAN_BUS_3 ||
            item->device_id < 1u || item->device_id > 8u || !MotorIdentTypeValid(item->motor_type))
            return 0u; // 编号、总线或型号越界时整张表都不使用。
        for (uint32_t inner = outer + 1u; inner < MOTOR_IDENT_COUNT; ++inner)
        {
            const MotorIdentSpec_t *other = &motor_ident_specs[inner];
            if (other->bus == item->bus && other->device_id == item->device_id)
                return 0u; // 同一总线上重复编号会抢占同一个反馈 ID。
        }
    }
    return 1u;
}

/* 收集清单用到的总线，供板级一次性初始化。 */
static uint8_t MotorIdentCollectBuses(PlatformCanBus_t *buses)
{
    uint8_t count = 0u;
    for (uint32_t index = 0u; index < MOTOR_IDENT_COUNT; ++index)
    {
        const PlatformCanBus_t bus = motor_ident_specs[index].bus;
        uint8_t existed = 0u;
        for (uint8_t used = 0u; used < count; ++used)
            if (buses[used] == bus)
                existed = 1u;
        if (!existed)
            buses[count++] = bus; // 同一条总线只初始化一次。
    }
    return count;
}

/* 构造一份最小的只读电机配置：开环、无前馈、角色未声明。 */
static Motor_Init_Config_s MotorIdentBuildConfig(const MotorIdentSpec_t *spec)
{
    const Motor_Init_Config_s config = {
        .controller_param_init_config = {0}, // 三个环都关闭，PID 参数保持零值。
        .controller_setting_init_config = {
            .outer_loop_type = OPEN_LOOP,
            .close_loop_type = OPEN_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .feedforward_flag = 0,
            .enable = 0u,
        },
        .output_axis = {.gear_ratio = 1.0f, .direction = MOTOR_AXIS_DIRECTION_NORMAL},
        .motor_type = spec->motor_type,
        .output_role = MOTOR_OUTPUT_UNASSIGNED, // 未声明机构；许可策略启用时禁止输出。
        .can_init_config = {
            .can_bus = spec->bus,
            .tx_id = spec->device_id,
            .rx_id = 0u,
            .identifier_type = CAN_TX_ID_STANDARD,
        },
        .dji_chassis_output_limit_raw = 0u,
    };
    return config;
}

/* 撤销本次已经登记的实例；失败时只记录，启动仍然返回失败。 */
static void MotorIdentRollback(uint32_t count)
{
    while (count > 0u)
    {
        --count;
        (void)DJIMotorRollbackStartup(motor_ident_instances[count]); // 尽力撤销，不掩盖首个失败。
        motor_ident_instances[count] = NULL;
    }
    motor_ident_registered = 0u;
}

uint8_t MotorIdentInit(void)
{
    motor_ident_registered = 0u;
    memset((void *)&motor_ident_record, 0, sizeof(motor_ident_record));
    if (!MotorIdentSpecsValid())
        return 0u; // 清单无效时连 CAN 也不打开。

    PlatformCanBus_t buses[3] = {0};
    const uint8_t bus_count = MotorIdentCollectBuses(buses);
    if (!PlatformFeatureCanInit(buses, bus_count))
        return 0u; // 总线编号无效时一条控制器也不初始化。
    for (uint8_t index = 0u; index < bus_count; ++index)
    {
        if (!PlatformFeatureCanReady(buses[index]) || !PlatformCanStartBus(buses[index]))
            return 0u; // 任一总线未准备或启动失败都不登记电机。
    }

    for (uint32_t index = 0u; index < MOTOR_IDENT_COUNT; ++index)
    {
        const Motor_Init_Config_s config = MotorIdentBuildConfig(&motor_ident_specs[index]);
        DJIMotorInstance *instance = DJIMotorInit(&config);
        if (instance == NULL)
        {
            MotorIdentRollback(motor_ident_registered);
            return 0u;
        }
        motor_ident_instances[motor_ident_registered++] = instance;
    }
    return 1u;
}

uint32_t MotorIdentCount(void)
{
    return motor_ident_registered;
}

/* 刷新一台电机的记录；角度和速度分别来自驱动公开接口。 */
static void MotorIdentFillEntry(uint32_t index, MotorIdentEntry_t *entry)
{
    const MotorIdentSpec_t *spec = &motor_ident_specs[index];
    memset(entry, 0, sizeof(*entry));
    entry->bus = (uint32_t)spec->bus;
    entry->device_id = spec->device_id;
    entry->motor_type = (uint32_t)spec->motor_type;

    DJIMotorInstance *instance = motor_ident_instances[index];
    DJIMotorSummary_t summary = {0};
    DJIMotorGetSummary(instance, &summary);
    entry->online = summary.online;
    entry->enabled = summary.enabled; // 应为 0；非 0 由只读工具报告为违规。
    entry->sample_count = summary.feedback_sample_count;
    entry->speed_mdeg_s = (int32_t)lroundf(summary.speed_aps * 1000.0f);
    entry->current_raw = summary.current;
    entry->temperature_c = summary.temperature;

    float angle_deg = 0.0f;
    uint32_t source_ms = 0u;
    if (DJIMotorGetSingleTurnAngle(instance, &angle_deg, &source_ms))
    {
        entry->angle_valid = 1u;
        entry->angle_mdeg = (int32_t)lroundf(angle_deg * 1000.0f);
        entry->source_time_ms = source_ms;
    }
}

void MotorIdentTask(void)
{
    // 接收派发由既有的电机任务负责（它是本固件里 CANProcessRx() 的唯一调用者），
    // 这里只按当前反馈刷新只读记录，不参与解码顺序。
    if (motor_ident_registered == 0u)
        return;

    volatile MotorIdentRecord_t *record = &motor_ident_record;
    ++record->generation; // 奇数表示正在写入，读取方据此丢弃半成品。
    record->magic = MOTOR_IDENT_MAGIC;
    record->version = MOTOR_IDENT_VERSION;
    record->layout = MOTOR_IDENT_LAYOUT;
    record->count = motor_ident_registered;
    record->captured_ms = PlatformTimeNowMs();
    for (uint32_t index = 0u; index < motor_ident_registered; ++index)
        MotorIdentFillEntry(index, (MotorIdentEntry_t *)&record->entry[index]);
    ++record->sample_id;
    ++record->generation; // 偶数表示本次写入完成。
}
