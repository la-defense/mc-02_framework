/**
 * @file dji_motor.h
 * @author neozng
 * @brief DJI智能电机头文件
 * @version 0.2
 * @date 2022-11-01
 *
 * @todo  为M2006和M3508增加开环的零位校准函数,并在初始化时调用(根据用户配置决定是否调用)

 * @copyright Copyright (c) 2022 HNU YueLu EC all rights reserved
 *
 */

#ifndef DJI_MOTOR_H
#define DJI_MOTOR_H

#include "../../../platform/api/platform_can.h"
#include "controller.h"
#include "motor_def.h"
#include "stdint.h"
#include "daemon.h"
#include "sample_filter.h"
#include "dji_motor_task.h"

#define DJI_MOTOR_CNT 12
#define DJI_FEEDBACK_MAX_AGE_MS 20u // 速度、电流反馈最多沿用到原始接收后的这个时间。

/* 原DJIMotorInit()继续沿用这两个逐帧兼容系数。 */
#define SPEED_SMOOTH_COEF 0.85f
#define CURRENT_SMOOTH_COEF 0.9f
#define ECD_ANGLE_COEF_DJI 0.043945f // (360/8192),将编码器值转化为角度制

/** @brief DJI 已注册电机按机构统计的速度和电流反馈状态。 */
typedef struct
{
    uint32_t present_roles; // 存在至少一台已注册电机的机构位，位号取 MotorOutputRole_t。
    uint32_t valid_roles; // 该机构所有已注册 DJI 电机的速度和电流反馈均有效时置位。
    uint32_t observed_at_ms; // 读取时的本机毫秒，用于避免长期沿用本次结果。
    uint32_t oldest_source_ms[MOTOR_OUTPUT_LOADER_TEST + 1u]; // 各有效机构中最早的 DJI 采样时刻，按机构枚举索引。
    uint8_t motor_count[MOTOR_OUTPUT_LOADER_TEST + 1u]; // 各机构已注册的 DJI 数量，供调用方与车型预期比较。
    uint8_t unassigned_count; // 未声明机构的已注册电机数量，不归入任何有效机构。
} DJI_Feedback_Roles_s;

/** @brief 汇总当前已注册 DJI 电机的速度和电流反馈，不授予运行许可。
 * @param[in] now_ms 本机毫秒时间，使用与反馈相同的时钟。
 * @param[out] output 非空时接收本次统计；空指针时不做任何处理。
 * @note 只有 valid_roles 中相应位为1时，oldest_source_ms 才有意义；其期限为 DJI_FEEDBACK_MAX_AGE_MS。
 *       空机构不会被标为有效。位置、多圈基准、外部反馈和其他电机驱动需要调用方另行检查；
 *       逐台读取期间反馈可能更新；注册表须在启动阶段完成，运行期不得同时注册或注销电机。
 */
void DJIMotorGetFeedbackRoles(uint32_t now_ms, DJI_Feedback_Roles_s *output);

/** @brief 单台已登记 DJI 电机的恢复检查数据。 */
typedef struct {
    PlatformCanBus_t bus; /**< 电机实际使用的逻辑 CAN 总线。 */
    MotorOutputRole_t role; /**< 登记时声明的机构用途。 */
    Motor_Type_e motor_type; /**< 由车型配置登记的 DJI 电机型号。 */
    uint32_t motor_id; /**< 设备编号，范围 1～8。 */
    uint32_t sequence; /**< 本机反馈序号，0 表示尚未收到合法样本。 */
    uint32_t gap_generation; /**< 反馈超时或质量失效时递增，便于识别检查间的短暂中断。 */
    uint32_t source_time_ms; /**< 样本原始接收时间；sequence 为 0 时无意义。 */
    uint8_t speed_valid; /**< 速度已验证且没有过期。 */
    uint8_t current_valid; /**< 电流已验证且没有过期。 */
    uint8_t position_valid; /**< 多圈位置可信且没有过期。 */
} DJI_RecoveryFeedbackItem_s;

/** @brief 按固定登记顺序保存全部 DJI 电机的恢复检查数据。 */
typedef struct {
    uint8_t count; /**< 有效条目数，最多 DJI_MOTOR_CNT。 */
    DJI_RecoveryFeedbackItem_s motors[DJI_MOTOR_CNT]; /**< 下标与启动登记顺序对应。 */
} DJI_RecoveryFeedback_s;

/** @brief 读取各台 DJI 电机的来源时间、序号、用途及有效性。
 * @param[in] now_ms 本机毫秒时刻，允许回绕。
 * @param[out] output 非空时接收完整结果；参数无效时不改写。
 * @return 1 为成功，0 为参数无效或登记表不完整。
 * @note 运行前须完成设备登记；运行期间不能并发注册或注销。逐台读取期间反馈可更新，
 * 每条数据应继续按各自源时间检查；调用方须核对车型期望数量和其他型号的反馈。
 */
uint8_t DJIMotorGetRecoveryFeedback(uint32_t now_ms, DJI_RecoveryFeedback_s *output);

/** @brief 短中断保护内复核必需电机反馈没有间断且仍然有效。
 * @param[in] observed 先前成功取得的完整登记结果，不能为空。
 * @param[in] registered_mask 必需电机在登记数组中的位图，不能为零。
 * @param[in] now_ms 检查时的本机毫秒；样本等于 20 ms 仍有效。
 * @return 1 为所有必需项身份一致、反馈连续且最新样本未过期；否则为 0。
 * @note 不执行 HAL 或日志；登记表须在运行前固定。可与最终安全代际复核放在同一中断保护中。
 */
uint8_t DJIMotorRecoveryStillValid(const DJI_RecoveryFeedback_s *observed,
                                   uint32_t registered_mask, uint32_t now_ms);

/** @brief 每个反馈量可单独选择旧逐帧滤波、按真实dt计算的一阶低通或原始值。 */
typedef enum
{
    DJI_MOTOR_FILTER_LEGACY_FRAME = 0,
    DJI_MOTOR_FILTER_TIME_CONSTANT = 1,
    DJI_MOTOR_FILTER_DISABLED = 2
} DJI_Motor_Filter_Mode_e;

/** @brief 反馈滤波状态；异常间隔后，下一份合法样本会明确标记为重建。 */
typedef enum
{
    DJI_FILTER_STATUS_WAITING = 0,
    DJI_FILTER_STATUS_VALID = 1,
    DJI_FILTER_STATUS_REBUILT = 2,
    DJI_FILTER_STATUS_GAP = 3,
    DJI_FILTER_STATUS_BYPASSED = 4,
    DJI_FILTER_STATUS_ERROR = 5
} DJI_Motor_Filter_Status_e;

/** @brief 每实例固定滤波配置；时间常数和间隔单位均为秒。 */
typedef struct
{
    DJI_Motor_Filter_Mode_e speed_mode;
    DJI_Motor_Filter_Mode_e current_mode;
    float speed_tau_s; /**< 速度时间常数；仅 TIME_CONSTANT 模式要求大于0。 */
    float current_tau_s; /**< 电流时间常数；仅 TIME_CONSTANT 模式要求大于0。 */
    float dt_min_s; /**< 相邻反馈间隔下限，含边界，默认与 PID 下限相同。 */
    float dt_max_s; /**< 相邻反馈间隔上限，含边界，最大不超过50ms。 */
} DJI_Motor_Filter_Config_s;

/* DJI电机CAN反馈信息*/
typedef struct
{
    uint16_t last_ecd;        // 上一次读取的编码器值
    uint16_t ecd;             // 0-8191,刻度总共有8192格
    float angle_single_round; // 单圈角度，单位 deg。
    float speed_aps;          // 当前有效速度反馈，单位deg/s。
    int16_t real_current;     // 当前有效电流的整数兼容值，不换算为A。
    float raw_speed_aps;      // 当前CAN帧直接换算的速度，单位deg/s。
    int16_t raw_current;      // 当前CAN帧中的原始电流字段，不换算为A。
    float current_feedback;   // 控制器实际使用的电流反馈，保留时间常数滤波的小数结果。
    uint8_t temperature;      // 温度 Celsius

    float total_angle;   // 总角度,注意方向
    int32_t total_round; // 总圈数,注意方向
} DJI_Motor_Measure_s;

/**
 * @brief DJI intelligent motor typedef
 *
 */
typedef struct
{
    DJI_Motor_Measure_s measure;            // 电机测量值
    Motor_Output_Axis_Config_s output_axis; // 控制与公开位置／速度均按此配置换算。
    uint32_t reference_safety_generation; // 业务提交这条参考时所用的安全代际。
    uint8_t reference_generation_valid; // 显式绑定代际且尚未撤销时才保持有效。
    uint8_t reference_has_deadline; // 底盘命令截止点可恰好为零，单独记录是否有期限。
    uint8_t reference_source_kind; // 有非零来源序号时，标记它属于方向反馈还是裁判供电。
    uint32_t reference_deadline_ms; // 原始命令的本机截止时刻，允许毫秒计数回绕。
    uint32_t reference_source_sequence; // 底盘参考使用的外部来源序号，0 表示无此依赖。
    uint32_t chassis_stop_generation; // 单板底盘每次停止时递增，以撤销已计算的轮位目标。
    Motor_Control_Setting_s motor_settings; // 电机设置
    MotorPIDClock_t pid_clock; // 独立记录控制调用时刻，不复用反馈计时。
    Motor_Controller_s motor_controller;    // 电机控制器

    PlatformCanRxPort_t motor_can_port; // 长期保存的逻辑 CAN 接收端点。
    PlatformCanEndpoint_t motor_can_endpoint; // 当前电机使用的逻辑总线及收发 ID。
    // 分组发送设置
    uint8_t sender_group;
    uint8_t message_num;
    uint16_t output_limit_raw; // 登记时确定，不随 PID 参数变化，单位为电调命令原始值。

    Motor_Type_e motor_type;        // 电机类型
    MotorOutputRole_t output_role; // 本电机所属功能，用于共享帧的逐电机许可检查。
    Motor_Working_Type_e stop_flag; // 启停标志
    Motor_Online_Flag_e online_flag; // 在线标志

    DaemonInstance* daemon;
    DJI_Motor_Filter_Config_s filter_config;
    SampleFilter_t speed_filter;
    SampleFilter_t current_filter;
    uint32_t last_feedback_cycles;
    uint32_t last_feedback_timestamp_ms;
    uint32_t feedback_sample_count;
    float feedback_dt_s;
    DJI_Motor_Filter_Status_e speed_filter_status;
    DJI_Motor_Filter_Status_e current_filter_status;
    uint8_t has_feedback_timestamp;
    uint8_t speed_filter_valid;
    uint8_t current_filter_valid;
    uint8_t speed_filter_started;
    uint8_t current_filter_started;
    uint8_t speed_filter_needs_rebuild;
    uint8_t current_filter_needs_rebuild;
    uint8_t encoder_baseline_valid;
    uint8_t output_position_trusted;
    uint32_t feedback_sequence;
    uint32_t feedback_gap_generation; // 记录接收间隔超时及滤波质量失效。
} DJIMotorInstance;

typedef struct
{
    uint8_t online;
    uint8_t enabled;
    float speed_aps;
    float angle_single_round;
    float total_angle;
    int16_t current;
    uint8_t temperature;
    float raw_speed_aps;
    int16_t raw_current;
    float current_feedback;
    float feedback_dt_s;
    uint32_t feedback_sample_count;
    DJI_Motor_Filter_Status_e speed_filter_status;
    DJI_Motor_Filter_Status_e current_filter_status;
    uint8_t speed_filter_valid;
    uint8_t current_filter_valid;
} DJIMotorSummary_t;

/** @brief 注册 DJI 电机、CAN 接收与离线计数，成功后保持停止输出。
* @param[in] config 有效配置；支持 M2006、M3508、GM6020，当前检查设备编号 1～8，按型号分别计算接收 ID。
* @return 成功返回长期有效对象，参数、重复 ID、容量或注册分配失败返回 NULL，并清理本次已分配资源。
* @note 先配置BSP，再在应用初始化阶段注册；output_axis须明确减速比与方向。
*       角度／速度闭环的参考、反馈和PID输入分别使用输出轴rad、rad/s；电流环保留设备电流数值。
*       外部来源上下文须在实例使用期间有效，回调复制带单位、参考系、时刻、序号和有效标记的快照。
 */
DJIMotorInstance *DJIMotorInit(const Motor_Init_Config_s *config);

/** @brief 使用独立反馈滤波配置注册 DJI 电机，滤波历史由返回实例长期保存。
* @param[in] config 有效电机配置；函数不修改输入，成功实例长期保存 CAN 与 Daemon 资源。
* @param[in] filter_config 非空配置；速度／电流可各自选择逐帧兼容、时间常数或关闭滤波。
*        dt_min_s、dt_max_s 使用秒，范围须满足 0 < min <= max <= 0.05；边界允许。
*        TIME_CONSTANT 模式的对应 tau 使用秒且须有限并大于0；其他模式的 tau 须为0。
* @return 成功返回长期实例；参数、滤波配置、PID、Daemon 或 CAN 注册失败返回 NULL，且不发布半成品。
* @note 初始化必须在接收派发与电机控制任务启动前串行调用。输入配置在返回后可释放；
*       DJIMotorInit() 仍默认使用速度alpha=0.85、电流alpha=0.9的逐帧兼容滤波。
*       时间常数模式首个有效样本直接建立历史，后续使用CAN RX中断记录的DWT周期差。
*/
DJIMotorInstance *DJIMotorInitWithFilter(const Motor_Init_Config_s *config,
                                         const DJI_Motor_Filter_Config_s *filter_config);

/** @brief 撤销启动阶段已注册但尚未投入运行的 DJI 电机。
* @param[in] motor 注册成功的实例；NULL 或未登记实例不做处理。
* @return 1 表示软件与硬件过滤器均已撤销；实例不存在、守护监控已运行或硬件关闭失败返回 0。
* @note 仅在启动协调者创建接收派发、电机控制和守护任务之前串行调用；
*       调用者须确保没有其他任务或回调访问实例。守护监控已运行时原实例保持有效；
*       开始撤销后即使硬件过滤器关闭失败，软件实例也被释放，旧指针不得再使用。
*/
uint8_t DJIMotorRollbackStartup(DJIMotorInstance *motor);

/** @brief 保存目标，供下一轮 DJIMotorControl() 计算，不直接发送。
* @param[in,out] motor 有效实例，不能为 NULL。
* @param[in] ref 有限参考；角度外环使用输出轴rad，速度外环使用输出轴rad/s，直接输出仍为电调设备数值。
* @note 外部来源须声明匹配单位和参考系；电调原始电流不自动换算为A。
 */
void DJIMotorSetRef(DJIMotorInstance *motor, float ref);

/** @brief 为拨弹电机设置属于指定安全代际的参考值。
 * @param[in,out] motor 已注册的拨弹电机，不能为空。
 * @param[in] ref 有限参考，单位与 DJIMotorSetRef 相同。
  * @param[in] generation 运动或发射命令计算时保存的安全代际。
 * @return 1 为当前许可和代际匹配并已写入，0 为参数或许可无效且不改写参考。
  * @note 仅支持底盘、云台和拨弹。单板检查对应功能许可，拨弹还检查击发许可；停止时用普通接口清零参考并撤销其代际。其他板角色沿用原路径。
 */
uint8_t DJIMotorSetRefForGeneration(DJIMotorInstance *motor, float ref, uint32_t generation);

/** @brief 为单板底盘提交同时带安全代际与原始截止时刻的轮速目标。
 * @param[in,out] motor 已登记的底盘 DJI 电机实例。
 * @param[in] ref 输出轴速度，rad/s，须为有限数。
 * @param[in] generation 生产本条命令时的安全代际。
 * @param[in] deadline_ms 本机毫秒截止点，允许当时刻使用；距现在不得超过 INT32_MAX ms。
 * @return 接受返回 1。角色、许可、期限或数值不符返回 0，保留原参考。
 * @note 电机计算及已排队 CAN 帧都使用该期限。调用者重提同一条命令时须传入同一截止时刻。
 */
uint8_t DJIMotorSetChassisRefUntil(DJIMotorInstance *motor, float ref, uint32_t generation, uint32_t deadline_ms);

/** @brief 需要随底盘目标复核的外部数据类型。 */
typedef enum {
    DJI_CHASSIS_SOURCE_DIRECTION = 0, /**< 大 yaw 方向反馈序号。 */
    DJI_CHASSIS_SOURCE_REFEREE_POWER, /**< 裁判供电连续区间编号。 */
} DJIChassisReferenceKind_t;

/** @brief 给出一个指定类型的底盘来源在本机时刻是否仍有效，1 为可用。 */
typedef uint8_t (*DJIChassisReferenceSourceCheck_t)(DJIChassisReferenceKind_t kind, uint32_t sequence, uint32_t now_ms);

/** @brief 在单板底盘启动时登记参考来源的检查函数。
 * @param[in] check 长期有效的非空函数。电机计算及 CAN 提交前会在任务临界区调用，不得等待或发报文。
 * @return 首次绑定或重复绑定同一函数返回 1，其他情况返回 0。
 */
uint8_t DJIMotorBindChassisReferenceSource(DJIChassisReferenceSourceCheck_t check);

/** @brief 提交还依赖一份外部来源的单板轮速目标。
 * @param[in,out] motor 已登记的底盘 DJI 电机。
 * @param[in] ref 输出轴速度，rad/s，须为有限数。
 * @param[in] generation 产生本条命令时的安全代际。
 * @param[in] deadline_ms 该命令原有的本机毫秒截止点，允许当时刻使用。
 * @param[in] source_sequence 传给已绑定的检查函数。0 表示无需外部来源检查。
 * @return 接受返回 1。缺少检查函数、角色、许可、期限或数值不符时返回 0，保留原参考。
 * @note 计算与软件队列提交前均复核来源；新参考不能改写旧排队目标的来源序号。
 */
uint8_t DJIMotorSetChassisRefUntilWithSource(DJIMotorInstance *motor, float ref, uint32_t generation,
                                            uint32_t deadline_ms, uint32_t source_sequence);

/** @brief 提交依赖原裁判供电区间的单板轮速目标。
 * @param[in,out] motor 已登记的底盘 DJI 电机。
 * @param[in] ref 输出轴速度，rad/s，须为有限数。
 * @param[in] generation 本次命令的安全代际。
 * @param[in] deadline_ms 命令原有的本机毫秒截止点。
 * @param[in] power_generation 命令引用的非零裁判供电区间编号。
 * @return 参数和许可有效并接受目标时为 1，否则为 0，保持原参考。
 */
uint8_t DJIMotorSetChassisRefUntilWithPower(DJIMotorInstance *motor, float ref, uint32_t generation,
                                           uint32_t deadline_ms, uint32_t power_generation);

/** @brief 改写角度或速度反馈来源，下一轮控制生效。
* @param[in,out] motor 有效实例，不能为 NULL。
* @param[in] loop ANGLE_LOOP 或 SPEED_LOOP，其他值只打印错误。
* @param[in] type MOTOR_FEED 用本机反馈，OTHER_FEED 用初始化时保存且本轮有效的快照来源。
 */
void DJIMotorChangeFeed(DJIMotorInstance *motor, Closeloop_Type_e loop, Feedback_Source_e type);


/** @brief 停止电机输出。单板底盘同时撤销当前参考和已计算的轮位目标。
* @param[in,out] motor 有效实例，不能为 NULL。
* @note 其他板角色和电机用途保留参考值，确需清零时另调用 DJIMotorSetRef()。
 */
void DJIMotorStop(DJIMotorInstance *motor);

/** @brief 设置运行标记。单板底盘需要停止后提交的有效参考，输出仍检查整车许可。
* @param[in,out] motor 有效实例，不能为 NULL；初始化成功时默认保持停止。
 */
void DJIMotorEnable(DJIMotorInstance *motor);

/** @brief 改写从哪个控制环开始使用参考值。
* @param[in,out] motor 有效实例，不能为 NULL。
* @param[in] outer_loop 目标最外层类型，须与 close_loop_type 和 PID 配置匹配。
 */
void DJIMotorOuterLoop(DJIMotorInstance *motor, Closeloop_Type_e outer_loop);

/** @brief 查询 Daemon 并更新实例 online_flag，本函数没有返回值。
* @param[in,out] motor 有效实例，不能为 NULL；在线不等于已允许输出。
 */
void DJIMotorIsOnline(DJIMotorInstance *motor);

/** @brief 改写参与计算的控制环组合。
* @param[in,out] motor 有效实例，不能为 NULL。
* @param[in] outer_loop 实际写入 close_loop_type 的标志组合，可按位或，名称沿用旧接口。
 */
void DJIMotorCloseLoop(DJIMotorInstance *motor, Closeloop_Type_e outer_loop);

/** @brief 复制在线、运行及当前测量值，供显示读取。
* @param[in] motor 电机实例，NULL 时不处理。
* @param[out] summary 输出对象，NULL 时不处理；失败时保持原值，不自动清零。
* @note 兼容摘要的angle／speed保留设备侧deg、deg/s；控制闭环及统一反馈接口使用输出轴rad、rad/s。
*       温度用摄氏度，current为电调原始反馈整数，不代表安培。
 */
void DJIMotorGetSummary(DJIMotorInstance *motor, DJIMotorSummary_t *summary);

/** @brief 以当前有效编码器读数为新的相对零点，显式恢复多圈位置可信度。 */
Motor_Feedback_Status_e DJIMotorRebaseReference(DJIMotorInstance *motor, uint32_t now_ms);

/**
 * @brief 复制统一反馈数据；读取不刷新样本时间或滤波状态。
 * @param[in] motor 已注册实例。
 * @param[in] now_ms 调用方毫秒时刻，允许0和回绕；读取时还会检查同一时钟域的本机时刻。
 * @param[out] snapshot 输出对象；参数或换算失败时保持原值。
 * @return MOTOR_FEEDBACK_OK 表示已收到样本；各字段是否可用由字段 valid 表示。
 * @note 使用调用时刻与数据复制时刻中较新的本机时刻，避免把并发发布的新样本判为过期。
 */
Motor_Feedback_Status_e DJIMotorGetFeedbackSnapshot(const DJIMotorInstance *motor,
                                                     uint32_t now_ms,
                                                     Motor_Feedback_Snapshot_s *snapshot);

/** @brief 检查驱动速度反馈仍有效并且与已取得的样本处于同一连续区间。
 * @param[in] motor 已登记的实例，NULL 时返回0。
 * @param[in] generation 先前有效样本的 continuity_generation。
 * @param[in] now_ms 本机毫秒时刻，允许回绕。
 * @return 1 表示当前轮速可用且未发生间断，0 表示缺样、失效、过期、离线或间断。
 * @note 由任务调用。复核间断期间也必须使用先前样本自己的有效期。
 */
uint8_t DJIMotorSpeedFeedbackIsContinuous(const DJIMotorInstance *motor,
                                          uint32_t generation, uint32_t now_ms);

/** @brief 读取仍在有效期内的转子单圈角度与原始接收时刻。
 * @param[in] motor 已登记的 DJI 电机。
 * @param[out] angle_deg 同一帧的转子角度，范围 [0, 360) 度。
 * @param[out] source_time_ms 同一帧的本机接收时间，单位 ms，允许回绕。
 * @return 1 为成功；0 为参数错误或反馈不可用，两个输出均保留原值。
 * @note 由任务调用。单圈读数不要求可信的多圈位置。
 */
uint8_t DJIMotorGetSingleTurnAngle(const DJIMotorInstance *motor, float *angle_deg, uint32_t *source_time_ms);

/* ============================================================================
   DJI 假反馈注入自测(默认关闭)
   ----------------------------------------------------------------------------
   用途: 在没有真实电机的情况下验证整条 CAN 反馈链路 ——
         "回环发送 → 中断入队 → CANProcessRx() 派发 → DecodeDJIMotor 解码 → 多圈累加"。
   原理: 把某条总线切到内部回环, 注册一个"只发不收"的临时实例(tx_id = 目标电机的
         rx_id, 比如 0x201), 它发出去的帧会命中该电机的接收滤镜, 于是走进正常解码路径。
   取值: 0 = 关闭(默认); 1 = 启动时跑一次功能自测; 2 = 功能自测 + daemon 循环持续压测
   注意: 会覆盖目标电机的 measure, 只在确认没接真实电机时打开。
   ========================================================================== */
#ifndef CAN_DJI_INJECT_TEST
#define CAN_DJI_INJECT_TEST 0
#endif

#if CAN_DJI_INJECT_TEST >= 1
/** @brief 跑一次注入自测(解码 + 多圈累加), 返回 1=全通过 */
uint8_t CANRunDjiFeedbackInjectTest(void);
extern volatile uint32_t can_dji_inject_pass;
extern volatile uint32_t can_dji_inject_fail;
extern volatile uint32_t can_dji_inject_multi_turn_err;
extern volatile uint32_t can_dji_inject_frame_cnt;
#endif
#if CAN_DJI_INJECT_TEST >= 2
/** @brief 压测模式: 由 daemon 循环周期调用, 每轮塞一批帧观察队列深度与丢帧 */
void DJIInjectStressTick(void);
#endif

#endif // !DJI_MOTOR_H
