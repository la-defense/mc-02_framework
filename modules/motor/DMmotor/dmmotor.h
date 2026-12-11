/**
 * @file dmmotor.h
 * @brief DM 直接力矩模式的注册、任务命令和状态读取接口。
 * @note 当前仅支持 CAN 标准帧下的直接力矩控制；MIT 闭环扩展由 MC02-0073 跟踪。
 *       运行期接口只从普通任务调用，不得从中断调用。
 */
#ifndef MC02_DMMOTOR_H
#define MC02_DMMOTOR_H

#include <stdint.h>
#include "motor_def.h"
#include "dm_protocol.h"

#define DM_MOTOR_CNT 4u

// 仅供旧DMMotorInit调用的默认量程；新车型用显式逐实例配置，不修改这些兼容值。
#define DM_P_MIN  (-12.5f)
#define DM_P_MAX  12.5f
#define DM_V_MIN  (-30.0f)
#define DM_V_MAX  30.0f
#define DM_T_MIN  (-10.0f)
#define DM_T_MAX  10.0f

typedef struct DMMotorInstance DMMotorInstance;

/** @brief 区分参数、配置、就绪、队列和资源结果；QUEUED 不代表 CAN 已接受。 */
typedef enum
{
    DMMOTOR_STATUS_OK = 0,
    DMMOTOR_STATUS_QUEUED,
    DMMOTOR_STATUS_CANCELLED,
    DMMOTOR_STATUS_INVALID_PARAMETER,
    DMMOTOR_STATUS_INVALID_CONFIG,
    DMMOTOR_STATUS_NOT_REGISTERED,
    DMMOTOR_STATUS_NOT_READY,
    DMMOTOR_STATUS_BUSY,
    DMMOTOR_STATUS_RESOURCE_ERROR,
    DMMOTOR_STATUS_INVALID_VALUE,
    DMMOTOR_STATUS_OUTPUT_INHIBITED, /**< 只读实例拒绝所有发帧和参考请求。 */
} DMMotorStatus_t;

/** @brief 注册时固定的访问方式；没有运行期解除只读限制的接口。 */
typedef enum {
    DMMOTOR_ACCESS_RX_ONLY = 0, /**< 只解码反馈；使能、置零、失能和周期力矩均不发帧。 */
    DMMOTOR_ACCESS_CONTROL = 1 /**< 保留旧显式控制流程；仍须等待使能反馈才能采用参考。 */
} DMMotorAccess_t;

/** @brief 逐实例协议配置；初始化复制后不可通过调用者变量改写。 */
typedef struct {
    DMProtocolRange_t range; /**< 与该电调实际P/V/T映射相同，不是运行安全限幅。 */
    DMMotorAccess_t access; /**< 轮腿截图适配仅使用RX_ONLY，不开放控制。 */
} DMMotorProfile_t;

/** @brief DM 任务可提交的显式协议命令。 */
typedef enum
{
    DMMOTOR_COMMAND_NONE = 0,
    DMMOTOR_COMMAND_ENABLE,
    DMMOTOR_COMMAND_ZERO_POSITION,
    DMMOTOR_COMMAND_DISABLE,
} DMMotorCommandType_t;

/** @brief 最近命令结果；ACCEPTED 表示 CAN 发送完成，仍需电调反馈确认实际模式。 */
typedef enum
{
    DMMOTOR_COMMAND_RESULT_NONE = 0,
    DMMOTOR_COMMAND_PENDING,
    DMMOTOR_COMMAND_ACCEPTED,
    DMMOTOR_COMMAND_REJECTED,
    DMMOTOR_COMMAND_CANCELLED,
} DMMotorCommandResult_t;

/** @brief 最近一轮控制输入检查结果；无参考时发送零力矩，不复用旧目标。 */
typedef enum
{
    DMMOTOR_CALCULATION_NO_REFERENCE = 0,
    DMMOTOR_CALCULATION_OK,
    DMMOTOR_CALCULATION_INVALID_INPUT,
} DMMotorCalculationStatus_t;

typedef enum
{
    DM_CMD_MOTOR_MODE = 0xfc,
    DM_CMD_RESET_MODE = 0xfd,
    DM_CMD_ZERO_POSITION = 0xfe,
    DM_CMD_CLEAR_ERROR = 0xfb,
} DMMotor_Mode_e;

/** @brief 查询到的实例状态；该副本可修改，不会改变电机实例。 */
typedef struct
{
    uint8_t task_ready; /**< 1 表示全部 DM 任务已创建并可处理命令。 */
    uint8_t running; /**< 1 表示本地正在采用参考；只有电调反馈确认使能后才置位。 */
    uint8_t protocol_enabled; /**< 1 表示最近的 DM 反馈确认处于使能模式。 */
    uint8_t reference_available; /**< 1 表示存在有限的新参考值。 */
    uint32_t command_sequence; /**< 最近命令序号；从1递增，回绕时跳过0。 */
    DMMotorCommandType_t command_type; /**< 最近命令类型。 */
    DMMotorCommandResult_t command_result; /**< 最近命令排队、接受、拒绝或取消状态。 */
    DMMotorCalculationStatus_t calculation_status; /**< 最近一轮力矩计算结果。 */
} DMMotorState_t;

/** @brief 最近一帧反馈的只读测量值；位置、速度、力矩仍为协议量纲。 */
typedef struct
{
    float position; /**< 按本实例PMAX解码的协议位置；不做机械零点和减速换算。 */
    float velocity; /**< 按本实例VMAX解码的协议速度。 */
    float torque; /**< 按本实例TMAX解码的协议力矩；不承诺输出轴SI标定。 */
    float mos_temperature; /**< MOS 温度，单位摄氏度。 */
    float rotor_temperature; /**< 转子温度，单位摄氏度。 */
    uint32_t update_ms; /**< 最近一帧的接收时刻，单位 ms；0 表示尚未收到。 */
} DMMotorMeasure_t;

/**
 * @brief 注册 DM 电机并准备 CAN 与 Daemon 资源。
 * @param[in] config 初始化配置；标准 CAN 收发 ID 必须在0～0x7FF，同总线发送 ID 或接收 ID 不可重复，
 *            最多注册4个实例。方向只能为正向或反向，闭环须为 OPEN_LOOP 且前馈须关闭；PID 与反馈字段不使用，可为空。
 * @return 成功返回长期有效实例；配置错误、未知 CAN、重复 ID、容量或资源失败返回 NULL，配置不会被改写。
 * @note 限调度器启动前串行调用。成功后配置可释放，逻辑总线必须在板级绑定中存在。
 *       使用旧P±12.5/V±30/T±10及CONTROL；DM8009须走显式配置入口，否则拒绝。初始化不发帧、不使能。
 */
DMMotorInstance *DMMotorInit(const Motor_Init_Config_s *config);

/** @brief 按显式P/V/T量程和访问方式注册电机，其他资源规则与DMMotorInit相同。
 * @param[in] config 普通任务、逻辑CAN及方向配置，不可为空。
 * @param[in] profile 有效的对称量程及访问方式，不可为空；不允许未知访问值或默认量程回退。
 * @return 成功返回长期有效实例，失败返回NULL；量程/访问错误在申请资源前拒绝，资源失败沿用原回退及隔离处理。
 * @note 限调度器启动前串行调用。成功后两份输入可释放，RX_ONLY实例永不自行发帧。
 *       CONTROL量程适配不等于已确认安全输出限值，调用方仍须完成型号和机构验收。
 */
DMMotorInstance *DMMotorInitWithProfile(const Motor_Init_Config_s *config, const DMMotorProfile_t *profile);

/** @brief 复制登记时固定的协议量程及访问方式，不发送帧。
 * @param[in] motor 已登记实例。
 * @param[out] profile 不可为空；失败时保持原值，修改副本不影响实例。
 * @return OK、INVALID_PARAMETER或NOT_REGISTERED。
 */
DMMotorStatus_t DMMotorGetProfile(const DMMotorInstance *motor, DMMotorProfile_t *profile);

/**
 * @brief 保存有限力矩参考。
 * @param[in] motor 已注册实例；实例由模块长期保存。
 * @param[in] ref 有限协议力矩值，发送时限制到本实例±TMAX；不是运行安全限幅。
 * @return 成功返回OK；只读实例返回OUTPUT_INHIBITED；未确认使能时NOT_READY；非有限输入INVALID_VALUE。
 * @note 非有限输入会清除旧参考。只有收到电调使能反馈后才能保存力矩目标；重新使能时先清除旧目标。
 */
DMMotorStatus_t DMMotorSetRef(DMMotorInstance *motor, float ref);

/**
 * @brief 检查控制模式请求。
 * @param[in] motor 已注册实例。
 * @param[in] type 本轮只接受 OPEN_LOOP 直接力矩模式。
 * @return 支持时返回 DMMOTOR_STATUS_OK；其他闭环配置返回 DMMOTOR_STATUS_INVALID_CONFIG。
 */
DMMotorStatus_t DMMotorOuterLoop(DMMotorInstance *motor, Closeloop_Type_e type);

/**
 * @brief 请求使能 DM 电机。
 * @param[in] motor 已注册且 DM 控制任务已就绪的实例。
 * @return 只读实例返回OUTPUT_INHIBITED；新命令QUEUED，等待反馈BUSY，失败锁定或未就绪NOT_READY。
 * @note CAN 完成后仍等待 DM 反馈确认实际使能，最多每100 ms重发，累计三次。确认前 SetRef 返回
 *       NOT_READY；三次仍未确认时须先请求失能，才能再次使能。已运行时返回 OK。
 */
DMMotorStatus_t DMMotorEnable(DMMotorInstance *motor);

/**
 * @brief 停止采用参考并清除旧目标。
 * @param[in] motor 已注册实例。
 * @return 成功返回 OK；尚未提交的命令被取消时返回 CANCELLED；非法实例返回错误。
 * @note CONTROL实例已使能时每轮发送零力矩帧；RX_ONLY只清本地状态，不发帧。
 *       已进入 CAN 提交的报文不能撤回，提交结束后也不会重新打开本地运行状态。
 */
DMMotorStatus_t DMMotorStop(DMMotorInstance *motor);

/**
 * @brief 请求将当前位置设为编码器零位。
 * @param[in] motor 已注册、任务就绪且本地停止的实例。
 * @return 只读实例返回OUTPUT_INHIBITED；命令排队QUEUED；运行中NOT_READY；命令槽占用BUSY。
 * @note 命令由任务发送一次，发送结果仅表示本机 CAN 接受状态。调用方负责确认机械静止。
 *       置零命令不等待、不使能电机，置零后仍保持停止。
 */
DMMotorStatus_t DMMotorCaliEncoder(DMMotorInstance *motor);

/**
 * @brief 为已注册电机创建独立任务。
 * @return 全部任务创建成功或已启动时返回 OK；无实例、资源隔离或创建／回收错误返回明确状态。
 * @note 只可在调度器启动前串行调用。任务保留普通优先级、128字节请求栈和约2ms循环周期。
 *       创建失败会回收本次已创建任务；无法确认回收时模块隔离，须重启系统恢复。
 */
DMMotorStatus_t DMMotorControlInit(void);

/** @brief 清除本地参考，撤销待发力矩并请求电调退出使能。
 * @param[in] motor 已登记且任务已创建的实例。
 * @return 只读实例返回OUTPUT_INHIBITED；QUEUED表示退出已排队，OK表示CAN已接受；BUSY时下拍重试。
 * @note 即使主控刚复位、协议状态为零，也会发一次退出命令；CAN 接受不代替现场卸力确认。
 */
DMMotorStatus_t DMMotorDisable(DMMotorInstance *motor);

/**
 * @brief 复制实例最近状态。
 * @param[in] motor 已注册实例。
 * @param[out] state 输出结构；失败时原内容保持不变。
 * @return 成功返回 OK；空参数或未注册实例返回对应错误。
 * @note 查询不推进命令、不发送报文，也不修改实例。
 */
DMMotorStatus_t DMMotorGetState(const DMMotorInstance *motor, DMMotorState_t *state);

/**
 * @brief 复制最近一帧反馈的测量值。
 * @param[in] motor 已注册实例。
 * @param[out] measure 输出结构；失败时原内容保持不变。
 * @return 成功返回 OK；空参数或未注册实例返回对应错误。
 */
DMMotorStatus_t DMMotorGetMeasure(const DMMotorInstance *motor, DMMotorMeasure_t *measure);

#endif /* MC02_DMMOTOR_H */
