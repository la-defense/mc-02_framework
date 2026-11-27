/**
 * @file motor_ident.h
 * @brief 只登记 DJI 电机反馈的识别入口：不发命令、不使能，只公布编码器与速度。
 * @author MC-02 contributors
 * @license BSD-3-Clause; see LICENSE.
 */
#ifndef MOTOR_IDENT_H
#define MOTOR_IDENT_H

#include <stdint.h>

#define MOTOR_IDENT_MAGIC 0x4D494431u   /* 'MID1' */
#define MOTOR_IDENT_VERSION 1u
#define MOTOR_IDENT_LAYOUT 0x4D490101u
#define MOTOR_IDENT_MAX_MOTORS 12u

/** @brief 一台被登记电机的固定只读记录；下标与车型清单顺序一致。 */
typedef struct
{
    uint32_t bus;                 /**< 逻辑 CAN 总线编号，1 起。 */
    uint32_t device_id;           /**< 电调设备编号，1 至 8。 */
    uint32_t motor_type;          /**< Motor_Type_e 数值。 */
    uint32_t online;              /**< 1 表示守护对象认为反馈在有效期内。 */
    uint32_t enabled;             /**< 必须始终为 0；非 0 表示识别固件违反了禁用约定。 */
    uint32_t angle_valid;         /**< 1 表示单圈角度与时间来自同一份合法反馈。 */
    int32_t angle_mdeg;           /**< 单圈角度，单位 0.001 度。 */
    uint32_t source_time_ms;      /**< 该帧反馈的接收时刻，单位 ms。 */
    uint32_t sample_count;        /**< 驱动累计的合法反馈帧数。 */
    int32_t speed_mdeg_s;         /**< 滤波后的速度，单位 0.001 度每秒。 */
    int32_t current_raw;          /**< 电流原始值，不换算为安培。 */
    uint32_t temperature_c;       /**< 温度，单位摄氏度。 */
    uint32_t reserved;            /**< 保留为 0，保持每条 13 个字。 */
} MotorIdentEntry_t;

/** @brief 识别记录；generation 为奇数时表示正在写入。 */
typedef struct
{
    uint32_t magic;
    uint32_t version;
    uint32_t layout;
    uint32_t count;
    uint32_t generation;
    uint32_t sample_id;
    uint32_t captured_ms;
    MotorIdentEntry_t entry[MOTOR_IDENT_MAX_MOTORS];
} MotorIdentRecord_t;

extern volatile MotorIdentRecord_t motor_ident_record;

/**
 * @brief 按车型清单初始化 CAN、启动总线并登记电机，全程不使能、不发送。
 * @return 1 表示全部登记成功；0 表示配置无效、总线未就绪或登记失败，已登记的实例已回退。
 * @note 必须在 RTOS 任务开始调度前、且在其他 CAN 使用者之前调用。
 */
uint8_t MotorIdentInit(void);

/**
 * @brief 周期入口：把已解码的反馈刷新到只读记录。
 * @note 只允许在整车任务上下文调用。CAN 接收派发仍由既有电机任务负责，
 *       本入口不调用 CANProcessRx()，也不发送或使能任何电机。
 */
void MotorIdentTask(void);

/**
 * @brief 查询已登记的电机台数；未初始化时为 0。
 * @return 当前清单长度，上限为 MOTOR_IDENT_MAX_MOTORS。
 */
uint32_t MotorIdentCount(void);

#endif // MOTOR_IDENT_H
