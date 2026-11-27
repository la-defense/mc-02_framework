/** @file sentinel_motor_ids.h
 * @brief 哨兵实车已确认的 DJI 电机总线与设备编号。
 * @note 数据来自 2026-11-27 现场清单。只登记编码器与速度可读的 DJI 电机；
 *       pitch 是达妙 4310、拨弹与摩擦轮编号未定，都没有列进来。
 *       这里的编号只描述接线，不代表安装方向或运动参数已验收。
 */
#ifndef SENTINEL_MOTOR_IDS_H
#define SENTINEL_MOTOR_IDS_H

#include "motor_def.h"
#include "platform_can.h"

/* 四轮：CAN1，编号按实物接线。 */
#define SENTINEL_WHEEL_LF_BUS PLATFORM_CAN_BUS_1
#define SENTINEL_WHEEL_LF_ID 4u
#define SENTINEL_WHEEL_RF_BUS PLATFORM_CAN_BUS_1
#define SENTINEL_WHEEL_RF_ID 1u
#define SENTINEL_WHEEL_RB_BUS PLATFORM_CAN_BUS_1
#define SENTINEL_WHEEL_RB_ID 2u
#define SENTINEL_WHEEL_LB_BUS PLATFORM_CAN_BUS_1
#define SENTINEL_WHEEL_LB_ID 3u

/* 云台两条 yaw：CAN1 大 yaw 编号 5，CAN2 小 yaw 编号 6。 */
#define SENTINEL_YAW_BUS PLATFORM_CAN_BUS_1
#define SENTINEL_YAW_ID 5u
#define SENTINEL_MINI_YAW_BUS PLATFORM_CAN_BUS_2
#define SENTINEL_MINI_YAW_ID 6u

/* 本轮识别固件登记的电机集合；顺序同时是记录里的下标顺序。 */
#define SENTINEL_IDENT_MOTOR_LIST(X) \
    X("LF", SENTINEL_WHEEL_LF_BUS, SENTINEL_WHEEL_LF_ID, M3508) \
    X("RF", SENTINEL_WHEEL_RF_BUS, SENTINEL_WHEEL_RF_ID, M3508) \
    X("RB", SENTINEL_WHEEL_RB_BUS, SENTINEL_WHEEL_RB_ID, M3508) \
    X("LB", SENTINEL_WHEEL_LB_BUS, SENTINEL_WHEEL_LB_ID, M3508) \
    X("YAW", SENTINEL_YAW_BUS, SENTINEL_YAW_ID, GM6020) \
    X("MINIYAW", SENTINEL_MINI_YAW_BUS, SENTINEL_MINI_YAW_ID, GM6020)

#endif // SENTINEL_MOTOR_IDS_H
