/** @file vehicle_motor_map.h
 * @brief 本车型只读配置：将识别清单交给只读诊断，不在应用中硬编码编号。
 */
#ifndef VEHICLE_MOTOR_MAP_H
#define VEHICLE_MOTOR_MAP_H

#include "sentinel_motor_ids.h"

#define VEHICLE_IDENT_MOTOR_LIST(X) SENTINEL_IDENT_MOTOR_LIST(X)

#endif /* VEHICLE_MOTOR_MAP_H */
