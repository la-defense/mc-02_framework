/** @file vehicle_input_limits.h
 * @brief 主机测试样本，禁止用于固件：编码器对齐、方向与人工输入比例。
 * 未确认的机械或运动限制保持关闭，不能用测试角度替代。
 */
#ifndef VEHICLE_INPUT_LIMITS_H
#define VEHICLE_INPUT_LIMITS_H

/* 机器人重要参数定义,注意根据不同机器人进行修改,浮点数需要以.0或f结尾,无符号以u结尾 */
// 云台参数
#define YAW_CHASSIS_ALIGN_ECD 2711  // 云台和底盘对齐指向相同方向时的电机编码器值,若对云台有机械改动需要修改
#define YAW_ECD_GREATER_THAN_4096 0 // ALIGN_ECD值是否大于4096,是为1,否为0;用于计算云台偏转角度
#define PITCH_HORIZON_ECD 3412      // 云台处于水平位置时编码器值,若对云台有机械改动需要修改
#ifndef PITCH_MAX_ANGLE
#define PITCH_MAX_ANGLE 0           // 未实测配置；不能据此启用视觉接管
#endif
#ifndef PITCH_MIN_ANGLE
#define PITCH_MIN_ANGLE 0
#endif
// 视觉使用换算成度并加完补偿后的云台目标检查范围；没有实测前保持未配置。
// 测试可覆盖这些宏，实际固件不能把测试角度当成已确认的机械范围。
#ifndef VISION_LIMITS_CONFIGURED
#define VISION_LIMITS_CONFIGURED 0u
#endif
#ifndef VISION_YAW_CONSTRAINT
#define VISION_YAW_CONSTRAINT VISION_YAW_UNCONFIGURED
#endif
#ifndef VISION_YAW_MIN_DEG
#define VISION_YAW_MIN_DEG 0.0f
#endif
#ifndef VISION_YAW_MAX_DEG
#define VISION_YAW_MAX_DEG 0.0f
#endif
#ifndef VISION_PITCH_ZERO_OFFSET_DEG
#define VISION_PITCH_ZERO_OFFSET_DEG 0.0f
#endif
/* 底盘输出限值须由实车参数确认后配置；角速度与电机轴转速单位均为 deg/s。 */
#ifndef CHASSIS_MOTION_LIMITS_CONFIGURED
#define CHASSIS_MOTION_LIMITS_CONFIGURED 0u
#endif
#ifndef CHASSIS_MAX_WZ_DEG_S
#define CHASSIS_MAX_WZ_DEG_S 0.0f
#endif
#ifndef CHASSIS_ROTATE_WZ_DEG_S
#define CHASSIS_ROTATE_WZ_DEG_S 0.0f
#endif
#ifndef CHASSIS_MAX_MOTOR_SPEED_DEG_S
#define CHASSIS_MAX_MOTOR_SPEED_DEG_S 0.0f
#endif

#define GYRO2GIMBAL_DIR_YAW 1   // 陀螺仪数据相较于云台的yaw的方向,1为相同,-1为相反
#define GYRO2GIMBAL_DIR_PITCH 1 // 陀螺仪数据相较于云台的pitch的方向,1为相同,-1为相反
#define GYRO2GIMBAL_DIR_ROLL 1  // 陀螺仪数据相较于云台的roll的方向,1为相同,-1为相反

#define RC_TO_YAW_ANGLE 0.002f    // 每个命令周期、每单位摇杆读数增加的 yaw 角度，单位 deg。
#define RC_TO_PITCH_ANGLE 0.001f  // 每个命令周期、每单位摇杆读数增加的 pitch 角度，单位 deg。

#endif /* VEHICLE_INPUT_LIMITS_H */
