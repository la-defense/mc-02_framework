/** @file sentinel_config.c
* @brief 保存移入的哨兵配置，供 RobotConfigInit() 选择；来源说明保留如下。
 */
#include "sentinel_config.h"
#include "sentinel_chassis_config.h"
#include "general_def.h"
#include "robot_safety.h"
#include "topics/robot_topics.h"
#include "referee_protocol.h"

#define SENTINEL_WHEEL_GEAR_RATIO SENTINEL_WHEEL_REDUCTION_RATIO // 减速比只在底盘配置模块里维护。

#if defined(MC02_PROFILE_COMMISSIONING_GIMBAL)
// 用户要求增强四连杆pitch的保持与跟踪；静态配平仍以现场反馈力矩校准。
#define SENTINEL_PITCH_MIN_DEG (-35.0f)
#define SENTINEL_PITCH_MAX_DEG 25.0f
#define SENTINEL_PITCH_TORQUE_LIMIT 3.6f
#define SENTINEL_PITCH_GRAVITY_OFFSET 1.8f
#define SENTINEL_PITCH_ANGLE_KP 10.0f
#define SENTINEL_PITCH_ANGLE_KD 0.0f
#define SENTINEL_PITCH_SPEED_LIMIT_RAD_S 1.5f
#define SENTINEL_PITCH_SPEED_KP 3.0f
#define SENTINEL_PITCH_SPEED_KI 1.5f
#define SENTINEL_PITCH_SPEED_INTEGRAL_LIMIT 1.2f
#define SENTINEL_PITCH_SPEED_IMPROVE (PID_Derivative_On_Measurement | PID_Integral_Limit | PID_Trapezoid_Intergral | PID_OutputFilter)
#define SENTINEL_PITCH_OUTPUT_FILTER_S 0.005f
#else
#define SENTINEL_PITCH_MIN_DEG (-25.0f)
#define SENTINEL_PITCH_MAX_DEG 10.0f
#define SENTINEL_PITCH_TORQUE_LIMIT 2.0f
#define SENTINEL_PITCH_GRAVITY_OFFSET 0.0f
#define SENTINEL_PITCH_ANGLE_KP 10.0f
#define SENTINEL_PITCH_ANGLE_KD 0.3f
#define SENTINEL_PITCH_SPEED_LIMIT_RAD_S 10.0f
#define SENTINEL_PITCH_SPEED_KP 2.0f
#define SENTINEL_PITCH_SPEED_KI 0.0f
#define SENTINEL_PITCH_SPEED_INTEGRAL_LIMIT 0.0f
#define SENTINEL_PITCH_SPEED_IMPROVE PID_Derivative_On_Measurement
#define SENTINEL_PITCH_OUTPUT_FILTER_S 0.0f
#endif

static const RefereeUIFieldConfig_t sentinel_referee_ui_fields[] = {
    {{'u', '0', '0'}, "stage:", 80u, 150u, 20u, 2u, UI_Color_Cyan,
     REFEREE_UI_SOURCE_GAME_STAGE_REMAIN},
    {{'u', '0', '1'}, "HP:", 80u, 195u, 20u, 2u, UI_Color_Green,
     REFEREE_UI_SOURCE_ROBOT_HP},
    {{'u', '0', '2'}, "limit:", 80u, 240u, 20u, 2u, UI_Color_Yellow,
     REFEREE_UI_SOURCE_CHASSIS_POWER_LIMIT},
    {{'u', '0', '3'}, "buffer:", 80u, 285u, 20u, 2u, UI_Color_Cyan,
     REFEREE_UI_SOURCE_BUFFER_ENERGY},
    {{'u', '0', '4'}, "heat:", 80u, 330u, 20u, 2u, UI_Color_Orange,
     REFEREE_UI_SOURCE_HEAT_17MM},
};

static const RefereeUIConfig_t sentinel_referee_ui_config = {
    .fields = sentinel_referee_ui_fields,
    .field_count = (uint8_t)(sizeof(sentinel_referee_ui_fields) /
                             sizeof(sentinel_referee_ui_fields[0])),
    .frame_interval_ms = 115u,
};

/* 这些是哨兵软件默认提示色和节奏，不代表灯珠实测亮度、蜂鸣器声压或故障安全等级标定。 */
static const RobotAlarmSoundSegment_t sentinel_beep_short[] = {
    {100u, OCTAVE_5, 220u}, {180u, BUZZER_SILENT, 0u}};
static const RobotAlarmSoundSegment_t sentinel_beep_double[] = {
    {90u, OCTAVE_6, 220u}, {100u, BUZZER_SILENT, 0u},
    {90u, OCTAVE_6, 220u}, {720u, BUZZER_SILENT, 0u}};
static const RobotAlarmSoundSegment_t sentinel_beep_urgent[] = {
    {90u, OCTAVE_7, 250u}, {90u, BUZZER_SILENT, 0u},
    {90u, OCTAVE_7, 250u}, {90u, BUZZER_SILENT, 0u},
    {90u, OCTAVE_7, 250u}, {550u, BUZZER_SILENT, 0u}};
static const RobotAlarmLedSegment_t sentinel_estop_led[] = {
    {160u, 255u, 0u, 0u}, {160u, 0u, 0u, 0u},
    {160u, 0u, 0u, 255u}, {520u, 0u, 0u, 0u}};

#define SENTINEL_LED(_mode, _period, _r, _g, _b) \
    {.led = {.mode = (_mode), .period_ms = (_period), .r = (_r), .g = (_g), .b = (_b)}}
#define SENTINEL_LED_SOUND(_mode, _period, _r, _g, _b, _sound) \
    {.led = {.mode = (_mode), .period_ms = (_period), .r = (_r), .g = (_g), .b = (_b)}, \
     .sound = {.segment_count = (uint8_t)(sizeof(_sound) / sizeof((_sound)[0])), \
               .segments = (_sound)}}
#define SENTINEL_SEGMENTED(_segments, _sound) \
    {.led = {.mode = ROBOT_ALARM_LED_SEGMENTED, \
             .repeat = ROBOT_ALARM_REPEAT_LOOP, \
             .segment_count = (uint8_t)(sizeof(_segments) / sizeof((_segments)[0])), \
             .segments = (_segments)}, \
     .sound = {.segment_count = (uint8_t)(sizeof(_sound) / sizeof((_sound)[0])), \
               .segments = (_sound)}}

static const RobotAlarmFaultRule_t sentinel_alarm_faults[] = {
    {.fault_bit = ROBOT_FAULT_INIT_FAILURE, .priority = 0u, .mute_level = 0u,
     .style = SENTINEL_LED_SOUND(ROBOT_ALARM_LED_BLINK, 240u, 255u, 0u, 0u,
                                 sentinel_beep_urgent)},
    {.fault_bit = ROBOT_FAULT_RESET_LOCKOUT, .priority = 1u, .mute_level = 1u,
     .style = SENTINEL_LED_SOUND(ROBOT_ALARM_LED_BLINK, 300u, 255u, 0u, 180u,
                                 sentinel_beep_urgent)},
    {.fault_bit = ROBOT_FAULT_TASK_TIMEOUT, .priority = 2u, .mute_level = 2u,
     .style = SENTINEL_LED_SOUND(ROBOT_ALARM_LED_BLINK, 360u, 255u, 0u, 0u,
                                 sentinel_beep_double)},
    {.fault_bit = ROBOT_FAULT_RC_OFFLINE, .priority = 3u, .mute_level = 3u,
     .style = SENTINEL_LED_SOUND(ROBOT_ALARM_LED_BLINK, 500u, 255u, 100u, 0u,
                                 sentinel_beep_double)},
    {.fault_bit = ROBOT_FAULT_MOTOR_OFFLINE, .priority = 4u, .mute_level = 4u,
     .style = SENTINEL_LED_SOUND(ROBOT_ALARM_LED_BREATHE, 900u, 255u, 30u, 0u,
                                 sentinel_beep_short)},
    {.fault_bit = ROBOT_FAULT_CAN_BUSOFF, .priority = 5u, .mute_level = 5u,
     .style = SENTINEL_LED_SOUND(ROBOT_ALARM_LED_BLINK, 700u, 255u, 120u, 0u,
                                 sentinel_beep_short)},
    {.fault_bit = ROBOT_FAULT_IMU_INVALID, .priority = 6u, .mute_level = 6u,
     .style = SENTINEL_LED_SOUND(ROBOT_ALARM_LED_BLINK, 900u, 120u, 0u, 255u,
                                 sentinel_beep_short)},
    {.fault_bit = ROBOT_FAULT_TILT, .priority = 7u, .mute_level = 7u,
     .style = SENTINEL_SEGMENTED(sentinel_estop_led, sentinel_beep_double)},
    {.fault_bit = ROBOT_FAULT_CALIB_INVALID, .priority = 8u, .mute_level = 7u,
     .style = SENTINEL_LED_SOUND(ROBOT_ALARM_LED_BLINK, 1200u, 0u, 180u, 255u,
                                 sentinel_beep_short)},
};

static const RobotAlarmStateRule_t sentinel_alarm_states[] = {
    {.state = ROBOT_ALARM_STATE_STOP,
     .style = SENTINEL_LED(ROBOT_ALARM_LED_OFF, 0u, 0u, 0u, 0u)},
    {.state = ROBOT_ALARM_STATE_INIT,
     .style = SENTINEL_LED(ROBOT_ALARM_LED_BLINK, 1000u, 0u, 60u, 255u)},
    {.state = ROBOT_ALARM_STATE_SAFE,
     .style = SENTINEL_LED(ROBOT_ALARM_LED_SOLID, 0u, 0u, 40u, 120u)},
    {.state = ROBOT_ALARM_STATE_CALIB,
     .style = SENTINEL_LED(ROBOT_ALARM_LED_BREATHE, 1400u, 255u, 150u, 0u)},
    {.state = ROBOT_ALARM_STATE_READY,
     .style = SENTINEL_LED(ROBOT_ALARM_LED_SOLID, 0u, 0u, 180u, 0u)},
    {.state = ROBOT_ALARM_STATE_FAULT,
     .style = SENTINEL_LED(ROBOT_ALARM_LED_BLINK, 600u, 255u, 0u, 0u)},
    {.state = ROBOT_ALARM_STATE_ESTOP,
     .style = SENTINEL_SEGMENTED(sentinel_estop_led, sentinel_beep_urgent)},
};

static const RobotAlarmConfig_t sentinel_alarm_config = {
    .rgb_port = PLATFORM_RGB_BOARD_1, // 选择本板 RGB 指示灯。
    .buzzer_pwm = PLATFORM_PWM_BUZZER_1, // 选择本板蜂鸣器 PWM 通道。
    .fault_rule_count = (uint8_t)(sizeof(sentinel_alarm_faults) /
                                  sizeof(sentinel_alarm_faults[0])),
    .fault_rules = sentinel_alarm_faults,
    .state_rule_count = (uint8_t)(sizeof(sentinel_alarm_states) /
                                  sizeof(sentinel_alarm_states[0])),
    .state_rules = sentinel_alarm_states,
    .unknown_fault_style = SENTINEL_LED_SOUND(ROBOT_ALARM_LED_BLINK, 450u,
                                              255u, 0u, 180u, sentinel_beep_urgent),
    .unknown_state_style = SENTINEL_LED(ROBOT_ALARM_LED_BLINK, 1600u,
                                        255u, 180u, 0u),
    .mute_level_mask = 0xF0u,
    .max_mute_ms = 30000u,
    .max_pattern_ms = ROBOT_ALARM_MAX_PATTERN_MS,
};

#undef SENTINEL_LED
#undef SENTINEL_LED_SOUND
#undef SENTINEL_SEGMENTED

/*
 * 哨兵机器人配置使用板级声明的逻辑 CAN 编号；MC-02 当前将编号 1／2 绑定 FDCAN1／2。
 * 机械参数/电机ID/PID 沿用远程 v1.0.0-autoaim-stable, 后续按实车标定.
 */
const Robot_Config_s *SentinelConfigInit(void)
{
    static Robot_Config_s sentinel_config; // 对外按只读使用；首次调用一次性填充。
    static uint8_t sentinel_config_filled; // 1 表示已完成填充，重复调用不再改写。
    if (sentinel_config_filled == 0u)
    {
        static const Robot_Config_s template = {
        .control_tasks = {
            [ROBOT_CONTROL_TASK_CHASSIS] = {
                .timing = {
                    .period_us = SENTINEL_CHASSIS_TASK_PERIOD_US, // 约定 5 ms；首次上板后按实测复核。
                    .budget_us = SENTINEL_CHASSIS_TASK_BUDGET_US, // 单轮执行预算，单位 μs。
                },
                .source = PLATFORM_PERIODIC_SOURCE_AUTO, // 优先使用能精确表示时间配置的 RTOS 刻度。
                .deadline_ms = SENTINEL_CHASSIS_TASK_DEADLINE_MS, // 进度监控期限，单位 ms。
                .startup_grace_ms = SENTINEL_CHASSIS_STARTUP_GRACE_MS, // 放行后的首次工作宽限。
                .stack_words = SENTINEL_CHASSIS_TASK_STACK_WORDS, // 独立任务栈容量，单位为字。
            },
            [ROBOT_CONTROL_TASK_GIMBAL] = {
                .timing = {
                    .period_us = 0u, // 云台周期待结合反馈周期确认，单位 μs。
                    .budget_us = 0u, // 包含反馈发布及控制的单轮预算待确认，单位 μs。
                },
                .source = PLATFORM_PERIODIC_SOURCE_AUTO, // 优先使用能精确表示时间配置的 RTOS 刻度。
                .deadline_ms = 0u, // 云台任务进度监控期限待确认，单位 ms。
                .startup_grace_ms = 0u, // 云台放行到首次工作的宽限待确认，单位 ms。
                .stack_words = 0u, // 云台独立任务栈容量待确认，单位为字。
            },
            [ROBOT_CONTROL_TASK_SHOOTER] = {
                .timing = {
                    .period_us = 0u, // 发射模块任务周期待实测确认，单位 μs。
                    .budget_us = 0u, // 发射模块单轮预算待实测确认，单位 μs。
                },
                .source = PLATFORM_PERIODIC_SOURCE_AUTO, // 优先使用能精确表示时间配置的 RTOS 刻度。
                .deadline_ms = 0u, // 发射模块的进度监控期限待确认，单位 ms。
                .startup_grace_ms = 0u, // 发射模块放行到首次工作的宽限待确认，单位 ms。
                .stack_words = 0u, // 发射模块任务栈容量待确认，单位为字。
            },
        },
        .motor_periods = {
            .compute_us = SENTINEL_MOTOR_COMPUTE_US, // 电机计算周期，约定 1 ms。
            .transmit_us = SENTINEL_MOTOR_TRANSMIT_US, // CAN 发送服务周期，约定 1 ms。
        },
        .can_recovery = {
            .feedback_stable_ms = 100u, // 哨兵候选稳定等待时间 100 ms，需结合真实反馈周期验证。
            .confirmed = 0u, // 尚未完成实车故障注入，不能凭此启用自动恢复。
        },
        .manual_input = {
            .map = 0, // 首次调用时由 SentinelManualInputMap() 覆盖；模板里保留空指针。
            .max_dt_ms = SENTINEL_MANUAL_MAX_DT_MS, // 允许的最大计算间隔，约定 20 ms。
            .commissioning_linear_accel_m_s2 = SENTINEL_MANUAL_LINEAR_ACCEL_M_S2, // 平移变化率，单位 m/s²。
            .commissioning_angular_accel_rad_s2 = SENTINEL_MANUAL_ANGULAR_ACCEL_RAD_S2, // 转动变化率，单位 rad/s²。
        },
        .alarm_config = &sentinel_alarm_config,
        .referee_ui_config = &sentinel_referee_ui_config,
        .imu_sensor = PLATFORM_IMU_BOARD_1, // 当前使用 MC-02 板载 IMU。
        .imu_heater_pwm = PLATFORM_PWM_IMU_HEATER, // 使用板载 IMU 加热输出。
        .imu_heater_supply = PLATFORM_ADC_VCC_IN, // 用输入电压限制加热功率。
        .referee_uart = PLATFORM_UART_1, // 当前裁判系统接在板级声明的串口 1。
        .vision_uart = PLATFORM_UART_9, // 使用 UART 通信时沿用板级声明的串口 9。
        .remote_uart = PLATFORM_UART_5, // 当前遥控器接在板级声明的串口 5。
#if defined(CHASSIS_BOARD)
        .can_bridge = {
            .can_bus = PLATFORM_CAN_BUS_2, // 底盘板使用板级声明的第二条 CAN 总线。
            .tx_id = 0x311u, // 底盘板发送反馈时使用的标准 ID。
            .rx_id = 0x312u, // 底盘板接收云台侧消息使用的标准 ID。
            .command_topic = ROBOT_TOPIC_CHASSIS_COMMAND, // 从对端接收的底盘命令话题。
            .feedback_topic = ROBOT_TOPIC_CHASSIS_FEEDBACK, // 发往对端的底盘反馈话题。
        },
#elif defined(GIMBAL_BOARD)
        .can_bridge = {
            .can_bus = PLATFORM_CAN_BUS_1, // 云台板使用板级声明的第一条 CAN 总线。
            .tx_id = 0x312u, // 云台板发送命令时使用的标准 ID。
            .rx_id = 0x311u, // 云台板接收底盘侧消息使用的标准 ID。
            .command_topic = ROBOT_TOPIC_CHASSIS_COMMAND, // 发往对端的底盘命令话题。
            .feedback_topic = ROBOT_TOPIC_CHASSIS_FEEDBACK, // 从对端接收的底盘反馈话题。
        },
#endif
        .chassis_param = {
            .wheel_motors = {
                // 2026-11-28 晚用户第二次更正编号：左前 3、右前 2、右后 1、左后 4。
                // 方向按新编号后的手转实测：让轮子顶部朝车头转时，左前原始速度为正，
                // 右前、右后、左后为负；因此后三个轮子取 REVERSE，把物理前进统一到输出正方向。
                [MOTOR_LF] = {.device_id = SENTINEL_WHEEL_LF_ID, .direction = MOTOR_AXIS_DIRECTION_NORMAL},
                [MOTOR_RF] = {.device_id = SENTINEL_WHEEL_RF_ID, .direction = MOTOR_AXIS_DIRECTION_REVERSE},
                [MOTOR_LB] = {.device_id = SENTINEL_WHEEL_LB_ID, .direction = MOTOR_AXIS_DIRECTION_NORMAL},
                [MOTOR_RB] = {.device_id = SENTINEL_WHEEL_RB_ID, .direction = MOTOR_AXIS_DIRECTION_REVERSE},
            },

            .wheel_type = OMNI_WHEEL,
            .motion_limits = {0}, // 首次调用时由 SentinelChassisMotionLimits() 覆盖。
            .omni_geometry = {0}, // 首次调用时由 SentinelChassisGeometry() 覆盖。
            .odometry_max_gap_ms = 0u, // 轮速来源间隔待实测；0 关闭本地里程计。
            .chassis_motor_config = {
                .dji_chassis_output_limit_raw = SENTINEL_WHEEL_OUTPUT_LIMIT_RAW, // 约定的保守电流上限。
                .can_init_config.can_bus = PLATFORM_CAN_BUS_1,
                .controller_param_init_config = {
                    .speed_PID = {
                        .DtMin_s = MOTOR_PID_DT_MIN_S,
                        .DtMax_s = MOTOR_PID_DT_MAX_S,
                        .Kp = 5.0f * RAD_2_DEGREE * SENTINEL_WHEEL_GEAR_RATIO, // 将原转子速度比例换算到轮轴。
                        .Ki = 1.0f * RAD_2_DEGREE * SENTINEL_WHEEL_GEAR_RATIO, // 积分系数使用同一减速比换算。
                        .Kd = 0.0,
                        .IntegralLimit = 3000.0f * DEGREE_2_RAD / SENTINEL_WHEEL_GEAR_RATIO, // 历史转子积分限值换算到轮轴。
                        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                        .MaxOut = 12000,
                    },
                    .current_PID = {
                        .DtMin_s = MOTOR_PID_DT_MIN_S,
                        .DtMax_s = MOTOR_PID_DT_MAX_S,
                        .Kp = 0.5,
                        .Ki = 0.0,
                        .Kd = 0.0,
                        .IntegralLimit = 3000,
                        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                        .MaxOut = 15000,
                    },
                },
                .controller_setting_init_config = {
                    .angle_feedback_source = MOTOR_FEED,
                    .speed_feedback_source = MOTOR_FEED,
                    .outer_loop_type = SPEED_LOOP,
                    .close_loop_type = CURRENT_LOOP | SPEED_LOOP,
                    .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
                },
                .output_axis = {.gear_ratio = SENTINEL_WHEEL_GEAR_RATIO}, // 这里只声明公共减速比，方向分别由四轮声明。
                .motor_type = M3508,
            }
        },

        // 角度字段用度；PID 及反馈来源必须与实际电机和安装方向配套。
        .gimbal_param = {
            .gimbal_type = MINI_GIMBAL,
            .gimbal_offset = {
                .mini_yaw_offset = -36.0f,
                .yaw_offset = 88.24f, // 2026-12-02失能对正车头，编码器5次读取均值。
                .pitch_min_angle = SENTINEL_PITCH_MIN_DEG, // 受限调试允许低头35度，其他profile保留原下限。
                .pitch_max_angle = SENTINEL_PITCH_MAX_DEG, // 受限调试允许抬头25度，其他profile保留原上限。
            },

            .yaw_motor_config = {
                .can_init_config = {
                    .can_bus = PLATFORM_CAN_BUS_1,
                    .tx_id = 5,
                },
                .controller_param_init_config = {
                    .angle_PID = {
                        .DtMin_s = MOTOR_PID_DT_MIN_S,
                        .DtMax_s = MOTOR_PID_DT_MAX_S,
                        .Kp = 10.0,
                        .Ki = 0.0,
                        .Kd = 0.0f, // 串级速度环提供阻尼，避免编码器角度微分在强速度增益下放大噪声。
                        .DeadBand = 0.1f * DEGREE_2_RAD,
                        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                        .IntegralLimit = 100.0f * DEGREE_2_RAD,
                        .MaxOut = 500.0f * DEGREE_2_RAD,
                    },
                    .speed_PID = {
                        .DtMin_s = MOTOR_PID_DT_MIN_S,
                        .DtMax_s = MOTOR_PID_DT_MAX_S,
                        .Kp = 100.0f * RAD_2_DEGREE, // 原deg/s增益换到rad/s，与实际反馈单位一致。
                        .Ki = 0.0,
                        .Kd = 0.0,
                        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                        .IntegralLimit = 3000,
                        .MaxOut = 20000,
                    },
                },
                .controller_setting_init_config = {
                    .angle_feedback_source = MOTOR_FEED, // 大 yaw 用自身编码器，追中由应用层合成。
                    .speed_feedback_source = MOTOR_FEED,
                    .outer_loop_type = ANGLE_LOOP,
                    .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
                    .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
                    .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,
                },
                .output_axis = {1.0f, MOTOR_AXIS_DIRECTION_NORMAL},
                .motor_type = GM6020,
            },

            .mini_yaw_motor_config = {
                .can_init_config = {
                    .can_bus = PLATFORM_CAN_BUS_2,
                    .tx_id = 6, // 2026-11-28 现场清单：小 yaw 在 CAN2 上编号 6；CAN2 反馈尚未接通，方向待测。
                },
                .controller_param_init_config = {
                    .angle_PID = {
                        .DtMin_s = MOTOR_PID_DT_MIN_S,
                        .DtMax_s = MOTOR_PID_DT_MAX_S,
                        .Kp = 10.0,
                        .Ki = 0.0,
                        .Kd = 0.0,
                        .DeadBand = 0.1f * DEGREE_2_RAD,
                        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                        .IntegralLimit = 100.0f * DEGREE_2_RAD,
                        .MaxOut = 300.0f * DEGREE_2_RAD,
                    },
                    .speed_PID = {
                        .DtMin_s = MOTOR_PID_DT_MIN_S,
                        .DtMax_s = MOTOR_PID_DT_MAX_S,
                        /* 内部转子速度由 deg/s 改为 rad/s，按输入单位缩放。 */
                        .Kp = 40.0f * RAD_2_DEGREE,
                        .Ki = 0.0,
                        .Kd = 0.0,
                        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                        .IntegralLimit = 8000.0f * DEGREE_2_RAD,
                        .MaxOut = 10000,
                    },
                },
                .controller_setting_init_config = {
                    .angle_feedback_source = MOTOR_FEED,
                    .speed_feedback_source = MOTOR_FEED,
                    .outer_loop_type = ANGLE_LOOP,
                    .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
                    .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
                    .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,
                },
                .output_axis = {1.0f, MOTOR_AXIS_DIRECTION_NORMAL},
                .motor_type = GM6020,
            },

            .pitch_motor_config = {
                .can_init_config = {
                    .can_bus = PLATFORM_CAN_BUS_2,
                    .tx_id = 0x01, // 达妙 DM4310 的 CAN ID。
                    .rx_id = 0x11, // Master ID，也是反馈帧 ID。
                },
                .controller_setting_init_config = {
                    .outer_loop_type = OPEN_LOOP, // DM 只接受直接力矩，外环在应用层。
                    .close_loop_type = OPEN_LOOP,
                    .feedforward_flag = FEEDFORWARD_NONE,
                    .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
                    .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,
                },
                .output_axis = {1.0f, MOTOR_AXIS_DIRECTION_NORMAL},
                .motor_type = DM4310,
            },
            .pitch_control = {
                .torque_limit = SENTINEL_PITCH_TORQUE_LIMIT, // 受限调试按用户要求提高至3.6，运动时仍受闭环和总输出限制。
                .gravity_gain = 0.0f, // 前馈增益待台架标定。
                .gravity_offset = SENTINEL_PITCH_GRAVITY_OFFSET, // 零位附近实测保持约1.8，减小保持力对快速积分的依赖。
                .angle_pid = {
                    .DtMin_s = MOTOR_PID_DT_MIN_S,
                    .DtMax_s = MOTOR_PID_DT_MAX_S,
                    .Kp = SENTINEL_PITCH_ANGLE_KP,
                    .Ki = 0.0f,
                    .Kd = SENTINEL_PITCH_ANGLE_KD,
                    .Improve = PID_Derivative_On_Measurement | PID_OutputFilter,
                    .MaxOut = SENTINEL_PITCH_SPEED_LIMIT_RAD_S, // 角速度参考上限，单位 rad/s。
                    .Output_LPF_RC = 0.01f,
                },
                .speed_pid = {
                    .DtMin_s = MOTOR_PID_DT_MIN_S,
                    .DtMax_s = MOTOR_PID_DT_MAX_S,
                    .Kp = SENTINEL_PITCH_SPEED_KP,
                    .Ki = SENTINEL_PITCH_SPEED_KI,
                    .Kd = 0.0f,
                    .Improve = SENTINEL_PITCH_SPEED_IMPROVE,
                    .Output_LPF_RC = SENTINEL_PITCH_OUTPUT_FILTER_S, // 5ms平滑快速力矩变化，实际下放效果仍需联测。
                    .IntegralLimit = SENTINEL_PITCH_SPEED_INTEGRAL_LIMIT, // 积分补足静摩擦和配平误差，禁止无限累积。
                    .MaxOut = SENTINEL_PITCH_TORQUE_LIMIT, // 与总输出上限一致。
                },
                .feedback_max_age_ms = 20u,
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_AIM)
                .smc_enabled = 1u, // 仅自瞄离线候选改为回中后滑模；既有人工／整车预设仍用 PID。
                .smc = {
                    .lambda=10.0f, .reach_gain=7.0f, .switch_accel=1.5f,
                    .boundary_rate=0.35f, .drive_gain=0.25f,
                    .angle_deadband_rad=0.25f*DEGREE_2_RAD,
                    .integral_gain=1.0f, .integral_limit=0.15f,
                    .target_rate_max=2.0f, .target_accel_max=20.0f,
                    .rate_filter_s=0.01f, .output_slew_raw_s=30.0f,
                    .output_max=3.6f, .max_dt_ms=20u,
                }, // 修正力矩用 DM 协议量；参数仅供离线验证，尚未由实物辨识。
#endif
            },
            .yaw_sign = 1, // 实测：物理左转对应 IMU yaw 增大。
            .pitch_sign = -1, // 实测：抬头对应 IMU pitch 减小。
            .directions_confirmed = 1u,
            .mini_yaw_center_deg = 284.21f, // 实测小 yaw 机械中位原始角。
            .mini_yaw_min_deg = -80.0f, // 距约−90度机械端点留10度余量。
            .mini_yaw_max_deg = 80.0f, // 距约+90度机械端点留10度余量。
            .mini_yaw_sign = 1, // 实测：左转编码器增大。
            .big_yaw_sign = 1, // 实测：左转编码器增大。
#if defined(MC02_PROFILE_COMMISSIONING_VEHICLE)
            .mini_yaw_smc_enabled = 1u, // MC02-0162用户要求更换小yaw控制，保留单独云台PID作比较。
#endif
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_AIM)
            .big_yaw_smc_enabled = 1u, // 仅自瞄候选让大 yaw 直接使用同轴反馈的滑模驱动。
            .big_yaw_smc = {
                .lambda=12.0f, .reach_gain=8.0f, .switch_accel=4.0f,
                .boundary_rate=0.35f, .drive_gain=250.0f,
                .angle_deadband_rad=0.25f*DEGREE_2_RAD,
                .target_rate_max=3.0f, .target_accel_max=30.0f,
                .rate_filter_s=0.008f, .output_slew_raw_s=120000.0f,
                .output_max=10000.0f, .max_dt_ms=20u,
            }, // 输出为 GM6020 原始驱动值，不能与 DM 力矩或小 yaw 参数混用。
#endif
            .big_follow_max_dps = 120.0f, // 匹配人工yaw命令，避免持续转动时小yaw逐渐顶到限位。
            .big_follow_start_deg = 15.0f,
            .big_follow_stop_deg = 10.0f,
        },

        // 发射参数含电机编号与传动比例；ShootTask() 按拨弹盘输出轴计算每发角度，单位为rad。
        .shoot_param = {
            .friction_motor_id[MOTOR_LF] = 8,
            .friction_motor_id[MOTOR_RF] = 4,
            .friction_motor_reverse_flag[MOTOR_LF] = MOTOR_DIRECTION_REVERSE,
            .friction_motor_reverse_flag[MOTOR_RF] = MOTOR_DIRECTION_NORMAL,

            .shoot_type = DUAL_SHOOT,
            .friction_motor_config = {
                .can_init_config = {
                    .can_bus = PLATFORM_CAN_BUS_2,
                },
                .controller_param_init_config = {
                    .speed_PID = {
                        .DtMin_s = MOTOR_PID_DT_MIN_S,
                        .DtMax_s = MOTOR_PID_DT_MAX_S,
                        .Kp = 15.0f * RAD_2_DEGREE,
                        .Ki = 1.0f * RAD_2_DEGREE,
                        .Kd = 0.0,
                        .Improve = PID_Integral_Limit,
                        .IntegralLimit = 2000.0f, // 电流原始积分输出上限，后续空仓调速再确认。
                        .MaxOut = 15000,
                    },
                    .current_PID = {
                        .DtMin_s = MOTOR_PID_DT_MIN_S,
                        .DtMax_s = MOTOR_PID_DT_MAX_S,
                        .Kp = 0.4,
                        .Ki = 0.0,
                        .Kd = 0.0,
                        .Improve = PID_Integral_Limit,
                        .IntegralLimit = 10000,
                        .MaxOut = 15000,
                    },
                },
                .controller_setting_init_config = {
                    .angle_feedback_source = MOTOR_FEED,
                    .speed_feedback_source = MOTOR_FEED,
                    .outer_loop_type = SPEED_LOOP,
                    .close_loop_type = SPEED_LOOP | CURRENT_LOOP,
                    .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
                },
                .output_axis = {1.0f, MOTOR_AXIS_DIRECTION_NORMAL},
                .motor_type = M3508
            },

            .loader_motor_config = {
                .can_init_config = {
                    .can_bus = PLATFORM_CAN_BUS_2,
                    .tx_id = 7,
                },
                .controller_param_init_config = {
                    .angle_PID = {
                        .DtMin_s = MOTOR_PID_DT_MIN_S,
                        .DtMax_s = MOTOR_PID_DT_MAX_S,
                        /* 角度输入与角速度输出同时按同一输出轴比例缩放，增益保持不变。 */
                        .Kp = 5.0f,
                        .Ki = 1.0f,
                        .Kd = 0.0,
                        .MaxOut = 200.0f * DEGREE_2_RAD / 19.0f,
                    },
                    .speed_PID = {
                        .DtMin_s = MOTOR_PID_DT_MIN_S,
                        .DtMax_s = MOTOR_PID_DT_MAX_S,
                        .Kp = 5.0f * RAD_2_DEGREE * 19.0f,
                        .Ki = 1.0f * RAD_2_DEGREE * 19.0f,
                        .Kd = 0.0,
                        .Improve = PID_Integral_Limit,
                        .IntegralLimit = 8000.0f * DEGREE_2_RAD / 19.0f,
                        .MaxOut = 10000,
                    },
                    .current_PID = {
                        .DtMin_s = MOTOR_PID_DT_MIN_S,
                        .DtMax_s = MOTOR_PID_DT_MAX_S,
                        .Kp = 0.4,
                        .Ki = 0.0,
                        .Kd = 0.0,
                        .Improve = PID_Integral_Limit,
                        .IntegralLimit = 5000,
                        .MaxOut = 5000,
                    },
                },
                .controller_setting_init_config = {
                    .angle_feedback_source = MOTOR_FEED,
                    .speed_feedback_source = MOTOR_FEED,
                    .outer_loop_type = SPEED_LOOP,
                    .close_loop_type = CURRENT_LOOP | SPEED_LOOP,
                    .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
                },
                .output_axis = {19.0f, MOTOR_AXIS_DIRECTION_REVERSE}, // 2026-12-02空仓实测：第二段B侧为协议负转，用户确认为送料方向。
                .motor_type = M3508
            },
            .friction_directions_confirmed = 0u, // 直驱1:1已确认，旋转方向待另行测试。
            .loader_direction_confirmed = 1u, // 2026-12-02已确认负转送料；摩擦轮方向仍未确认，普通发射继续禁止。
            .loader_slot_num = 8,           // 拨弹盘槽位数(每转一圈发射弹丸数), 待实测确认
            .loader_gearbox_ratio = 19.0f,  // M3508减速箱，用户确认1:19
            .loader_disk_ratio = 1.0f,      // 输出轴 -> 拨弹盘减速比(哨兵=1)
            .friction_default_speed_rad_s = 30000.0f * DEGREE_2_RAD, // 直接转子rad/s；候选约5000rpm，本轮不启动。
            .loader_reverse_speed_rad_s = 500.0f * DEGREE_2_RAD / 19.0f,
        }
    };
        sentinel_config = template; // 先复制静态初值，再用实测模块覆盖几何、限值和映射。
        sentinel_config.chassis_param.omni_geometry = *SentinelChassisGeometry(); // 四轮实测位置、半径与滚动方向。
        sentinel_config.chassis_param.motion_limits = *SentinelChassisMotionLimits(); // 约定转速上限。
        sentinel_config.manual_input.map = SentinelManualInputMap(); // 摇杆与键鼠映射。
        sentinel_config_filled = 1u; // 之后的重复调用保持同一份内容。
    }

    return &sentinel_config;
}
