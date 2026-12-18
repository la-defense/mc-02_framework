/** @file sentinel_config.h
* @brief 当前哨兵的静态配置入口；配置的含义和单位见 config.h。
*/
#include "config.h"

/* 四轮 CAN 设备编号；识别固件与底盘配置共用这一组宏。
 * 2026-11-28 晚按用户第二次更正：左前 3、右前 2、右后 1、左后 4。 */
#define SENTINEL_WHEEL_LF_ID 3u
#define SENTINEL_WHEEL_RF_ID 2u
#define SENTINEL_WHEEL_RB_ID 1u
#define SENTINEL_WHEEL_LB_ID 4u

/** @brief 返回哨兵机械和电机参数，不执行硬件初始化。
* @return 内部静态对象地址，长期有效、不可释放；重复调用返回同一对象，不重置字段。
*/
const Robot_Config_s *SentinelConfigInit(void);
