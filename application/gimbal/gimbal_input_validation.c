/** @file gimbal_input_validation.c
 * @brief 验证当前产品提供的联测输入。缺失数据与非法参数都不能放行。
 */
#include "commissioning_gimbal_config.h"

#include <math.h>
#include <stddef.h>

uint8_t RobotCommissioningGimbalConfigValid(void)
{
    const RobotCommissioningGimbalConfig_s *input = RobotCommissioningGimbalConfig();
    if (input == NULL)
        return 0u;

    return (uint8_t)(isfinite(input->yaw_rate_dps) && input->yaw_rate_dps > 0.0f &&
                     isfinite(input->pitch_rate_dps) && input->pitch_rate_dps > 0.0f &&
                     isfinite(input->pitch_accel_dps2) && input->pitch_accel_dps2 > 0.0f &&
                     input->stick_deadband >= 0 &&
                     input->max_dt_ms > 0u && input->max_dt_ms <= 1000u);
}
