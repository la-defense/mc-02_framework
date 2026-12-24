/** @file example.c
 * @brief 单腿数值示例。时间、参考、位置和速度均为合成值，不是实车指令。
 */
#include "wheel_leg_state.h"
#include <stdio.h>

int main(void)
{
    // 大腿向下、小腿向前，角速度分别为 +2、−1 rad/s。左侧读速先保留电机符号。
    const WheelLegHipSample_t lb = {{4, -1, 0.5, 0.5}, -2.0, 1000000};
    const WheelLegHipSample_t lf = {{1, -1, -2.5707963267948966, -1.0}, 1.0, 1000000};
    const WheelLegSampleWindow_t window = {1000010, 100, 0}; // 示例只接受同刻的两路合成输入。
    WheelLegState_t s;
    const WheelLegStateStatus_t rc = WheelLegStateFromFeedback(&lf, &lb, &window, &s);
    if (rc != WHEEL_LEG_STATE_OK)
    {
        fprintf(stderr, "Invalid leg sample: %d\n", (int)rc);
        return 1; // 不使用失败时清零的状态。
    }
    printf("length_m=%.15g swing_rad=%.15g length_rate_m_s=%.15g swing_rate_rad_s=%.15g\n",
           s.length_m, s.swing_rad, s.length_rate_m_s, s.swing_rate_rad_s);
    return 0;
}
