/** @file wheel_leg_motor_readback_test.c
 * @brief 只读截图表的单位和安全标记回归；不初始化驱动、不发送CAN。
 */
#include "hip_motor_readback.h"
#include "../../test_check.h"
#include <string.h>
static float Difference(float a,float b) { return a>b ? a-b:b-a; }
int main(void)
{
    const WheelLegHipReadback_t *motors=WheelLegHipReadbackTable();
    const char *labels[]={"LF","RF","RB","LB"};
    const float resistance[]={0.144639f,0.157094f,0.157382f,0.158201f};
    const float inductance[]={0.0000598869f,0.0000627402f,0.0000629705f,0.0000639847f};
    const float speed_limits[]={600.0f,143.724f,140.172f,145.053f};
    TEST_CHECK(!WHEEL_LEG_RUNTIME_OUTPUTS_ENABLED && !WHEEL_LEG_RUNTIME_DRIVER_BINDING_ENABLED);
    TEST_CHECK(!WHEEL_LEG_DRIVER_PROFILE_COMPATIBLE && !WHEEL_LEG_HIP_DIRECTIONS_CONFIRMED && !WHEEL_LEG_HIP_ZERO_OFFSETS_CONFIRMED);
    TEST_CHECK(WHEEL_LEG_HIP_POSITION_MAPPING_CONFIRMED && WHEEL_LEG_HIP_REPORTED_CONTROL_MODE==1u && WHEEL_LEG_HIP_REPORTED_POLE_PAIRS==21u);
    for (unsigned i=0u;i<WHEEL_LEG_HIP_READBACK_COUNT;++i) {
        TEST_CHECK(strcmp(motors[i].position,labels[i])==0 && motors[i].can_id==i+1u && motors[i].reported_master_id==i+1u);
        TEST_CHECK(motors[i].mc02_can_bus==1u && motors[i].observed_can_bitrate_bps==(i==0u ? 1000000u:0u));
        TEST_CHECK(motors[i].configured_can_bitrate_bps==1000000u); // 用户确认四台1M，工具未识别不能把配置清成0。
        TEST_CHECK(motors[i].pmax_rad==12.5f && motors[i].vmax_rad_s==45.0f && motors[i].tmax_nm==54.0f);
        TEST_CHECK(motors[i].internal_reduction_ratio==9.0f && motors[i].speed_limit_raw==speed_limits[i]);
        TEST_CHECK(Difference(motors[i].phase_resistance_ohm,resistance[i])<1e-7f);
        TEST_CHECK(Difference(motors[i].phase_inductance_h,inductance[i])<1e-10f);
    }
    return 0;
}
