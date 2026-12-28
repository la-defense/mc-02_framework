/** @file ins_filter_test.c
 * @brief 生产INS使用真实EKF/DSP，检查三类结果对有效许可和状态帧的影响；替换采样与传输。
 */
#include "../../test_check.h"
#include "ins_task.h"
#include "ins_sensor_port.h"
#include "board_spi_stm32.h"
#include "board_gpio_stm32.h"
#include "attitude_filter.h"
#include "master_process.h"
#include "ins_hardware.h"
#include "imu_heater.h"
#include "vector3.h"
#include <math.h>
#include <string.h>
#ifdef INS_TEST_HEATER_DEGRADED
#include "vehicle_selection.h"
static unsigned heater_init_calls, heater_update_calls;
uint8_t RobotBuildModuleStarted(RobotModule_t module)
{
    TEST_CHECK(module == ROBOT_MODULE_HEATER); // 本场景只查询辅助温控。
    return 0u; // 模拟温控启动失败，姿态链路仍可运行。
}
#endif
static uint32_t now,seq;
static int scenario,valid,mode,force_off,calib_valid=1;
static int fail_bmi_registration;
static uint8_t calibration_pending; // 模拟 INS 取走一次标定请求。
static unsigned bmi_registration_calls;
#ifdef INS_TEST_RESOURCE_WRAP
static int missing_resource;
SPI_HandleTypeDef *__real_BoardSpiResolve(PlatformSpiBus_t bus);
uint8_t __real_BoardGpioResolve(PlatformGpioPin_t id, BoardGpioBinding_t *output);
SPI_HandleTypeDef *__wrap_BoardSpiResolve(PlatformSpiBus_t bus)
{
    return missing_resource == 1 ? NULL : __real_BoardSpiResolve(bus); // 可模拟 SPI 未绑定。
}
uint8_t __wrap_BoardGpioResolve(PlatformGpioPin_t id, BoardGpioBinding_t *output)
{
    if ((missing_resource == 2 && id == PLATFORM_GPIO_IMU_GYRO_CS) ||
        (missing_resource == 3 && id == PLATFORM_GPIO_IMU_ACCEL_CS)) return 0u; // 可单独模拟两个片选缺失。
    return __real_BoardGpioResolve(id, output);
}
#endif
static float frame[4];
static float gyro_input[3]; // 测试时分别指定 X、Y、Z 的角速度，单位 rad/s。
static float tx_yaw_vel, tx_pitch_vel;
static VisionIMUSample_t vision_imu_sample;
static uint32_t imu_sample_updates;
static float period_s=.001f;
#ifdef INS_TEST_INIT_WRAP
static int fail_init;
KFStatus_t __real_AttitudeFilterInit(AttitudeFilter_t *,const AttitudeFilterConfig_t *,const float *,void *,size_t);
KFStatus_t __wrap_AttitudeFilterInit(AttitudeFilter_t *filter,const AttitudeFilterConfig_t *config,
    const float *q,void *workspace,size_t bytes)
{ return fail_init ? KF_ERROR_WORKSPACE : __real_AttitudeFilterInit(filter,config,q,workspace,bytes); }
#endif
extern volatile uint32_t imu_filter_mode_diag;
extern volatile uint32_t imu_filter_age_ms_diag;
extern volatile int32_t imu_filter_cause_diag;
SPI_HandleTypeDef hspi1, hspi2;
GPIO_TypeDef test_gyro_port, test_accel_port;
volatile uint32_t dwt_cpu_freq_mhz = 480u;
volatile uint32_t bmi088_init_error,bmi088_init_retry_count;
float DWT_GetDeltaT(uint32_t *p){ *p=now;return period_s; }
uint32_t DWT_ProbeStart(void){ return 0; }
void DWT_ProbeDone(volatile DWT_Probe_t *p,uint32_t s){(void)p;(void)s;}
uint32_t HAL_GetTick(void){return now;}
BMI088Instance *BMI088Register(const BMI088_Init_Config_s *c)
{
    static BMI088Instance i;
    // 不同片选值可以识别陀螺和加速度计绑定被交换的情况。
    TEST_CHECK(c != NULL && c->work_mode == BMI088_BLOCK_PERIODIC_MODE);
    TEST_CHECK(c->cali_mode == BMI088_CALIBRATE_ONLINE_MODE);
    TEST_CHECK(c->spi_gyro_config.bus == PLATFORM_SPI_BUS_2 && c->spi_acc_config.bus == PLATFORM_SPI_BUS_2);
    TEST_CHECK(c->spi_gyro_config.chip_select == PLATFORM_GPIO_IMU_GYRO_CS);
    TEST_CHECK(c->spi_acc_config.chip_select == PLATFORM_GPIO_IMU_ACCEL_CS);
    bmi_registration_calls++;
    return fail_bmi_registration ? NULL : &i;
}
uint8_t BMI088Acquire(BMI088Instance *i,BMI088_Data_t *s){
    (void)i; *s=(BMI088_Data_t){.sequence=++seq,.timestamp_ms=now,.valid=1,.temperature=25};
    memcpy(s->gyro, gyro_input, sizeof(gyro_input));
    s->acc[2]=scenario==1?0:9.8f; if(scenario==2)s->gyro[0]=NAN;
    if(scenario==4)s->acc[0]=NAN;
    if(scenario==5){s->acc[0]=4;s->acc[2]=3;}
    if(scenario==6)s->acc[2]=-9.8f;
    if(scenario==7)
    {
        // 这里模拟驱动已扣过静态零偏的输出，后续发布不能再扣。
        s->gyro[0]=0.002f; s->gyro[1]=-0.003f; s->gyro[2]=2.0f;
    }
    if(scenario==3){s->valid=0;return 0;} return BMI088_ACQUIRE_OK;
}
uint8_t BMI088CalibService(void)
{
    uint8_t handled = calibration_pending;
    calibration_pending = 0u;
    return handled;
}
void RobotSafetySetImuValid(uint8_t v){valid=v;}
void RobotSafetySetCalibValid(uint8_t v){calib_valid=v;}
Robot_Status_e RobotSafetyGetState(void){return ROBOT_READY;}
uint8_t RobotSafetyIsReady(void){return valid;}
void VisionUpdateTx(uint8_t m,float w,float x,float y,float z,float a,float yaw_vel,float c,float pitch_vel,float e,uint8_t f){
    (void)a;(void)c;(void)e;(void)f; mode=m;frame[0]=w;frame[1]=x;frame[2]=y;frame[3]=z;
    tx_yaw_vel = yaw_vel;
    tx_pitch_vel = pitch_vel;
}
VisionIMUSampleUpdateStatus_t VisionUpdateIMUSample(const VisionIMUSample_t *sample){
    if(!sample)return VISION_IMU_SAMPLE_UPDATE_ERR_ARGUMENT;
    vision_imu_sample=*sample;imu_sample_updates++;
    return VISION_IMU_SAMPLE_UPDATE_OK;
}
void TaskMonitorDelayMs(int task,uint32_t ms){(void)task;now+=ms;}
void IMUHeaterForceOff(void){force_off=1;}
void IMUHeaterInit(void){
#ifdef INS_TEST_HEATER_DEGRADED
    ++heater_init_calls;
#endif
}
void IMUHeaterUpdate(const BMI088_Data_t *s,uint8_t off){
#ifdef INS_TEST_HEATER_DEGRADED
    ++heater_update_calls;
#endif
    force_off=off || !s || !s->valid;
}
static void tick(void){now+=(uint32_t)lroundf(period_s*1000);INS_Task();}
static void invalid(void){TEST_CHECK(!valid && mode==0);for(int i=0;i<4;i++)TEST_CHECK(frame[i]==0);}
int main(int argc,char **argv)
{
    float elapsed = -1.0f;
    TEST_CHECK(PlatformProbeElapsedSeconds(UINT32_MAX - 99u, 380u, &elapsed));
    TEST_CHECK(fabsf(elapsed - 0.000001f) < 0.00000001f); // 跨回绕后的 480 周期是 1 微秒。
    dwt_cpu_freq_mhz = 0u;
    TEST_CHECK(!PlatformProbeElapsedSeconds(0u, 1u, &elapsed) && elapsed > 0.0f);
    dwt_cpu_freq_mhz = 480u;
#ifdef INS_TEST_RESOURCE_WRAP
    if (argc > 1 && strncmp(argv[1], "--missing-", 10) == 0)
    {
        if (strcmp(argv[1], "--missing-spi") == 0) missing_resource = 1;
        else if (strcmp(argv[1], "--missing-gyro") == 0) missing_resource = 2;
        else {TEST_CHECK(strcmp(argv[1], "--missing-accel") == 0); missing_resource = 3;}
        TEST_CHECK(!INS_ConfigureSensor(PLATFORM_IMU_BOARD_1)); // 启动前必须发现资源缺失。
        TEST_CHECK(InsSensorRegister(PLATFORM_IMU_BOARD_1) == NULL && bmi_registration_calls == 0u);
        return 0;
    }
#endif
    TEST_CHECK(!INS_ConfigureSensor(PLATFORM_IMU_INVALID)); // 未绑定时不能选择或启动传感器。
    TEST_CHECK(BoardSpiResolve(PLATFORM_SPI_BUS_1) == &hspi1 && BoardSpiResolve(PLATFORM_SPI_BUS_2) == &hspi2);
    TEST_CHECK(BoardSpiResolve(PLATFORM_SPI_INVALID) == NULL);
    BoardGpioBinding_t binding = {&test_gyro_port, CS2_GYRO_Pin};
    TEST_CHECK(!BoardGpioResolve(PLATFORM_GPIO_INVALID, &binding));
    TEST_CHECK(binding.port == &test_gyro_port && binding.pin == CS2_GYRO_Pin); // 无效查询不覆盖旧结果。
    TEST_CHECK(!BoardGpioResolve(PLATFORM_GPIO_IMU_GYRO_CS, NULL));
    TEST_CHECK(InsSensorRegister(PLATFORM_IMU_INVALID) == NULL && bmi_registration_calls == 0u);
    if (argc > 1 && strcmp(argv[1], "--unconfigured") == 0)
    {
        TEST_CHECK(INS_Init() == NULL && !valid && !calib_valid && force_off); // 缺少配置时保持失能。
        TEST_CHECK(bmi_registration_calls == 0u); // 不得尝试初始化未选择的 SPI 设备。
        return 0;
    }
    TEST_CHECK(INS_ConfigureSensor(PLATFORM_IMU_BOARD_1)); // 所有场景均使用显式板载选择。
#ifdef INS_TEST_HEATER_DEGRADED
    TEST_CHECK(INS_Init() != NULL); // 辅助温控失败不阻止姿态初始化。
    for (unsigned index = 0u; index < 4u; ++index) tick(); // 正常样本走周期处理。
    TEST_CHECK(valid && heater_init_calls == 0u && heater_update_calls == 0u);
    scenario = 3; // 样本失败也不能重新调用已降级的温控更新。
    tick();
    TEST_CHECK(!valid && heater_update_calls == 0u);
    return 0;
#endif
    TEST_CHECK(!INS_ConfigureSensor(PLATFORM_IMU_INVALID)); // 无效选择不能覆盖已确认的编号。
    if(argc>1 && strcmp(argv[1],"--bmi-registration-failure")==0)
    {
        fail_bmi_registration=1;
        TEST_CHECK(INS_Init()==NULL && !valid && !calib_valid && force_off);
        TEST_CHECK(INS_Init()==NULL && bmi_registration_calls==1u);
        return 0;
    }
    if (argc > 1 && strcmp(argv[1], "--recalibrate") == 0)
    {
        TEST_CHECK(INS_Init() != NULL);
        INS_Control_Snapshot_s sample = {0};
        scenario = 7;
        for (unsigned i = 0; i < 5000u; ++i) tick(); // 先越过一圈，重标定不能丢掉圈数。
        TEST_CHECK(INSGetControlSnapshot(&sample));
        TEST_CHECK(sample.gyro_rad_s[X] == 0.002f && sample.gyro_rad_s[Y] == -0.003f);
        TEST_CHECK(sample.gyro_rad_s[Z] == 2.0f && sample.attitude.Gyro[Z] == 2.0f);
        const float previous_yaw = sample.yaw_total_rad;
        TEST_CHECK(previous_yaw > 6.28f);
        calibration_pending = 1u;
        tick();
        TEST_CHECK(!valid && !INSGetControlSnapshot(&sample));
        TEST_CHECK(imu_filter_mode_diag == KF_INVALID && imu_filter_cause_diag == KF_NO_MEASUREMENT);
        scenario = 1; // 没有可用重力方向，不能凭标定前的校正继续发布预测。
        tick();
        TEST_CHECK(!valid && !INSGetControlSnapshot(&sample));
        scenario = 0;
        tick();
        TEST_CHECK(valid && INSGetControlSnapshot(&sample));
        TEST_CHECK(fabsf(sample.yaw_total_rad - previous_yaw) < 0.01f);
        for (unsigned axis = 0; axis < 3; ++axis)
            TEST_CHECK(sample.gyro_rad_s[axis] == 0.0f && sample.attitude.Gyro[axis] == 0.0f);
        return 0;
    }
    if(argc>1 && strncmp(argv[1],"--initial-",10)==0)
    {
        const char *kind=argv[1]+10;
        if(strcmp(kind,"tilt")==0)scenario=5;
        else if(strcmp(kind,"inverted")==0)scenario=6;
        else if(strcmp(kind,"zero")==0)scenario=1;
        else {TEST_CHECK(strcmp(kind,"short")==0);scenario=3;}
        TEST_CHECK(INS_Init()!=NULL);
        // 各轴角输入仍须完成完整采样；姿态数值由公共后端接口单测固定向量覆盖。
        TEST_CHECK(seq==(scenario==3?200u:100u));
        return 0;
    }
    // 非有限初始加速度必须由真实向量入口拒绝，并保持初始化失败。
    if(argc>1 && strcmp(argv[1],"--math-failure")==0)
    {
        scenario=4;
        TEST_CHECK(INS_Init()==NULL && !valid && !calib_valid && force_off);
        TEST_CHECK(INS_Init()==NULL);
        return 0;
    }
#ifdef INS_TEST_INIT_WRAP
    if(argc>1){fail_init=1;TEST_CHECK(INS_Init()==NULL && !valid && force_off);return 0;}
#else
    (void)argc;
#endif
    TEST_CHECK(INS_Init()!=NULL);
    TEST_CHECK(!INS_ConfigureSensor(PLATFORM_IMU_BOARD_1)); // 初始化后不能改变传感器。
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION)
    // 实际 EKF 输出的四元数必须与本拍的标量角、陀螺和时刻一致。不能再由 INS 写第二份 SP 发送缓存。
    INS_Control_Snapshot_s sp = {0};
    mode = 99; // 如果误调 VisionUpdateTx，替身会把这个值覆盖成 0 或 1。
    for (unsigned n = 1u; n <= 100u; ++n)
    {
        gyro_input[X] = -0.0025f * (float)n;
        gyro_input[Y] = 0.5f;
        gyro_input[Z] = 0.75f;
        tick();
        TEST_CHECK(valid && INSGetControlSnapshot(&sp) && sp.timestamp_ms == now && sp.sequence == seq);
        TEST_CHECK(sp.gyro_rad_s[X] == gyro_input[X] && sp.gyro_rad_s[Y] == 0.5f && sp.gyro_rad_s[Z] == 0.75f);
        const float w = sp.q[0], x = sp.q[1], y = sp.q[2], z = sp.q[3];
        TEST_CHECK(fabsf(w*w + x*x + y*y + z*z - 1.0f) < 0.02f);
        TEST_CHECK(fabsf(sp.yaw_rad - atan2f(2*(w*z+x*y), 2*(w*w+x*x)-1)) < 1e-5f);
        TEST_CHECK(fabsf(sp.pitch_rad - atan2f(2*(w*x+y*z), 2*(w*w+z*z)-1)) < 1e-5f);
        TEST_CHECK(mode == 99);
    }
    scenario = 3; // 采样失败后不能让发送任务继续拿到可用的旧姿态。
    tick();
    TEST_CHECK(!valid && !INSGetControlSnapshot(&sp) && mode == 99);
    return 0;
#endif
    tick();TEST_CHECK(valid && mode==1);
    TEST_CHECK(imu_sample_updates==1u && vision_imu_sample.valid==1u &&
        vision_imu_sample.sample_sequence==seq && vision_imu_sample.sample_time_ms==now &&
        vision_imu_sample.acceleration_m_s2[2]==9.8f);
    INS_Control_Snapshot_s control_snapshot = {0};
    TEST_CHECK(INSGetControlSnapshot(&control_snapshot) == 1u);
    TEST_CHECK(control_snapshot.valid == 1u && control_snapshot.sequence == seq &&
               control_snapshot.timestamp_ms == now);
    TEST_CHECK(isfinite(control_snapshot.yaw_rad) && isfinite(control_snapshot.yaw_total_rad) &&
               isfinite(control_snapshot.pitch_rad));
    TEST_CHECK(control_snapshot.attitude.Accel[Z] == vision_imu_sample.acceleration_m_s2[2]); // 完整姿态保留同一份有效样本的加速度。
    for (unsigned axis = 0u; axis < 3u; ++axis)
        TEST_CHECK(isfinite(control_snapshot.gyro_rad_s[axis]) &&
                   control_snapshot.gyro_rad_s[axis] == control_snapshot.attitude.Gyro[axis]); // 电机和应用读取同一份角速度。
    scenario=1;
    for(unsigned i=1;i<=20;i++){tick();TEST_CHECK(valid && imu_filter_mode_diag==KF_PREDICTION);}
    tick();invalid();TEST_CHECK(force_off);
    TEST_CHECK(INSGetControlSnapshot(&control_snapshot) == 0u && control_snapshot.valid == 0u);
    scenario=0;tick();TEST_CHECK(valid && mode==1 && imu_filter_mode_diag==KF_CORRECTED);
    scenario=3;tick();invalid();
    TEST_CHECK(vision_imu_sample.valid==0u && vision_imu_sample.sample_sequence==0u &&
        vision_imu_sample.sample_time_ms==0u && vision_imu_sample.acceleration_m_s2[0]==0.0f &&
        vision_imu_sample.acceleration_m_s2[1]==0.0f && vision_imu_sample.acceleration_m_s2[2]==0.0f);
    scenario=0;tick();TEST_CHECK(valid && vision_imu_sample.valid==1u);
    // 调度或原始采样延迟超过20ms时，正常预测加新鲜校正仍应恢复，不能附加dt故障。
    period_s=.025f;tick();TEST_CHECK(valid && imu_filter_mode_diag==KF_CORRECTED);
    scenario=1;tick();invalid();
    period_s=.001f;scenario=0;tick();TEST_CHECK(valid);
    scenario=3;period_s=.025f;tick();invalid();
    scenario=0;period_s=.001f;tick();TEST_CHECK(valid);
    scenario=2;tick();invalid();TEST_CHECK(imu_filter_cause_diag==KF_ERROR_NUMERIC);
    TEST_CHECK(vision_imu_sample.valid==1u && vision_imu_sample.acceleration_m_s2[2]==9.8f);
    scenario=0;tick();TEST_CHECK(valid && imu_filter_mode_diag==KF_CORRECTED);
    TEST_CHECK(INS_Init()!=NULL);tick();TEST_CHECK(valid); // 重复INS_Init不能偷偷重建姿态参考。

    // 三轴故意给不同的值。上行使用 IMU 方向，不乘电机方向，也不换算成度。
    gyro_input[X] = -0.25f;
    gyro_input[Y] = 0.50f;
    gyro_input[Z] = 0.75f;
    tick();
    TEST_CHECK(valid && mode == 1 && INSGetControlSnapshot(&control_snapshot));
    TEST_CHECK(tx_pitch_vel == -0.25f && tx_pitch_vel == control_snapshot.gyro_rad_s[X]);
    TEST_CHECK(tx_yaw_vel == 0.75f && tx_yaw_vel == control_snapshot.gyro_rad_s[Z]);
    gyro_input[X] = 0.125f; // 只改变 X，检查下一拍的俯仰速度随之更新。
    tick();
    TEST_CHECK(valid && mode == 1 && tx_pitch_vel == 0.125f && tx_yaw_vel == 0.75f);
    scenario = 3; // 采样失败时，不能把上一次的速度继续发给主机。
    tick();
    invalid();
    TEST_CHECK(tx_pitch_vel == 0.0f && tx_yaw_vel == 0.0f);
    return 0;
}
