/** @file bmi088_gyro_bias_test.c
 * @brief 用固定 SPI 读数检查生产驱动的静止、转动和重复标定，不连接设备。
 */
#include "../../support/bmi088_host_fixture.h"
#include "bmi088_regNdef.h"
#include "../../test_check.h"
#include <math.h>
#include <string.h>
#include <stdio.h>

static const int16_t first[3] = {3, -1, -2};
static const int16_t second[3] = {-2, 4, 1};

#if defined(MC02_PROFILE_COMMISSIONING_GIMBAL) && MC02_PROFILE_COMMISSIONING_GIMBAL
/** @brief 诊断构建只需模拟 SPI 读数的微秒时间，不读取实际硬件。
 * @return 从当前测试开始累计的模拟微秒数。
 */
uint64_t PlatformTimeNowUs(void) { return bmi088_host_fixture.synthetic_time_us; }
#endif

/** @brief 每次重新读取寄存器；第二次输出不能在第一次的结果上再扣一遍。 */
static void check_rate(BMI088Instance *imu, const int16_t raw[3], const int16_t expected[3])
{
    BMI088HostSetGyroCounts(raw);
    BMI088_Data_t sample = {0};
    for (unsigned n = 0; n < 2; ++n)
    {
        TEST_CHECK(BMI088Acquire(imu, &sample) == BMI088_ACQUIRE_OK && sample.valid);
        if (n == 0u)
            fprintf(stderr, "z rad/s: register=%.9g offset=%.9g output=%.9g expected=%.9g\n",
                    (double)imu->gyro[2], (double)imu->gyro_offset[2], (double)sample.gyro[2],
                    (double)(expected[2] * BMI088_GYRO_2000_SEN));
        for (unsigned i = 0; i < 3; ++i)
        {
            // 缓存保留寄存器换算值，输出只剩真实转动。容差覆盖 6000 次浮点累加的舍入。
            TEST_CHECK(fabsf(imu->gyro[i] - raw[i] * BMI088_GYRO_2000_SEN) < 0.000002f);
#if defined(MC02_PROFILE_COMMISSIONING_GIMBAL) && MC02_PROFILE_COMMISSIONING_GIMBAL
            TEST_CHECK(sample.raw_gyro[i] == imu->gyro[i]); // 原始诊断列不能混入补偿值。
#endif
            TEST_CHECK(fabsf(sample.gyro[i] - expected[i] * BMI088_GYRO_2000_SEN) < 0.000002f);
        }
    }
}

// 触发模式保留换算后的原始缓存；只有凑齐一份新读数才允许再用一次。
static void check_trigger(BMI088Instance *imu)
{
    float original[3];
    memcpy(original, imu->gyro, sizeof(original)); // 上一份周期采样含真实转动。
    const uint32_t now = bmi088_host_fixture.synthetic_time_us / 1000u;
    imu->work_mode = BMI088_BLOCK_TRIGGER_MODE;
    BMI088_Data_t sample = {0};
    for (unsigned n = 0; n < 2u; ++n)
    {
        imu->update_flag.acc = imu->update_flag.gyro = imu->update_flag.imu_ready = 1u;
        imu->acc_sample_timestamp_ms = now;
        imu->gyro_sample_timestamp_ms = now;
        TEST_CHECK(BMI088Acquire(imu, &sample) == BMI088_ACQUIRE_OK);
        for (unsigned i = 0; i < 3u; ++i)
        {
            TEST_CHECK(sample.gyro[i] == original[i] - imu->gyro_offset[i]);
            TEST_CHECK(imu->gyro[i] == original[i]); // 再触发时不能在补偿后读数上继续扣。
        }
        const uint32_t seq = sample.sequence;
        TEST_CHECK(BMI088Acquire(imu, &sample) == BMI088_ACQUIRE_NO_DATA);
        TEST_CHECK(sample.sequence == seq && imu->sample_sequence == seq);
    }
    // 只有加速度新鲜也不能发布新的角速度。
    imu->update_flag.acc = imu->update_flag.gyro = imu->update_flag.imu_ready = 1u;
    imu->gyro_sample_timestamp_ms = now - BMI088_SAMPLE_MAX_AGE_MS - 1u;
    TEST_CHECK(BMI088Acquire(imu, &sample) == BMI088_ACQUIRE_NO_DATA);
    TEST_CHECK(imu->sample_sequence == sample.sequence && !imu->update_flag.imu_ready);
    imu->work_mode = BMI088_BLOCK_PERIODIC_MODE;
}

/** @brief 每个场景在独立进程启动，参数替身只提供已通过整组校验的记录或无记录。 */
int main(int argc, char **argv)
{
    TEST_CHECK(argc == 2);
    const int reload = strcmp(argv[1], "auto") != 0;
    const int invalid = strcmp(argv[1], "invalid") == 0;
    BMI088HostReset();
    BMI088HostSetKernelRunning(1u);
    BMI088HostSetGyroCounts(first);
    if (reload)
    {
        ParamImuCalibrationGroup_t *saved = &bmi088_host_fixture.committed_calibration_group;
        saved->g_norm_m_s2 = 9.805f;
        for (unsigned i = 0; i < 3; ++i)
            saved->gyro_offset_rad_s[i] = first[i] * BMI088_GYRO_2000_SEN; // 存储单位是 rad/s。
        bmi088_host_fixture.calibration_group_committed = 1u;
    }
    BMI088Instance *imu = BMI088HostRegisterOnline();
    TEST_CHECK(imu != NULL && BMI088CalibIsValid());
    TEST_CHECK(bmi088_calib_source == (reload ? BMI088_CALIB_SRC_FLASH : BMI088_CALIB_SRC_FIRST_AUTO));
    TEST_CHECK(bmi088_host_fixture.startup_progress_count == (reload ? 0u : 6000u));
    if (invalid)
    {
        // 监控拒绝进入标定，实例中还留着旧值。失效后不得继续扣它或解除失效标志。
        bmi088_host_fixture.calibration_monitor_allow = 0u;
        TEST_CHECK(BMI088CalibRequest() && BMI088CalibService());
        TEST_CHECK(!BMI088CalibIsValid() && BMI088CalibGetState() == BMI088_RECALIB_FAIL);
        check_rate(imu, first, first);
        TEST_CHECK(!BMI088CalibIsValid());
        return 0;
    }

    const int16_t still[3] = {0, 0, 0};
    check_rate(imu, first, still);
    const int16_t rotating[3] = {13, -21, 5};
    const int16_t motion[3] = {10, -20, 7};
    check_rate(imu, rotating, motion);
    check_trigger(imu);

    // 同样的寄存器输入不代表共用同一台 IMU 的标定记录。
    BMI088Instance other = *imu;
    check_rate(&other, rotating, rotating);

    // 改变静止输入后重标定，保存的是新偏置本身，不能写成新旧偏置的差。
    BMI088HostSetGyroCounts(second);
    TEST_CHECK(BMI088CalibRequest() && BMI088CalibService());
    TEST_CHECK(BMI088CalibIsValid() && bmi088_calib_source == BMI088_CALIB_SRC_MANUAL);
    TEST_CHECK(bmi088_host_fixture.calibration_group_committed);
    for (unsigned i = 0; i < 3; ++i)
        TEST_CHECK(fabsf(bmi088_host_fixture.committed_calibration_group.gyro_offset_rad_s[i] -
                         second[i] * BMI088_GYRO_2000_SEN) < 0.000002f);
    check_rate(imu, second, still);

    // 已有可用结果后，坏偏置也不能发布半份数据或推进样本序号。
    BMI088_Data_t sample = {0};
    TEST_CHECK(BMI088Acquire(imu, &sample) == BMI088_ACQUIRE_OK);
    BMI088_Data_t before;
    memcpy(&before, &sample, sizeof(sample)); // 连同填充字节检查失败时是否保留原输出。
    imu->gyro_offset[1] = NAN;
    TEST_CHECK(BMI088Acquire(imu, &sample) == BMI088_ACQUIRE_INVALID_DATA);
    TEST_CHECK(imu->sample_sequence == before.sequence && memcmp(&before, &sample, sizeof(sample)) == 0);
    imu->gyro_offset[1] = PARAM_IMU_GYRO_OFFSET_LIMIT_RAD_S + 0.01f;
    TEST_CHECK(BMI088Acquire(imu, &sample) == BMI088_ACQUIRE_INVALID_DATA);
    TEST_CHECK(imu->sample_sequence == before.sequence && memcmp(&before, &sample, sizeof(sample)) == 0);
    return 0;
}
