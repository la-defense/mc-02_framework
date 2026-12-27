#include "../../support/bmi088_host_fixture.h"
#include "bmi088_regNdef.h"
#include "main.h" // 测试替身声明用于比较的毫秒时钟。
#include "../../../../framework/platform/api/platform_spi_blocking.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void fail(const char *message)
{
    fprintf(stderr, "%s\n", message);
    exit(EXIT_FAILURE);
}

static void expect_failed_sample(BMI088Instance *instance,
                                 BMI088_Data_t *sample,
                                 uint32_t transfer_offset,
                                 HAL_StatusTypeDef spi_status,
                                 BMI088_AcquireStatus_e expected_status)
{
    BMI088_Data_t previous_sample = *sample;
    float previous_acc[3];
    float previous_gyro[3];
    memcpy(previous_acc, instance->acc, sizeof(previous_acc));
    memcpy(previous_gyro, instance->gyro, sizeof(previous_gyro));
    float previous_temperature = instance->temperature;
    BMI088HostFailTransferAfter(transfer_offset, spi_status);

    BMI088_AcquireStatus_e actual_status = BMI088Acquire(instance, sample);
    if (actual_status != expected_status)
        fail("BMI088Acquire must return the SPI failure class");

    if (memcmp(sample, &previous_sample, sizeof(previous_sample)) != 0)
        fail("failed or partial BMI088 transfers must not publish a mixed sample");
    if (instance->sample_sequence != previous_sample.sequence)
        fail("failed BMI088 transfers must not advance the published sample sequence");
    if (memcmp(instance->acc, previous_acc, sizeof(previous_acc)) != 0 ||
        memcmp(instance->gyro, previous_gyro, sizeof(previous_gyro)) != 0 ||
        instance->temperature != previous_temperature)
        fail("failed BMI088 transfers must not update the instance's last complete sample");
    if (instance->last_acquire_status != expected_status)
        fail("BMI088 instance diagnostics must preserve the mapped acquire error class");
}

static void expect_non_finite_sample_rejected(BMI088Instance *instance, BMI088_Data_t *sample)
{
    BMI088_Data_t previous_sample = *sample;
    float previous_acc[3];
    float previous_gyro[3];
    memcpy(previous_acc, instance->acc, sizeof(previous_acc));
    memcpy(previous_gyro, instance->gyro, sizeof(previous_gyro));
    float previous_temperature = instance->temperature;
    uint32_t previous_sequence = instance->sample_sequence;

    if (BMI088Acquire(instance, sample) != BMI088_ACQUIRE_INVALID_DATA)
        fail("BMI088 must classify non-finite converted sensor data as invalid");
    if (instance->last_acquire_status != BMI088_ACQUIRE_INVALID_DATA)
        fail("BMI088 diagnostics must retain the invalid-sample status");
    if (memcmp(sample, &previous_sample, sizeof(previous_sample)) != 0)
        fail("non-finite BMI088 data must not replace the last published snapshot");
    if (instance->sample_sequence != previous_sequence)
        fail("non-finite BMI088 data must not advance the sample sequence");
    if (memcmp(instance->acc, previous_acc, sizeof(previous_acc)) != 0 ||
        memcmp(instance->gyro, previous_gyro, sizeof(previous_gyro)) != 0 ||
        instance->temperature != previous_temperature)
        fail("non-finite BMI088 data must not replace the last complete instance sample");
}

int main(void)
{
    BMI088HostReset();
    BMI088_Init_Config_s trigger_config = {0};
    trigger_config.work_mode = BMI088_BLOCK_TRIGGER_MODE;
    if (BMI088Register(&trigger_config) != NULL)
        fail("unsupported asynchronous mode must fail closed instead of publishing transient DMA buffers");

    PWM_Init_Config_s legacy_pwm = {0}; // 板级替身保存旧 PWM 配置。
    BMI088_Init_Config_s legacy_config = {0};
    legacy_config.spi_acc_config = (PlatformSpiEndpoint_t){PLATFORM_SPI_BUS_2, PLATFORM_GPIO_IMU_ACCEL_CS};
    legacy_config.spi_gyro_config = (PlatformSpiEndpoint_t){PLATFORM_SPI_BUS_2, PLATFORM_GPIO_IMU_GYRO_CS};
    legacy_config.legacy_pwm_config = &legacy_pwm;
    bmi088_host_fixture.legacy_pid_fail = 1u; // PID 失败应发生在申请 SPI 资源之前。
    if (BMI088Register(&legacy_config) != NULL || bmi088_host_fixture.legacy_pid_calls != 1u ||
        bmi088_host_fixture.legacy_pwm_calls != 0u || bmi088_host_fixture.spi_unregister_count != 0u)
        fail("invalid legacy heater PID must fail before registering peripherals");
    BMI088HostReset();
    if (BMI088Register(&legacy_config) != NULL || bmi088_host_fixture.legacy_pid_calls != 1u ||
        bmi088_host_fixture.legacy_pwm_calls != 1u || bmi088_host_fixture.spi_unregister_count != 2u ||
        bmi088_host_fixture.transfer_count != 0u)
        fail("legacy PWM registration failure must release both SPI devices before transfers");
    BMI088HostReset();
    bmi088_host_fixture.legacy_pwm_allow = 1u; // 成功注册 PWM 后模拟传感器初始化失败。
    BMI088HostSetAccelChipId(0u);
    if (BMI088Register(&legacy_config) != NULL || bmi088_host_fixture.legacy_pwm_calls != 1u ||
        bmi088_host_fixture.legacy_pwm_owner == NULL || legacy_pwm.id != NULL ||
        bmi088_host_fixture.legacy_pwm_unregister_count != 1u || bmi088_host_fixture.spi_unregister_count != 2u)
        fail("sensor failure must release legacy PWM and leave the caller configuration unchanged");
    BMI088HostReset();

    BMI088_Init_Config_s partial_config = {0};
    partial_config.spi_acc_config = (PlatformSpiEndpoint_t){PLATFORM_SPI_BUS_2, PLATFORM_GPIO_IMU_ACCEL_CS};
    partial_config.spi_gyro_config = (PlatformSpiEndpoint_t){PLATFORM_SPI_BUS_2, PLATFORM_GPIO_INVALID};
    if (BMI088Register(&partial_config) != NULL || bmi088_host_fixture.spi_unregister_count != 1u ||
        bmi088_host_fixture.transfer_count != 0u)
        fail("failed gyro registration must release the accelerometer before sensor transfers");
    BMI088HostReset(); // 后续采样测试独立使用干净的设备替身。

    BMI088Instance *instance = BMI088HostCreateAcquireInstance();

    BMI088_Data_t sample = {0};
    if (BMI088Acquire(instance, &sample) != BMI088_ACQUIRE_OK)
        fail("a complete accelerometer, gyroscope, and temperature read must succeed");
    if (!sample.valid || sample.sequence != 1u || sample.timestamp_ms != HAL_GetTick())
        fail("a complete BMI088 read must publish validity, sequence, and acquisition time");

    BMI088_Data_t before_mode_failure = sample; // 用已发布样本检查拒绝异步设备时的结果。
    uint32_t before_transfers = bmi088_host_fixture.transfer_count;
    SPIInstance *fake_acc = instance->spi_acc; // 测试替身在板级边界检查设备模式。
    fake_acc->spi_work_mode = SPI_DMA_MODE; // 栈缓冲不能用于 DMA。
    if (BMI088Acquire(instance, &sample) != BMI088_ACQUIRE_SPI_ERROR ||
        memcmp(&sample, &before_mode_failure, sizeof(sample)) != 0 ||
        bmi088_host_fixture.transfer_count != before_transfers)
        fail("blocking transfer must reject DMA without publishing or submitting");
    fake_acc->spi_work_mode = SPI_BLOCK_MODE; // 恢复后续测试所需的同步模式。

    uint8_t tx = 0u, rx = 0u;
    if (PlatformSpiTransferBlocking(NULL, &rx, &tx, 1u) != PLATFORM_SPI_ERROR ||
        PlatformSpiTransferBlocking(instance->spi_acc, NULL, &tx, 1u) != PLATFORM_SPI_ERROR ||
        PlatformSpiTransferBlocking(instance->spi_acc, &rx, &tx, 0u) != PLATFORM_SPI_ERROR)
        fail("blocking platform transfer must reject invalid arguments");

    instance->acc_coef = NAN;
    expect_non_finite_sample_rejected(instance, &sample);
    instance->acc_coef = BMI088_ACCEL_6G_SEN;

    instance->BMI088_GYRO_SEN = INFINITY;
    expect_non_finite_sample_rejected(instance, &sample);
    instance->BMI088_GYRO_SEN = BMI088_GYRO_2000_SEN;

    instance->work_mode = BMI088_BLOCK_TRIGGER_MODE;
    instance->acc[0] = NAN;
    instance->acc_sample_timestamp_ms = HAL_GetTick();
    instance->gyro_sample_timestamp_ms = HAL_GetTick();
    instance->update_flag.acc = 1u;
    instance->update_flag.gyro = 1u;
    instance->update_flag.imu_ready = 1u;
    expect_non_finite_sample_rejected(instance, &sample);
    instance->work_mode = BMI088_BLOCK_PERIODIC_MODE;

    const HAL_StatusTypeDef spi_status[] = {HAL_ERROR, HAL_BUSY, HAL_TIMEOUT};
    const BMI088_AcquireStatus_e acquire_status[] = {
        BMI088_ACQUIRE_SPI_ERROR,
        BMI088_ACQUIRE_SPI_BUSY,
        BMI088_ACQUIRE_SPI_TIMEOUT,
    };
    for (uint32_t transfer = 1u; transfer <= 3u; ++transfer)
        for (uint32_t status = 0u; status < 3u; ++status)
            expect_failed_sample(instance, &sample, transfer,
                                 spi_status[status], acquire_status[status]);

    BMI088_Data_t wrap_sample = {
        .sequence = 8u,
        .timestamp_ms = UINT32_MAX - 2u,
        .valid = 1u,
    };
    if (!BMI088SampleIsFresh(&wrap_sample, 1u))
        fail("sample-age comparison must tolerate HAL tick wraparound");
    if (BMI088SampleIsFresh(&wrap_sample, 4u))
        fail("samples older than the 5ms IMU freshness limit must be rejected");
    wrap_sample.valid = 0u;
    if (BMI088SampleIsFresh(&wrap_sample, 1u))
        fail("invalid samples must never pass the shared freshness check");

    return EXIT_SUCCESS;
}
