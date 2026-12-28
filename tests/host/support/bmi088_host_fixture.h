#ifndef MC02_BMI088_HOST_FIXTURE_H
#define MC02_BMI088_HOST_FIXTURE_H

#include "bmi088.h"
#include "bsp_spi.h" // 测试替身需要表示注入的 HAL 状态。
#include "bsp_pwm.h" // 旧温控测试使用板级配置替身。
#include "bsp_param.h"

typedef struct
{
    uint32_t synthetic_time_us;
    uint32_t unyielded_busy_wait_us;
    uint32_t max_unyielded_busy_wait_us;
    uint32_t os_delay_call_count;
    uint32_t ins_monitor_feed_count;
    uint32_t transfer_count;
    uint32_t spi_unregister_count; // 统计启动失败回退时释放的有效设备。
    uint32_t legacy_pid_calls; // 统计旧温控 PID 检查次数。
    uint32_t legacy_pwm_calls; // 统计旧 PWM 注册次数。
    uint32_t legacy_pwm_unregister_count; // 统计旧 PWM 失败回退次数。
    void *legacy_pwm_owner; // 验证后端为 PWM 传入传感器上下文。
    uint8_t legacy_pid_fail; // 非零时模拟 PID 参数校验失败。
    uint8_t legacy_pwm_allow; // 非零时模拟 PWM 注册成功。
    uint32_t failed_spi_transfer_count;
    uint32_t fail_transfer_number;
    uint32_t spi_write_transfer_count;
    uint32_t failed_spi_write_transfer_count;
    HAL_StatusTypeDef fail_status;
    uint8_t fail_next_transfer_after_param_init;
    HAL_StatusTypeDef param_init_failure_status;
    ParamImuCalibrationGroup_t committed_calibration_group;
    uint8_t calibration_group_committed;
    uint32_t legacy_calibration_parameter_access_count;
    ParamImuCalibMeta_t committed_calibration_meta;
    uint8_t calibration_meta_committed;
    uint32_t calibration_monitor_begin_count;
    uint32_t calibration_monitor_end_count;
    uint32_t startup_progress_count; // 统计有效样本报告次数。
    uint32_t startup_progress_last_sequence; // 核对每次标定内的连续编号。
    uint32_t startup_progress_sequence_errors; // 记录跳号或倒退。
    uint32_t startup_progress_fail_at; // 非零时在指定样本模拟启动监控拒绝。
    uint32_t calibration_heater_begin_count;
    uint32_t calibration_heater_end_count;
    uint8_t calibration_monitor_end_success;
    uint8_t calibration_heater_end_success;
    uint8_t calibration_monitor_allow;
    uint8_t scheduler_running;
    uint8_t accel_chip_id;
    uint8_t post_reset_dummy_reads;
    uint8_t post_reset_dummy_reads_remaining;
    uint32_t accel_soft_reset_count;
    uint32_t accel_chip_id_reads_after_reset;
} BMI088HostFixture_t;

extern BMI088HostFixture_t bmi088_host_fixture;

void BMI088HostReset(void);
/** @brief 设置模拟陀螺仪的三个有符号寄存器读数；后续传输持续返回这组计数。
 * @param[in] counts 依次为 X、Y、Z 轴原始计数，不能为 NULL。
 */
void BMI088HostSetGyroCounts(const int16_t counts[3]);
void BMI088HostSetKernelRunning(uint8_t running);
void BMI088HostSetAccelChipId(uint8_t chip_id);
void BMI088HostModelPostResetDummyRead(uint8_t enabled);
void BMI088HostFailTransferAfter(uint32_t transfer_offset, HAL_StatusTypeDef status);
void BMI088HostFailNextTransferAfterParamInit(HAL_StatusTypeDef status);
BMI088Instance *BMI088HostCreateAcquireInstance(void);
BMI088Instance *BMI088HostRegisterOnline(void);

#endif
