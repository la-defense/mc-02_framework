#ifndef __BMI088_H__ // 防止重复包含
#define __BMI088_H__

/**
* @file bmi088.h
* @brief 声明 BMI088 传感器、采样和标定接口。
* 当前 BMI088Register 只接受周期读取模式；注册成功后再读取数据。
* 样本中的角速度单位为 rad/s，加速度为 m/s²，温度为 °C。
 */

#include "bmi088_data.h"
#include "controller.h"
#include "stdint.h"
#include "bmi088_calibration.h"
#include "../../../platform/api/platform_spi_blocking.h"

#define BMI088_INIT_MAX_RETRY 5u // 初始化重试上限, 传感器异常时避免开机死循环

/* Last BMI088 startup result; readable through SWD when the sensor is unavailable. */
extern volatile uint32_t bmi088_init_error;
extern volatile uint32_t bmi088_init_retry_count;
extern volatile uint32_t bmi088_init_stage;
extern volatile uint32_t bmi088_init_failure_stage;
extern volatile uint32_t bmi088_init_acc_status;
extern volatile uint32_t bmi088_init_gyro_status;
extern volatile uint32_t bmi088_init_acc_chip_id;
extern volatile uint32_t bmi088_init_gyro_chip_id;

typedef enum
{
    BMI088_INIT_STAGE_IDLE = 0u,
    BMI088_INIT_STAGE_ACCEL_INTERFACE_PROBE,
    BMI088_INIT_STAGE_ACCEL_SOFT_RESET,
    BMI088_INIT_STAGE_ACCEL_DUMMY_READ,
    BMI088_INIT_STAGE_ACCEL_ID_CHECK,
    BMI088_INIT_STAGE_ACCEL_CONFIG,
    BMI088_INIT_STAGE_GYRO_SOFT_RESET,
    BMI088_INIT_STAGE_GYRO_ID_CHECK,
    BMI088_INIT_STAGE_GYRO_CONFIG,
    BMI088_INIT_STAGE_READY
} BMI088_Init_Stage_e;

/** @brief 传感器数据的读取方式；当前注册接口只接受周期读取模式。 */
typedef enum
{
    BMI088_BLOCK_PERIODIC_MODE = 0, // 阻塞模式,周期性读取
    BMI088_BLOCK_TRIGGER_MODE,      // 阻塞模式,触发读取(中断)
} BMI088_Work_Mode_e;

/** @brief 启动时在线标定，或使用编译时设置的预设参数。 */
typedef enum
{
    BMI088_CALIBRATE_ONLINE_MODE = 0, // 初始化时进行标定
    BMI088_LOAD_PRE_CALI_MODE,        // 使用预设标定参数,
} BMI088_Calibrate_Mode_e;

/** @brief 说明本次采样为何成功或失败；成功后才会写入完整样本。 */
typedef enum
{
    BMI088_ACQUIRE_NO_DATA = 0, // 本轮没有完整新样本
    BMI088_ACQUIRE_OK = 1,      // 加速度、角速度和温度均已读取
    BMI088_ACQUIRE_SPI_ERROR,   // SPI 读取失败
    BMI088_ACQUIRE_SPI_BUSY,    // SPI 当前由其他操作使用
    BMI088_ACQUIRE_SPI_TIMEOUT, // 等待 SPI 超时
    BMI088_ACQUIRE_INVALID_DATA // 读数不是有效数字，例如 NaN 或 Inf
} BMI088_AcquireStatus_e;

/** @brief 保存 BMI088 的接口、样本、标定结果和温控状态。 */
typedef struct
{
    // 传输模式和工作模式控制
    BMI088_Work_Mode_e work_mode;
    BMI088_Calibrate_Mode_e cali_mode;
    // SPI接口
    void *spi_gyro; // 不透明设备句柄，由平台同步 SPI 接口使用。
    void *spi_acc;  // 加速度计和陀螺仪分别保持各自的片选。
    // 温度控制
    PIDInstance heat_pid; // 恒温PID
    void *heat_pwm; // 仅旧温控路径使用的不透明 PWM 设备。
    // IMU数据
    float gyro[3];     // 寄存器换算值，单位 rad/s，不扣零偏；业务读取 BMI088Acquire 的输出。
    float acc[3];      // 加速度计 x/y/z 轴读数，单位 m/s²，包含重力
    float temperature; // 传感器温度，单位 °C
    // 标定数据
    float gyro_offset[3]; // 传感器各轴静止均值，单位 rad/s；标定完成且有效时才用于采样。
    float gNorm;          // 标定时测得的重力加速度大小，单位 m/s²
    float acc_coef;       // 加速度计原始数据转换系数
    // 传感器灵敏度,用于计算实际值(regNdef.h中定义)
    float BMI088_ACCEL_SEN;
    float BMI088_GYRO_SEN;
    uint32_t sample_sequence;          // 完整样本成功更新后递增
    uint32_t acc_sample_timestamp_ms;  // 最近一次加速度采样时间，单位 ms
    uint32_t gyro_sample_timestamp_ms; // 最近一次角速度采样时间，单位 ms
    BMI088_AcquireStatus_e last_acquire_status; // 最近一次采样结果
    // 用于计算两次采样的时间间隔
    uint32_t bias_dwt_cnt;
    // 数据更新标志位
    struct // 位域,节省空间提高可读性
    {
        uint8_t gyro : 1; // 1:有新数据,0:无新数据
        uint8_t acc : 1;
        uint8_t temp : 1;
        uint8_t gyro_overrun : 1; // 1:数据溢出,0:无溢出
        uint8_t acc_overrun : 1;
        uint8_t temp_overrun : 1;
        uint8_t imu_ready : 1; // 1:IMU数据准备好,0:IMU数据未准备好(gyro+acc)
        // 后续可添加其他标志位,不够用可以扩充16or32,太多可以删
    } update_flag;
} BMI088Instance;

/** @brief 注册 BMI088 时使用的接口和运行设置。 */
typedef struct
{
    BMI088_Work_Mode_e work_mode;
    BMI088_Calibrate_Mode_e cali_mode;
    PlatformSpiEndpoint_t spi_gyro_config; // 陀螺仪逻辑总线和片选。
    PlatformSpiEndpoint_t spi_acc_config; // 加速度计逻辑总线和片选。
    PID_Init_Config_s heat_pid_config; // 仅配置旧热控 PWM 时检查，启用时须给出有效 dt 范围。
    const void *legacy_pwm_config; // NULL 时由独立温控模块管理；非空由平台后端解释。
} BMI088_Init_Config_s;

/**
* @brief 注册并初始化 BMI088，成功后返回传感器实例。
* @param config SPI、读取方式、标定方式和可选旧温控配置；不能为 NULL。
* @return 成功时返回 BMI088 实例；配置为空、读取方式不支持或资源/传感器初始化失败时返回 NULL。
* @note 当前只支持 BMI088_BLOCK_PERIODIC_MODE。初始化最多重试 BMI088_INIT_MAX_RETRY 次。
* 非空 legacy_pwm_config 必须是所选平台后端接受的有效配置，注册期间保持有效。
 */
BMI088Instance *BMI088Register(const BMI088_Init_Config_s *config);

/**
* @brief 读取并换算一份完整的 BMI088 样本。
* @param bmi088 已成功注册的传感器实例。
* @param data_store 用来接收样本的可写对象；读取失败时保持原内容。
* @return BMI088_ACQUIRE_OK 表示成功；其他值说明没有数据、SPI 忙/超时/失败或数据无效。
* @note 角速度单位为 rad/s，当前实例标定有效时已扣除静态零偏，调用方不可重复扣除。
*       标定失效时返回未扣偏读数供诊断，采样成功不代表标定有效。加速度为 m/s²，温度为 °C。
 */
BMI088_AcquireStatus_e BMI088Acquire(BMI088Instance *bmi088, BMI088_Data_t *data_store);

/**
* @brief 使用静止时采集的数据计算陀螺仪零偏和重力大小。
* @param _bmi088 已注册并处于阻塞读取模式的传感器实例。
* @return 在线标定的样本数和稳定程度符合要求时返回1；超时、样本不足或数据变化过大时返回0。
* @note 启动时由驱动内部调用。生产程序没有运行中的人工请求入口；主机测试可单独验证底层服务。
*       选择预设模式时会载入预设值，本函数仍返回0，因为没有执行在线标定。
*       在线标定最多尝试3轮，每轮最多收集6000份有效样本；总用时超过12.01 s会放弃。
 */
uint8_t BMI088CalibrateIMU(BMI088Instance *_bmi088);

/**
* @brief 在 INS 任务中处理已受理的标定请求。
* @return 返回1表示本轮已处理请求，调用方应跳过姿态解算；返回0表示没有待处理请求。
* @note 必须由 INS 任务调用，避免标定读取和姿态采样同时使用 BMI088 的 SPI。
 */
uint8_t BMI088CalibService(void);

/** @brief 当前标定值可信时返回非0；返回0时安全状态不能进入 READY。 */
uint8_t BMI088CalibIsValid(void);

#endif // !__BMI088_H__
