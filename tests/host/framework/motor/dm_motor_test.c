/**
 * @file dm_motor_test.c
 * @brief 用生产 DM、CAN 与 Daemon 验证注册回退、任务命令和力矩报文。
 * @note HAL、RTOS 和时间由主机替身提供；不连接或驱动真实电机。
 */
#include "dmmotor.h"
#include "bsp_can.h"
#include "bsp_dwt.h"
#include "cmsis_os.h"
#include "../../test_check.h"
#if defined(DM_TEST_HIP_READBACK)
#include "hip_dm_config.h"
#endif
#if defined(DM_TEST_GIMBAL_DISPATCH)
#include "../../../../framework/platform/api/platform_dispatch.h"
#endif
#include <float.h>
#include <math.h>
#include <setjmp.h>
#include <stdlib.h>
#include <string.h>

volatile uint32_t test_ipsr;
#if defined(DM_TEST_THREADS)
#include <pthread.h>
#include <sched.h>
#endif

static FDCAN_GlobalTypeDef fdcan_registers[DEVICE_CAN_CNT];
FDCAN_HandleTypeDef hfdcan1 = {.Init = {.StdFiltersNbr = 14u}, .Instance = &fdcan_registers[0]};
FDCAN_HandleTypeDef hfdcan2 = {.Init = {.StdFiltersNbr = 14u}, .Instance = &fdcan_registers[1]};
FDCAN_HandleTypeDef hfdcan3 = {.Init = {.StdFiltersNbr = 14u}, .Instance = &fdcan_registers[2]};
volatile uint32_t dwt_cpu_freq_mhz = 480u;
volatile uint32_t test_dwt_cycles = 0u;

typedef struct
{
    const osThreadDef_t *definition;
    void *argument;
    uint8_t terminated;
} TestThread;

static TestThread threads[DM_MOTOR_CNT];
static unsigned thread_create_calls;
static unsigned fail_thread_create_call;
static unsigned fail_thread_terminate_call;
static unsigned thread_terminate_calls;
static unsigned task_iterations;
static uint32_t tick_ms;
static uint8_t fail_filter_once;
static uint8_t fail_tx_once;
static uint8_t busy_tx;
static uint8_t pending_dm_feedback;
static uint8_t dm_feedback_state;
static FDCAN_HandleTypeDef *dm_feedback_handle;
static uint32_t dm_feedback_id;
static uint8_t use_custom_feedback;
static uint8_t custom_feedback[8]; // 逐实例量程测试的固定原始反馈，仍经过生产CAN派发。
static uint8_t hold_tx_completion;
static unsigned tx_calls;
static unsigned tx_accepts;
static DMMotorInstance *stop_during_tx;
static uint32_t sent_id[128];
static uint8_t sent_frame[128][8];
static uint32_t tx_latest_buffer[DEVICE_CAN_CNT];
static uint8_t tx_next_buffer_index[DEVICE_CAN_CNT];
static jmp_buf task_exit;
#if defined(DM_TEST_THREADS)
static pthread_mutex_t critical_mutex = PTHREAD_MUTEX_INITIALIZER;
static _Thread_local unsigned critical_depth;
#else
static unsigned critical_depth;
#endif

#if defined(DM_TEST_ALLOC_WRAP)
static unsigned allocation_calls;
static unsigned free_calls;
static unsigned fail_allocation_call;
void *__real_malloc(size_t size);
void *__real_calloc(size_t count, size_t size);
void __real_free(void *pointer);
void *__wrap_malloc(size_t size)
{
    ++allocation_calls;
    if (allocation_calls == fail_allocation_call)
        return NULL;
    return __real_malloc(size);
}
void *__wrap_calloc(size_t count, size_t size)
{
    ++allocation_calls;
    if (allocation_calls == fail_allocation_call)
        return NULL;
    return __real_calloc(count, size);
}
void __wrap_free(void *pointer)
{
    if (pointer != NULL)
        ++free_calls;
    __real_free(pointer);
}
#endif

static uint8_t bus_index(const FDCAN_HandleTypeDef *handle)
{
    if (handle == &hfdcan1) return 0u;
    if (handle == &hfdcan2) return 1u;
    if (handle == &hfdcan3) return 2u;
    return UINT8_MAX;
}

uint64_t DWT_GetTimeline_us(void) { return (uint64_t)tick_ms * 1000u; }
float DWT_GetDeltaT(uint32_t *counter) { (void)counter; return 0.002f; }
uint32_t HAL_GetTick(void) { return tick_ms; }

uint32_t HAL_FDCAN_ConfigRxFifoOverwrite(FDCAN_HandleTypeDef *handle, uint32_t fifo, uint32_t mode)
{ (void)handle; (void)fifo; (void)mode; return HAL_OK; }
uint32_t HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *handle, uint32_t a, uint32_t b, uint32_t c, uint32_t d)
{ (void)handle; (void)a; (void)b; (void)c; (void)d; return HAL_OK; }
uint32_t HAL_FDCAN_Start(FDCAN_HandleTypeDef *handle)
{ handle->State = HAL_FDCAN_STATE_BUSY; handle->Instance->CCCR &= ~FDCAN_CCCR_INIT; return HAL_OK; }
uint32_t HAL_FDCAN_Stop(FDCAN_HandleTypeDef *handle)
{ handle->State = HAL_FDCAN_STATE_READY; handle->Instance->CCCR |= FDCAN_CCCR_INIT; return HAL_OK; }
uint32_t HAL_FDCAN_Init(FDCAN_HandleTypeDef *handle)
{ handle->State = HAL_FDCAN_STATE_READY; handle->Instance->CCCR |= FDCAN_CCCR_INIT; return HAL_OK; }
uint32_t HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *handle, uint32_t mask, uint32_t indexes)
{ (void)indexes; handle->Instance->IE = mask; return HAL_OK; }
uint32_t HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *handle, FDCAN_FilterTypeDef *filter)
{
    (void)filter;
    if (bus_index(handle) >= DEVICE_CAN_CNT || fail_filter_once != 0u)
    { fail_filter_once = 0u; return HAL_ERROR; }
    return HAL_OK;
}
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(FDCAN_HandleTypeDef *handle)
{ return bus_index(handle) < DEVICE_CAN_CNT && busy_tx == 0u ? 1u : 0u; }
uint32_t HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *handle,
                                       FDCAN_TxHeaderTypeDef *header, uint8_t *data)
{
    ++tx_calls;
    if (stop_during_tx != NULL)
    {
        TEST_CHECK(0 && "停止交错应在发送推进前注入");
    }
    if (bus_index(handle) >= DEVICE_CAN_CNT || fail_tx_once != 0u)
    { fail_tx_once = 0u; return HAL_ERROR; }
    if (tx_accepts < (sizeof(sent_frame) / sizeof(sent_frame[0])))
    {
        sent_id[tx_accepts] = header->Identifier;
        memcpy(sent_frame[tx_accepts], data, sizeof(sent_frame[tx_accepts]));
    }
    const uint8_t bus = bus_index(handle);
    tx_latest_buffer[bus] = 1u << tx_next_buffer_index[bus];
    tx_next_buffer_index[bus] = (uint8_t)((tx_next_buffer_index[bus] + 1u) % 16u);
    ++tx_accepts;
    return HAL_OK;
}
uint32_t HAL_FDCAN_GetLatestTxFifoQRequestBuffer(FDCAN_HandleTypeDef *handle)
{
    const uint8_t bus = bus_index(handle);
    return bus < DEVICE_CAN_CNT ? tx_latest_buffer[bus] : 0u;
}
uint32_t HAL_FDCAN_GetProtocolStatus(FDCAN_HandleTypeDef *handle, FDCAN_ProtocolStatusTypeDef *status)
{ (void)handle; memset(status, 0, sizeof(*status)); return HAL_OK; }
uint32_t HAL_FDCAN_GetErrorCounters(FDCAN_HandleTypeDef *handle, FDCAN_ErrorCountersTypeDef *counters)
{ (void)handle; memset(counters, 0, sizeof(*counters)); return HAL_OK; }
uint32_t HAL_FDCAN_GetRxFifoFillLevel(FDCAN_HandleTypeDef *handle, uint32_t fifo)
{ (void)fifo; return handle == dm_feedback_handle && pending_dm_feedback ? 1u : 0u; }
uint32_t HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *handle, uint32_t fifo,
                                FDCAN_RxHeaderTypeDef *header, uint8_t *data)
{
    (void)fifo;
    if (handle != dm_feedback_handle || !pending_dm_feedback) return HAL_ERROR;
    *header = (FDCAN_RxHeaderTypeDef){.Identifier=dm_feedback_id, .IdType=FDCAN_STANDARD_ID,
        .RxFrameType=FDCAN_DATA_FRAME, .DataLength=8u << 16u}; // 接收头按真实 HAL 的 DLC 位域编码。
    const uint8_t feedback[8] = {(uint8_t)((dm_feedback_state << 4u) | 0x01u),
        0x7f,0xff,0x7f,0xf7,0xff,25,25};
    memcpy(data,feedback,sizeof(feedback));
    if (use_custom_feedback) memcpy(data,custom_feedback,sizeof(custom_feedback));
    pending_dm_feedback=0u;
    return HAL_OK;
}

void dm_test_critical_enter(void)
{
#if defined(DM_TEST_THREADS)
    if (critical_depth == 0u)
        TEST_CHECK(pthread_mutex_lock(&critical_mutex) == 0);
#endif
    ++critical_depth;
}
void dm_test_critical_exit(void)
{
    TEST_CHECK(critical_depth != 0u);
    --critical_depth;
#if defined(DM_TEST_THREADS)
    if (critical_depth == 0u)
        TEST_CHECK(pthread_mutex_unlock(&critical_mutex) == 0);
#endif
}

osThreadId osThreadCreate(const osThreadDef_t *definition, void *argument)
{
    ++thread_create_calls;
    if (thread_create_calls == fail_thread_create_call || thread_create_calls > DM_MOTOR_CNT)
        return NULL;
    unsigned index = thread_create_calls - 1u;
    TEST_CHECK(definition != NULL && definition->entry != NULL);
    TEST_CHECK(definition->priority == osPriorityNormal && definition->stack_size == 128u);
    threads[index].definition = definition;
    threads[index].argument = argument;
    threads[index].terminated = 0u;
    return &threads[index];
}
osStatus osThreadTerminate(osThreadId thread_id)
{
    ++thread_terminate_calls;
    if (thread_terminate_calls == fail_thread_terminate_call || thread_id == NULL)
        return osErrorOS;
    ((TestThread *)thread_id)->terminated = 1u;
    return osOK;
}
void osDelay(uint32_t milliseconds)
{
    tick_ms += milliseconds;
#if defined(DM_TEST_THREADS)
    (void)sched_yield();
#endif
    if (task_iterations != 0u && --task_iterations == 0u)
        longjmp(task_exit, 1);
}

static Motor_Init_Config_s config_for(FDCAN_HandleTypeDef *handle, uint32_t tx_id, uint32_t rx_id)
{
    Motor_Init_Config_s config = {0};
    config.can_init_config.can_bus = handle == &hfdcan1 ? PLATFORM_CAN_BUS_1 :
        handle == &hfdcan2 ? PLATFORM_CAN_BUS_2 :
        handle == &hfdcan3 ? PLATFORM_CAN_BUS_3 : PLATFORM_CAN_INVALID;
    config.can_init_config.tx_id = tx_id;
    config.can_init_config.rx_id = rx_id;
    config.controller_setting_init_config.close_loop_type = OPEN_LOOP;
    config.controller_setting_init_config.outer_loop_type = OPEN_LOOP;
    config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    config.controller_setting_init_config.feedforward_flag = FEEDFORWARD_NONE;
    return config;
}
static DMMotorInstance *register_motor(FDCAN_HandleTypeDef *handle, uint32_t tx_id, uint32_t rx_id)
{ Motor_Init_Config_s config = config_for(handle, tx_id, rx_id); return DMMotorInit(&config); }

static void run_task(unsigned index, unsigned iterations)
{
    TEST_CHECK(index < thread_create_calls && iterations != 0u);
    TEST_CHECK(threads[index].definition != NULL && threads[index].terminated == 0u);
    for (unsigned i = 0u; i < iterations; ++i)
    {
        // 每个测试轮次后推进一次集中发送服务，模拟 MotorControlTask 的调度点。
        task_iterations = 1u;
        if (setjmp(task_exit) == 0)
        { threads[index].definition->entry(threads[index].argument); TEST_CHECK(0 && "DMMotorTask returned"); }
        TEST_CHECK(task_iterations == 0u);
        if (stop_during_tx != NULL)
        {
            DMMotorInstance *motor = stop_during_tx;
            stop_during_tx = NULL;
            TEST_CHECK(DMMotorStop(motor) == DMMOTOR_STATUS_CANCELLED);
        }
#if defined(DM_TEST_GIMBAL_DISPATCH)
        PlatformDispatchCanTx(NULL, NULL); // 受限云台用真实的平台发送入口。
#else
        CANProcessTx();
#endif
        if (!hold_tx_completion)
        {
            HAL_FDCAN_TxBufferCompleteCallback(&hfdcan1, 0xffffu);
            HAL_FDCAN_TxBufferCompleteCallback(&hfdcan2, 0xffffu);
            HAL_FDCAN_TxBufferCompleteCallback(&hfdcan3, 0xffffu);
        }
    }
}
static uint16_t torque_field(const uint8_t frame[8])
{ return (uint16_t)(((uint16_t)(frame[6] & 0x0fu) << 8u) | frame[7]); }
// 指定总线与 Master ID 注入反馈，随后仍由生产 CAN 接收队列和解码回调处理。
static void inject_dm_feedback(FDCAN_HandleTypeDef *handle, uint32_t feedback_id, uint8_t motor_state)
{
    dm_feedback_state = motor_state;
    dm_feedback_handle = handle;
    dm_feedback_id = feedback_id;
    pending_dm_feedback = 1u;
    HAL_FDCAN_RxFifo0Callback(handle, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
    CANProcessRx();
}
static void expect_mode_frame(unsigned index, DMMotor_Mode_e command)
{
    static const uint8_t prefix[7] = {0xffu, 0xffu, 0xffu, 0xffu, 0xffu, 0xffu, 0xffu};
    TEST_CHECK(index < tx_accepts && memcmp(sent_frame[index], prefix, 7u) == 0);
    TEST_CHECK(sent_frame[index][7] == (uint8_t)command);
}

static void expect_zero_control_frame(unsigned index)
{
    static const uint8_t expected[8] = {0x7fu, 0xffu, 0x7fu, 0xf0u, 0x00u, 0x00u, 0x07u, 0xffu};
    TEST_CHECK(index < tx_accepts && memcmp(sent_frame[index], expected, 8u) == 0);
}

// 用固定反馈字节经生产CAN接收队列核对实例解码，避免直接调用私有回调。
static void inject_range_feedback(FDCAN_HandleTypeDef *handle, uint32_t id, const uint8_t frame[8])
{
    memcpy(custom_feedback,frame,sizeof(custom_feedback));
    use_custom_feedback=1u;
    inject_dm_feedback(handle,id,frame[0]>>4u);
    use_custom_feedback=0u;
}

static void test_profile_config(void)
{
    Motor_Init_Config_s config=config_for(&hfdcan1,1u,0x262u);
    DMMotorProfile_t profile={{12.5f,45.0f,54.0f},DMMOTOR_ACCESS_RX_ONLY};
#if defined(DM_TEST_ALLOC_WRAP)
    const unsigned allocations_before=allocation_calls;
#endif
    TEST_CHECK(DMMotorInitWithProfile(&config,NULL)==NULL);
    TEST_CHECK(DMMotorInitWithProfile(NULL,&profile)==NULL);
    const float invalid[]={0.0f,-1.0f,NAN,INFINITY,FLT_MAX};
    for (unsigned i=0u;i<5u;++i) {
        for (unsigned field=0u;field<3u;++field) {
            DMMotorProfile_t bad=profile;
            if (field==0u) bad.range.position_max=invalid[i];
            else if (field==1u) bad.range.velocity_max=invalid[i];
            else bad.range.torque_max=invalid[i];
            TEST_CHECK(DMMotorInitWithProfile(&config,&bad)==NULL);
        }
    }
    DMMotorProfile_t bad=profile;
    bad.access=(DMMotorAccess_t)2;
    TEST_CHECK(DMMotorInitWithProfile(&config,&bad)==NULL);
    config.motor_type=DM8009;
    TEST_CHECK(DMMotorInit(&config)==NULL); // DM8009 不能误用本分支旧入口的 ±18 力矩量程。
#if defined(DM_TEST_ALLOC_WRAP)
    TEST_CHECK(allocation_calls==allocations_before);
#endif
    const Motor_Init_Config_s old_config=config;
    const DMMotorProfile_t old_profile=profile;
    DMMotorInstance *motor=DMMotorInitWithProfile(&config,&profile);
    TEST_CHECK(motor!=NULL && memcmp(&config,&old_config,sizeof(config))==0);
    TEST_CHECK(memcmp(&profile,&old_profile,sizeof(profile))==0);
    profile.range.torque_max=1.0f;
    profile.access=DMMOTOR_ACCESS_CONTROL; // 改外部候选配置不能解除已登记实例的只读限制。
    TEST_CHECK(DMMotorGetProfile(motor,&profile)==DMMOTOR_STATUS_OK);
    TEST_CHECK(profile.range.torque_max==54.0f && profile.access==DMMOTOR_ACCESS_RX_ONLY);
    const DMMotorProfile_t before=profile;
    TEST_CHECK(DMMotorGetProfile(NULL,&profile)==DMMOTOR_STATUS_INVALID_PARAMETER);
    TEST_CHECK(DMMotorGetProfile((DMMotorInstance *)(uintptr_t)1u,&profile)==DMMOTOR_STATUS_NOT_REGISTERED);
    TEST_CHECK(DMMotorGetProfile(motor,NULL)==DMMOTOR_STATUS_INVALID_PARAMETER);
    TEST_CHECK(memcmp(&profile,&before,sizeof(profile))==0);
    // 让电机编号和 Master ID 的低四位不同，才能发现误用接收 ID 校验的实现。
    uint8_t feedback[8]={1u,0x80u,0u,0x80u,0x08u,0u,25u,26u};
    DMMotorMeasure_t measure;
    tick_ms=23u;
    inject_range_feedback(&hfdcan1,0x262u,feedback);
    TEST_CHECK(DMMotorGetMeasure(motor,&measure)==DMMOTOR_STATUS_OK && measure.update_ms==23u);
    feedback[0]=2u;
    ++tick_ms;
    inject_range_feedback(&hfdcan1,0x262u,feedback);
    TEST_CHECK(DMMotorGetMeasure(motor,&measure)==DMMOTOR_STATUS_OK && measure.update_ms==23u);
    TEST_CHECK(tx_calls==0u);
}

static void test_mixed_ranges(void)
{
    Motor_Init_Config_s config=config_for(&hfdcan1,0x152u,0x252u);
    DMMotorProfile_t profile={{12.5f,45.0f,54.0f},DMMOTOR_ACCESS_CONTROL};
    DMMotorInstance *motors[3];
    motors[0]=register_motor(&hfdcan1,0x151u,0x251u);
    motors[1]=DMMotorInitWithProfile(&config,&profile);
    config=config_for(&hfdcan3,0x153u,0x253u);
    profile.range=(DMProtocolRange_t){6.25f,20.0f,2.0f};
    motors[2]=DMMotorInitWithProfile(&config,&profile);
    profile.range.torque_max=100.0f; // 三个实例不能引用同一份可变候选变量。
    // 固定期望值独立于驱动宏。相同的 5 分别按本分支原 ±18、四髋 ±54 和测试 ±2 量程编码。
    const uint16_t words[]={0xa38u,0x8bdu,0xfffu};
    const uint8_t maximum[]={0x11,0xff,0xff,0xff,0xff,0xff,25,26};
    const float pmax[]={12.5f,12.5f,6.25f}, vmax[]={45.0f,45.0f,20.0f}, tmax[]={18.0f,54.0f,2.0f};
    TEST_CHECK(motors[0] && motors[1] && motors[2] && DMMotorControlInit()==DMMOTOR_STATUS_OK);
    for (unsigned i=0u;i<3u;++i) {
        TEST_CHECK(DMMotorEnable(motors[i])==DMMOTOR_STATUS_QUEUED);
        run_task(i,2u);
        inject_range_feedback(i==2u ? &hfdcan3:&hfdcan1,0x251u+i,maximum);
        DMMotorMeasure_t measure;
        TEST_CHECK(DMMotorGetMeasure(motors[i],&measure)==DMMOTOR_STATUS_OK);
        TEST_CHECK(measure.position==pmax[i] && measure.velocity==vmax[i] && measure.torque==tmax[i]);
        TEST_CHECK(DMMotorSetRef(motors[i],5.0f)==DMMOTOR_STATUS_OK);
        const unsigned before=tx_accepts;
        run_task(i,1u);
        TEST_CHECK(tx_accepts==before+1u && sent_id[before]==0x151u+i);
        TEST_CHECK(torque_field(sent_frame[before])==words[i]);
    }
    TEST_CHECK(DMMotorSetRef(motors[1],-27.0f)==DMMOTOR_STATUS_OK);
    run_task(1u,1u); TEST_CHECK(torque_field(sent_frame[tx_accepts-1u])==0x3ffu);
    TEST_CHECK(DMMotorSetRef(motors[1],FLT_MAX)==DMMOTOR_STATUS_OK);
    run_task(1u,1u); TEST_CHECK(torque_field(sent_frame[tx_accepts-1u])==0xfffu);
    TEST_CHECK(DMMotorSetRef(motors[1],NAN)==DMMOTOR_STATUS_INVALID_VALUE);
    run_task(1u,1u); expect_zero_control_frame(tx_accepts-1u);
    TEST_CHECK(DMMotorStop(motors[1])==DMMOTOR_STATUS_OK);
    run_task(1u,1u); expect_zero_control_frame(tx_accepts-1u);
}

#if defined(DM_TEST_HIP_READBACK)
static void test_wheel_leg_rx_only(void)
{
    WheelLegHipDmConfig_t candidate;
    memset(&candidate,0xa5,sizeof(candidate));
    const WheelLegHipDmConfig_t before=candidate;
    TEST_CHECK(WheelLegHipBuildDmConfig((WheelLegHipPosition_t)-1,&candidate)==DMMOTOR_STATUS_INVALID_PARAMETER);
    TEST_CHECK(WheelLegHipBuildDmConfig(WHEEL_LEG_HIP_COUNT,&candidate)==DMMOTOR_STATUS_INVALID_PARAMETER);
    TEST_CHECK(WheelLegHipBuildDmConfig(WHEEL_LEG_HIP_LF,NULL)==DMMOTOR_STATUS_INVALID_PARAMETER);
    TEST_CHECK(memcmp(&candidate,&before,sizeof(candidate))==0);
    DMMotorInstance *motors[4];
    for (unsigned i=0u;i<4u;++i) {
        TEST_CHECK(WheelLegHipBuildDmConfig((WheelLegHipPosition_t)i,&candidate)==DMMOTOR_STATUS_OK);
        TEST_CHECK(candidate.motor.motor_type==DM8009 && candidate.motor.can_init_config.can_bus==PLATFORM_CAN_BUS_1);
        TEST_CHECK(candidate.motor.can_init_config.tx_id==i+1u && candidate.motor.can_init_config.rx_id==i+1u);
        TEST_CHECK(candidate.profile.access==DMMOTOR_ACCESS_RX_ONLY && candidate.profile.range.torque_max==54.0f);
        TEST_CHECK(candidate.observed_can_bitrate_bps==(i==0u ? 1000000u:0u));
        TEST_CHECK(candidate.configured_can_bitrate_bps==1000000u); // 同时保留工具识别结果与可用于后续总线配置的1M。
        TEST_CHECK(DMMotorInit(&candidate.motor)==NULL);
        motors[i]=DMMotorInitWithProfile(&candidate.motor,&candidate.profile);
        TEST_CHECK(motors[i]!=NULL && DMMotorEnable(motors[i])==DMMOTOR_STATUS_OUTPUT_INHIBITED);
    }
    TEST_CHECK(DMMotorControlInit()==DMMOTOR_STATUS_OK);
    tick_ms=10u;
    for (unsigned i=0u;i<4u;++i) {
        // 大腿与小腿的 Master ID 分开登记，反馈第 0 字节低四位也必须属于本台。
        const uint8_t maximum[]={(uint8_t)(0x11u+i),0xff,0xff,0xff,0xff,0xff,25,26};
        inject_range_feedback(&hfdcan1,i+1u,maximum); // 外部回报已使能也不能让只读任务发帧。
        TEST_CHECK(DMMotorEnable(motors[i])==DMMOTOR_STATUS_OUTPUT_INHIBITED);
        TEST_CHECK(DMMotorSetRef(motors[i],27.0f)==DMMOTOR_STATUS_OUTPUT_INHIBITED);
        TEST_CHECK(DMMotorCaliEncoder(motors[i])==DMMOTOR_STATUS_OUTPUT_INHIBITED);
        TEST_CHECK(DMMotorDisable(motors[i])==DMMOTOR_STATUS_OUTPUT_INHIBITED);
        TEST_CHECK(DMMotorStop(motors[i])==DMMOTOR_STATUS_OK);
        run_task(i,160u); // 覆盖原驱动使能重试的100ms间隔，不能悄悄发使能或零力矩。
        DMMotorState_t state;
        DMMotorMeasure_t measure;
        TEST_CHECK(DMMotorGetState(motors[i],&state)==DMMOTOR_STATUS_OK);
        TEST_CHECK(!state.running && !state.protocol_enabled && !state.reference_available && state.command_sequence==0u);
        TEST_CHECK(DMMotorGetMeasure(motors[i],&measure)==DMMOTOR_STATUS_OK);
        TEST_CHECK(measure.position==12.5f && measure.velocity==45.0f && measure.torque==54.0f && measure.update_ms!=0u);
        // 时间推进、另一条总线或未登记的 Master ID 都不能让这台电机变“新”。
        const uint32_t valid_ms=measure.update_ms;
        ++tick_ms;
        TEST_CHECK(DMMotorGetMeasure(motors[i],&measure)==DMMOTOR_STATUS_OK && measure.update_ms==valid_ms);
        inject_range_feedback(&hfdcan2,i+1u,maximum);
        inject_range_feedback(&hfdcan1,0x41u,maximum);
        TEST_CHECK(DMMotorGetMeasure(motors[i],&measure)==DMMOTOR_STATUS_OK && measure.update_ms==valid_ms);
        // 同一仲裁 ID，仅改 D0 低四位。串号不能刷新时间。
        uint8_t crossed[8];
        memcpy(crossed,maximum,sizeof(crossed));
        crossed[0]=(uint8_t)(0x11u+(i+1u)%4u);
        inject_range_feedback(&hfdcan1,i+1u,crossed);
        TEST_CHECK(DMMotorGetMeasure(motors[i],&measure)==DMMOTOR_STATUS_OK);
        TEST_CHECK(measure.update_ms==valid_ms);
        // 错号且位置、速度、扭矩也变了，旧测量仍要保留。
        memset(crossed+1,0,7);
        inject_range_feedback(&hfdcan1,i+1u,crossed);
        TEST_CHECK(DMMotorGetMeasure(motors[i],&measure)==DMMOTOR_STATUS_OK);
        TEST_CHECK(measure.update_ms==valid_ms);
        TEST_CHECK(measure.position==12.5f && measure.velocity==45.0f && measure.torque==54.0f);
        // 恢复正确编号和失能状态。不能靠丢掉全部反馈来通过错号测试。
        crossed[0]=(uint8_t)(i+1u);
        inject_range_feedback(&hfdcan1,i+1u,crossed);
        TEST_CHECK(DMMotorGetMeasure(motors[i],&measure)==DMMOTOR_STATUS_OK);
        TEST_CHECK(measure.update_ms==tick_ms && measure.position==-12.5f);
        TEST_CHECK(measure.velocity==-45.0f && measure.torque==-54.0f);
        TEST_CHECK(DMMotorGetState(motors[i],&state)==DMMOTOR_STATUS_OK);
        TEST_CHECK(!state.running && !state.protocol_enabled && state.command_sequence==0u);
    }
    TEST_CHECK(tx_calls==0u && tx_accepts==0u);
    CAN_TxSchedulerStats_t stats;
    TEST_CHECK(CANGetTxSchedulerStats(&hfdcan1,&stats));
    TEST_CHECK(stats.submitted==0u && stats.queued==0u && stats.completed==0u); // 不仅HAL没发送，生产队列也未接到命令。
}
#endif

static void test_init(void)
{
    TEST_CHECK(DMMotorControlInit() == DMMOTOR_STATUS_NOT_REGISTERED);
    DMMotorState_t unchanged = {.task_ready = 7u};
    TEST_CHECK(DMMotorGetState(NULL, &unchanged) == DMMOTOR_STATUS_INVALID_PARAMETER);
    TEST_CHECK(unchanged.task_ready == 7u);
    DMMotorInstance *unknown = (DMMotorInstance *)(uintptr_t)0x1234u;
    TEST_CHECK(DMMotorGetState(unknown, &unchanged) == DMMOTOR_STATUS_NOT_REGISTERED);
    TEST_CHECK(unchanged.task_ready == 7u);
    Motor_Init_Config_s config = config_for(&hfdcan1, 0x123u, 0x321u), original = config;
    DMMotorInstance *motor = DMMotorInit(&config);
    TEST_CHECK(motor != NULL && memcmp(&config, &original, sizeof(config)) == 0 && tx_calls == 0u);
    DMMotorState_t state = {0};
    TEST_CHECK(DMMotorGetState(motor, &state) == DMMOTOR_STATUS_OK);
    TEST_CHECK(state.task_ready == 0u && state.running == 0u && state.reference_available == 0u);
    TEST_CHECK(DMMotorControlInit() == DMMOTOR_STATUS_OK && thread_create_calls == 1u);
    TEST_CHECK(DMMotorControlInit() == DMMOTOR_STATUS_OK && thread_create_calls == 1u);
    TEST_CHECK(DMMotorInit(&config) == NULL);
}

static void test_config(void)
{
    FDCAN_HandleTypeDef unknown_handle = {0};
    Motor_Init_Config_s config = config_for(&hfdcan1, 0u, 0u);
    config.can_init_config.can_bus = PLATFORM_CAN_INVALID; TEST_CHECK(DMMotorInit(&config) == NULL);
    config = config_for(&unknown_handle, 1u, 1u); TEST_CHECK(DMMotorInit(&config) == NULL);
    config = config_for(&hfdcan1, 0x800u, 1u); TEST_CHECK(DMMotorInit(&config) == NULL);
    config = config_for(&hfdcan1, 1u, 0x800u); TEST_CHECK(DMMotorInit(&config) == NULL);
    config = config_for(&hfdcan1, 1u, 1u);
    config.controller_setting_init_config.motor_reverse_flag = (Motor_Reverse_Flag_e)2;
    TEST_CHECK(DMMotorInit(&config) == NULL);
    config = config_for(&hfdcan1, 1u, 1u);
    config.controller_setting_init_config.close_loop_type = SPEED_LOOP;
    TEST_CHECK(DMMotorInit(&config) == NULL);
    config = config_for(&hfdcan1, 1u, 1u);
    config.controller_setting_init_config.outer_loop_type = SPEED_LOOP;
    TEST_CHECK(DMMotorInit(&config) == NULL);
    config = config_for(&hfdcan1, 1u, 1u);
    config.controller_setting_init_config.feedforward_flag = SPEED_FEEDFORWARD;
    TEST_CHECK(DMMotorInit(&config) == NULL);
    TEST_CHECK(register_motor(&hfdcan1, 0x7ffu, 0u) != NULL);
    config = config_for(&hfdcan1, 0x100u, 0u); TEST_CHECK(DMMotorInit(&config) == NULL);
    config = config_for(&hfdcan1, 0x7ffu, 0x201u); TEST_CHECK(DMMotorInit(&config) == NULL);
    TEST_CHECK(register_motor(&hfdcan2, 0x7ffu, 0u) != NULL);
    TEST_CHECK(register_motor(&hfdcan3, 0x7ffu, 0u) != NULL);
    TEST_CHECK(register_motor(&hfdcan1, 0x102u, 0x202u) != NULL);
    TEST_CHECK(register_motor(&hfdcan1, 0x103u, 0x203u) == NULL);
    TEST_CHECK(DMMotorControlInit() == DMMOTOR_STATUS_OK);
}

static void test_task_rollback(void)
{
    TEST_CHECK(register_motor(&hfdcan1, 1u, 2u) != NULL);
    TEST_CHECK(register_motor(&hfdcan2, 3u, 4u) != NULL);
    fail_thread_create_call = 2u;
    TEST_CHECK(DMMotorControlInit() == DMMOTOR_STATUS_RESOURCE_ERROR);
    TEST_CHECK(thread_create_calls == 2u && thread_terminate_calls == 1u && threads[0].terminated != 0u);
    fail_thread_create_call = 0u; thread_create_calls = 0u;
    TEST_CHECK(DMMotorControlInit() == DMMOTOR_STATUS_OK);
    TEST_CHECK(DMMotorControlInit() == DMMOTOR_STATUS_OK && thread_create_calls == 2u);
    DMMotorState_t state = {0};
    TEST_CHECK(DMMotorGetState((DMMotorInstance *)threads[0].argument, &state) == DMMOTOR_STATUS_OK);
    TEST_CHECK(state.task_ready != 0u);
}

static void test_frames(void)
{
    Motor_Init_Config_s config = config_for(&hfdcan1, 0x123u, 0x223u);
    DMMotorInstance *motor = DMMotorInit(&config);
    DMMotorState_t state = {0};
    TEST_CHECK(motor != NULL && DMMotorControlInit() == DMMOTOR_STATUS_OK);
    TEST_CHECK(DMMotorSetRef(motor, DM_T_MAX * 0.5f) == DMMOTOR_STATUS_NOT_READY);
    run_task(0u, 1u); TEST_CHECK(tx_calls == 0u);
    TEST_CHECK(DMMotorCaliEncoder(motor) == DMMOTOR_STATUS_QUEUED);
    TEST_CHECK(DMMotorGetState(motor, &state) == DMMOTOR_STATUS_OK);
    TEST_CHECK(state.command_type == DMMOTOR_COMMAND_ZERO_POSITION &&
               state.command_result == DMMOTOR_COMMAND_PENDING && tx_calls == 0u);
    run_task(0u, 1u); expect_mode_frame(0u, DM_CMD_ZERO_POSITION);
    TEST_CHECK(DMMotorGetState(motor, &state) == DMMOTOR_STATUS_OK);
    TEST_CHECK(state.running == 0u && state.protocol_enabled == 0u);
    run_task(0u, 1u);
    TEST_CHECK(DMMotorEnable(motor) == DMMOTOR_STATUS_QUEUED);
    TEST_CHECK(DMMotorGetState(motor, &state) == DMMOTOR_STATUS_OK);
    TEST_CHECK(state.command_result == DMMOTOR_COMMAND_PENDING && tx_accepts == 1u);
    TEST_CHECK(DMMotorCaliEncoder(motor) == DMMOTOR_STATUS_BUSY);
    run_task(0u, 1u); TEST_CHECK(tx_accepts == 2u); expect_mode_frame(1u, DM_CMD_MOTOR_MODE);
    run_task(0u, 1u);
    TEST_CHECK(DMMotorGetState(motor, &state) == DMMOTOR_STATUS_OK);
    inject_dm_feedback(&hfdcan1, 0x223u, 1u);
    TEST_CHECK(DMMotorGetState(motor, &state) == DMMOTOR_STATUS_OK);
    TEST_CHECK(state.running != 0u && state.command_result == DMMOTOR_COMMAND_ACCEPTED);
    TEST_CHECK(state.reference_available == 0u);
#if defined(DM_TEST_ALLOC_WRAP)
    unsigned allocations_before_runtime = allocation_calls;
#endif
    TEST_CHECK(DMMotorSetRef(motor, DM_T_MAX * 0.5f) == DMMOTOR_STATUS_OK);
    run_task(0u, 1u); TEST_CHECK(tx_accepts == 3u && torque_field(sent_frame[2]) == 0xbffu);
    TEST_CHECK(sent_id[2] == 0x123u);
    TEST_CHECK(DMMotorStop(motor) == DMMOTOR_STATUS_OK);
    run_task(0u, 1u); expect_zero_control_frame(3u);
    TEST_CHECK(DMMotorCaliEncoder(motor) == DMMOTOR_STATUS_QUEUED);
    run_task(0u, 1u); expect_mode_frame(4u, DM_CMD_ZERO_POSITION);
    TEST_CHECK(DMMotorGetState(motor, &state) == DMMOTOR_STATUS_OK);
    TEST_CHECK(state.running == 0u && state.protocol_enabled != 0u);
#if defined(DM_TEST_ALLOC_WRAP)
    TEST_CHECK(allocation_calls == allocations_before_runtime);
#endif
}

static void test_reverse(void)
{
    Motor_Init_Config_s config = config_for(&hfdcan1, 0x124u, 0x224u);
    config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    DMMotorInstance *motor = DMMotorInit(&config);
    TEST_CHECK(motor != NULL && DMMotorControlInit() == DMMOTOR_STATUS_OK);
    TEST_CHECK(DMMotorEnable(motor) == DMMOTOR_STATUS_QUEUED); run_task(0u, 2u);
    inject_dm_feedback(&hfdcan1, 0x224u, 1u);
    TEST_CHECK(DMMotorSetRef(motor, DM_T_MAX * 0.5f) == DMMOTOR_STATUS_OK); run_task(0u, 1u);
    TEST_CHECK(torque_field(sent_frame[1]) == 0x3ffu);
    TEST_CHECK(DMMotorSetRef(motor, FLT_MAX) == DMMOTOR_STATUS_OK); run_task(0u, 1u);
    TEST_CHECK(torque_field(sent_frame[2]) == 0x000u);
    TEST_CHECK(DMMotorSetRef(motor, -FLT_MAX) == DMMOTOR_STATUS_OK); run_task(0u, 1u);
    TEST_CHECK(torque_field(sent_frame[3]) == 0xfffu);
    TEST_CHECK(DMMotorSetRef(motor, NAN) == DMMOTOR_STATUS_INVALID_VALUE); run_task(0u, 1u);
    expect_zero_control_frame(4u);
    TEST_CHECK(DMMotorSetRef(motor, INFINITY) == DMMOTOR_STATUS_INVALID_VALUE); run_task(0u, 1u);
    expect_zero_control_frame(5u);
    TEST_CHECK(DMMotorSetRef(motor, -0.0f) == DMMOTOR_STATUS_OK); run_task(0u, 1u);
    expect_zero_control_frame(6u);
}

/* 用协议量程的固定比例检查独立的黄金字节，兼容电调配置的不同力矩上限。 */
static void test_normal_edges(void)
{
    DMMotorInstance *motor = register_motor(&hfdcan1, 0x128u, 0x228u);
    TEST_CHECK(motor != NULL && DMMotorControlInit() == DMMOTOR_STATUS_OK);
    TEST_CHECK(DMMotorEnable(motor) == DMMOTOR_STATUS_QUEUED);
    run_task(0u, 2u);
    inject_dm_feedback(&hfdcan1, 0x228u, 1u);
    const float references[] = {DM_T_MAX * 0.5f, DM_T_MIN * 0.5f, DM_T_MIN, DM_T_MAX, 0.0f};
    const uint16_t expected[] = {0xbffu, 0x3ffu, 0x000u, 0xfffu, 0x7ffu};
    for (unsigned i = 0u; i < sizeof(references) / sizeof(references[0]); ++i)
    {
        TEST_CHECK(DMMotorSetRef(motor, references[i]) == DMMOTOR_STATUS_OK);
        run_task(0u, 1u);
        TEST_CHECK(torque_field(sent_frame[i + 1u]) == expected[i]);
    }
}

static void test_commands(void)
{
    DMMotorInstance *motor = register_motor(&hfdcan1, 0x125u, 0x225u);
    TEST_CHECK(motor != NULL && DMMotorControlInit() == DMMOTOR_STATUS_OK);
    TEST_CHECK(DMMotorEnable(motor) == DMMOTOR_STATUS_QUEUED);
    TEST_CHECK(DMMotorStop(motor) == DMMOTOR_STATUS_CANCELLED);
    run_task(0u, 1u); TEST_CHECK(tx_calls == 0u);
    fail_tx_once = 1u;
    TEST_CHECK(DMMotorEnable(motor) == DMMOTOR_STATUS_QUEUED); run_task(0u, 3u);
    DMMotorState_t state = {0};
    TEST_CHECK(DMMotorGetState(motor, &state) == DMMOTOR_STATUS_OK);
    inject_dm_feedback(&hfdcan1, 0x225u, 1u);
    TEST_CHECK(DMMotorGetState(motor, &state) == DMMOTOR_STATUS_OK);
    TEST_CHECK(state.running != 0u && state.command_result == DMMOTOR_COMMAND_ACCEPTED);
    TEST_CHECK(tx_calls == 2u && tx_accepts == 1u); expect_mode_frame(0u, DM_CMD_MOTOR_MODE);
    TEST_CHECK(DMMotorSetRef(motor, DM_T_MAX * (2.0f / 9.0f)) == DMMOTOR_STATUS_OK);
    fail_tx_once = 1u;
    run_task(0u, 1u);
    TEST_CHECK(tx_calls == 3u && tx_accepts == 1u);
    run_task(0u, 1u);
    TEST_CHECK(tx_calls == 4u && tx_accepts == 2u);
    TEST_CHECK(torque_field(sent_frame[1]) == 0x9c6u);
}

static void test_instance_routing(void)
{
    DMMotorInstance *first = register_motor(&hfdcan1, 0x141u, 0x241u);
    DMMotorInstance *second = register_motor(&hfdcan3, 0x142u, 0x242u);
    TEST_CHECK(first != NULL && second != NULL && DMMotorControlInit() == DMMOTOR_STATUS_OK);
    TEST_CHECK(DMMotorEnable(first) == DMMOTOR_STATUS_QUEUED);
    TEST_CHECK(DMMotorEnable(second) == DMMOTOR_STATUS_QUEUED);
    run_task(1u, 1u);
    run_task(0u, 1u);
    expect_mode_frame(0u, DM_CMD_MOTOR_MODE);
    expect_mode_frame(1u, DM_CMD_MOTOR_MODE);
    TEST_CHECK(sent_id[0] == 0x142u && sent_id[1] == 0x141u);
    run_task(0u, 1u);
    run_task(1u, 1u);
    inject_dm_feedback(&hfdcan1, 0x241u, 1u);
    inject_dm_feedback(&hfdcan3, 0x242u, 1u);
    TEST_CHECK(DMMotorSetRef(first, DM_T_MAX * 0.5f) == DMMOTOR_STATUS_OK);
    TEST_CHECK(DMMotorSetRef(second, DM_T_MIN * 0.5f) == DMMOTOR_STATUS_OK);
    run_task(0u, 1u);
    run_task(1u, 1u);
    TEST_CHECK(sent_id[2] == 0x141u);
    TEST_CHECK(torque_field(sent_frame[2]) == 0xbffu);
    TEST_CHECK(sent_id[3] == 0x142u);
    TEST_CHECK(torque_field(sent_frame[3]) == 0x3ffu);
}

static void test_quarantine(void)
{
    DMMotorInstance *motor = register_motor(&hfdcan1, 0x126u, 0x226u);
    TEST_CHECK(motor != NULL && register_motor(&hfdcan2, 0x127u, 0x227u) != NULL);
    fail_thread_create_call = 2u; fail_thread_terminate_call = 1u;
    TEST_CHECK(DMMotorControlInit() == DMMOTOR_STATUS_RESOURCE_ERROR);
    DMMotorState_t state = {0};
    TEST_CHECK(DMMotorGetState(motor, &state) == DMMOTOR_STATUS_OK && state.task_ready == 0u);
    TEST_CHECK(DMMotorControlInit() == DMMOTOR_STATUS_RESOURCE_ERROR);
    TEST_CHECK(DMMotorEnable(motor) == DMMOTOR_STATUS_NOT_READY);
}

static void test_stop_during_submit(void)
{
    DMMotorInstance *motor = register_motor(&hfdcan1, 0x129u, 0x229u);
    TEST_CHECK(motor != NULL && DMMotorControlInit() == DMMOTOR_STATUS_OK);
    TEST_CHECK(DMMotorEnable(motor) == DMMOTOR_STATUS_QUEUED);
    stop_during_tx = motor;
    run_task(0u, 1u);
    DMMotorState_t state = {0};
    TEST_CHECK(DMMotorGetState(motor, &state) == DMMOTOR_STATUS_OK);
    TEST_CHECK(state.protocol_enabled == 0u && state.running == 0u);
    TEST_CHECK(state.command_result == DMMOTOR_COMMAND_CANCELLED && tx_accepts == 0u);
    run_task(0u, 1u);
    TEST_CHECK(tx_accepts == 0u);
}

#if defined(DM_TEST_THREADS)
typedef struct { DMMotorInstance *motor; } ConcurrentInput;
static void *run_task_thread(void *argument)
{
    (void)argument;
    task_iterations = 2000u;
    if (setjmp(task_exit) == 0)
        threads[0].definition->entry(threads[0].argument);
    TEST_CHECK(task_iterations == 0u);
    return NULL;
}
static void *run_reference_writer(void *argument)
{
    ConcurrentInput *input = (ConcurrentInput *)argument;
    for (unsigned i = 0u; i < 2000u; ++i)
    {
        DMMotorState_t state = {0};
        const DMMotorStatus_t reference_status = DMMotorSetRef(input->motor, (float)((int)(i % 73u) - 36));
        // Stop/Enable尚未被电调确认时拒绝非零参考属于正确行为，不能要求异步切换期间每次都成功。
        TEST_CHECK(reference_status == DMMOTOR_STATUS_OK || reference_status == DMMOTOR_STATUS_NOT_READY);
        TEST_CHECK(DMMotorGetState(input->motor, &state) == DMMOTOR_STATUS_OK);
        if ((i % 17u) == 0u)
        {
            DMMotorStatus_t stop_status = DMMotorStop(input->motor);
            TEST_CHECK(stop_status == DMMOTOR_STATUS_OK ||
                       stop_status == DMMOTOR_STATUS_CANCELLED);
            // 并发任务可能正处理上一条命令；此时 BUSY 是接口允许的结果。
            DMMotorStatus_t enable_status = DMMotorEnable(input->motor);
            TEST_CHECK(enable_status == DMMOTOR_STATUS_OK ||
                       enable_status == DMMOTOR_STATUS_QUEUED ||
                       enable_status == DMMOTOR_STATUS_BUSY);
        }
    }
    return NULL;
}
static void test_threads(void)
{
    DMMotorInstance *motor = register_motor(&hfdcan1, 0x12au, 0x22au);
    TEST_CHECK(motor != NULL && DMMotorControlInit() == DMMOTOR_STATUS_OK);
    TEST_CHECK(DMMotorEnable(motor) == DMMOTOR_STATUS_QUEUED);
    run_task(0u, 1u);
    inject_dm_feedback(&hfdcan1, 0x22au, 1u);
    TEST_CHECK(DMMotorSetRef(motor, 1.0f) == DMMOTOR_STATUS_OK);
    ConcurrentInput input = {.motor = motor};
    pthread_t task_thread, writer_thread;
    TEST_CHECK(pthread_create(&task_thread, NULL, run_task_thread, NULL) == 0);
    TEST_CHECK(pthread_create(&writer_thread, NULL, run_reference_writer, &input) == 0);
    TEST_CHECK(pthread_join(task_thread, NULL) == 0);
    TEST_CHECK(pthread_join(writer_thread, NULL) == 0);
    DMMotorState_t state = {0};
    TEST_CHECK(DMMotorGetState(motor, &state) == DMMOTOR_STATUS_OK);
    // Stop 与 Enable 并发时，最终由最后一次完整状态迁移决定结果。
    // 查询需要保证字段仍是合法快照，不假设线程调度后的最终运行状态。
    TEST_CHECK(state.command_type <= DMMOTOR_COMMAND_ZERO_POSITION);
    TEST_CHECK(state.command_result <= DMMOTOR_COMMAND_CANCELLED);
    TEST_CHECK(state.calculation_status <= DMMOTOR_CALCULATION_INVALID_INPUT);
}
#endif

static void test_resources(void)
{
    Motor_Init_Config_s config = config_for(&hfdcan1, 0x130u, 0x230u);
#if defined(DM_TEST_ALLOC_WRAP)
    unsigned free_base = free_calls;
    fail_allocation_call = allocation_calls + 1u; TEST_CHECK(DMMotorInit(&config) == NULL);
    TEST_CHECK(free_calls == free_base);
    fail_allocation_call = allocation_calls + 2u; TEST_CHECK(DMMotorInit(&config) == NULL);
    TEST_CHECK(free_calls == free_base + 1u);
    fail_allocation_call = allocation_calls + 3u; TEST_CHECK(DMMotorInit(&config) == NULL);
    TEST_CHECK(free_calls == free_base + 3u);
    fail_allocation_call = 0u;
#endif
    Motor_Init_Config_s original = config;
    fail_filter_once = 1u; TEST_CHECK(DMMotorInit(&config) == NULL);
    TEST_CHECK(memcmp(&config, &original, sizeof(config)) == 0);
    TEST_CHECK(register_motor(&hfdcan1, 0x130u, 0x230u) != NULL);
}

static void test_disable(void)
{
    DMMotorInstance *motor = register_motor(&hfdcan2, 0x01u, 0x11u);
    TEST_CHECK(motor != NULL && DMMotorControlInit() == DMMOTOR_STATUS_OK);
    TEST_CHECK(DMMotorDisable(motor) == DMMOTOR_STATUS_QUEUED); // 主控刚启动也要明确退出电调旧使能。
    run_task(0u, 2u);
    expect_mode_frame(0u, DM_CMD_RESET_MODE);
    TEST_CHECK(DMMotorDisable(motor) == DMMOTOR_STATUS_OK);
    run_task(0u, 3u);
    TEST_CHECK(tx_accepts == 1u); // 重复失能不泛洪，也不发送周期控制帧。
    TEST_CHECK(DMMotorEnable(motor) == DMMOTOR_STATUS_QUEUED);
    run_task(0u, 2u);
    expect_mode_frame(1u, DM_CMD_MOTOR_MODE);
    TEST_CHECK(DMMotorSetRef(motor, 1.0f) == DMMOTOR_STATUS_NOT_READY);
    inject_dm_feedback(&hfdcan2, 0x11u, 1u);
    TEST_CHECK(DMMotorSetRef(motor, 1.0f) == DMMOTOR_STATUS_OK);
    busy_tx = 1u;
    run_task(0u, 1u); // 非零力矩尚在软件队列时失能。
    TEST_CHECK(DMMotorDisable(motor) == DMMOTOR_STATUS_QUEUED);
    TEST_CHECK(DMMotorDisable(motor) == DMMOTOR_STATUS_QUEUED);
    busy_tx = 0u;
    run_task(0u, 4u);
    expect_mode_frame(2u, DM_CMD_RESET_MODE);
    TEST_CHECK(tx_accepts == 3u); // 退出后不能补发旧力矩。
    DMMotorState_t state = {0};
    TEST_CHECK(DMMotorGetState(motor, &state) == DMMOTOR_STATUS_OK);
    TEST_CHECK(!state.running && !state.protocol_enabled && !state.reference_available);
    TEST_CHECK(DMMotorEnable(motor) == DMMOTOR_STATUS_QUEUED);
    run_task(0u, 2u);
    expect_mode_frame(3u, DM_CMD_MOTOR_MODE); // 再次使能必须重新发协议命令。
    inject_dm_feedback(&hfdcan2, 0x11u, 0u); // 电调明确回报未使能，不能继续沿用主控的协议使能标志。
    TEST_CHECK(DMMotorGetState(motor, &state) == DMMOTOR_STATUS_OK);
    TEST_CHECK(!state.running && !state.protocol_enabled);
    TEST_CHECK(DMMotorEnable(motor) == DMMOTOR_STATUS_BUSY);
    TEST_CHECK(DMMotorDisable(motor) == DMMOTOR_STATUS_QUEUED);
    run_task(0u, 2u);
    TEST_CHECK(DMMotorEnable(motor) == DMMOTOR_STATUS_QUEUED);
}

static void test_mode_completion(void)
{
    DMMotorInstance *motor = register_motor(&hfdcan2, 0x01u, 0x11u);
    TEST_CHECK(motor != NULL && DMMotorControlInit() == DMMOTOR_STATUS_OK);
    hold_tx_completion = 1u;
    TEST_CHECK(DMMotorEnable(motor) == DMMOTOR_STATUS_QUEUED);
    run_task(0u, 3u); // 只接受进硬件，不模拟总线发送完成。
    DMMotorState_t state = {0};
    TEST_CHECK(DMMotorGetState(motor, &state) == DMMOTOR_STATUS_OK);
    TEST_CHECK(state.command_result == DMMOTOR_COMMAND_PENDING && !state.running);
    HAL_FDCAN_TxBufferCompleteCallback(&hfdcan2, 0xffffu);
    run_task(0u, 1u);
    TEST_CHECK(DMMotorGetState(motor, &state) == DMMOTOR_STATUS_OK);
    TEST_CHECK(state.command_result == DMMOTOR_COMMAND_ACCEPTED && !state.running);
    inject_dm_feedback(&hfdcan2, 0x11u, 1u);
    TEST_CHECK(DMMotorGetState(motor, &state) == DMMOTOR_STATUS_OK && state.running);
}

static void test_enable_waits_for_feedback(void)
{
    DMMotorInstance *motor = register_motor(&hfdcan2, 0x01u, 0x11u);
    TEST_CHECK(motor != NULL && DMMotorControlInit() == DMMOTOR_STATUS_OK);
    TEST_CHECK(DMMotorEnable(motor) == DMMOTOR_STATUS_QUEUED);
    run_task(0u, 2u); // CAN 已发送使能帧，但电调反馈尚未确认实际模式。
    DMMotorState_t state = {0};
    TEST_CHECK(DMMotorGetState(motor, &state) == DMMOTOR_STATUS_OK);
    TEST_CHECK(state.command_result == DMMOTOR_COMMAND_ACCEPTED);
    TEST_CHECK(!state.running && !state.protocol_enabled);
    TEST_CHECK(DMMotorEnable(motor) == DMMOTOR_STATUS_BUSY);
    TEST_CHECK(DMMotorSetRef(motor, 1.0f) == DMMOTOR_STATUS_NOT_READY);
    inject_dm_feedback(&hfdcan2, 0x11u, 0u); // 电调明确回报失能时，驱动继续等待而不发送力矩。
    run_task(0u, 48u);
    TEST_CHECK(tx_accepts == 1u);
    run_task(0u, 52u);
    expect_mode_frame(1u, DM_CMD_MOTOR_MODE);
    inject_dm_feedback(&hfdcan2, 0x11u, 0u);
    run_task(0u, 105u);
    expect_mode_frame(2u, DM_CMD_MOTOR_MODE);
    DMMotorGetState(motor, &state);
    TEST_CHECK(!state.running && !state.protocol_enabled);
    run_task(0u, 105u); // 第三次超时后锁定，不能每拍重发或保存力矩。
    DMMotorGetState(motor, &state);
    TEST_CHECK(state.command_result == DMMOTOR_COMMAND_REJECTED);
    TEST_CHECK(!state.running && !state.protocol_enabled);
    TEST_CHECK(DMMotorEnable(motor) == DMMOTOR_STATUS_NOT_READY);
    TEST_CHECK(DMMotorSetRef(motor, 1.0f) == DMMOTOR_STATUS_NOT_READY);
    TEST_CHECK(tx_accepts == 3u);
    TEST_CHECK(DMMotorDisable(motor) == DMMOTOR_STATUS_QUEUED);
    run_task(0u, 2u);
    expect_mode_frame(3u, DM_CMD_RESET_MODE);
    TEST_CHECK(DMMotorEnable(motor) == DMMOTOR_STATUS_QUEUED);
}

#if defined(DM_TEST_GIMBAL_DISPATCH)
/* 只给第一帧预算，检查新增的第二次发送不会越过原任务期限。 */
static uint8_t AllowFirstFrame(void *context)
{
    unsigned *checks = context;
    return (uint8_t)((*checks)++ == 0u);
}

/* 两路电机同为 2 ms 周期；小 yaw 的较短期限不能让 DM 永远等不到发送。 */
static void test_shared_bus_dispatch(void)
{
    DMMotorInstance *motor = register_motor(&hfdcan2, 0x01u, 0x11u);
    TEST_CHECK(motor != NULL && DMMotorControlInit() == DMMOTOR_STATUS_OK);
    TEST_CHECK(DMMotorEnable(motor) == DMMOTOR_STATUS_QUEUED);
    run_task(0u, 3u); // 先完成 DM 协议使能，再复现两路周期帧竞争。
    inject_dm_feedback(&hfdcan2, 0x11u, 1u);
    TEST_CHECK(DMMotorSetRef(motor, 1.0f) == DMMOTOR_STATUS_OK);
    const unsigned baseline = tx_accepts;
    static const uint8_t yaw_source = 0u;
    const uint8_t data[8] = {0};
    const CAN_TxFrame_t yaw_frame = {0x2ffu, CAN_TX_ID_STANDARD, data, 8u};
    for (unsigned cycle = 0u; cycle < 20u; ++cycle)
    {
        uint32_t request = 0u;
        TEST_CHECK(CANSubmitPeriodic(&hfdcan2, &yaw_source, 0u, &yaw_frame,
            CAN_TX_PRIORITY_CONTROL, 4u, 2000u, &request) <= CAN_TX_SUBMIT_COALESCED);
        run_task(0u, 1u); // 生产 DM 任务提交 10 ms 期限帧，模拟器只前进 2 ms。
        HAL_FDCAN_TxBufferCompleteCallback(&hfdcan2, 0xffffu); // 本拍硬件帧完成，释放结果与邮箱。
    }
    unsigned dm_sent = 0u, yaw_sent = 0u;
    for (unsigned index = baseline; index < tx_accepts; ++index)
    {
        if (sent_id[index] == 0x01u) ++dm_sent;
        if (sent_id[index] == 0x2ffu) ++yaw_sent;
    }
    TEST_CHECK(dm_sent >= 19u && yaw_sent >= 19u); // 两路都应按拍发送，而非只有总帧数增长。
    uint32_t request = 0u;
    TEST_CHECK(CANSubmitOneShot(&hfdcan2, &yaw_source, &yaw_frame,
        CAN_TX_PRIORITY_CONTROL, 4u, &request) == CAN_TX_SUBMIT_ACCEPTED);
    TEST_CHECK(CANSubmitOneShot(&hfdcan2, &yaw_source, &yaw_frame,
        CAN_TX_PRIORITY_CONTROL, 4u, &request) == CAN_TX_SUBMIT_ACCEPTED);
    unsigned checks = 0u;
    const unsigned before_budget = tx_accepts;
    PlatformDispatchCanTx(AllowFirstFrame, &checks);
    TEST_CHECK(tx_accepts == before_budget + 1u && checks == 2u); // 第二帧必须留在队列中。
}
// 两轮分别占0x1FF、0x200的第四槽；每拍两份新目标都须真正交给HAL。
static void test_friction_pair_dispatch(void)
{
    TEST_CHECK(CANStartBus(&hfdcan2));
    static const uint8_t sources[2]={0u,0u};
    const uint8_t data[8]={0u,0u,0u,0u,0u,0u,1u,2u};
    const CAN_TxFrame_t frames[2]={{0x1ffu,CAN_TX_ID_STANDARD,data,8u},{0x200u,CAN_TX_ID_STANDARD,data,8u}};
    const unsigned baseline=tx_accepts;
    for(unsigned cycle=0u;cycle<20u;++cycle)
    {
        for(unsigned group=0u;group<2u;++group)
        {
            uint32_t request=0u;
            TEST_CHECK(CANSubmitPeriodic(&hfdcan2,&sources[group],0u,&frames[group],CAN_TX_PRIORITY_CONTROL,4u,2000u,&request)<=CAN_TX_SUBMIT_COALESCED);
        }
        PlatformDispatchCanTx(NULL,NULL); // 生产摩擦轮配置的发送次数，不能用测试额外补发。
        HAL_FDCAN_TxBufferCompleteCallback(&hfdcan2,0xffffu);tick_ms+=2u;
    }
    unsigned left=0u,right=0u;
    for(unsigned index=baseline;index<tx_accepts;++index)
    {
        if(sent_id[index]==0x1ffu)++left;
        if(sent_id[index]==0x200u)++right;
        TEST_CHECK(sent_frame[index][6]==1u && sent_frame[index][7]==2u); // 检查最后槽位的两字节都保留。
    }
    TEST_CHECK(left==20u && right==20u); // 旧单帧派发会持续饿死第二组。
    for(unsigned group=0u;group<2u;++group)
    {
        uint32_t request=0u;TEST_CHECK(CANSubmitPeriodic(&hfdcan2,&sources[group],0u,&frames[group],CAN_TX_PRIORITY_CONTROL,4u,2000u,&request)<=CAN_TX_SUBMIT_COALESCED);
    }
    unsigned checks=0u;const unsigned before=tx_accepts;
    PlatformDispatchCanTx(AllowFirstFrame,&checks);
    TEST_CHECK(tx_accepts==before+1u && checks==2u); // 第二帧预算不足时仍不得发送。
}
// 整车CAN2有小yaw、DM、左摩擦轮／拨弹、右摩擦轮四组；每组每拍都必须到HAL。
static void test_integrated_quad_dispatch(void)
{
    TEST_CHECK(CANStartBus(&hfdcan2));
    static const uint8_t sources[4]={0u,0u,0u,0u};
    const uint8_t data[8]={0u,0u,0u,0u,0u,0u,1u,2u};
    const uint32_t ids[4]={0x2ffu,0x01u,0x1ffu,0x200u};
    const unsigned baseline=tx_accepts;
    for(unsigned cycle=0u;cycle<20u;++cycle)
    {
        for(unsigned group=0u;group<4u;++group)
        {
            uint32_t request=0u;const CAN_TxFrame_t frame={ids[group],CAN_TX_ID_STANDARD,data,8u};
            TEST_CHECK(CANSubmitPeriodic(&hfdcan2,&sources[group],0u,&frame,CAN_TX_PRIORITY_CONTROL,4u,2000u,&request)<=CAN_TX_SUBMIT_COALESCED);
        }
        PlatformDispatchCanTx(NULL,NULL); // 仅调用生产派发一次，不能由测试补发缺失组。
        HAL_FDCAN_TxBufferCompleteCallback(&hfdcan2,0xffffu);tick_ms+=2u;
    }
    unsigned counts[4]={0u,0u,0u,0u};
    for(unsigned index=baseline;index<tx_accepts;++index)
        for(unsigned group=0u;group<4u;++group)if(sent_id[index]==ids[group])++counts[group];
    for(unsigned group=0u;group<4u;++group)TEST_CHECK(counts[group]==20u);
    for(unsigned group=0u;group<4u;++group)
    {
        uint32_t request=0u;const CAN_TxFrame_t frame={ids[group],CAN_TX_ID_STANDARD,data,8u};
        TEST_CHECK(CANSubmitPeriodic(&hfdcan2,&sources[group],0u,&frame,CAN_TX_PRIORITY_CONTROL,4u,2000u,&request)<=CAN_TX_SUBMIT_COALESCED);
    }
    unsigned checks=0u;const unsigned before=tx_accepts;
    PlatformDispatchCanTx(AllowFirstFrame,&checks);
    TEST_CHECK(tx_accepts==before+1u && checks>=2u); // 首次之后的预算拒绝必须阻止其余所有组提交。
}

#endif

int main(int argc, char **argv)
{
    TEST_CHECK(argc == 2);
    if (strcmp(argv[1], "init") == 0) test_init();
    else if (strcmp(argv[1], "config") == 0) test_config();
    else if (strcmp(argv[1], "rollback") == 0) test_task_rollback();
    else if (strcmp(argv[1], "frames") == 0) test_frames();
    else if (strcmp(argv[1], "reverse") == 0) test_reverse();
    else if (strcmp(argv[1], "edges") == 0) test_normal_edges();
    else if (strcmp(argv[1], "commands") == 0) test_commands();
    else if (strcmp(argv[1], "instances") == 0) test_instance_routing();
    else if (strcmp(argv[1], "quarantine") == 0) test_quarantine();
    else if (strcmp(argv[1], "submit-stop") == 0) test_stop_during_submit();
    else if (strcmp(argv[1], "resources") == 0) test_resources();
    else if (strcmp(argv[1], "disable") == 0) test_disable();
    else if (strcmp(argv[1], "mode-completion") == 0) test_mode_completion();
    else if (strcmp(argv[1], "enable-feedback") == 0) test_enable_waits_for_feedback();
    else if (strcmp(argv[1], "range-config") == 0) test_profile_config();
    else if (strcmp(argv[1], "range-mixed") == 0) test_mixed_ranges();
#if defined(DM_TEST_HIP_READBACK)
    else if (strcmp(argv[1], "readback-rx-only") == 0) test_wheel_leg_rx_only();
#endif
#if defined(DM_TEST_GIMBAL_DISPATCH)
    else if (strcmp(argv[1], "shared-bus") == 0) test_shared_bus_dispatch();
    else if (strcmp(argv[1], "integrated-quad") == 0) test_integrated_quad_dispatch();
    else if (strcmp(argv[1], "friction-pair") == 0) test_friction_pair_dispatch();
#endif
#if defined(DM_TEST_THREADS)
    else if (strcmp(argv[1], "threads") == 0) test_threads();
#endif
    else TEST_CHECK(0 && "unknown scenario");
    TEST_CHECK(critical_depth == 0u);
    return EXIT_SUCCESS;
}
