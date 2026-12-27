/** @file log_test.c
 * @brief 直接验证生产类型化日志核心的字段复制、队列、关键历史和处理失败。
 * @note BSPLogPort_* 仅替换时钟、临界区、任务创建和RTT写入；测试检查在Release下有效。
 */
#include "bsp_log.h"
#include "bsp_log_diag.h"
#include "bsp_log_port.h"
#include "../../test_check.h"
#include "crc.h"

#include <stdarg.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#if defined(LOG_TOPIC_DIAGNOSTIC_TEST)
#include "message_center.h"
#include "robot_topics_diag.h"
#include "chassis_feedback.h"
#include "chassis_motion_diag.h"
#endif

#if defined(LOG_TEST_THREADS)
#include <pthread.h>
#endif

typedef struct
{
    BSPLogEventId_t id;
    BSPLogSourceId_t source;
    const char *types;
    const char *labels;
    const char *units;
    BSPLogCategory_t category;
} LogCatalogRow_t;

#define BSP_LOG_EVENT(name, value, source, severity, category, file, message, types, labels, units) \
    {name, source, types, labels, units, category},
static const LogCatalogRow_t catalog[] = {
#include "bsp_log_events.def"
};
#undef BSP_LOG_EVENT

#define LOG_OUTPUT_CAPACITY 1024u
static char output[LOG_OUTPUT_CAPACITY][BSP_LOG_OUTPUT_CAPACITY];
static size_t output_lengths[LOG_OUTPUT_CAPACITY];
static uint32_t output_count;
static uint32_t tick_ms;
static uint8_t fail_next_write;
static uint8_t worker_create_success = 1u;
static uint32_t worker_create_count;
static uint8_t interrupt_context;
static uint8_t scheduler_running;
static uint8_t worker_context;
static uint32_t format_call_count;
static uint8_t diagnostic_available = 1u;
static uint8_t fail_next_diagnostic_submit;
static BSPLogDiagnosticRx_t diagnostic_receive;
static uint8_t diagnostic_frames[LOG_OUTPUT_CAPACITY][BSP_LOG_DIAGNOSTIC_TX_FRAME_MAX];
static size_t diagnostic_lengths[LOG_OUTPUT_CAPACITY];
static uint32_t diagnostic_frame_count;
static BSPLogPortDiagnosticState_t diagnostic_port_state;
static uint8_t health_handler_calls;
static uint8_t health_handler_length = BSP_LOG_DIAGNOSTIC_REPLY_PAYLOAD_MAX;

void BSPLogTestSetNextSequence(uint32_t sequence);

#if defined(LOG_TEST_THREADS)
static pthread_mutex_t log_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t output_lock = PTHREAD_MUTEX_INITIALIZER;
#endif

uint32_t BSPLogPortNowMs(void)
{
    return __atomic_load_n(&tick_ms, __ATOMIC_RELAXED);
}

#if defined(LOG_TOPIC_DIAGNOSTIC_TEST)
uint32_t HAL_GetTick(void)
{
    return tick_ms;
}
#endif

uint8_t BSPLogPortInInterrupt(void)
{
    return interrupt_context;
}

uint8_t BSPLogPortSchedulerRunning(void)
{
    return __atomic_load_n(&scheduler_running, __ATOMIC_RELAXED);
}

uint8_t BSPLogPortIsWorker(void)
{
    return worker_context;
}

uint8_t BSPLogPortInit(void)
{
    return 1u;
}

uint8_t BSPLogPortDiagnosticInit(BSPLogDiagnosticRx_t receive)
{
    diagnostic_receive = receive;
    diagnostic_port_state.available = diagnostic_available;
    return diagnostic_available;
}

uint8_t BSPLogPortSubmitDiagnosticFrame(const uint8_t *data, size_t length)
{
    if (fail_next_diagnostic_submit)
    {
        fail_next_diagnostic_submit = 0u;
        diagnostic_port_state.rejected++;
        return 0u;
    }
    if (data == NULL || length == 0u || length > BSP_LOG_DIAGNOSTIC_TX_FRAME_MAX ||
        diagnostic_frame_count >= LOG_OUTPUT_CAPACITY)
    {
        diagnostic_port_state.rejected++;
        return 0u;
    }
    memcpy(diagnostic_frames[diagnostic_frame_count], data, length);
    diagnostic_lengths[diagnostic_frame_count] = length;
    diagnostic_frame_count++;
    diagnostic_port_state.accepted++;
    return 1u;
}

uint8_t BSPLogPortGetDiagnosticState(BSPLogPortDiagnosticState_t *state)
{
    if (state == NULL)
        return 0u;
    *state = diagnostic_port_state;
    state->available = diagnostic_available;
    return 1u;
}

static void inject_diagnostic_bytes(const uint8_t *data, size_t length)
{
    TEST_CHECK(diagnostic_receive != NULL);
    diagnostic_receive(data, length);
}

static size_t make_diagnostic_request(uint8_t command, uint8_t sequence,
                                      const uint8_t *payload, uint8_t payload_length,
                                      uint8_t output_frame[BSP_LOG_DIAG_REQUEST_MAX])
{
    output_frame[0] = BSP_LOG_DIAG_SYNC_0;
    output_frame[1] = BSP_LOG_DIAG_SYNC_1;
    output_frame[2] = BSP_LOG_DIAG_VERSION;
    output_frame[3] = command;
    output_frame[4] = sequence;
    output_frame[5] = payload_length;
    if (payload_length != 0u)
        memcpy(output_frame + BSP_LOG_DIAG_HEADER_SIZE, payload, payload_length);
    uint32_t crc = 0u;
    size_t crc_offset = BSP_LOG_DIAG_HEADER_SIZE + payload_length;
    TEST_CHECK(CRCCompute(CRC16_MODBUS_A5, output_frame, crc_offset, &crc) == CRC_OK);
    output_frame[crc_offset] = (uint8_t)crc;
    output_frame[crc_offset + 1u] = (uint8_t)(crc >> 8u);
    return crc_offset + BSP_LOG_DIAG_CRC_SIZE;
}

static uint8_t diagnostic_frame_crc_valid(const uint8_t *frame, size_t length)
{
    if (frame == NULL || length < BSP_LOG_DIAG_HEADER_SIZE + BSP_LOG_DIAG_CRC_SIZE)
        return 0u;
    uint32_t expected = 0u;
    if (CRCCompute(CRC16_MODBUS_A5, frame, length - BSP_LOG_DIAG_CRC_SIZE, &expected) != CRC_OK)
        return 0u;
    return frame[length - 2u] == (uint8_t)expected &&
           frame[length - 1u] == (uint8_t)(expected >> 8u);
}

static uint8_t health_snapshot_reply(uint8_t *payload, uint8_t capacity, uint8_t *length)
{
    if ((payload == NULL) || (length == NULL) || (capacity < health_handler_length))
        return 0u;
    ++health_handler_calls;
    for (uint8_t index = 0u; index < health_handler_length; ++index)
        payload[index] = (uint8_t)(0xA0u + (index & 0x0Fu));
    *length = health_handler_length;
    return 1u;
}

uint8_t BSPLogPortStartWorker(BSPLogWorkerEntry_t entry)
{
    TEST_CHECK(entry != NULL);
    worker_create_count++;
    return worker_create_success;
}

uint8_t BSPLogPortWriteWholeRecord(const char *data, size_t length)
{
    if (fail_next_write)
    {
        fail_next_write = 0u;
        return 0u;
    }
    if (data == NULL || length == 0u || length >= BSP_LOG_OUTPUT_CAPACITY)
        return 0u;

#if defined(LOG_TEST_THREADS)
    pthread_mutex_lock(&output_lock);
#endif
    if (output_count >= LOG_OUTPUT_CAPACITY)
    {
#if defined(LOG_TEST_THREADS)
        pthread_mutex_unlock(&output_lock);
#endif
        return 0u;
    }
    memcpy(output[output_count], data, length);
    output[output_count][length] = '\0';
    output_lengths[output_count] = length;
    output_count++;
#if defined(LOG_TEST_THREADS)
    pthread_mutex_unlock(&output_lock);
#endif
    return 1u;
}

void BSPLogPortEnterCritical(void)
{
#if defined(LOG_TEST_THREADS)
    pthread_mutex_lock(&log_lock);
#endif
}

void BSPLogPortExitCritical(void)
{
#if defined(LOG_TEST_THREADS)
    pthread_mutex_unlock(&log_lock);
#endif
}

void BSPLogPortDelayMs(uint32_t milliseconds)
{
    (void)milliseconds;
}

#if defined(LOG_TEST_WRAP_FORMAT)
int __real_vsnprintf(char *buffer, size_t length, const char *format, va_list args);
int __wrap_vsnprintf(char *buffer, size_t length, const char *format, va_list args)
{
    (void)buffer;
    (void)length;
    (void)format;
    (void)args;
    format_call_count++;
    return -1;
}
int __wrap_snprintf(char *buffer, size_t length, const char *format, ...)
{
    (void)buffer;
    (void)length;
    (void)format;
    format_call_count++;
    return -1;
}
#if defined(__linux__)
int __wrap___vsnprintf_chk(char *buffer, size_t length, int flag, size_t object_size,
                           const char *format, va_list args)
{
    (void)flag;
    (void)object_size;
    return __wrap_vsnprintf(buffer, length, format, args);
}
int __wrap___snprintf_chk(char *buffer, size_t length, int flag, size_t object_size,
                          const char *format, ...)
{
    (void)buffer;
    (void)length;
    (void)flag;
    (void)object_size;
    (void)format;
    format_call_count++;
    return -1;
}
#endif
#endif

static void test_values(void)
{
    BSPLogState_t state;
    memset(&state, 0xA5, sizeof(state));
    TEST_CHECK(BSPLogGetState(&state) == BSP_LOG_STATUS_NOT_INITIALIZED);
    TEST_CHECK(((const uint8_t *)&state)[0] == 0xA5u);
    BSPLogInit();

    TEST_CHECK(BSPLogSubmit(EV_MODULES_SAFETY_ROBOT_SAFETY_C_02, NULL, 0u) == BSP_LOG_STATUS_QUEUED);
    TEST_CHECK(BSPLogSubmit(EV_MODULES_TASK_MONITOR_TASK_MONITOR_C_02, NULL, 0u) == BSP_LOG_STATUS_BAD_ARGUMENT);
    TEST_CHECK(BSPLogGetState(&state) == BSP_LOG_STATUS_OK);
    TEST_CHECK(state.queue_depth == 1u && state.first_fault_sequence == 1u);

    char text[64];
    memset(text, 'a', sizeof(text));
    BSPLogField_t field = BSP_LOG_FIELD_TEXT(text, sizeof(text));
    TEST_CHECK(BSPLogSubmit(EV_MODULES_TASK_MONITOR_TASK_MONITOR_C_02, &field, 1u) == BSP_LOG_STATUS_QUEUED);
    memset(text, 'z', sizeof(text));
    TEST_CHECK(BSPLogProcessPending(1u) == BSP_LOG_STATUS_PROCESSED);
    TEST_CHECK(output_count == 1u);
    TEST_CHECK(strstr(output[0], "IMU数据无效") != NULL);
    TEST_CHECK(BSPLogGetState(&state) == BSP_LOG_STATUS_OK);
    TEST_CHECK(state.shortened_text_fields == 1u && state.queue_depth == 1u);
    TEST_CHECK(BSPLogProcessPending(1u) == BSP_LOG_STATUS_PROCESSED);
    TEST_CHECK(output_count == 2u);
    TEST_CHECK(strstr(output[1], "任务名=aaaaaaaa") != NULL);
    TEST_CHECK(strstr(output[1], "text-shortened") != NULL);

    BSPLogHistoryRecord_t history;
    TEST_CHECK(BSPLogGetHistory(2u, &history) == BSP_LOG_STATUS_OK);
    TEST_CHECK(history.payload_length == BSP_LOG_PAYLOAD_MAX - 46u);
    TEST_CHECK((history.flags & 1u) != 0u);

    interrupt_context = 1u;
    TEST_CHECK(BSPLogSubmit(EV_MODULES_SAFETY_ROBOT_SAFETY_C_02, NULL, 0u) == BSP_LOG_STATUS_BAD_CONTEXT);
    interrupt_context = 0u;

    fail_next_write = 1u;
    TEST_CHECK(BSPLogSubmit(EV_BSP_WATCHDOG_BSP_WATCHDOG_C_01, NULL, 0u) == BSP_LOG_STATUS_QUEUED);
    TEST_CHECK(BSPLogProcessPending(1u) == BSP_LOG_STATUS_PROCESSED);
    TEST_CHECK(BSPLogGetState(&state) == BSP_LOG_STATUS_OK);
    TEST_CHECK(state.output_failures == 1u && state.queue_depth == 0u);
    TEST_CHECK(BSPLogGetHistory(3u, &history) == BSP_LOG_STATUS_OK);
    TEST_CHECK(format_call_count == 0u);
}

static void test_history(void)
{
    BSPLogInit();
    tick_ms = UINT32_MAX - 3u;
    TEST_CHECK(BSPLogSubmit(EV_MODULES_SAFETY_ROBOT_SAFETY_C_02, NULL, 0u) == BSP_LOG_STATUS_QUEUED);
    TEST_CHECK(BSPLogSubmit(EV_MODULES_SAFETY_ROBOT_SAFETY_C_02, NULL, 0u) == BSP_LOG_STATUS_MERGED);
    BSPLogHistoryRecord_t history;
    TEST_CHECK(BSPLogGetHistory(1u, &history) == BSP_LOG_STATUS_OK);
    TEST_CHECK(history.repeat_count == 2u && history.first_ms == UINT32_MAX - 3u);
    TEST_CHECK(history.last_ms == UINT32_MAX - 3u);

    char text[8];
    BSPLogField_t field;
    for (uint32_t i = 0u; i < 20u; ++i)
    {
        text[0] = (char)('A' + (i % 26u));
        text[1] = (char)('a' + (i / 26u));
        field = BSP_LOG_FIELD_TEXT(text, 2u);
        TEST_CHECK(BSPLogSubmit(EV_MODULES_TASK_MONITOR_TASK_MONITOR_C_02,
                                &field, 1u) == BSP_LOG_STATUS_QUEUED);
    }

    /* 最近16条已覆盖序号1；独立保存的首次故障仍可读取。 */
    TEST_CHECK(BSPLogGetHistory(1u, &history) == BSP_LOG_STATUS_OK);
    TEST_CHECK(history.event_id == EV_MODULES_SAFETY_ROBOT_SAFETY_C_02);
    TEST_CHECK(BSPLogGetHistory(2u, &history) == BSP_LOG_STATUS_NOT_FOUND);
    BSPLogState_t state;
    TEST_CHECK(BSPLogGetState(&state) == BSP_LOG_STATUS_OK);
    TEST_CHECK(state.merged == 1u && state.history_count == BSP_LOG_HISTORY_CAPACITY);
}

static void test_sequence_wrap(void)
{
    BSPLogInit();
    tick_ms = UINT32_MAX - 4u;
    BSPLogTestSetNextSequence(UINT32_MAX);
    TEST_CHECK(BSPLogSubmit(EV_MODULES_SAFETY_ROBOT_SAFETY_C_02, NULL, 0u) == BSP_LOG_STATUS_QUEUED);
    tick_ms = 12u;
    TEST_CHECK(BSPLogSubmit(EV_BSP_WATCHDOG_BSP_WATCHDOG_C_01, NULL, 0u) == BSP_LOG_STATUS_QUEUED);

    BSPLogHistoryRecord_t history;
    TEST_CHECK(BSPLogGetHistory(UINT32_MAX, &history) == BSP_LOG_STATUS_OK);
    TEST_CHECK(history.first_ms == UINT32_MAX - 4u);
    TEST_CHECK(BSPLogGetHistory(1u, &history) == BSP_LOG_STATUS_OK);
    TEST_CHECK(history.first_ms == 12u);
}

static void test_queue(void)
{
    BSPLogInit();
#if MC02_LOG_COMPILED_MAX_LEVEL >= 3
    TEST_CHECK(BSPLogSetSourceLevel(SRC_BSP_USB_BSP_USB_C, BSP_LOG_LEVEL_VERBOSE) == BSP_LOG_STATUS_OK);
    for (uint32_t i = 0u; i < BSP_LOG_NORMAL_QUEUE_LIMIT; ++i)
    {
        tick_ms = i * 50u;
        BSPLogField_t normal = BSP_LOG_FIELD_U32(i);
        TEST_CHECK(BSPLogSubmit(EV_BSP_USB_BSP_USB_C_01, &normal, 1u) == BSP_LOG_STATUS_QUEUED);
    }
    tick_ms = 1200u;
    BSPLogField_t full_normal = BSP_LOG_FIELD_U32(99u);
    TEST_CHECK(BSPLogSubmit(EV_BSP_USB_BSP_USB_C_01, &full_normal, 1u) == BSP_LOG_STATUS_FULL);

    for (int32_t i = 0; i < (int32_t)BSP_LOG_QUEUE_CAPACITY; ++i)
    {
        BSPLogField_t reason = BSP_LOG_FIELD_I32(i);
        BSPLogStatus_t status = BSPLogSubmit(EV_MODULES_SAFETY_ROBOT_SAFETY_C_04, &reason, 1u);
        TEST_CHECK(status == BSP_LOG_STATUS_QUEUED);
    }
    BSPLogState_t state;
    TEST_CHECK(BSPLogGetState(&state) == BSP_LOG_STATUS_OK);
    TEST_CHECK(state.queue_depth == BSP_LOG_QUEUE_CAPACITY);
    TEST_CHECK(state.normal_queue_depth == 0u);
    TEST_CHECK(state.evicted_normal == BSP_LOG_NORMAL_QUEUE_LIMIT);

    BSPLogField_t retained = BSP_LOG_FIELD_I32(1000);
    TEST_CHECK(BSPLogSubmit(EV_MODULES_SAFETY_ROBOT_SAFETY_C_04, &retained, 1u) == BSP_LOG_STATUS_RETAINED);
    TEST_CHECK(BSPLogGetState(&state) == BSP_LOG_STATUS_OK);
    TEST_CHECK(state.queue_depth == BSP_LOG_QUEUE_CAPACITY && state.retained_only == 1u);
#else
    for (int32_t i = 0; i < (int32_t)BSP_LOG_QUEUE_CAPACITY; ++i)
    {
        BSPLogField_t reason = BSP_LOG_FIELD_I32(i);
        TEST_CHECK(BSPLogSubmit(EV_MODULES_SAFETY_ROBOT_SAFETY_C_04, &reason, 1u) == BSP_LOG_STATUS_QUEUED);
    }
    BSPLogField_t retained = BSP_LOG_FIELD_I32(1000);
    TEST_CHECK(BSPLogSubmit(EV_MODULES_SAFETY_ROBOT_SAFETY_C_04, &retained, 1u) == BSP_LOG_STATUS_RETAINED);
    BSPLogState_t state;
    TEST_CHECK(BSPLogGetState(&state) == BSP_LOG_STATUS_OK);
    TEST_CHECK(state.queue_depth == BSP_LOG_QUEUE_CAPACITY && state.normal_queue_depth == 0u);
    TEST_CHECK(state.retained_only == 1u && state.queue_full == 1u);
    TEST_CHECK(BSPLogGetHistory(state.first_fault_sequence, &(BSPLogHistoryRecord_t){0}) == BSP_LOG_STATUS_OK);
#endif
}

static void make_catalog_fields(const char *types, BSPLogField_t fields[BSP_LOG_MAX_FIELDS], uint8_t *count)
{
    static char sample_text[BSP_LOG_TEXT_MAX + 8u];
    memset(sample_text, 'q', sizeof(sample_text));
    *count = (uint8_t)strlen(types);
    for (uint8_t i = 0u; i < *count; ++i)
    {
        switch (types[i])
        {
        case 'I':
            fields[i] = BSP_LOG_FIELD_I32(-123456);
            break;
        case 'F':
            fields[i] = BSP_LOG_FIELD_F32(1.25f);
            break;
        case 'T':
            fields[i] = BSP_LOG_FIELD_TEXT(sample_text, sizeof(sample_text));
            break;
        case 'H':
        case 'U':
            fields[i] = BSP_LOG_FIELD_U32(0x12345678u);
            break;
        default:
            TEST_CHECK(0);
        }
    }
}

static void test_catalog(void)
{
    BSPLogInit();
    BSPLogField_t fields[BSP_LOG_MAX_FIELDS];
    uint32_t processed = 0u;
    uint32_t filtered = 0u;
    for (size_t row = 0u; row < sizeof(catalog) / sizeof(catalog[0]); ++row)
    {
        TEST_CHECK(((uint32_t)catalog[row].id >> 8u) == (uint32_t)catalog[row].source);
        size_t type_count = strlen(catalog[row].types);
        size_t label_count = catalog[row].labels[0] == '\0' ? 0u : 1u;
        size_t unit_count = catalog[row].units[0] == '\0' ? 0u : 1u;
        for (const char *cursor = catalog[row].labels; *cursor != '\0'; ++cursor)
            label_count += (*cursor == '|') ? 1u : 0u;
        for (const char *cursor = catalog[row].units; *cursor != '\0'; ++cursor)
            unit_count += (*cursor == '|') ? 1u : 0u;
        if ((catalog[row].labels[0] != '\0' && type_count != label_count) ||
            (catalog[row].units[0] != '\0' && type_count != unit_count))
        {
            (void)fprintf(stderr, "catalog metadata mismatch: id=0x%04x fields=%zu labels=%zu units=%zu\n",
                          (unsigned)catalog[row].id, type_count, label_count, unit_count);
            TEST_CHECK(0);
        }
        for (size_t other = row + 1u; other < sizeof(catalog) / sizeof(catalog[0]); ++other)
            TEST_CHECK(catalog[row].id != catalog[other].id);

        uint8_t count;
        make_catalog_fields(catalog[row].types, fields, &count);
        tick_ms += 50u;
        BSPLogStatus_t status = BSPLogSubmit(catalog[row].id, fields, count);
        if (catalog[row].category == LOG_CATEGORY_NORMAL)
        {
            TEST_CHECK(status == BSP_LOG_STATUS_FILTERED);
            filtered++;
        }
        else
        {
            TEST_CHECK(status == BSP_LOG_STATUS_QUEUED);
            TEST_CHECK(BSPLogProcessPending(1u) == BSP_LOG_STATUS_PROCESSED);
            processed++;
        }
    }
    TEST_CHECK(output_count == processed);
    BSPLogState_t state;
    TEST_CHECK(BSPLogGetState(&state) == BSP_LOG_STATUS_OK);
    TEST_CHECK(state.filtered == filtered && filtered > 0u);
    TEST_CHECK(format_call_count == 0u);
}

static void test_levels(void)
{
    BSPLogInit();
    BSPLogLevel_t level = BSP_LOG_LEVEL_OFF;
    TEST_CHECK(BSPLogGetSourceLevel(SRC_BSP_USB_BSP_USB_C, &level) == BSP_LOG_STATUS_OK);
#if MC02_LOG_COMPILED_MAX_LEVEL >= BSP_LOG_COMPILED_LEVEL_STATUS
    TEST_CHECK(level == BSP_LOG_LEVEL_STATUS);
#else
    TEST_CHECK(level == BSP_LOG_LEVEL_FAULT);
#endif
    TEST_CHECK(BSPLogGetSourceLevel((BSPLogSourceId_t)31u, &level) == BSP_LOG_STATUS_BAD_SOURCE);

    BSPLogField_t normal = BSP_LOG_FIELD_U32(17u);
    TEST_CHECK(BSPLogSubmit(EV_BSP_USB_BSP_USB_C_01, &normal, 1u) == BSP_LOG_STATUS_FILTERED);
    TEST_CHECK(BSPLogProcessPending(1u) == BSP_LOG_STATUS_EMPTY);
    TEST_CHECK(format_call_count == 0u);

#if MC02_LOG_COMPILED_MAX_LEVEL >= 3
    TEST_CHECK(BSPLogSetSourceLevel(SRC_BSP_USB_BSP_USB_C, BSP_LOG_LEVEL_VERBOSE) == BSP_LOG_STATUS_OK);
    TEST_CHECK(BSPLogGetSourceLevel(SRC_BSP_USB_BSP_USB_C, &level) == BSP_LOG_STATUS_OK);
    TEST_CHECK(level == BSP_LOG_LEVEL_VERBOSE);
    TEST_CHECK(BSPLogGetSourceLevel(SRC_BSP_CAN_BSP_CAN_C, &level) == BSP_LOG_STATUS_OK);
    TEST_CHECK(level == BSP_LOG_LEVEL_STATUS);
    TEST_CHECK(BSPLogSubmit(EV_BSP_USB_BSP_USB_C_01, &normal, 1u) == BSP_LOG_STATUS_QUEUED);
    TEST_CHECK(BSPLogProcessPending(1u) == BSP_LOG_STATUS_PROCESSED);
    TEST_CHECK(output_count == 1u && strstr(output[0], "USB虚拟串口接收队列丢帧") != NULL);
#else
    TEST_CHECK(BSPLogSetSourceLevel(SRC_BSP_USB_BSP_USB_C, BSP_LOG_LEVEL_VERBOSE) ==
               BSP_LOG_STATUS_LEVEL_ABOVE_COMPILED);
    TEST_CHECK(BSPLogGetSourceLevel(SRC_BSP_USB_BSP_USB_C, &level) == BSP_LOG_STATUS_OK);
#if MC02_LOG_COMPILED_MAX_LEVEL >= BSP_LOG_COMPILED_LEVEL_STATUS
    TEST_CHECK(level == BSP_LOG_LEVEL_STATUS);
#else
    TEST_CHECK(level == BSP_LOG_LEVEL_FAULT);
#endif
    TEST_CHECK(BSPLogSubmit(EV_BSP_USB_BSP_USB_C_01, &normal, 1u) == BSP_LOG_STATUS_FILTERED);
#endif

    TEST_CHECK(BSPLogSetSourceLevel(SRC_BSP_USB_BSP_USB_C, (BSPLogLevel_t)9) ==
               BSP_LOG_STATUS_BAD_ARGUMENT);
    TEST_CHECK(BSPLogGetSourceLevel(SRC_BSP_USB_BSP_USB_C, NULL) == BSP_LOG_STATUS_BAD_ARGUMENT);
    TEST_CHECK(BSPLogSetSourceLevel(SRC_MODULES_SAFETY_ROBOT_SAFETY_C,
                                    BSP_LOG_LEVEL_OFF) == BSP_LOG_STATUS_OK);
    TEST_CHECK(BSPLogSubmit(EV_MODULES_SAFETY_ROBOT_SAFETY_C_02, NULL, 0u) ==
               BSP_LOG_STATUS_FILTERED);
    BSPLogState_t state;
    TEST_CHECK(BSPLogGetState(&state) == BSP_LOG_STATUS_OK);
    TEST_CHECK(state.first_fault_sequence != 0u && state.queue_depth == 0u);
    BSPLogHistoryRecord_t retained;
    TEST_CHECK(BSPLogGetHistory(state.first_fault_sequence, &retained) == BSP_LOG_STATUS_OK);
    interrupt_context = 1u;
    TEST_CHECK(BSPLogSetSourceLevel(SRC_BSP_USB_BSP_USB_C, BSP_LOG_LEVEL_FAULT) ==
               BSP_LOG_STATUS_BAD_CONTEXT);
    interrupt_context = 0u;
}

static void test_diagnostic(void)
{
    TEST_CHECK(BSPLogRegisterHealthSnapshotHandler(health_snapshot_reply) ==
               BSP_LOG_STATUS_NOT_INITIALIZED);
    BSPLogInit();
    TEST_CHECK(diagnostic_receive != NULL);
    TEST_CHECK(BSPLogRegisterHealthSnapshotHandler(NULL) == BSP_LOG_STATUS_BAD_ARGUMENT);
    interrupt_context = 1u;
    TEST_CHECK(BSPLogRegisterHealthSnapshotHandler(health_snapshot_reply) ==
               BSP_LOG_STATUS_BAD_CONTEXT);
    interrupt_context = 0u;
    scheduler_running = 1u;
    TEST_CHECK(BSPLogRegisterHealthSnapshotHandler(health_snapshot_reply) ==
               BSP_LOG_STATUS_BAD_CONTEXT);
    scheduler_running = 0u;
    TEST_CHECK(BSPLogRegisterHealthSnapshotHandler(health_snapshot_reply) == BSP_LOG_STATUS_OK);
    TEST_CHECK(BSPLogRegisterHealthSnapshotHandler(health_snapshot_reply) ==
               BSP_LOG_STATUS_HANDLER_ALREADY_REGISTERED);
#if MC02_LOG_COMPILED_MAX_LEVEL >= 3
    TEST_CHECK(BSPLogSetSourceLevel(SRC_BSP_USB_BSP_USB_C, BSP_LOG_LEVEL_VERBOSE) == BSP_LOG_STATUS_OK);
#else
    TEST_CHECK(BSPLogSetSourceLevel(SRC_BSP_USB_BSP_USB_C, BSP_LOG_LEVEL_VERBOSE) ==
               BSP_LOG_STATUS_LEVEL_ABOVE_COMPILED);
#endif
    BSPLogField_t field = BSP_LOG_FIELD_U32(5u);
    BSPLogStatus_t submit = BSPLogSubmit(EV_BSP_USB_BSP_USB_C_01, &field, 1u);
#if MC02_LOG_COMPILED_MAX_LEVEL >= 3
    TEST_CHECK(submit == BSP_LOG_STATUS_QUEUED);
    TEST_CHECK(BSPLogProcessPending(1u) == BSP_LOG_STATUS_PROCESSED);
#else
    TEST_CHECK(submit == BSP_LOG_STATUS_FILTERED);
    TEST_CHECK(BSPLogProcessPending(1u) == BSP_LOG_STATUS_EMPTY);
#endif
    /* 日志事件只走RTT，诊断串口不镜像日志帧。 */
    TEST_CHECK(diagnostic_frame_count == 0u);

    uint8_t payload[2] = {SRC_BSP_USB_BSP_USB_C, BSP_LOG_LEVEL_STATUS};
    uint8_t request[BSP_LOG_DIAG_REQUEST_MAX];
    size_t request_length = make_diagnostic_request(BSP_LOG_DIAG_SET_LEVEL, 42u,
                                                    payload, sizeof(payload), request);
    inject_diagnostic_bytes(request, 4u);
    BSPLogLevel_t level = BSP_LOG_LEVEL_OFF;
    TEST_CHECK(BSPLogGetSourceLevel(SRC_BSP_USB_BSP_USB_C, &level) == BSP_LOG_STATUS_OK);
#if MC02_LOG_COMPILED_MAX_LEVEL >= 3
    TEST_CHECK(level == BSP_LOG_LEVEL_VERBOSE);
#elif MC02_LOG_COMPILED_MAX_LEVEL >= BSP_LOG_COMPILED_LEVEL_STATUS
    TEST_CHECK(level == BSP_LOG_LEVEL_STATUS);
#else
    TEST_CHECK(level == BSP_LOG_LEVEL_FAULT);
#endif
    inject_diagnostic_bytes(request + 4u, request_length - 4u);
    TEST_CHECK(BSPLogGetSourceLevel(SRC_BSP_USB_BSP_USB_C, &level) == BSP_LOG_STATUS_OK);
#if MC02_LOG_COMPILED_MAX_LEVEL >= BSP_LOG_COMPILED_LEVEL_STATUS
    TEST_CHECK(level == BSP_LOG_LEVEL_STATUS);
#else
    TEST_CHECK(level == BSP_LOG_LEVEL_FAULT);
#endif
    TEST_CHECK(diagnostic_frame_count == 1u);
    const uint8_t *reply = diagnostic_frames[0];
    TEST_CHECK(reply[3] == (uint8_t)(BSP_LOG_DIAG_SET_LEVEL | BSP_LOG_DIAG_REPLY_BIT));
    TEST_CHECK(reply[4] == 42u && diagnostic_frame_crc_valid(reply, diagnostic_lengths[0]));
#if MC02_LOG_COMPILED_MAX_LEVEL >= BSP_LOG_COMPILED_LEVEL_STATUS
    TEST_CHECK(reply[BSP_LOG_DIAG_HEADER_SIZE] == BSP_LOG_STATUS_OK);
    TEST_CHECK(reply[BSP_LOG_DIAG_HEADER_SIZE + 2u] == BSP_LOG_LEVEL_STATUS);
#else
    TEST_CHECK(reply[BSP_LOG_DIAG_HEADER_SIZE] == BSP_LOG_STATUS_LEVEL_ABOVE_COMPILED);
    TEST_CHECK(reply[BSP_LOG_DIAG_HEADER_SIZE + 2u] == BSP_LOG_LEVEL_FAULT);
#endif

    payload[1] = BSP_LOG_LEVEL_VERBOSE;
    request_length = make_diagnostic_request(BSP_LOG_DIAG_SET_LEVEL, 44u,
                                             payload, sizeof(payload), request);
    inject_diagnostic_bytes(request, request_length);
    TEST_CHECK(diagnostic_frame_count == 2u);
    reply = diagnostic_frames[1];
#if MC02_LOG_COMPILED_MAX_LEVEL >= 3
    TEST_CHECK(reply[BSP_LOG_DIAG_HEADER_SIZE] == BSP_LOG_STATUS_OK);
    TEST_CHECK(BSPLogGetSourceLevel(SRC_BSP_USB_BSP_USB_C, &level) == BSP_LOG_STATUS_OK);
    TEST_CHECK(level == BSP_LOG_LEVEL_VERBOSE);
#else
    TEST_CHECK(reply[BSP_LOG_DIAG_HEADER_SIZE] == BSP_LOG_STATUS_LEVEL_ABOVE_COMPILED);
    TEST_CHECK(BSPLogGetSourceLevel(SRC_BSP_USB_BSP_USB_C, &level) == BSP_LOG_STATUS_OK);
#if MC02_LOG_COMPILED_MAX_LEVEL >= BSP_LOG_COMPILED_LEVEL_STATUS
    TEST_CHECK(level == BSP_LOG_LEVEL_STATUS);
#else
    TEST_CHECK(level == BSP_LOG_LEVEL_FAULT);
#endif
#endif

    uint8_t source = SRC_BSP_USB_BSP_USB_C;
    request_length = make_diagnostic_request(BSP_LOG_DIAG_GET_LEVEL, 43u, &source, 1u, request);
    inject_diagnostic_bytes(request, request_length);
    TEST_CHECK(diagnostic_frame_count == 3u);
    reply = diagnostic_frames[2];
    TEST_CHECK(reply[3] == (uint8_t)(BSP_LOG_DIAG_GET_LEVEL | BSP_LOG_DIAG_REPLY_BIT));
    TEST_CHECK(reply[4] == 43u && diagnostic_frame_crc_valid(reply, diagnostic_lengths[2]));
#if MC02_LOG_COMPILED_MAX_LEVEL >= 3
    TEST_CHECK(reply[BSP_LOG_DIAG_HEADER_SIZE + 2u] == BSP_LOG_LEVEL_VERBOSE);
#else
#if MC02_LOG_COMPILED_MAX_LEVEL >= BSP_LOG_COMPILED_LEVEL_STATUS
    TEST_CHECK(reply[BSP_LOG_DIAG_HEADER_SIZE + 2u] == BSP_LOG_LEVEL_STATUS);
#else
    TEST_CHECK(reply[BSP_LOG_DIAG_HEADER_SIZE + 2u] == BSP_LOG_LEVEL_FAULT);
#endif
#endif

    uint32_t output_count_before_health = output_count;
    request_length = make_diagnostic_request(BSP_LOG_DIAG_GET_HEALTH, 42u, NULL, 0u, request);
    const uint8_t fixed_health_request[] = {0xD3u, 0x6Cu, 0x01u, 0x03u,
                                            0x2Au, 0x00u, 0x6Du, 0x2Du};
    TEST_CHECK(request_length == sizeof(fixed_health_request));
    TEST_CHECK(memcmp(request, fixed_health_request, sizeof(fixed_health_request)) == 0);
    inject_diagnostic_bytes(request, request_length);
    TEST_CHECK(diagnostic_frame_count == 4u);
    reply = diagnostic_frames[3];
    TEST_CHECK(reply[3] == (uint8_t)(BSP_LOG_DIAG_GET_HEALTH | BSP_LOG_DIAG_REPLY_BIT));
    TEST_CHECK(reply[4] == 42u && diagnostic_lengths[3] == BSP_LOG_DIAGNOSTIC_TX_FRAME_MAX);
    TEST_CHECK(diagnostic_frame_crc_valid(reply, diagnostic_lengths[3]));
    TEST_CHECK(reply[BSP_LOG_DIAG_HEADER_SIZE] == 0xA0u);
    TEST_CHECK(reply[BSP_LOG_DIAG_HEADER_SIZE + BSP_LOG_DIAGNOSTIC_REPLY_PAYLOAD_MAX - 1u] == 0xA7u);
    TEST_CHECK(health_handler_calls == 1u);
    TEST_CHECK(output_count == output_count_before_health); /* 健康请求不把日志转到诊断串口。 */

    health_handler_length = 0u;
    request_length = make_diagnostic_request(BSP_LOG_DIAG_GET_HEALTH, 47u, NULL, 0u, request);
    inject_diagnostic_bytes(request, request_length);
    TEST_CHECK(diagnostic_frame_count == 5u);
    reply = diagnostic_frames[4];
    TEST_CHECK(reply[4] == 47u && reply[BSP_LOG_DIAG_HEADER_SIZE] == BSP_LOG_STATUS_BAD_ARGUMENT);

    request_length = make_diagnostic_request(4u, 48u, NULL, 0u, request);
    inject_diagnostic_bytes(request, request_length);
    TEST_CHECK(diagnostic_frame_count == 6u);
    reply = diagnostic_frames[5];
    TEST_CHECK(reply[BSP_LOG_DIAG_HEADER_SIZE] == BSP_LOG_STATUS_BAD_ARGUMENT);
    request[request_length - 1u] ^= 0x80u;
    inject_diagnostic_bytes(request, request_length);
    TEST_CHECK(diagnostic_frame_count == 6u);
    fail_next_diagnostic_submit = 1u;
    request_length = make_diagnostic_request(BSP_LOG_DIAG_GET_LEVEL, 49u,
                                             &source, 1u, request);
    inject_diagnostic_bytes(request, request_length);
    TEST_CHECK(diagnostic_frame_count == 6u);
    BSPLogState_t state;
    TEST_CHECK(BSPLogGetState(&state) == BSP_LOG_STATUS_OK);
    TEST_CHECK(state.diagnostic_crc_errors == 1u);
#if MC02_LOG_COMPILED_MAX_LEVEL >= 3
    TEST_CHECK(state.diagnostic_command_errors == 2u);
#elif MC02_LOG_COMPILED_MAX_LEVEL >= BSP_LOG_COMPILED_LEVEL_STATUS
    TEST_CHECK(state.diagnostic_command_errors == 3u);
#else
    TEST_CHECK(state.diagnostic_command_errors == 4u);
#endif
    TEST_CHECK(state.diagnostic_response_dropped == 1u);
    TEST_CHECK(state.diagnostic_tx_accepted == diagnostic_port_state.accepted);
    TEST_CHECK(state.diagnostic_tx_rejected == 1u);
}

#if defined(LOG_TOPIC_DIAGNOSTIC_TEST)
static uint8_t chassis_valid;
static unsigned chassis_reads;

uint8_t Chassis_GetMotionFeedback(ChassisVelocityFeedback_t *speed, ChassisOdometryFeedback_t *odometry)
{
    ++chassis_reads; // 确认一份合法诊断请求只读一次。
    *speed = (chassis_valid & 1u) ? (ChassisVelocityFeedback_t){{1.0f, -2.0f, 0.5f}, 0x78563412u}
                                  : (ChassisVelocityFeedback_t){0};
    *odometry = (chassis_valid & 2u) ? (ChassisOdometryFeedback_t){{0.0f, 1.5f, -0.5f}, 9u, 2u}
                                     : (ChassisOdometryFeedback_t){0};
    return chassis_valid;
}

static void test_chassis_motion(void)
{
    BSPLogInit();
    uint8_t request[BSP_LOG_DIAG_REQUEST_MAX];
    size_t length = make_diagnostic_request(5u, 71u, NULL, 0u, request); // 主机发送无负载的底盘查询。
    inject_diagnostic_bytes(request, length);
    TEST_CHECK(chassis_reads == 0u && diagnostic_frame_count == 1u); // 未登记的固件拒绝此查询。
    TEST_CHECK(diagnostic_frames[0][5] == 1u && diagnostic_frames[0][6] == BSP_LOG_STATUS_BAD_ARGUMENT);
    TEST_CHECK(ChassisMotionDiagnosticInit() == BSP_LOG_STATUS_OK);
    TEST_CHECK(ChassisMotionDiagnosticInit() == BSP_LOG_STATUS_HANDLER_ALREADY_REGISTERED);

    chassis_valid = 3u;
    inject_diagnostic_bytes(request, length);
    TEST_CHECK(chassis_reads == 1u && diagnostic_frame_count == 2u);
    const uint8_t *reply = diagnostic_frames[1];
    const uint8_t expected[] = {
        1u, 3u, // 版本和两个有效位。
        0x12u, 0x34u, 0x56u, 0x78u, // 速度来源时刻。
        0u, 0u, 0x80u, 0x3fu, // 前向 1 m/s。
        0u, 0u, 0u, 0xc0u, // 左向 -2 m/s。
        0u, 0u, 0u, 0x3fu, // 旋转 0.5 rad/s。
        9u, 0u, 0u, 0u, // 位姿来源时刻。
        2u, 0u, 0u, 0u, // 本地段号。
        0u, 0u, 0u, 0u, // 前向位移有效且为零。
        0u, 0u, 0xc0u, 0x3fu, // 左向位移 1.5 m。
        0u, 0u, 0u, 0xbfu, // 朝向 -0.5 rad。
    };
    TEST_CHECK(reply[3] == 0x85u && reply[4] == 71u && reply[5] == sizeof(expected));
    TEST_CHECK(diagnostic_frame_crc_valid(reply, diagnostic_lengths[1]));
    TEST_CHECK(memcmp(reply + BSP_LOG_DIAG_HEADER_SIZE, expected, sizeof(expected)) == 0);

    chassis_valid = 1u;
    inject_diagnostic_bytes(request, length);
    TEST_CHECK(chassis_reads == 2u && diagnostic_frame_count == 3u);
    reply = diagnostic_frames[2] + BSP_LOG_DIAG_HEADER_SIZE;
    TEST_CHECK(reply[1] == 1u && memcmp(reply + 2u, expected + 2u, 16u) == 0);
    TEST_CHECK(memcmp(reply + 18u, (const uint8_t[20]){0}, 20u) == 0); // 里程计关闭或无效时保留速度。

    chassis_valid = 0u;
    inject_diagnostic_bytes(request, length);
    TEST_CHECK(chassis_reads == 3u && diagnostic_frame_count == 4u);
    TEST_CHECK(memcmp(diagnostic_frames[3] + BSP_LOG_DIAG_HEADER_SIZE,
                      (const uint8_t[BSP_LOG_DIAG_CHASSIS_MOTION_REPLY_SIZE]){1u},
                      BSP_LOG_DIAG_CHASSIS_MOTION_REPLY_SIZE) == 0); // 无反馈时保留格式版本，其余字节清零。

    request[length - 1u] ^= 1u; // 坏 CRC 不得读取底盘。
    inject_diagnostic_bytes(request, length);
    TEST_CHECK(chassis_reads == 3u && diagnostic_frame_count == 4u);
    const uint8_t unexpected_payload = 0u;
    length = make_diagnostic_request(5u, 72u, &unexpected_payload, 1u, request);
    inject_diagnostic_bytes(request, length);
    TEST_CHECK(chassis_reads == 3u && diagnostic_frame_count == 5u); // 有负载的请求同样不读取。
    TEST_CHECK(diagnostic_frames[4][5] == 1u && diagnostic_frames[4][6] == BSP_LOG_STATUS_BAD_ARGUMENT);
}
#endif

static void test_diagnostic_unavailable(void)
{
    diagnostic_available = 0u;
    BSPLogInit();
    BSPLogState_t state;
    TEST_CHECK(BSPLogGetState(&state) == BSP_LOG_STATUS_OK);
    TEST_CHECK(state.backend_available == 1u && state.diagnostic_uart_available == 0u);
    TEST_CHECK(BSPLogSubmit(EV_MODULES_SAFETY_ROBOT_SAFETY_C_02, NULL, 0u) ==
               BSP_LOG_STATUS_QUEUED);
    TEST_CHECK(BSPLogProcessPending(1u) == BSP_LOG_STATUS_PROCESSED);
    TEST_CHECK(output_count == 1u);
}

#if defined(LOG_TOPIC_DIAGNOSTIC_TEST)
static void test_topic_diagnostics(void)
{
    static const MessageTopicDescriptor_t descriptors[] = {
        {0x1234u, sizeof(uint32_t), 100u, 1u, MESSAGE_DELIVERY_SNAPSHOT,
         MESSAGE_OVERFLOW_REPLACE_OLDEST, MESSAGE_CLOCK_LOCAL, 1u, 6u, 1u},
        {0x5678u, sizeof(uint32_t), 25u, 2u, MESSAGE_DELIVERY_EVENT_FIFO,
         MESSAGE_OVERFLOW_REJECT_NEWEST, MESSAGE_CLOCK_LOCAL, 1u, 4u, 1u},
        {0x9ABCu, sizeof(uint32_t), 25u, 1u, MESSAGE_DELIVERY_SNAPSHOT,
         MESSAGE_OVERFLOW_REPLACE_OLDEST, MESSAGE_CLOCK_LOCAL, 1u, 8u, 0u},
    };
    TEST_CHECK(RobotTopicsDiagnosticInit() == BSP_LOG_STATUS_NOT_INITIALIZED);
    BSPLogInit();
    TEST_CHECK(MessageCenterInit(descriptors, sizeof(descriptors) / sizeof(descriptors[0])) ==
               MESSAGE_OK);
    MessagePublisher_t *snapshot_pub = MessagePublisherRegister(0x1234u, 1u);
    MessageSubscriber_t *snapshot_sub = MessageSubscriberRegister(0x1234u, 2u);
    MessageSubscriber_t *snapshot_sub_second = MessageSubscriberRegister(0x1234u, 3u);
    MessagePublisher_t *event_pub = MessagePublisherRegister(0x5678u, 1u);
    MessageSubscriber_t *event_sub = MessageSubscriberRegister(0x5678u, 3u);
    TEST_CHECK(snapshot_pub != NULL && snapshot_sub != NULL && snapshot_sub_second != NULL &&
               event_pub != NULL && event_sub != NULL);
    TEST_CHECK(RobotTopicsDiagnosticInit() == BSP_LOG_STATUS_OK);
    TEST_CHECK(RobotTopicsDiagnosticInit() == BSP_LOG_STATUS_HANDLER_ALREADY_REGISTERED);

    tick_ms = 120u;
    uint32_t value = 1u;
    TEST_CHECK(MessagePublishAt(snapshot_pub, &value, 110u, 110u, 110u,
                                MESSAGE_CLOCK_LOCAL) == MESSAGE_OK);
    value = 2u;
    TEST_CHECK(MessagePublishAt(snapshot_pub, &value, 111u, 111u, 111u,
                                MESSAGE_CLOCK_LOCAL) == MESSAGE_OK);
    value = 10u;
    TEST_CHECK(MessagePublishAt(event_pub, &value, 100u, 100u, 100u,
                                MESSAGE_CLOCK_LOCAL) == MESSAGE_OK);
    value = 11u;
    TEST_CHECK(MessagePublishAt(event_pub, &value, 101u, 101u, 101u,
                                MESSAGE_CLOCK_LOCAL) == MESSAGE_OK);
    value = 12u;
    TEST_CHECK(MessagePublishAt(event_pub, &value, 102u, 102u, 102u,
                                MESSAGE_CLOCK_LOCAL) == MESSAGE_ERR_CAPACITY);

    const uint8_t requested_index = 0u;
    uint8_t request[BSP_LOG_DIAG_REQUEST_MAX];
    size_t request_length = make_diagnostic_request(
        BSP_LOG_DIAG_GET_TOPIC_DIAGNOSTICS, 91u, &requested_index, 1u, request);
    inject_diagnostic_bytes(request, 3u);
    TEST_CHECK(diagnostic_frame_count == 0u);
    inject_diagnostic_bytes(request + 3u, request_length - 3u);
    TEST_CHECK(diagnostic_frame_count == 1u);
    const uint8_t *frame = diagnostic_frames[0];
    TEST_CHECK(diagnostic_lengths[0] == BSP_LOG_DIAG_HEADER_SIZE +
               BSP_LOG_DIAG_TOPIC_REPLY_SIZE + BSP_LOG_DIAG_CRC_SIZE);
    TEST_CHECK(frame[3] == (BSP_LOG_DIAG_GET_TOPIC_DIAGNOSTICS | BSP_LOG_DIAG_REPLY_BIT));
    TEST_CHECK(frame[4] == 91u && frame[5] == BSP_LOG_DIAG_TOPIC_REPLY_SIZE &&
               diagnostic_frame_crc_valid(frame, diagnostic_lengths[0]));
    static const uint8_t expected_reply[BSP_LOG_DIAG_TOPIC_REPLY_SIZE] = {
        0u, 1u, 0u, 2u,
        0x34u, 0x12u, 4u, 0u, 100u, 0u, 0u, 0u,
        1u, 1u, 1u, 1u,
        1u, 0u, 0u, 0u, 6u, 0u, 0u, 0u,
        1u, 0u, 0u, 0u, 6u, 0u, 0u, 0u,
        2u, 0u, 0u, 0u, 2u, 0u, 0u, 0u,
        0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u,
        2u, 1u, 2u, 2u, 2u, 0u, 120u, 0u, 0u, 0u,
    };
    TEST_CHECK(memcmp(frame + BSP_LOG_DIAG_HEADER_SIZE, expected_reply,
                      sizeof(expected_reply)) == 0);
    uint32_t received_snapshot = 0u;
    TEST_CHECK(MessageReadSnapshot(snapshot_sub, &received_snapshot,
        sizeof(received_snapshot), tick_ms, NULL) == MESSAGE_OK && received_snapshot == 2u);
    TEST_CHECK(MessageReadSnapshot(snapshot_sub_second, &received_snapshot,
        sizeof(received_snapshot), tick_ms, NULL) == MESSAGE_OK && received_snapshot == 2u);

    uint8_t invalid_index = 2u;
    size_t invalid_length = make_diagnostic_request(
        BSP_LOG_DIAG_GET_TOPIC_DIAGNOSTICS, 92u, &invalid_index, 1u, request);
    inject_diagnostic_bytes(request, invalid_length);
    TEST_CHECK(diagnostic_frame_count == 2u);
    frame = diagnostic_frames[1];
    TEST_CHECK(frame[4] == 92u && frame[5] == 4u &&
               frame[BSP_LOG_DIAG_HEADER_SIZE] == MESSAGE_ERR_RANGE &&
               frame[BSP_LOG_DIAG_HEADER_SIZE + 3u] == 2u &&
               diagnostic_frame_crc_valid(frame, diagnostic_lengths[1]));

    request_length = make_diagnostic_request(BSP_LOG_DIAG_GET_TOPIC_DIAGNOSTICS,
        93u, &requested_index, 1u, request);
    request[request_length - 1u] ^= 1u;
    inject_diagnostic_bytes(request, request_length);
    TEST_CHECK(diagnostic_frame_count == 2u);

    MessageTopicDiagnostic_t diagnostic = {0};
    TEST_CHECK(MessageGetTopicDiagnostic(1u, &diagnostic) == MESSAGE_OK &&
               diagnostic.stats.published == 2u && diagnostic.stats.rejected == 1u &&
               diagnostic.queue_depth == 2u && diagnostic.queue_remaining == 0u);
    uint32_t received = 0u;
    TEST_CHECK(MessageReadEvent(event_sub, &received, sizeof(received), 127u, NULL) ==
               MESSAGE_ERR_EXPIRED);
    TEST_CHECK(MessageGetTopicDiagnostic(1u, &diagnostic) == MESSAGE_OK &&
               diagnostic.stats.expired == 2u && diagnostic.queue_depth == 0u &&
               diagnostic.queue_remaining == 2u);
    TEST_CHECK(MessageGetTopicDiagnostic(2u, &diagnostic) == MESSAGE_ERR_RANGE);
    TEST_CHECK(output_count == 0u);
}
#endif

static void test_task(void)
{
    BSPLogInit();
    worker_create_success = 0u;
    TEST_CHECK(BSPLogTaskInit() == BSP_LOG_STATUS_TASK_CREATE_FAILED);
    BSPLogState_t state;
    TEST_CHECK(BSPLogGetState(&state) == BSP_LOG_STATUS_OK);
    TEST_CHECK(state.task_create_failures == 1u && state.task_started == 0u);

    worker_create_success = 1u;
    TEST_CHECK(BSPLogTaskInit() == BSP_LOG_STATUS_OK);
    TEST_CHECK(BSPLogTaskInit() == BSP_LOG_STATUS_OK);
    TEST_CHECK(worker_create_count == 2u);
    TEST_CHECK(BSPLogSubmit(EV_BSP_USB_BSP_USB_C_02, NULL, 0u) == BSP_LOG_STATUS_QUEUED);
    TEST_CHECK(BSPLogProcessPending(2u) == BSP_LOG_STATUS_BAD_CONTEXT);
    TEST_CHECK(BSPLogProcessPending(1u) == BSP_LOG_STATUS_PROCESSED);

    scheduler_running = 1u;
    TEST_CHECK(BSPLogProcessPending(1u) == BSP_LOG_STATUS_BAD_CONTEXT);
    worker_context = 1u;
    TEST_CHECK(BSPLogProcessPending(2u) == BSP_LOG_STATUS_EMPTY);
    worker_context = 0u;
    scheduler_running = 0u;
}

#if MC02_LOG_COMPILED_MAX_LEVEL >= 3
static void test_ordinary(void)
{
    BSPLogInit();
    TEST_CHECK(BSPLogSetSourceLevel(SRC_BSP_USB_BSP_USB_C, BSP_LOG_LEVEL_VERBOSE) == BSP_LOG_STATUS_OK);
    for (uint32_t i = 0u; i < 8u; ++i)
    {
        BSPLogField_t field = BSP_LOG_FIELD_U32(i);
        TEST_CHECK(BSPLogSubmit(EV_BSP_USB_BSP_USB_C_01, &field, 1u) == BSP_LOG_STATUS_QUEUED);
    }
    BSPLogField_t field = BSP_LOG_FIELD_U32(8u);
    TEST_CHECK(BSPLogSubmit(EV_BSP_USB_BSP_USB_C_01, &field, 1u) == BSP_LOG_STATUS_RATE_LIMITED);
    tick_ms = 50u;
    TEST_CHECK(BSPLogSubmit(EV_BSP_USB_BSP_USB_C_01, &field, 1u) == BSP_LOG_STATUS_QUEUED);
    BSPLogState_t state;
    TEST_CHECK(BSPLogGetState(&state) == BSP_LOG_STATUS_OK);
    TEST_CHECK(state.queue_depth == 9u && state.normal_queue_depth == 9u);
    TEST_CHECK(state.rate_limited == 1u);
}

static void test_fairness(void)
{
    BSPLogInit();
    TEST_CHECK(BSPLogSetSourceLevel(SRC_BSP_USB_BSP_USB_C, BSP_LOG_LEVEL_VERBOSE) == BSP_LOG_STATUS_OK);
    BSPLogField_t normal_a = BSP_LOG_FIELD_U32(1u);
    BSPLogField_t normal_b = BSP_LOG_FIELD_U32(2u);
    TEST_CHECK(BSPLogSubmit(EV_BSP_USB_BSP_USB_C_01, &normal_a, 1u) == BSP_LOG_STATUS_QUEUED);
    TEST_CHECK(BSPLogSubmit(EV_BSP_USB_BSP_USB_C_01, &normal_b, 1u) == BSP_LOG_STATUS_QUEUED);
    TEST_CHECK(BSPLogSubmit(EV_MODULES_SAFETY_ROBOT_SAFETY_C_02, NULL, 0u) == BSP_LOG_STATUS_QUEUED);
    scheduler_running = 1u;
    worker_context = 1u;
    TEST_CHECK(BSPLogProcessPending(2u) == BSP_LOG_STATUS_PROCESSED);
    worker_context = 0u;
    scheduler_running = 0u;
    TEST_CHECK(output_count == 2u);
    TEST_CHECK(strstr(output[0], "IMU数据无效") != NULL);
    TEST_CHECK(strstr(output[1], "USB") != NULL);
}

static void test_format_overflow(void)
{
    char long_text[BSP_LOG_TEXT_MAX];
    memset(long_text, 'x', sizeof(long_text));
    BSPLogField_t fields[8] = {
        BSP_LOG_FIELD_TEXT(long_text, sizeof(long_text)), BSP_LOG_FIELD_U32(UINT32_MAX),
        BSP_LOG_FIELD_TEXT(long_text, sizeof(long_text)), BSP_LOG_FIELD_U32(UINT32_MAX),
        BSP_LOG_FIELD_TEXT(long_text, sizeof(long_text)), BSP_LOG_FIELD_U32(UINT32_MAX),
        BSP_LOG_FIELD_TEXT(long_text, sizeof(long_text)), BSP_LOG_FIELD_U32(UINT32_MAX),
    };

    BSPLogInit();
    TEST_CHECK(BSPLogSetSourceLevel(SRC_MODULES_LCD_LCD_STATS_C, BSP_LOG_LEVEL_VERBOSE) == BSP_LOG_STATUS_OK);
    TEST_CHECK(BSPLogSubmit(EV_MODULES_LCD_LCD_STATS_C_01, fields, 8u) == BSP_LOG_STATUS_QUEUED);
    scheduler_running = 1u;
    worker_context = 1u;
    TEST_CHECK(BSPLogProcessPending(2u) == BSP_LOG_STATUS_PROCESSED);
    worker_context = 0u;
    scheduler_running = 0u;

    BSPLogState_t state;
    TEST_CHECK(BSPLogGetState(&state) == BSP_LOG_STATUS_OK);
    TEST_CHECK(output_count == 0u);
    TEST_CHECK(state.format_failures == 1u && state.output_failures == 0u);
}
#endif

#if defined(LOG_TEST_THREADS)
typedef struct
{
    uint32_t base;
} ProducerArgs_t;
static atomic_uint producers_done;
static atomic_uint thread_failure;

static void *producer(void *argument)
{
    ProducerArgs_t *args = (ProducerArgs_t *)argument;
    for (uint32_t i = 0u; i < 100u; ++i)
    {
        BSPLogLevel_t requested = (i & 1u) ? BSP_LOG_LEVEL_STATUS : BSP_LOG_LEVEL_VERBOSE;
        BSPLogLevel_t current = BSP_LOG_LEVEL_OFF;
        if (BSPLogSetSourceLevel(SRC_BSP_USB_BSP_USB_C, requested) != BSP_LOG_STATUS_OK ||
            BSPLogGetSourceLevel(SRC_BSP_USB_BSP_USB_C, &current) != BSP_LOG_STATUS_OK ||
            (current != BSP_LOG_LEVEL_STATUS && current != BSP_LOG_LEVEL_VERBOSE))
            atomic_store(&thread_failure, 1u);
        BSPLogField_t field = BSP_LOG_FIELD_I32((int32_t)(args->base + i));
        BSPLogStatus_t status = BSPLogSubmit(EV_MODULES_SAFETY_ROBOT_SAFETY_C_04, &field, 1u);
        if (status != BSP_LOG_STATUS_QUEUED && status != BSP_LOG_STATUS_RETAINED &&
            status != BSP_LOG_STATUS_MERGED)
            atomic_store(&thread_failure, 1u);
    }
    atomic_fetch_add(&producers_done, 1u);
    return NULL;
}

static void *processor(void *argument)
{
    (void)argument;
    worker_context = 1u;
    scheduler_running = 1u;
    while (atomic_load(&producers_done) != 4u)
    {
        (void)BSPLogProcessPending(2u);
        BSPLogState_t state;
        if (BSPLogGetState(&state) != BSP_LOG_STATUS_OK || state.queue_depth > BSP_LOG_QUEUE_CAPACITY)
            atomic_store(&thread_failure, 1u);
    }
    while (BSPLogProcessPending(2u) == BSP_LOG_STATUS_PROCESSED)
        ;
    scheduler_running = 0u;
    worker_context = 0u;
    return NULL;
}

static void test_threads(void)
{
    BSPLogInit();
    pthread_t workers[4];
    pthread_t drain;
    ProducerArgs_t args[4];
    TEST_CHECK(pthread_create(&drain, NULL, processor, NULL) == 0);
    for (uint32_t i = 0u; i < 4u; ++i)
    {
        args[i].base = (i + 1u) * 1000u;
        TEST_CHECK(pthread_create(&workers[i], NULL, producer, &args[i]) == 0);
    }
    for (uint32_t i = 0u; i < 4u; ++i)
        TEST_CHECK(pthread_join(workers[i], NULL) == 0);
    TEST_CHECK(pthread_join(drain, NULL) == 0);
    TEST_CHECK(atomic_load(&thread_failure) == 0u);
    BSPLogState_t state;
    TEST_CHECK(BSPLogGetState(&state) == BSP_LOG_STATUS_OK);
    TEST_CHECK(state.submitted == 400u && state.queue_depth == 0u);
    TEST_CHECK(state.first_fault_sequence != 0u && state.history_count == BSP_LOG_HISTORY_CAPACITY);
}
#endif

int main(int argc, char **argv)
{
    TEST_CHECK(argc == 2);
    if (strcmp(argv[1], "values") == 0)
        test_values();
    else if (strcmp(argv[1], "history") == 0)
        test_history();
    else if (strcmp(argv[1], "sequence") == 0)
        test_sequence_wrap();
    else if (strcmp(argv[1], "queue") == 0)
        test_queue();
    else if (strcmp(argv[1], "catalog") == 0)
        test_catalog();
    else if (strcmp(argv[1], "task") == 0)
        test_task();
    else if (strcmp(argv[1], "levels") == 0)
        test_levels();
    else if (strcmp(argv[1], "diagnostic") == 0)
        test_diagnostic();
    else if (strcmp(argv[1], "diagnostic-unavailable") == 0)
        test_diagnostic_unavailable();
#if defined(LOG_TOPIC_DIAGNOSTIC_TEST)
    else if (strcmp(argv[1], "topic-diagnostics") == 0)
        test_topic_diagnostics();
    else if (strcmp(argv[1], "chassis-motion") == 0)
        test_chassis_motion();
#endif
#if MC02_LOG_COMPILED_MAX_LEVEL >= 3
    else if (strcmp(argv[1], "ordinary") == 0)
        test_ordinary();
    else if (strcmp(argv[1], "fairness") == 0)
        test_fairness();
    else if (strcmp(argv[1], "format-overflow") == 0)
        test_format_overflow();
#endif
#if defined(LOG_TEST_THREADS)
    else if (strcmp(argv[1], "threads") == 0)
        test_threads();
#endif
    else
        TEST_CHECK(0);
    return EXIT_SUCCESS;
}
