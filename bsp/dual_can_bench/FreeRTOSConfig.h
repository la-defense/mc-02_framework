/** @file FreeRTOSConfig.h
 * @brief 双平台无动作配置；同一内核、1kHz时基和可被任务临界区屏蔽的CAN中断。
 */
#ifndef BENCH_FREERTOS_CONFIG_H
#define BENCH_FREERTOS_CONFIG_H
#include <stdint.h>
extern uint32_t SystemCoreClock;
extern volatile uint32_t g_bench_switches;
void BenchRuntimeFault(uint32_t code);
#define configUSE_PREEMPTION 1
#define configUSE_TIME_SLICING 1
#define configSUPPORT_STATIC_ALLOCATION 0
#define configSUPPORT_DYNAMIC_ALLOCATION 1
#define configCPU_CLOCK_HZ (SystemCoreClock)
#define configTICK_RATE_HZ 1000u
#define configMAX_PRIORITIES 7u
#define configMINIMAL_STACK_SIZE 128u
#define configTOTAL_HEAP_SIZE (32u*1024u)
#define configMAX_TASK_NAME_LEN 16u
#define configUSE_16_BIT_TICKS 0
#define configUSE_MUTEXES 1
#define configUSE_RECURSIVE_MUTEXES 1
#define configUSE_COUNTING_SEMAPHORES 1
#define configUSE_TASK_NOTIFICATIONS 1
#define configUSE_TIMERS 0
#define configUSE_CO_ROUTINES 0
#define configUSE_IDLE_HOOK 1
#define configUSE_TICK_HOOK 0
#define configUSE_MALLOC_FAILED_HOOK 1
#define configCHECK_FOR_STACK_OVERFLOW 2
#define configUSE_TRACE_FACILITY 1
#define configGENERATE_RUN_TIME_STATS 0
#define configQUEUE_REGISTRY_SIZE 0u
#define configUSE_PORT_OPTIMISED_TASK_SELECTION 1
#define configENABLE_FPU 1
#define configENABLE_MPU 0
#define configPRIO_BITS 4u
#define configLIBRARY_LOWEST_INTERRUPT_PRIORITY 15u
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY 5u
#define configKERNEL_INTERRUPT_PRIORITY (15u<<4u)
#define configMAX_SYSCALL_INTERRUPT_PRIORITY (5u<<4u)
#define INCLUDE_vTaskPrioritySet 1
#define INCLUDE_uxTaskPriorityGet 1
#define INCLUDE_vTaskDelete 1
#define INCLUDE_vTaskSuspend 1
#define INCLUDE_vTaskDelay 1
#define INCLUDE_vTaskDelayUntil 1
#define INCLUDE_xTaskGetSchedulerState 1
#define INCLUDE_xTaskGetCurrentTaskHandle 1
#define INCLUDE_uxTaskGetStackHighWaterMark 1
#define INCLUDE_xQueueGetMutexHolder 1
#define vPortSVCHandler SVC_Handler
#define xPortPendSVHandler PendSV_Handler
/* SysTick由板级先增加HAL毫秒，再调用未重命名的xPortSysTickHandler。 */
#define configASSERT(x) do { if (!(x)) BenchRuntimeFault(0xf002u); } while (0)
#define traceTASK_SWITCHED_IN() do { g_bench_switches++; } while (0)
#endif
