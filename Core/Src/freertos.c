/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2024 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "usb_transport.h"
#include "usb_diagnostic.h"
#include "robot_startup.h"
#include "init_diagnostic.h"
#include "robot_safety.h"
#include "bsp_watchdog.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
// 观测工具从匹配ELF读取总深度，避免将新版任务的余量按旧128word换算。
const uint32_t mc02_usb_task_stack_words
  __attribute__((used, section(".rodata.mc02_observation_identity"))) = USB_TRANSPORT_TASK_STACK_WORDS;
/* 协调期间使用较深调用栈；固定存储不占用创建其他任务的 FreeRTOS 堆。 */
static StackType_t default_task_stack[USB_TRANSPORT_TASK_STACK_WORDS];
static StaticTask_t default_task_control;
/* USER CODE END Variables */
osThreadId defaultTaskHandle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void const * argument);

extern void MX_USB_DEVICE_Init(void);
uint8_t MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* GetIdleTaskMemory prototype (linked to static allocation support) */
void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize );

/* GetTimerTaskMemory prototype (linked to static allocation support) */
void vApplicationGetTimerTaskMemory( StaticTask_t **ppxTimerTaskTCBBuffer, StackType_t **ppxTimerTaskStackBuffer, uint32_t *pulTimerTaskStackSize );

/* Hook prototypes */
void configureTimerForRunTimeStats(void);
unsigned long getRunTimeCounterValue(void);

/* USER CODE BEGIN 1 */
/* configGENERATE_RUN_TIME_STATS=1 时需要提供计时源与初始化。
   之前这两个函数是空实现(getRunTimeCounterValue 恒返回 0)，导致
   ulRunTimeCounter 一直是 0、vTaskGetRunTimeStats() 数据无意义。
   这里改用 DWT 周期计数器(480MHz)。注意返回前 /1000 换算成微秒:
   - FreeRTOS 只用相邻两次上下文切换之间的增量, 增量很小, 回绕在无符号减法下正确;
   - 换算成 us 后, 每个任务的累计 ulRunTimeCounter 要 4295s 才回绕(原始周期数 8.9s 就回绕),
     这样"隔几十秒读两次 TCB 统计"才能算出正确的占用率。
   DWT 由 BSPStartupProtectionInit() 在系统时钟就绪后初始化，早于 osKernelStart()。 */
__weak void configureTimerForRunTimeStats(void)
{
    /* 计时源是 DWT->CYCCNT，无需额外配置 */
}

__weak unsigned long getRunTimeCounterValue(void)
{
    return (unsigned long)(DWT->CYCCNT / 1000u);
}
/* USER CODE END 1 */

/* USER CODE BEGIN GET_IDLE_TASK_MEMORY */
static StaticTask_t xIdleTaskTCBBuffer;
static StackType_t xIdleStack[configMINIMAL_STACK_SIZE];

void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize )
{
  *ppxIdleTaskTCBBuffer = &xIdleTaskTCBBuffer;
  *ppxIdleTaskStackBuffer = &xIdleStack[0];
  *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
  /* place for user code */
}
/* USER CODE END GET_IDLE_TASK_MEMORY */

/* USER CODE BEGIN GET_TIMER_TASK_MEMORY */
static StaticTask_t xTimerTaskTCBBuffer;
static StackType_t xTimerStack[configTIMER_TASK_STACK_DEPTH];

void vApplicationGetTimerTaskMemory( StaticTask_t **ppxTimerTaskTCBBuffer, StackType_t **ppxTimerTaskStackBuffer, uint32_t *pulTimerTaskStackSize )
{
  *ppxTimerTaskTCBBuffer = &xTimerTaskTCBBuffer;
  *ppxTimerTaskStackBuffer = &xTimerStack[0];
  *pulTimerTaskStackSize = configTIMER_TASK_STACK_DEPTH;
  /* place for user code */
}
/* USER CODE END GET_TIMER_TASK_MEMORY */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
uint8_t MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* definition and creation of defaultTask */
  // 固定分配协调任务的栈；实际最小余量仍需后续裸板测量。
  osThreadStaticDef(defaultTask, StartDefaultTask, osPriorityNormal, 0,
                    USB_TRANSPORT_TASK_STACK_WORDS, default_task_stack, &default_task_control);
  defaultTaskHandle = osThreadCreate(osThread(defaultTask), NULL);
  if (defaultTaskHandle == NULL)
    return 0u;

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */
  return 1u;
}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void const * argument)
{
  /* USER CODE BEGIN StartDefaultTask */
  const uint8_t startup_ok = RobotStartupRun(); // 初始化设备、创建任务并检查放行结果。
#if !defined(MC02_PROFILE_COMMISSIONING_CHASSIS) || defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION) || defined(MC02_PROFILE_COMMISSIONING_NAVIGATION)
  MX_USB_DEVICE_Init(); // 业务先登记回调；没有业务时创建空回调传输用于诊断。
#endif
  /* Infinite loop */
  for(;;)
  {
    if (!startup_ok)
    {
      InitDiagnosticHeartbeat(); // 保留初始化失败后的诊断心跳。
      RobotSafetyRequestDisable(); // 整车保持失能，等待修正后重启。
      BSP_WatchdogFeed(); // 沿用已有的初始化失败锁存诊断行为。
    }
#if !defined(MC02_PROFILE_COMMISSIONING_CHASSIS) || defined(MC02_PROFILE_COMMISSIONING_INTEGRATED_VISION) || defined(MC02_PROFILE_COMMISSIONING_NAVIGATION)
    // 唯一USB生命周期推进者；断开／等待主机配置跨多轮处理，不在控制任务内等待。
    (void)USBTransportProcess();
#endif
#if MC02_BENCH_USB_DIAGNOSTICS
    USBTransportDiagnosticPoll();
#endif
    osDelay(1);
  }
  /* USER CODE END StartDefaultTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */
