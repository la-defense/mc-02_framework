/**
  ******************************************************************************
  * @file           : board_entry.c
  * @brief          : MC-02 上电保护、外设选择与调度器入口；本文件不由 CubeMX 覆盖。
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

#include "main.h"
#include "bsp_safety.h"
#include "cmsis_os.h"
#include "adc.h"
#include "dma.h"
#include "fdcan.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"
#include "bsp_observation.h"
#include "robot.h"
#include "bsp_log.h"
#include "bsp_watchdog.h"
#include "bsp_init.h"
#include "init_diagnostic.h"
#include "robot_safety.h"
#include "bsp_reset_recovery.h"
#include "platform_clock_startup.h"
#include "platform_feature_startup.h"
#include "platform_can_diagnostic.h"
#include "robot_can_requirements.h"
#include "config.h"

void SystemClock_Config(void); // 芯片时钟配置由生成文件提供，并保留启动期限检查。
uint8_t MX_FREERTOS_Init(void); // 本板使用静态分配的默认任务，创建失败不能放行。

static __attribute__((noreturn)) void StartupDiagnosticLoop(void)
{
  for (;;)
  {
    // 调度器未启动时每轮只推进一条诊断，避免失败循环等待 RTT 空间。
    (void)BSPLogProcessPending(1u);
    BSP_SafetyStartupLatchOutputsOff();
    BSP_WatchdogFeed();
    InitDiagnosticHeartbeat();
    for (volatile uint32_t spin = 0u; spin < 200000u; ++spin)
      __NOP();
  }
}

/** @brief 从复位进入。先锁住输出，再检查时钟、供电计划和任务。
 * @return 正常情况下不返回。调度器意外返回时停留在失能诊断循环。
 */
int main(void)
{
  BSP_SafetyStartupLatchOutputsOff();
#if defined(MC02_PROFILE_COMMISSIONING_INTEGRATED)
  // 整车2ms任务同时处理三类机构；开启指令缓存，减少Flash取指等待。
  SCB_EnableICache(); // CMSIS先清除旧指令缓存，再执行同步屏障并启用。
#endif
  // 在看门狗清除RCC标志前保存本次复位来源。
  (void)BSP_ResetRecoveryInit(RCC->RSR);
  if (!BSPObservationInitEarly())
  {
    Error_Handler();
  }

  // 基础 HAL 时基失败时立即关断并记录。
  if (HAL_Init() != HAL_OK)
    PlatformClockStartupFail(PLATFORM_CLOCK_FAILURE_HAL);

  SystemClock_Config();
  // 外设初始化之前建立看门狗，失败时执行既有故障恢复。
  if (!BSPStartupProtectionInit())
    PlatformClockStartupFail(PLATFORM_CLOCK_FAILURE_WATCHDOG); // 关断并跨复位保存看门狗配置失败。

  MX_GPIO_Init();
  MX_DMA_Init();

  // 在设备注册前检查车型配置，避免使用错误的串口编号。
  const Robot_Config_s *startup_config = NULL;
  if (RobotConfigSelect(ROBOT_CONFIG_SUPPORTED_ID, &startup_config) != ROBOT_CONFIG_OK ||
      startup_config == NULL)
    Error_Handler(); // 配置无效时保持受控输出关闭。
  // 从固定起点开始检查板载外设，超期时关断并按恢复额度处理。
  if (!PlatformPeripheralStartupBegin() || !PlatformPeripheralStartupEnter())
    PlatformClockStartupFail(PLATFORM_CLOCK_FAILURE_PERIPHERAL_DEADLINE);
  PlatformFeaturePeripheralsInit();
  if (!PlatformPeripheralStartupLeave())
    PlatformClockStartupFail(PLATFORM_CLOCK_FAILURE_PERIPHERAL_DEADLINE);
  PlatformUartPort_t startup_uarts[3]; // 最多包含裁判、遥控与视觉各一项。
  uint8_t startup_uart_count = 0u;
#if MC02_FEATURE_REFEREE
  startup_uarts[startup_uart_count++] = startup_config->referee_uart; // 裁判接收端口。
#endif
#if MC02_FEATURE_REMOTE
  startup_uarts[startup_uart_count++] = startup_config->remote_uart; // 遥控输入端口。
#endif
#if MC02_FEATURE_VISION && defined(VISION_USE_UART)
  startup_uarts[startup_uart_count++] = startup_config->vision_uart; // UART 视觉端口。
#endif
  // 板级入口先检查全部编号，再初始化所需端口及诊断串口。
  // 串口沿用同一个期限，不因切换设备而重新计时。
  if (!PlatformPeripheralStartupEnter())
    PlatformClockStartupFail(PLATFORM_CLOCK_FAILURE_PERIPHERAL_DEADLINE);
  if (!PlatformFeatureUartsInit(startup_uarts, startup_uart_count))
    Error_Handler(); // 端口编号不受支持时停止启动。
  if (!PlatformPeripheralStartupLeave())
    PlatformClockStartupFail(PLATFORM_CLOCK_FAILURE_PERIPHERAL_DEADLINE);
  PlatformCanBus_t startup_can[8]; // 容纳现有电机、板间通信和电容所需总线。
  uint8_t startup_can_count = 0u;
#if CAN_SELFTEST_LOOPBACK
  startup_can[startup_can_count++] = PLATFORM_CAN_BUS_1; // 回环诊断逐一测试三条总线。
  startup_can[startup_can_count++] = PLATFORM_CAN_BUS_2; // 回环诊断第二条总线。
  startup_can[startup_can_count++] = PLATFORM_CAN_BUS_3; // 回环诊断第三条总线。
#else
  RobotCanFilterDemand_t startup_demands[8] = {0}; // 与容量预检使用同一固定容量设备清单。
  const uint8_t demand_count = RobotCollectCanDemands(startup_config, startup_demands); // 未启用模块不产生需求。
  for (uint8_t index = 0u; index < demand_count; ++index) // 控制器入口会合并同一总线的重复需求。
    startup_can[startup_can_count++] = startup_demands[index].bus; // 这里只准备控制器，不注册端点。
#endif
  // CAN 配置也使用此前的总期限。
  if (!PlatformPeripheralStartupEnter())
    PlatformClockStartupFail(PLATFORM_CLOCK_FAILURE_PERIPHERAL_DEADLINE);
  if (!PlatformFeatureCanInit(startup_can, startup_can_count))
    Error_Handler(); // 配置出现未知总线时停止启动。
  if (!PlatformPeripheralStartupLeave())
    PlatformClockStartupFail(PLATFORM_CLOCK_FAILURE_PERIPHERAL_DEADLINE);
  /* OCTOSPI 未被使用；重新生成后检查不得恢复初始化。 */
  if (!RobotInit())
    StartupDiagnosticLoop(); // 只留故障诊断，绝不能继续创建控制任务。
  // ADC 采样启动结束后再次检查同一总期限。
  if (!PlatformPeripheralStartupFinish())
    PlatformClockStartupFail(PLATFORM_CLOCK_FAILURE_PERIPHERAL_DEADLINE);
  BSP_WatchdogFeed(); // 仅在外设阶段按总期限完成后续期。
  BSP_LOG_EVENT_0(EV_CORE_SRC_MAIN_C_01);

  if (!MX_FREERTOS_Init())
  {
    InitDiagnosticReportFailure(INIT_STAGE_FREERTOS, INIT_MODULE_FREERTOS,
                                INIT_FAILURE_TASK_CREATE, INIT_RESOURCE_TASK_DEFAULT);
    RobotFaultReport(ROBOT_FAULT_INIT_FAILURE);
    RobotSafetyRequestDisable();
    StartupDiagnosticLoop();
  }

  if (osKernelStart() != osOK)
  {
    InitDiagnosticReportFailure(INIT_STAGE_FREERTOS, INIT_MODULE_FREERTOS,
                                INIT_FAILURE_SCHEDULER_RETURNED, 0u);
    RobotFaultReport(ROBOT_FAULT_INIT_FAILURE);
    RobotSafetyRequestDisable();
    StartupDiagnosticLoop();
  }

  StartupDiagnosticLoop(); // 即使调度器异常返回 osOK，也不允许越过故障路径。
}
