/** @file bench_board_stm32h723.c
 * @brief MC-02：只初始化CAN2 PB5/PB6；三路受控电源保持关闭。
 */
#include "bench_board.h"
#include "bench_can_service.h"
#include "bench_runtime.h"
#include "stm32h7xx_hal.h"
static FDCAN_HandleTypeDef bus;
static uint32_t was_busoff,last_recover,pending_deadline,pending_mask,abort_requested;
void SysTick_Handler(void) { HAL_IncTick(); BenchRuntimeTick(); }
uint32_t BenchBoardCycles(void) { return DWT->CYCCNT; }
uint32_t BenchBoardCyclesPerUs(void) { return SystemCoreClock/1000000u; }
uint32_t BenchBoardNow(void) { return HAL_GetTick(); }
uint32_t BenchBoardInit(DualBenchDiagnostics *d)
{
    d->reset_flags=RCC->RSR;
    __HAL_RCC_CLEAR_RESET_FLAGS(); // 不把上一次上电的POR位误作新的冷启动证据。
    __HAL_RCC_GPIOC_CLK_ENABLE();
    GPIOC->BSRR=(GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15)<<16u; // 先置低，再转为输出，避免开启受控电源。
    GPIO_InitTypeDef safe={.Pin=GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15,.Mode=GPIO_MODE_OUTPUT_PP,.Pull=GPIO_NOPULL,.Speed=GPIO_SPEED_FREQ_LOW};
    HAL_GPIO_Init(GPIOC,&safe);
    if (HAL_Init()!=HAL_OK) return 1u;
    if (HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY)!=HAL_OK) return 2u;
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);
    uint32_t start=HAL_GetTick();
    while (!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) if (HAL_GetTick()-start>100u) return 3u;
    RCC_OscInitTypeDef oscillator={0};
    oscillator.OscillatorType=RCC_OSCILLATORTYPE_HSE|RCC_OSCILLATORTYPE_HSI;
    oscillator.HSEState=RCC_HSE_ON; oscillator.HSIState=RCC_HSI_DIV1; oscillator.HSICalibrationValue=64u;
    oscillator.PLL.PLLState=RCC_PLL_ON; oscillator.PLL.PLLSource=RCC_PLLSOURCE_HSE;
    oscillator.PLL.PLLM=2u; oscillator.PLL.PLLN=40u; oscillator.PLL.PLLP=1u; oscillator.PLL.PLLQ=4u; oscillator.PLL.PLLR=2u;
    oscillator.PLL.PLLRGE=RCC_PLL1VCIRANGE_3; oscillator.PLL.PLLVCOSEL=RCC_PLL1VCOWIDE;
    if (HAL_RCC_OscConfig(&oscillator)!=HAL_OK) return 4u;
    RCC_ClkInitTypeDef clock={0};
    clock.ClockType=RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK|RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2|RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
    clock.SYSCLKSource=RCC_SYSCLKSOURCE_PLLCLK; clock.SYSCLKDivider=RCC_SYSCLK_DIV1; clock.AHBCLKDivider=RCC_HCLK_DIV2;
    clock.APB1CLKDivider=RCC_APB1_DIV2; clock.APB2CLKDivider=RCC_APB2_DIV2; clock.APB3CLKDivider=RCC_APB3_DIV2; clock.APB4CLKDivider=RCC_APB4_DIV2;
    if (HAL_RCC_ClockConfig(&clock,FLASH_LATENCY_3)!=HAL_OK) return 5u;
    RCC_PeriphCLKInitTypeDef peripheral={.PeriphClockSelection=RCC_PERIPHCLK_FDCAN,.FdcanClockSelection=RCC_FDCANCLKSOURCE_PLL};
    if (HAL_RCCEx_PeriphCLKConfig(&peripheral)!=HAL_OK) return 6u;
    CoreDebug->DEMCR|=CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT=0u; DWT->CTRL|=DWT_CTRL_CYCCNTENA_Msk; // 只测相邻唤醒间隔，不用它作跨板时钟。
    d->system_clock_hz=SystemCoreClock; d->can_clock_hz=HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_FDCAN);
    if (d->can_clock_hz!=120000000u) return 7u;
    __HAL_RCC_GPIOB_CLK_ENABLE(); __HAL_RCC_FDCAN_CLK_ENABLE();
    GPIO_InitTypeDef gpio={.Pin=GPIO_PIN_5|GPIO_PIN_6,.Mode=GPIO_MODE_AF_PP,.Pull=GPIO_NOPULL,.Speed=GPIO_SPEED_FREQ_VERY_HIGH,.Alternate=GPIO_AF9_FDCAN2};
    HAL_GPIO_Init(GPIOB,&gpio);
    bus.Instance=FDCAN2;
    bus.Init=(FDCAN_InitTypeDef){.FrameFormat=FDCAN_FRAME_CLASSIC,.Mode=FDCAN_MODE_NORMAL,.AutoRetransmission=ENABLE,
        .TransmitPause=DISABLE,.ProtocolException=ENABLE,.NominalPrescaler=3u,.NominalSyncJumpWidth=1u,.NominalTimeSeg1=29u,.NominalTimeSeg2=10u,
        .DataPrescaler=3u,.DataSyncJumpWidth=1u,.DataTimeSeg1=29u,.DataTimeSeg2=10u,.MessageRAMOffset=0u,
        .StdFiltersNbr=1u,.RxFifo0ElmtsNbr=16u,.RxFifo0ElmtSize=FDCAN_DATA_BYTES_8,.RxBufferSize=FDCAN_DATA_BYTES_8,
        .RxFifo1ElmtSize=FDCAN_DATA_BYTES_8,.TxFifoQueueElmtsNbr=16u,.TxFifoQueueMode=FDCAN_TX_FIFO_OPERATION,.TxElmtSize=FDCAN_DATA_BYTES_8};
    if (HAL_FDCAN_Init(&bus)!=HAL_OK) return 8u;
    FDCAN_FilterTypeDef filter={.IdType=FDCAN_STANDARD_ID,.FilterIndex=0u,.FilterType=FDCAN_FILTER_MASK,
        .FilterConfig=FDCAN_FILTER_DISABLE,.FilterID1=0x5a1u,.FilterID2=0x7ffu};
    if (HAL_FDCAN_ConfigFilter(&bus,&filter)!=HAL_OK) return 9u;
    if (HAL_FDCAN_ConfigGlobalFilter(&bus,FDCAN_REJECT,FDCAN_REJECT,FDCAN_REJECT_REMOTE,FDCAN_REJECT_REMOTE)!=HAL_OK) return 10u;
    if (HAL_FDCAN_Start(&bus)!=HAL_OK) return 11u;
    return 0u;
}
int BenchBoardReceive(DualBenchFrame *f)
{
    if (!HAL_FDCAN_GetRxFifoFillLevel(&bus,FDCAN_RX_FIFO0)) return 0;
    FDCAN_RxHeaderTypeDef h={0}; uint8_t bytes[64]; // 异常DLC也不能越过8字节业务缓冲区。
    if (HAL_FDCAN_GetRxMessage(&bus,FDCAN_RX_FIFO0,&h,bytes)!=HAL_OK) return -1;
    uint32_t n=h.DataLength>>16u;
    if (h.IdType!=FDCAN_STANDARD_ID || h.RxFrameType!=FDCAN_DATA_FRAME || h.FDFormat!=FDCAN_CLASSIC_CAN || n>8u) return -1;
    f->id=(uint16_t)h.Identifier; f->length=(uint8_t)n;
    for (uint32_t i=0u;i<n;++i) f->data[i]=bytes[i];
    return 1;
}
int BenchBoardSend(const DualBenchFrame *f)
{
    uint8_t slot;
    return BenchBoardSendUntil(f,HAL_GetTick()+50u,&slot);
}
int BenchBoardSendUntil(const DualBenchFrame *f,uint32_t expiry,uint8_t *slot)
{
    if (!f || !slot || f->length>8u || f->id>0x7ffu || (int32_t)(expiry-HAL_GetTick())<=0) return -1;
    if (pending_mask) return 0; // 完成通知尚未消费前不能复用位置。
    // 单个在途帧保留发送顺序；仲裁失败继续重试，但受50ms等待限制。
    if (FDCAN2->TXBRP) return 0;
    FDCAN_TxHeaderTypeDef h={.Identifier=f->id,.IdType=FDCAN_STANDARD_ID,.TxFrameType=FDCAN_DATA_FRAME,
        .DataLength=(uint32_t)f->length<<16u,.ErrorStateIndicator=FDCAN_ESI_ACTIVE,.BitRateSwitch=FDCAN_BRS_OFF,
        .FDFormat=FDCAN_CLASSIC_CAN,.TxEventFifoControl=FDCAN_NO_TX_EVENTS};
    uint8_t bytes[8];
    for (unsigned i=0u;i<8u;++i) bytes[i]=f->data[i]; // HAL旧接口没有const，保持调用方副本不变。
    if (HAL_FDCAN_AddMessageToTxFifoQ(&bus,&h,bytes)!=HAL_OK) return -1;
    pending_deadline=expiry;
    pending_mask=HAL_FDCAN_GetLatestTxFifoQRequestBuffer(&bus); // HAL保存的真实位置，不能依赖当前FIFO put index。
    abort_requested=0u;
    *slot=0u;
    while (*slot<16u && pending_mask!=(1u<<*slot)) (*slot)++;
    FDCAN2->TXBTIE=pending_mask; FDCAN2->TXBCIE=pending_mask; // 只为当前真实位置报告完成/中止。
    return 1;
}
void BenchBoardPoll(DualBenchDiagnostics *d)
{
    if (pending_mask && !abort_requested && (int32_t)(HAL_GetTick()-pending_deadline)>=0) {
        BenchBoardAbortPending();
        d->tx_expired++;
    }
    FDCAN_ProtocolStatusTypeDef status={0}; FDCAN_ErrorCountersTypeDef errors={0};
    if (HAL_FDCAN_GetProtocolStatus(&bus,&status)!=HAL_OK || HAL_FDCAN_GetErrorCounters(&bus,&errors)!=HAL_OK) return;
    if (errors.TxErrorCnt>d->max_tec) d->max_tec=errors.TxErrorCnt;
    if (errors.RxErrorCnt>d->max_rec) d->max_rec=errors.RxErrorCnt;
    if (status.BusOff && !was_busoff) d->busoff_count++;
    was_busoff=status.BusOff; d->last_lec=status.LastErrorCode;
    // FIFO丢失由接收ISR累计，避免在轮询与中断中重复消费。
    if (status.BusOff && HAL_GetTick()-last_recover>=100u) {
        last_recover=HAL_GetTick(); // 有界重试；接收/发送仍由主循环推进。
        (void)HAL_FDCAN_Stop(&bus);
        (void)HAL_FDCAN_Start(&bus); // 重新进入协议恢复，不能把Start成功当作链路在线。
    }
}

uint8_t BenchBoardTxBusy(void) { return pending_mask!=0u; }
void BenchBoardAbortPending(void)
{
    if (pending_mask && !abort_requested) {
        (void)HAL_FDCAN_AbortTxRequest(&bus,pending_mask);
        abort_requested=1u;
    }
}
int BenchBoardTxOutcome(uint8_t *slot,uint32_t *error)
{
    if (!pending_mask || !slot || !error || (FDCAN2->TXBRP&pending_mask)) return 0;
    *slot=0u;
    while (*slot<16u && pending_mask!=(1u<<*slot)) (*slot)++;
    uint8_t complete=(FDCAN2->TXBTO&pending_mask)!=0u; // 只有Transmission Occurred才报告真实完成。
    *error=complete ? 0u:(FDCAN2->TXBCF&pending_mask ? 1u:2u);
    pending_mask=0u; // 控制器已无此请求；未知结束原因也只报告失败，绝不补发该帧。
    return complete ? 1:-1;
}

uint8_t BenchBoardIsTask(void) { return __get_IPSR()==0u; }

uint8_t BenchBoardConfigureEndpoint(uint8_t enable)
{
    if (HAL_FDCAN_Stop(&bus)!=HAL_OK) return 0u;
    FDCAN_FilterTypeDef filter={.IdType=FDCAN_STANDARD_ID,.FilterIndex=0u,.FilterType=FDCAN_FILTER_MASK,
        .FilterConfig=enable ? FDCAN_FILTER_TO_RXFIFO0:FDCAN_FILTER_DISABLE,.FilterID1=0x5a1u,.FilterID2=0x7ffu};
    if (HAL_FDCAN_ConfigFilter(&bus,&filter)!=HAL_OK) return 0u;
    return HAL_FDCAN_Start(&bus)==HAL_OK; // HAL要求在停止状态安装过滤器，成功再恢复唯一总线。
}
void BenchBoardEnableInterrupts(void)
{
    DualBenchFrame old;
    for (unsigned i=0u;i<16u && BenchBoardReceive(&old)!=0;++i) { } // 没有ISR时刻的启动积留帧不能作为新帧派发。
    const uint32_t flags=FDCAN_IR_RF0N|FDCAN_IR_RF0L|FDCAN_IR_TC|FDCAN_IR_TCF;
    FDCAN2->IR=flags; FDCAN2->ILS&=~flags; FDCAN2->IE|=flags;
    FDCAN2->ILE|=FDCAN_ILE_EINT0;
    HAL_NVIC_SetPriority(FDCAN2_IT0_IRQn,6u,0u); // 可调用FromISR，并由任务临界区保护共享资源。
    HAL_NVIC_EnableIRQ(FDCAN2_IT0_IRQn);
}
void FDCAN2_IT0_IRQHandler(void)
{
    uint32_t flags=FDCAN2->IR&(FDCAN_IR_RF0N|FDCAN_IR_RF0L|FDCAN_IR_TC|FDCAN_IR_TCF);
    FDCAN2->IR=flags; // 先W1C，处理期间新到帧可以再次置位，不能在最后清掉新事件。
    if (flags&FDCAN_IR_RF0L) BenchCanHardwareLossFromISR();
    for (unsigned i=0u;i<16u;++i) {
        DualBenchFrame frame;
        int result=BenchBoardReceive(&frame);
        if (!result) break;
        if (result>0) BenchCanIngressFromISR(frame.id,frame.data,frame.length,HAL_GetTick(),DWT->CYCCNT);
        else BenchCanHardwareLossFromISR();
    }
    if (flags&(FDCAN_IR_TC|FDCAN_IR_TCF)) { FDCAN2->TXBTIE=0u; FDCAN2->TXBCIE=0u; }
    BenchRuntimeWakeFromISR(); // TXBTO/TXBCF证据由通信任务消费，不在ISR改队列结果。
}
