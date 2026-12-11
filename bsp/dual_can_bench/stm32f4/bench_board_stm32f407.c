/** @file bench_board_stm32f407.c
 * @brief DJI C板：12MHz HSE、168MHz内核、42MHz APB1、CAN1 PD0/PD1，轮询收发。
 */
#include "bench_board.h"
#include "stm32f4xx_hal.h"
static CAN_HandleTypeDef bus;
static uint32_t was_busoff, pending_deadline,pending_mask,abort_requested;
void SysTick_Handler(void) { HAL_IncTick(); }
uint32_t BenchBoardNow(void) { return HAL_GetTick(); }
uint32_t BenchBoardInit(DualBenchDiagnostics *d)
{
    d->reset_flags=RCC->CSR;
    __HAL_RCC_CLEAR_RESET_FLAGS(); // 保存后清除历史位，下次启动才能区分本轮复位原因。
    if (HAL_Init()!=HAL_OK) return 1u;
    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
    RCC_OscInitTypeDef oscillator={0};
    oscillator.OscillatorType=RCC_OSCILLATORTYPE_HSE;
    oscillator.HSEState=RCC_HSE_ON;
    oscillator.PLL.PLLState=RCC_PLL_ON;
    oscillator.PLL.PLLSource=RCC_PLLSOURCE_HSE;
    oscillator.PLL.PLLM=6u; oscillator.PLL.PLLN=168u;
    oscillator.PLL.PLLP=RCC_PLLP_DIV2; oscillator.PLL.PLLQ=7u;
    if (HAL_RCC_OscConfig(&oscillator)!=HAL_OK) return 2u;
    RCC_ClkInitTypeDef clock={0};
    clock.ClockType=RCC_CLOCKTYPE_SYSCLK|RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
    clock.SYSCLKSource=RCC_SYSCLKSOURCE_PLLCLK;
    clock.AHBCLKDivider=RCC_SYSCLK_DIV1;
    clock.APB1CLKDivider=RCC_HCLK_DIV4;
    clock.APB2CLKDivider=RCC_HCLK_DIV2;
    if (HAL_RCC_ClockConfig(&clock,FLASH_LATENCY_5)!=HAL_OK) return 3u;
    d->system_clock_hz=SystemCoreClock;
    d->can_clock_hz=HAL_RCC_GetPCLK1Freq();
    if (d->can_clock_hz!=42000000u) return 4u; // 位时间必须与当前实际时钟一致。
    __HAL_RCC_GPIOD_CLK_ENABLE(); __HAL_RCC_CAN1_CLK_ENABLE();
    GPIO_InitTypeDef gpio={.Pin=GPIO_PIN_0|GPIO_PIN_1,.Mode=GPIO_MODE_AF_PP,.Pull=GPIO_NOPULL,.Speed=GPIO_SPEED_FREQ_VERY_HIGH,.Alternate=GPIO_AF9_CAN1};
    HAL_GPIO_Init(GPIOD,&gpio);
    bus.Instance=CAN1;
    bus.Init=(CAN_InitTypeDef){.Prescaler=3u,.Mode=CAN_MODE_NORMAL,.SyncJumpWidth=CAN_SJW_1TQ,
        .TimeSeg1=CAN_BS1_10TQ,.TimeSeg2=CAN_BS2_3TQ,.TimeTriggeredMode=DISABLE,.AutoBusOff=ENABLE,
        .AutoWakeUp=DISABLE,.AutoRetransmission=ENABLE,.ReceiveFifoLocked=DISABLE,.TransmitFifoPriority=ENABLE};
    if (HAL_CAN_Init(&bus)!=HAL_OK) return 5u;
    CAN_FilterTypeDef filter={.FilterIdHigh=0x5a0u<<5u,.FilterMaskIdHigh=0x7ffu<<5u,.FilterMaskIdLow=6u,
        .FilterFIFOAssignment=CAN_RX_FIFO0,.FilterBank=0u,.FilterMode=CAN_FILTERMODE_IDMASK,
        .FilterScale=CAN_FILTERSCALE_32BIT,.FilterActivation=ENABLE,.SlaveStartFilterBank=14u};
    if (HAL_CAN_ConfigFilter(&bus,&filter)!=HAL_OK) return 6u;
    if (HAL_CAN_Start(&bus)!=HAL_OK) return 7u;
    return 0u;
}
int BenchBoardReceive(DualBenchFrame *f)
{
    if (!HAL_CAN_GetRxFifoFillLevel(&bus,CAN_RX_FIFO0)) return 0;
    CAN_RxHeaderTypeDef h={0};
    if (HAL_CAN_GetRxMessage(&bus,CAN_RX_FIFO0,&h,f->data)!=HAL_OK) return -1;
    if (h.IDE!=CAN_ID_STD || h.RTR!=CAN_RTR_DATA || h.DLC>8u) return -1;
    f->id=(uint16_t)h.StdId; f->length=(uint8_t)h.DLC;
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
    // 仅允许一个在途帧；仲裁失败由硬件重试，避免无错误计数的分片丢失。
    if (HAL_CAN_GetTxMailboxesFreeLevel(&bus)!=3u) return 0;
    CAN_TxHeaderTypeDef h={.StdId=f->id,.IDE=CAN_ID_STD,.RTR=CAN_RTR_DATA,.DLC=f->length,.TransmitGlobalTime=DISABLE};
    CAN1->TSR=CAN_TSR_RQCP0|CAN_TSR_RQCP1|CAN_TSR_RQCP2; // 清除上一帧的完成证据，避免把旧TXOK当新完成。
    uint32_t mailbox=0u;
    uint8_t bytes[8];
    for (unsigned i=0u;i<8u;++i) bytes[i]=f->data[i]; // HAL旧接口没有const，交给它独立副本。
    if (HAL_CAN_AddTxMessage(&bus,&h,bytes,&mailbox)!=HAL_OK) return -1;
    pending_deadline=expiry; pending_mask=mailbox; abort_requested=0u;
    *slot=mailbox==CAN_TX_MAILBOX0 ? 0u:mailbox==CAN_TX_MAILBOX1 ? 1u:2u;
    return 1;
}
void BenchBoardPoll(DualBenchDiagnostics *d)
{
    if (pending_mask && !abort_requested && (int32_t)(HAL_GetTick()-pending_deadline)>=0) {
        BenchBoardAbortPending(); // 用来源期限取消，不从硬件接受时重新增加50ms。
        d->tx_expired++;
    }
    uint32_t esr=CAN1->ESR;
    uint32_t tec=(esr>>16u)&255u, rec=(esr>>24u)&255u, off=(esr&CAN_ESR_BOFF)!=0u;
    if (tec>d->max_tec) d->max_tec=tec;
    if (rec>d->max_rec) d->max_rec=rec;
    if (off && !was_busoff) d->busoff_count++;
    was_busoff=off; d->last_lec=(esr>>4u)&7u;
    if (CAN1->RF0R&CAN_RF0R_FOVR0) { d->hardware_rx_lost++; __HAL_CAN_CLEAR_FLAG(&bus,CAN_FLAG_FOV0); }
}

uint8_t BenchBoardTxBusy(void) { return pending_mask!=0u; }
void BenchBoardAbortPending(void)
{
    if (pending_mask && !abort_requested) {
        (void)HAL_CAN_AbortTxRequest(&bus,pending_mask);
        abort_requested=1u; // 请求中止不等于位置已经归还。
    }
}
int BenchBoardTxOutcome(uint8_t *slot,uint32_t *error)
{
    if (!pending_mask || !slot || !error) return 0;
    uint8_t index=pending_mask==CAN_TX_MAILBOX0 ? 0u:pending_mask==CAN_TX_MAILBOX1 ? 1u:2u;
    uint32_t status=CAN1->TSR>>(8u*index); // 每个邮箱有独立RQCP/TXOK/ALST/TERR四个位。
    if (!(status&1u)) return 0; // 空闲邮箱数不能替代完成证据。
    *slot=index; *error=(status&2u) ? 0u:status;
    CAN1->TSR=1u<<(8u*index); // W1C归还本次证据，重复轮询不得再次报告。
    pending_mask=0u;
    return (status&2u) ? 1:-1;
}

uint8_t BenchBoardIsTask(void) { return __get_IPSR()==0u; }
