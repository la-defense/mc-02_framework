/** @file board.c
 * @brief C 板的 12 MHz 外部晶振、双 bxCAN 和串口中断。接收中断同优先级，前台是唯一消费者。
 */
#include "board.h"
#include "stm32f4xx.h"
#include <string.h>

volatile BoardStatus board_status;
static volatile uint32_t ticks;
static volatile uint8_t fault, rc_queued;
static uint8_t can_started;

// 两条 CAN 与遥控统一排队，时间在中断里取得，不把积压的旧帧当作刚收到。
typedef struct {
    uint32_t ms;
    uint16_t id;
    uint8_t bus, len, data[18]; // bus 为 0 时表示 DBUS。
} Input;
enum { QUEUE = 128 };
static Input inbox[QUEUE];
static volatile uint32_t head, tail;
static char log_line[512];
static volatile unsigned log_count, log_offset;

// 由 ST 的启动文件调用 __libc_init_array，本产品没有系统级构造动作。
void _init(void) {}

void SysTick_Handler(void) { ++ticks; }
uint32_t Millis(void) { return ticks; }
uint32_t Micros(void) { return TIM2->CNT; }
bool UserKey(void) { return !(GPIOA->IDR & 1u); }

void BoardLed(unsigned color)
{
    unsigned mask = color & 7u;
    GPIOH->BSRR = (mask << 10) | ((7u ^ mask) << 26); // 一次写入全部三色，避免短暂混色。
}

static bool Wait(volatile uint32_t *reg, uint32_t mask, uint32_t value)
{
    for (unsigned timeout = 2000000; timeout; --timeout)
        if ((*reg & mask) == value) return true;
    return false;
}

// 12 MHz / 6 × 168 / 2 = 168 MHz；PCLK1=42 MHz，PCLK2=84 MHz。
static bool Clock(void)
{
    RCC->APB1ENR |= RCC_APB1ENR_PWREN;
    (void)RCC->APB1ENR;
    PWR->CR |= PWR_CR_VOS;
    RCC->CR |= RCC_CR_HSEON;
    if (!Wait(&RCC->CR, RCC_CR_HSERDY, RCC_CR_HSERDY)) return false;
    FLASH->ACR = FLASH_ACR_ICEN | FLASH_ACR_DCEN | FLASH_ACR_PRFTEN | FLASH_ACR_LATENCY_5WS;
    if (!Wait(&FLASH->ACR, FLASH_ACR_LATENCY, FLASH_ACR_LATENCY_5WS)) return false;
    RCC->CFGR = RCC_CFGR_PPRE1_DIV4 | RCC_CFGR_PPRE2_DIV2;
    RCC->PLLCFGR = 6u | (168u << RCC_PLLCFGR_PLLN_Pos) | RCC_PLLCFGR_PLLSRC_HSE |
                   (7u << RCC_PLLCFGR_PLLQ_Pos); // PLLP 的零编码对应除以 2。
    RCC->CR |= RCC_CR_PLLON;
    if (!Wait(&RCC->CR, RCC_CR_PLLRDY, RCC_CR_PLLRDY)) return false;
    RCC->CFGR |= RCC_CFGR_SW_PLL;
    if (!Wait(&RCC->CFGR, RCC_CFGR_SWS, RCC_CFGR_SWS_PLL)) return false;
    SystemCoreClockUpdate();
    if (SystemCoreClock != 168000000u) return false;
    RCC->CR |= RCC_CR_CSSON; // 外部时钟丢失触发 NMI，不继续发旧命令。
    return true;
}

static void Pin(GPIO_TypeDef *port, unsigned pin, unsigned mode, unsigned af, unsigned pull)
{
    unsigned p = pin * 2u;
    unsigned q = (pin % 8u) * 4u;
    port->AFR[pin/8u] = (port->AFR[pin/8u] & ~(15u << q)) | (af << q);
    port->PUPDR = (port->PUPDR & ~(3u << p)) | (pull << p);
    port->OSPEEDR |= 2u << p;
    port->MODER = (port->MODER & ~(3u << p)) | (mode << p); // 先放好片选电平再切输出。
}

void BoardUsbPins(void)
{
    Pin(GPIOA, 11, 2, 10, 0); // OTG_FS_DM
    Pin(GPIOA, 12, 2, 10, 0); // OTG_FS_DP；PA9 仍是 USART1_TX
    RCC->AHB2ENR |= RCC_AHB2ENR_OTGFSEN;
    (void)RCC->AHB2ENR;
    NVIC_SetPriority(OTG_FS_IRQn, 4); // CAN 和 DBUS 先于 USB，USB 先于日志。
}

uint8_t BoardUid(unsigned i)
{
    return i < 12 ? ((const volatile uint8_t *)UID_BASE)[i] : 0;
}

bool BoardInit(void)
{
    board_status.reset_flags = RCC->CSR;
    RCC->CSR |= RCC_CSR_RMVF;
    SCB->VTOR = FLASH_BASE;
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOCEN |
                     RCC_AHB1ENR_GPIODEN | RCC_AHB1ENR_GPIOFEN | RCC_AHB1ENR_GPIOHEN;
    (void)RCC->AHB1ENR;
    for (unsigned i = 10; i <= 12; ++i) Pin(GPIOH, i, 1, 0, 0);
    BoardLed(RED);
    GPIOF->BSRR = 1u << (6+16); // IMU 加热器保持低电平，不启动 PWM。
    Pin(GPIOF, 6, 1, 0, 0);
    Pin(GPIOA, 0, 0, 0, 1); // KEY，按下接地
    if (!Clock()) return false;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN | RCC_APB1ENR_USART3EN |
                     RCC_APB1ENR_CAN1EN | RCC_APB1ENR_CAN2EN;
    RCC->APB2ENR |= RCC_APB2ENR_SPI1EN | RCC_APB2ENR_USART1EN;
    (void)RCC->APB2ENR;
    TIM2->PSC = 84u - 1u; // APB1 的定时器时钟为 84 MHz。
    TIM2->ARR = UINT32_MAX;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->CR1 = TIM_CR1_CEN;
    if (SysTick_Config(SystemCoreClock/1000u)) return false;
    NVIC_SetPriority(SysTick_IRQn, 0);
    Pin(GPIOD, 0, 2, 9, 1); // CAN1 RX
    Pin(GPIOD, 1, 2, 9, 1); // CAN1 TX
    Pin(GPIOB, 5, 2, 9, 1); // CAN2 RX
    Pin(GPIOB, 6, 2, 9, 1); // CAN2 TX
    Pin(GPIOC, 11, 2, 7, 1); // DBUS RX，板上已反相。
    Pin(GPIOA, 9, 2, 7, 1); // 外壳 UART2 的 TX，单向日志。
    USART1->BRR = (84000000u + 57600u) / 115200u;
    USART1->CR1 = USART_CR1_TE | USART_CR1_UE;
    NVIC_SetPriority(USART1_IRQn, 5);
    NVIC_EnableIRQ(USART1_IRQn);
    GPIOA->BSRR = 1u << 4;
    GPIOB->BSRR = 1u;
    Pin(GPIOA, 4, 1, 0, 0); // 加速度计片选
    Pin(GPIOB, 0, 1, 0, 0); // 陀螺片选
    Pin(GPIOB, 3, 2, 5, 0); // SPI1 SCK
    Pin(GPIOB, 4, 2, 5, 0); // SPI1 MISO
    Pin(GPIOA, 7, 2, 5, 0); // SPI1 MOSI
    SPI1->CR1 = SPI_CR1_MSTR | SPI_CR1_CPOL | SPI_CR1_CPHA | SPI_CR1_SSM |
                SPI_CR1_SSI | SPI_CR1_BR_1 | SPI_CR1_BR_0 | SPI_CR1_SPE; // 模式 3，84/16=5.25 MHz。
    return true;
}

void StartWatchdog(void)
{
    IWDG->KR = 0xcccc; // 先启动低速时钟。
    IWDG->KR = 0x5555;
    IWDG->PR = 3;      // LSI / 32，32 kHz 标称时约 100 ms 复位。
    IWDG->RLR = 99;
    if (!Wait(&IWDG->SR, 3u, 0u)) for (;;) {} // 写入超时则等硬件复位。
    FeedWatchdog();
}
void FeedWatchdog(void) { IWDG->KR = 0xaaaa; }

static bool EnterCan(CAN_TypeDef *can)
{
    // 不无限重发旧扭矩。FIFO 溢出和错误被动都由前台撤销控制。
    can->MCR = CAN_MCR_INRQ | CAN_MCR_ABOM | CAN_MCR_NART | CAN_MCR_RFLM;
    if (!Wait(&can->MSR, CAN_MSR_INAK, CAN_MSR_INAK)) return false;
    can->BTR = (2u << CAN_BTR_TS2_Pos) | (9u << CAN_BTR_TS1_Pos) | 2u; // 42/3/(1+10+3)=1 Mbit/s
    return true;
}

static bool LeaveCan(CAN_TypeDef *can, IRQn_Type irq)
{
    can->MCR &= ~CAN_MCR_INRQ;
    if (!Wait(&can->MSR, CAN_MSR_INAK, 0u)) return false;
    can->IER = CAN_IER_FMPIE0 | CAN_IER_FOVIE0;
    NVIC_SetPriority(irq, 2);
    NVIC_EnableIRQ(irq);
    return true;
}

void StartReceivers(void)
{
    bool first = EnterCan(CAN1);
    bool second = EnterCan(CAN2);
    // bxCAN 共享滤波器，0 给 CAN1，14 给 CAN2。只接收 0x200..207 的标准数据帧。
    const uint32_t banks = 1u | (1u << 14);
    CAN1->FMR = CAN_FMR_FINIT | (14u << CAN_FMR_CAN2SB_Pos);
    CAN1->FA1R = 0;
    CAN1->FS1R = banks;
    CAN1->FM1R = 0;
    CAN1->FFA1R = 0;
    for (unsigned bank = 0; bank <= 14; bank += 14) {
        CAN1->sFilterRegister[bank].FR1 = 0x200u << 21;
        CAN1->sFilterRegister[bank].FR2 = (0x7f8u << 21) | CAN_RI0R_IDE | CAN_RI0R_RTR;
    }
    CAN1->FA1R = banks;
    CAN1->FMR &= ~CAN_FMR_FINIT;
    if (first && LeaveCan(CAN1, CAN1_RX0_IRQn)) can_started |= BUS1_OK;
    if (second && LeaveCan(CAN2, CAN2_RX0_IRQn)) can_started |= BUS2_OK;
    USART3->BRR = 420u; // 42 MHz / 100000，16 倍过采样。
    USART3->CR3 = USART_CR3_EIE;
    USART3->CR1 = USART_CR1_RE | USART_CR1_M | USART_CR1_PCE | USART_CR1_RXNEIE |
                  USART_CR1_PEIE | USART_CR1_IDLEIE | USART_CR1_UE; // 9 位含偶校验，即 8E1。
    NVIC_SetPriority(USART3_IRQn, 2);
    NVIC_EnableIRQ(USART3_IRQn);
}

// 只有同优先级的三个接收中断能写队列，不会出现两个生产者同时占据一个槽位。
static void Push(const Input *event)
{
    unsigned w = head;
    if (w - tail >= QUEUE) {
        ++board_status.rx_drops;
        fault = 1;
        return;
    }
    inbox[w % QUEUE] = *event;
    if (!event->bus) ++rc_queued;
    __DMB(); // 完整写入后才允许前台读这一个槽。
    head = w + 1u;
}

static void CanRx(CAN_TypeDef *can, unsigned bus)
{
    // 每次最多取满一个硬件 FIFO，留给另一条总线和串口执行的机会。
    for (unsigned k = 0; k < 3; ++k) {
        uint32_t status = can->RF0R;
        if (status & CAN_RF0R_FOVR0) {
            can->RF0R = CAN_RF0R_FOVR0;
            ++board_status.can_overrun[bus-1];
            fault = 1;
        }
        if (!(status & CAN_RF0R_FMP0)) break;
        CAN_FIFOMailBox_TypeDef *mb = &can->sFIFOMailBox[0];
        uint32_t id = mb->RIR;
        Input event = {.ms = Millis(), .bus = (uint8_t)bus, .id = (uint16_t)(id >> 21),
                       .len = (uint8_t)(mb->RDTR & 15u)};
        uint32_t lo = mb->RDLR, hi = mb->RDHR;
        can->RF0R = CAN_RF0R_RFOM0; // 读完再释放硬件接收槽。
        if (id & (CAN_RI0R_IDE | CAN_RI0R_RTR)) continue;
        memcpy(event.data, &lo, 4); // F407 小端字序与 bxCAN 接收寄存器的字节位置相同。
        memcpy(event.data + 4, &hi, 4);
        Push(&event);
    }
}
void CAN1_RX0_IRQHandler(void) { CanRx(CAN1, 1); }
void CAN2_RX0_IRQHandler(void) { CanRx(CAN2, 2); }

void USART3_IRQHandler(void)
{
    static Input block;
    static bool bad;
    uint32_t sr = USART3->SR;
    uint8_t byte = (uint8_t)USART3->DR; // 先读 SR 再读 DR，清 IDLE 和错误标志。
    if (sr & (USART_SR_PE | USART_SR_FE | USART_SR_NE | USART_SR_ORE)) {
        ++board_status.serial_errors;
        bad = true;
        fault = 1;
    }
    if (sr & USART_SR_RXNE) {
        if (block.len < sizeof block.data) block.data[block.len++] = byte;
        else bad = true; // 长帧不能截成一条合法指令。
    }
    if ((sr & USART_SR_IDLE) && (block.len || bad)) {
        block.ms = Millis();
        if (bad) block.len = 0;
        Push(&block);
        block.len = 0;
        bad = false;
    }
}

bool InputPending(void) { return fault || rc_queued; }

unsigned BoardReceive(Infantry *c)
{
    for (unsigned i = 0; i < QUEUE && tail != head; ++i) {
        __DMB();
        Input event = inbox[tail % QUEUE]; // 先复制再归还，处理过程允许中断继续写。
        __DMB();
        ++tail;
        if (event.bus) {
            InfantryCan(c, event.bus, event.id, event.data, event.len, event.ms);
        } else {
            InfantryDbus(c, event.data, event.len, event.ms);
            __disable_irq();
            --rc_queued;
            __enable_irq();
        }
    }
    __disable_irq();
    uint8_t lost = fault;
    fault = 0;
    __enable_irq();
    if (lost) c->input_lost = 1;
    unsigned buses = can_started;
    const uint32_t errors = CAN_ESR_BOFF | CAN_ESR_EPVF;
    board_status.can_fault[0] = CAN1->ESR;
    board_status.can_fault[1] = CAN2->ESR;
    if (board_status.can_fault[0] & errors) buses &= ~BUS1_OK;
    if (board_status.can_fault[1] & errors) buses &= ~BUS2_OK;
    board_status.buses = (uint8_t)buses;
    return buses;
}

void BoardLog(const char *line)
{
    if (log_count) return; // 上一行仍在发，绝不等待串口。
    size_t n = strlen(line);
    if (!n || n >= sizeof log_line) return;
    memcpy(log_line, line, n);
    log_offset = 0;
    __DMB();
    log_count = (unsigned)n;
    USART1->CR1 |= USART_CR1_TXEIE;
}

void USART1_IRQHandler(void)
{
    if ((USART1->SR & USART_SR_TXE) && log_count) {
        USART1->DR = (uint8_t)log_line[log_offset++];
        if (--log_count == 0) USART1->CR1 &= ~USART_CR1_TXEIE;
    }
}
