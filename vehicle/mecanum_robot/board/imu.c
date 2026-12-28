/** @file imu.c
 * @brief 复用 MC-02 的 BMI088 寄存器定义。PC4/PC5 中断只记时间，SPI 在前台限时读取。
 */
#include "board.h"
#include "stm32f4xx.h"
#include "bmi088_regNdef.h"

static volatile uint32_t acc_seq, gyro_seq, acc_ms, gyro_ms;

void EXTI4_IRQHandler(void)
{
    EXTI->PR = 1u << 4;
    acc_ms = Millis();
    ++acc_seq;
}

void EXTI9_5_IRQHandler(void)
{
    EXTI->PR = 1u << 5;
    gyro_ms = Millis();
    ++gyro_seq;
}

static void DelayUs(uint32_t duration)
{
    uint32_t start = Micros();
    while (Micros() - start < duration) {} // 只用于传感器上电、复位和片选间隔。
}

static bool Exchange(uint8_t tx, uint8_t *rx, uint32_t start)
{
    while (!(SPI1->SR & SPI_SR_TXE))
        if (Micros() - start > 100u) return false;
    *(volatile uint8_t *)&SPI1->DR = tx;
    while (!(SPI1->SR & SPI_SR_RXNE))
        if (Micros() - start > 100u) return false;
    *rx = *(volatile uint8_t *)&SPI1->DR;
    return true;
}

static bool Transfer(bool acc, bool read, uint8_t reg, uint8_t *data, unsigned n)
{
    GPIO_TypeDef *port = acc ? GPIOA : GPIOB;
    unsigned pin = acc ? 4u : 0u;
    uint8_t dummy;
    uint32_t start = Micros();
    port->BSRR = 1u << (pin + 16); // 两颗芯片各有一根低有效的片选。
    DelayUs(1);
    bool ok = Exchange((uint8_t)(reg | (read ? 0x80u : 0)), &dummy, start);
    if (ok && read && acc) ok = Exchange(0xff, &dummy, start); // 仅加速度计需要一个空字节。
    for (unsigned i = 0; i < n && ok; ++i)
        ok = Exchange(read ? 0xff : data[i], read ? &data[i] : &dummy, start);
    while (ok && (SPI1->SR & SPI_SR_BSY))
        if (Micros() - start > 100u) ok = false;
    port->BSRR = 1u << pin; // 即使超时也要先释放总线。
    DelayUs(2);
    return ok;
}

static bool Chip(bool acc, uint8_t expected)
{
    uint8_t id = 0;
    return Transfer(acc, true, 0, &id, 1) && id == expected;
}

static bool Configure(bool acc, uint8_t reg, uint8_t value)
{
    if (!Transfer(acc, false, reg, &value, 1)) return false;
    DelayUs(2000);
    uint8_t check = 0;
    return Transfer(acc, true, reg, &check, 1) && check == value;
}

bool ImuInit(void)
{
    DelayUs(60000);
    uint8_t reset = BMI088_ACC_SOFTRESET_VALUE;
    (void)Chip(true, BMI088_ACC_CHIP_ID_VALUE); // 首次片选把加速度计切到 SPI。
    if (!Transfer(true, false, BMI088_ACC_SOFTRESET, &reset, 1)) return false;
    reset = BMI088_GYRO_SOFTRESET_VALUE;
    if (!Transfer(false, false, BMI088_GYRO_SOFTRESET, &reset, 1)) return false;
    DelayUs(80000);
    (void)Chip(true, BMI088_ACC_CHIP_ID_VALUE);
    if (!Chip(true, BMI088_ACC_CHIP_ID_VALUE) || !Chip(false, BMI088_GYRO_CHIP_ID_VALUE)) return false;
    if (!Configure(true, BMI088_ACC_PWR_CTRL, BMI088_ACC_ENABLE_ACC_ON) ||
        !Configure(true, BMI088_ACC_PWR_CONF, BMI088_ACC_PWR_ACTIVE_MODE)) return false;
    DelayUs(50000);
    if (!Configure(true, BMI088_ACC_CONF, BMI088_ACC_NORMAL | BMI088_ACC_800_HZ | BMI088_ACC_CONF_MUST_Set) ||
        !Configure(true, BMI088_ACC_RANGE, BMI088_ACC_RANGE_6G) ||
        !Configure(true, BMI088_INT1_IO_CTRL, BMI088_ACC_INT1_IO_ENABLE) || // 推挽低有效
        !Configure(true, BMI088_INT_MAP_DATA, BMI088_ACC_INT1_DRDY_INTERRUPT)) return false;
    if (!Configure(false, BMI088_GYRO_RANGE, BMI088_GYRO_2000) ||
        !Configure(false, BMI088_GYRO_BANDWIDTH, BMI088_GYRO_1000_116_HZ | BMI088_GYRO_BANDWIDTH_MUST_Set) ||
        !Configure(false, BMI088_GYRO_LPM1, BMI088_GYRO_NORMAL_MODE) ||
        !Configure(false, BMI088_GYRO_CTRL, BMI088_DRDY_ON) ||
        !Configure(false, BMI088_GYRO_INT3_INT4_IO_CONF, 0) ||
        !Configure(false, BMI088_GYRO_INT3_INT4_IO_MAP, BMI088_GYRO_DRDY_IO_INT3)) return false;
    // 不能每隔 2 ms 轮询一次只有数百微秒的陀螺数据就绪脉冲。
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
    (void)RCC->APB2ENR;
    GPIOC->PUPDR = (GPIOC->PUPDR & ~(15u << 8)) | (5u << 8);
    SYSCFG->EXTICR[1] = (SYSCFG->EXTICR[1] & ~255u) | 0x22u; // EXTI4、5 都来自 C 口。
    const uint32_t lines = (1u << 4) | (1u << 5);
    EXTI->FTSR |= lines;
    EXTI->PR = lines;
    EXTI->IMR |= lines;
    NVIC_SetPriority(EXTI4_IRQn, 3);
    NVIC_SetPriority(EXTI9_5_IRQn, 3);
    NVIC_EnableIRQ(EXTI4_IRQn);
    NVIC_EnableIRQ(EXTI9_5_IRQn);
    return true;
}

static int16_t Raw(const uint8_t *d)
{
    return (int16_t)((uint16_t)d[0] | (uint16_t)d[1] << 8);
}

void PollImu(Infantry *c)
{
    static uint32_t seen_a, seen_w;
    if (!board_status.imu_configured) return;
    __disable_irq();
    uint32_t a = acc_seq, w = gyro_seq, ta = acc_ms, tw = gyro_ms;
    __enable_irq();
    if (a == seen_a || w == seen_w) return; // 缺任意一组新反馈时，旧时间不能刷新。
    seen_a = a;
    seen_w = w;
    uint32_t now = Millis();
    uint32_t ms = now - ta > now - tw ? ta : tw; // 采用两者中更早的接收时间。
    uint8_t acc[6], rate[6];
    if (now - ms >= IMU_LIMIT_MS || !Transfer(true, true, BMI088_ACCEL_XOUT_L, acc, 6) ||
        !Transfer(false, true, BMI088_GYRO_X_L, rate, 6) ||
        !Chip(true, BMI088_ACC_CHIP_ID_VALUE) || !Chip(false, BMI088_GYRO_CHIP_ID_VALUE)) {
        ++board_status.imu_errors;
        InfantryImu(c, NULL, NULL, now);
        return;
    }
    float accel[3], gyro[3];
    for (unsigned j = 0; j < 3; ++j) {
        accel[j] = Raw(&acc[2*j]) * (6.0f / 32768.0f); // ±6 g
        gyro[j] = Raw(&rate[2*j]) * (2000.0f * 0.01745329252f / 32768.0f); // ±2000 °/s 转 rad/s
    }
    InfantryImu(c, accel, gyro, ms);
}
