/** @file spi_init_isolation_test.c
 * @brief 注入外设时钟和引脚配置失败，检查不同 SPI 控制器互不释放资源。
 */
#include "spi.h" // 测试直接构造 SPI 句柄替身。
#include <stdio.h>
#include <stdlib.h>

GPIO_TypeDef fake_gpiob, fake_gpioc, fake_gpiod, fake_gpioe;
static unsigned clock_fail, spi_fail, spi_init_calls, gpio_deinit_calls;

#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL: %s (line %d)\n", #c, __LINE__); return 1; } } while (0)

HAL_StatusTypeDef HAL_SPI_Init(SPI_HandleTypeDef *handle)
{
    ++spi_init_calls; // 记录实际进入 HAL 初始化的次数。
    HAL_SPI_MspInit(handle); // 模拟首次初始化时 HAL 调用板级 MSP 回调。
    if (spi_fail != 0u) return HAL_ERROR; // 注入引脚准备后的控制器初始化失败。
    return HAL_OK;
}
HAL_StatusTypeDef HAL_RCCEx_PeriphCLKConfig(RCC_PeriphCLKInitTypeDef *cfg) { (void)cfg; return clock_fail ? HAL_ERROR : HAL_OK; }
void HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *cfg) { (void)port; (void)cfg; }
void HAL_GPIO_DeInit(GPIO_TypeDef *port, uint32_t pins) { (void)port; (void)pins; ++gpio_deinit_calls; }
void Error_Handler(void) { abort(); } // 可恢复的初始化失败不应进入致命错误处理。

int main(void)
{
    clock_fail = 1u; // 时钟准备失败时不应访问控制器或配置引脚。
    CHECK(!MX_SPI1_InitChecked());
    CHECK(spi_init_calls == 0u && gpio_deinit_calls == 0u && hspi1.Instance == NULL);
    clock_fail = 0u;
    spi_fail = 1u; // MSP 已配置引脚后失败，应释放 SPI1 资源。
    CHECK(!MX_SPI1_InitChecked());
    CHECK(spi_init_calls == 1u && gpio_deinit_calls == 2u && hspi1.Instance == NULL);
    spi_fail = 0u;
    CHECK(MX_SPI1_InitChecked()); // 保留已运行的 SPI1，检查 SPI2 失败不会释放它。
    clock_fail = 1u;
    CHECK(!MX_SPI2_InitChecked()); // SPI2 时钟失败时不触及已就绪的 SPI1。
    CHECK(hspi2.Instance == NULL && hspi1.Instance == SPI1 && gpio_deinit_calls == 2u);
    clock_fail = 0u;
    spi_fail = 1u;
    CHECK(!MX_SPI2_InitChecked()); // SPI2 引脚配置后失败时只释放其引脚。
    CHECK(hspi2.Instance == NULL && hspi1.Instance == SPI1 && gpio_deinit_calls == 4u);
    spi_fail = 0u;
    CHECK(MX_SPI2_InitChecked()); // 再试成功后两个句柄都保持有效。
    CHECK(hspi1.Instance == SPI1 && hspi2.Instance == SPI2 && gpio_deinit_calls == 4u);
    return 0;
}
