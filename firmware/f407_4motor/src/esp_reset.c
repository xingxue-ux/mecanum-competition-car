#include "esp_reset.h"

#include "board_config.h"

static void configure_output(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    GPIOB->BSRR = GPIO_BSRR_BS8;
    GPIOB->OTYPER |= GPIO_OTYPER_OT_8;
    GPIOB->OSPEEDR = (GPIOB->OSPEEDR & ~GPIO_OSPEEDR_OSPEED8) |
                     GPIO_OSPEEDR_OSPEED8_0;
    GPIOB->PUPDR = (GPIOB->PUPDR & ~GPIO_PUPDR_PUPDR8) |
                   GPIO_PUPDR_PUPDR8_0;
    GPIOB->MODER = (GPIOB->MODER & ~GPIO_MODER_MODER8) |
                   GPIO_MODER_MODER8_0;
}

void esp_reset_init(void)
{
    configure_output();
    GPIOB->BSRR = GPIO_BSRR_BS8;
}

void esp_reset_assert(void)
{
    GPIOB->BSRR = GPIO_BSRR_BR8;
}

void esp_reset_release(void)
{
    GPIOB->BSRR = GPIO_BSRR_BS8;
}
