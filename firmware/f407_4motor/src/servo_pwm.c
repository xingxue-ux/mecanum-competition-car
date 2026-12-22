/**
 * servo.c -- three 50 Hz hobby-servo PWM channels
 */
#include "board_config.h"
#include "clock.h"
#include "log.h"
#include "pca9685.h"
#include "servo_pwm.h"

static bool pca_online;

static uint8_t pca_channel(uint8_t servo_idx)
{
    switch (servo_idx) {
    case SERVO_STAGE:   return 0U;
    case SERVO_GIMBAL:  return 1U;
    case SERVO_GRIPPER: return 2U;
    default:            return 0xFFU;
    }
}

static void gpio_af(GPIO_TypeDef *port, uint32_t pin, uint32_t af)
{
    port->MODER = (port->MODER & ~(3UL << (pin * 2U))) | (2UL << (pin * 2U));
    port->OTYPER &= ~(1UL << pin);
    port->OSPEEDR = (port->OSPEEDR & ~(3UL << (pin * 2U))) | (2UL << (pin * 2U));
    port->PUPDR &= ~(3UL << (pin * 2U));
    if (pin < 8U) {
        port->AFR[0] = (port->AFR[0] & ~(0xFUL << (pin * 4U))) |
                       (af << (pin * 4U));
    } else {
        port->AFR[1] = (port->AFR[1] & ~(0xFUL << ((pin - 8U) * 4U))) |
                       (af << ((pin - 8U) * 4U));
    }
}

void servo_pwm_write(uint8_t idx, uint16_t pulse_us)
{
    if (pca_online) {
        /* 板端接线固定：CH0=载物台，CH1=云台，CH2=夹爪。 */
        const uint8_t channel = pca_channel(idx);
        if (channel < 16U) (void)pca9685_set_pulse_us(channel, pulse_us);
        return;
    }
    switch (idx) {
    case SERVO_GIMBAL:  TIM9->CCR1 = pulse_us; break;
    case SERVO_STAGE:   TIM11->CCR1 = pulse_us; break;
    case SERVO_GRIPPER: TIM12->CCR1 = pulse_us; break;
    }
}

static void timer_base_init_hz(TIM_TypeDef *tim, uint32_t pclk_hz)
{
    tim->CR1 = 0U;
    /* STM32F4 的 APB 定时器时钟在 APB 分频不为 1 时等于 PCLK 的两倍。
     * PSC 把计数频率校准到 1 MHz，因此 CCR 的单位可直接使用微秒。 */
    uint32_t timer_hz = pclk_hz;
    if (timer_hz != clock_sysclk_hz()) timer_hz *= 2U;
    tim->PSC = timer_hz / 1000000U - 1U;
    tim->ARR = 20000U - 1U;
    tim->CNT = 0U;
}

static void timer_base_init(TIM_TypeDef *tim)
{
    timer_base_init_hz(tim, clock_apb2_hz());
}

static void timer_base_init_apb1(TIM_TypeDef *tim)
{
    timer_base_init_hz(tim, clock_apb1_hz());
}

void servo_pwm_init(void)
{
    /* 先探测外部 PCA9685。插好且地址为 0x40 时全部舵机走 I2C；
     * 探测失败才回退到原来的 STM32 定时器直连方案。 */
    pca_online = pca9685_init();
    if (pca_online) {
        log_printf("[SERVO] PCA9685 online at I2C 0x%02X (%s), channels 0-2\r\n",
                   (unsigned)pca9685_address(),
                   pca9685_uses_alternate_pins() ? "SCL=PA8 SDA=PC9"
                   : pca9685_uses_swapped_pins() ? "SCL=PB9 SDA=PB8"
                                                 : "SCL=PB8 SDA=PB9");
        return;
    }
    log_printf("[SERVO] PCA9685 not found, using direct PWM\r\n");

    /* 三路均为 50 Hz、20 ms 周期的普通舵机 PWM。
     * 云台/载物台属于 APB2 定时器，夹爪 TIM12 属于 APB1。 */
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOEEN;
    RCC->APB2ENR |= RCC_APB2ENR_TIM9EN | RCC_APB2ENR_TIM11EN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM12EN;

    /* PE5 = TIM9_CH1 AF3, PB9 = TIM11_CH1 AF3, PB14 = TIM12_CH1 AF9. */
    gpio_af(GPIOE, 5U, 3U);
    gpio_af(GPIOB, 9U, 3U);
    gpio_af(GPIOB, 14U, 9U);

    timer_base_init(TIM9);
    TIM9->CCMR1 = TIM_CCMR1_OC1PE | TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1;
    TIM9->CCER = TIM_CCER_CC1E;
    TIM9->CCR1 = 0U;
    TIM9->EGR = TIM_EGR_UG;
    TIM9->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;

    timer_base_init(TIM11);
    TIM11->CCMR1 = TIM_CCMR1_OC1PE | TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1;
    TIM11->CCER = TIM_CCER_CC1E;
    TIM11->CCR1 = 0U;
    TIM11->EGR = TIM_EGR_UG;
    TIM11->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;

    /* 夹爪舵机：PB14 / TIM12_CH1。TIM12 位于 APB1，不能使用 APB2 时钟。 */
    timer_base_init_apb1(TIM12);
    TIM12->CCMR1 = TIM_CCMR1_OC1PE | TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1;
    TIM12->CCER = TIM_CCER_CC1E;
    TIM12->CCR1 = 0U;
    TIM12->EGR = TIM_EGR_UG;
    TIM12->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
}

bool servo_pwm_uses_pca9685(void)
{
    return pca_online;
}
