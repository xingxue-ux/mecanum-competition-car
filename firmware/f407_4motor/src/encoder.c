/**
 * encoder.c -- 4 路增量式编码器
 *
 *  编码器1  TIM2  PA0(CH1) / PA1(CH2)   AF1   硬件编码器模式
 *  编码器2  TIM8  PC6(CH1) / PC7(CH2)   AF3   硬件编码器模式
 *  编码器3  EXTI  PA2 / PA3                    ★软件正交解码（见下）
 *  编码器4  TIM4  PB6(CH1) / PB7(CH2)   AF2   硬件编码器模式
 *
 * ★为什么编码器3用软件解码：
 *   PA2/PA3 是 TIM5 的 CH3/CH4，而定时器"编码器模式"只能用 CH1/CH2（TI1/TI2），
 *   所以 TIM5 无法从 PA2/PA3 计数。这里改用 EXTI 双边沿中断 + 状态机解码。
 *   （GB37-520 在 250RPM 时约 5.5k 计数/秒，168MHz 的 MCU 完全够用）
 *
 * GB37-520：11 线 × 30 减速比 = 330 线（输出轴），四倍频 = 1320 计数/圈
 */
#include <stddef.h>

#include "board_config.h"
#include "encoder.h"
#include "clock.h"

/* 遥测：供 SWD 调试口读取（不要改成 static） */
volatile int32_t g_encoder_count[ENCODER_COUNT];
volatile int32_t g_encoder_rpm[ENCODER_COUNT];

typedef struct {
    TIM_TypeDef *tim;          /* NULL = 软件解码通道 */
    uint32_t     last;         /* 上次计数（16 位视角） */
    int32_t      last32;       /* 上次计数（软件通道用 32 位） */
    int32_t      accum;
    int32_t      rpm;
} encoder_ctx_t;

static encoder_ctx_t s_e[ENCODER_COUNT] = {
    { TIM2, 0U, 0, 0, 0 },
    { TIM8, 0U, 0, 0, 0 },
    { NULL, 0U, 0, 0, 0 },      /* 编码器3：软件解码 */
    { TIM4, 0U, 0, 0, 0 },
};

/* 编码器3 软件计数（EXTI 中断里更新，volatile） */
static volatile int32_t s_exti_count;
static volatile uint8_t s_exti_prev_state;

/* 正交解码状态表：index = (prev<<2)|cur，值 = +1/-1/0 */
/* 编码器符号：四路统一 +1（未做单独翻转）。如需修正某路：改这个数组 */
static const int8_t s_enc_sign[ENCODER_COUNT] = { +1, +1, +1, +1 };

static const int8_t s_quad_tab[16] = {
     0, +1, -1,  0,     /* prev=0 */
    -1,  0,  0, +1,     /* prev=1 */
    +1,  0,  0, -1,     /* prev=2 */
     0, -1, +1,  0,     /* prev=3 */
};

/* ============================================================================
 * GPIO / 定时器初始化
 * ==========================================================================*/
static void gpio_af(GPIO_TypeDef *port, uint32_t pin, uint32_t af)
{
    port->MODER = (port->MODER & ~(3UL << (pin * 2U))) | (2UL << (pin * 2U));
    port->OTYPER &= ~(1UL << pin);
    port->OSPEEDR = (port->OSPEEDR & ~(3UL << (pin * 2U))) | (2UL << (pin * 2U));
    port->PUPDR = (port->PUPDR & ~(3UL << (pin * 2U))) | (1UL << (pin * 2U));
    if (pin < 8U) {
        port->AFR[0] = (port->AFR[0] & ~(0xFUL << (pin * 4U))) | (af << (pin * 4U));
    } else {
        port->AFR[1] = (port->AFR[1] & ~(0xFUL << ((pin - 8U) * 4U))) |
                       (af << ((pin - 8U) * 4U));
    }
}

static void tim_encoder_init(TIM_TypeDef *tim)
{
    tim->CR1 = 0U;
    tim->SMCR = 0U;
    tim->PSC = 0U;
    tim->ARR = 0xFFFFU;
    tim->CNT = 0U;
    tim->CCMR1 = (1UL << 0) | (0x5UL << 4) | (1UL << 8) | (0x5UL << 12);
    tim->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E;
    tim->SMCR = 3UL << 0;                  /* 编码器模式 3 */
    tim->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
}

/* 编码器3：PA2/PA3 EXTI 双边沿 */
static void exti_encoder_init(void)
{
    /* PA2/PA3：输入 + 上拉 */
    GPIOA->MODER &= ~((3UL << (2U * 2U)) | (3UL << (3U * 2U)));
    GPIOA->PUPDR = (GPIOA->PUPDR & ~((3UL << (2U * 2U)) | (3UL << (3U * 2U)))) |
                   (1UL << (2U * 2U)) | (1UL << (3U * 2U));

    /* SYSCFG：EXTI2/EXTI3 映射到 PA */
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
    SYSCFG->EXTICR[0] &= ~((0xFUL << (2U * 4U)) | (0xFUL << (3U * 4U)));   /* PA */

    EXTI->IMR  |= (1UL << 2) | (1UL << 3);
    EXTI->RTSR |= (1UL << 2) | (1UL << 3);     /* 上升沿 */
    EXTI->FTSR |= (1UL << 2) | (1UL << 3);     /* 下降沿 */

    s_exti_prev_state = (uint8_t)((((GPIOA->IDR >> 3) & 1U) << 1) | ((GPIOA->IDR >> 2) & 1U));
    s_exti_count = 0;

    NVIC_SetPriority(EXTI2_IRQn, 3U);
    NVIC_SetPriority(EXTI3_IRQn, 3U);
    NVIC_EnableIRQ(EXTI2_IRQn);
    NVIC_EnableIRQ(EXTI3_IRQn);
}

void encoder_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOCEN;

    /* TIM2: PA0/PA1 AF1 */
    gpio_af(GPIOA, 0U, 1U);
    gpio_af(GPIOA, 1U, 1U);
    /* TIM8: PC6/PC7 AF3 */
    gpio_af(GPIOC, 6U, 3U);
    gpio_af(GPIOC, 7U, 3U);
    /* TIM4: PB6/PB7 AF2 */
    gpio_af(GPIOB, 6U, 2U);
    gpio_af(GPIOB, 7U, 2U);

    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN | RCC_APB1ENR_TIM4EN;
    RCC->APB2ENR |= RCC_APB2ENR_TIM8EN;

    tim_encoder_init(TIM2);
    tim_encoder_init(TIM8);
    tim_encoder_init(TIM4);

    exti_encoder_init();

    for (uint8_t i = 0U; i < ENCODER_COUNT; i++) {
        s_e[i].last = 0U;
        s_e[i].last32 = 0;
        s_e[i].accum = 0;
        s_e[i].rpm = 0;
    }
}

/* ============================================================================
 * EXTI 中断：正交解码
 * ==========================================================================*/
static void quad_update(void)
{
    /* 注意：这里把 A/B 顺序对调（B 当高位），因为实测该电机 A/B 相接线相反，
     * 对调后正转时计数为正，与其它三路一致。如果方向又不一致，把下面两个 bit 换回来即可。 */
    uint8_t cur = (uint8_t)((((GPIOA->IDR >> 3) & 1U) << 1) | ((GPIOA->IDR >> 2) & 1U));
    if (cur != s_exti_prev_state) {
        s_exti_count += (int32_t)s_quad_tab[((uint32_t)s_exti_prev_state << 2) | cur];
        s_exti_prev_state = cur;
    }
}

void EXTI2_IRQHandler(void)
{
    if ((EXTI->PR & (1UL << 2)) != 0U) {
        EXTI->PR = (1UL << 2);
        quad_update();
    }
}

void EXTI3_IRQHandler(void)
{
    if ((EXTI->PR & (1UL << 3)) != 0U) {
        EXTI->PR = (1UL << 3);
        quad_update();
    }
}

/* ============================================================================
 * 周期采样
 * ==========================================================================*/
static int32_t read_delta(uint8_t i, bool consume)
{
    encoder_ctx_t *e = &s_e[i];
    int32_t delta;
    if (e->tim != NULL) {
        uint16_t count = (uint16_t)e->tim->CNT;
        delta = (int16_t)(uint16_t)(count - (uint16_t)e->last);
        if (consume) e->last = count;
    } else {
        int32_t count = s_exti_count;
        delta = (int32_t)((uint32_t)count - (uint32_t)e->last32);
        if (consume) e->last32 = count;
    }
    return delta * s_enc_sign[i];
}

int32_t encoder_pending_delta(uint8_t idx)
{
    return idx < ENCODER_COUNT ? read_delta(idx, false) : 0;
}

void encoder_poll(uint32_t ms)
{
    for (uint8_t i = 0U; i < ENCODER_COUNT; i++) {
        int32_t delta = read_delta(i, true);
        s_e[i].accum += delta;
        s_e[i].rpm = (int32_t)((int64_t)delta * 60000 / ((int64_t)ENCODER_CPR * ms));

        g_encoder_count[i] = s_e[i].accum;
        g_encoder_rpm[i] = s_e[i].rpm;
    }
}

int32_t encoder_get_count(uint8_t idx)
{
    return (idx < ENCODER_COUNT) ? s_e[idx].accum : 0;
}

int32_t encoder_get_rpm(uint8_t idx)
{
    return (idx < ENCODER_COUNT) ? s_e[idx].rpm : 0;
}
