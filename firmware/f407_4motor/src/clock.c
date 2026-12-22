/**
 * clock.c -- STM32F407 时钟树：HSE 8MHz -> PLL 168MHz，失败回退 HSI 16MHz -> PLL 168MHz
 *
 * 注意：
 *   - SystemInit() 由启动文件在 .data/.bss 初始化【之前】调用，因此这里只做 FPU 打开，
 *     绝不要访问全局变量；真正的时钟配置放在 clock_init()（由 main 调用）。
 *   - 本文件同时提供 SystemCoreClock / AHBPrescTable / APBPrescTable 定义，
 *     避免链接 system_stm32f4xx.c（我们不用 ST 的默认 168MHz 配置）。
 */
#include "board_config.h"
#include "clock.h"

/* 等待循环次数：HSI 16MHz 下每次循环约数个周期，0x80000 约 100ms 量级 */
#define HSE_WAIT_LOOPS      0x80000U
#define PLL_WAIT_LOOPS      0x80000U

/* --- CMSIS 要求的全局符号（system_stm32f4xx.h 中 extern 声明） --- */
uint32_t SystemCoreClock = 16000000U;
const uint8_t AHBPrescTable[16] = {0, 0, 0, 0, 0, 0, 0, 0, 1, 2, 3, 4, 6, 7, 8, 9};
const uint8_t APBPrescTable[8]  = {0, 0, 0, 0, 1, 2, 3, 4};

static volatile uint32_t s_ms_ticks;
static uint32_t s_sysclk_hz = 16000000U;
static uint32_t s_apb1_hz   = 16000000U;
static uint32_t s_apb2_hz   = 16000000U;
static uint32_t s_cycles_per_us = 16U;
static bool     s_hse_ok;

void servo_tick(void);   /* local timer-paced servo ramp, servo.c */

/* ============================================================================
 * SysTick / 毫秒节拍
 * ==========================================================================*/
void SysTick_Handler(void)
{
    s_ms_ticks++;
    servo_tick();
}

uint32_t millis(void)
{
    return s_ms_ticks;
}

void delay_ms(uint32_t ms)
{
    uint32_t start = s_ms_ticks;
    while ((uint32_t)(s_ms_ticks - start) < ms) {
        /* 忙等；SysTick 中断负责递增 s_ms_ticks */
    }
}

uint32_t clock_sysclk_hz(void) { return s_sysclk_hz; }
uint32_t clock_apb1_hz(void)   { return s_apb1_hz; }
uint32_t clock_apb2_hz(void)   { return s_apb2_hz; }
bool     clock_hse_ok(void)    { return s_hse_ok; }
uint32_t clock_cycles(void)    { return DWT->CYCCNT; }
uint32_t clock_cycles_to_us(uint32_t cycles) { return cycles / s_cycles_per_us; }

/* ============================================================================
 * 寄存器等待辅助
 * ==========================================================================*/
static bool wait_bits_set(volatile uint32_t *reg, uint32_t mask, uint32_t loops)
{
    while (loops-- > 0U) {
        if ((*reg & mask) != 0U) {
            return true;
        }
    }
    return false;
}

static bool wait_bits_clear(volatile uint32_t *reg, uint32_t mask, uint32_t loops)
{
    while (loops-- > 0U) {
        if ((*reg & mask) == 0U) {
            return true;
        }
    }
    return false;
}

/* ============================================================================
 * DWT 周期计数器（delay_us 用）
 * ==========================================================================*/
static void dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
}

/* ============================================================================
 * SysTick 1ms 启动
 * ==========================================================================*/
static void systick_start(void)
{
    SystemCoreClock = s_sysclk_hz;
    s_cycles_per_us = s_sysclk_hz / 1000000U;
    if (s_cycles_per_us == 0U) {
        s_cycles_per_us = 1U;
    }
    (void)SysTick_Config(s_sysclk_hz / 1000U); /* 1ms；168MHz 下重装值 167999 */
    NVIC_SetPriority(SysTick_IRQn, 0U);
    __enable_irq();
}

/* 极端兜底：PLL 切换失败时退回 HSI 直跑 16MHz（UART 仍可 115200） */
static void fallback_hsi_direct(void)
{
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_HSI;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_HSI) {
        /* 等切回 HSI */
    }
    s_sysclk_hz = 16000000U;
    s_apb1_hz   = 16000000U;
    s_apb2_hz   = 16000000U;
    SystemCoreClock = s_sysclk_hz;
    systick_start();
}

/* ============================================================================
 * 公共接口
 * ==========================================================================*/

/* 由启动文件调用（.data/.bss 初始化之前）：只打开 FPU，不碰任何全局变量 */
void SystemInit(void)
{
#if (__FPU_PRESENT == 1) && (__FPU_USED == 1)
    /* CPACR：使能 CP10/CP11（FPU）全访问，硬浮点指令才能执行 */
    SCB->CPACR |= ((3UL << (10U * 2U)) | (3UL << (11U * 2U)));
#endif
}

void SystemCoreClockUpdate(void)
{
    SystemCoreClock = s_sysclk_hz;
}

void clock_init(void)
{
    /* 1) 先确保 HSI 可用（后续任何失败都能回退） */
    RCC->CR |= RCC_CR_HSION;
    (void)wait_bits_set(&RCC->CR, RCC_CR_HSIRDY, HSE_WAIT_LOOPS);

    /* 2) 尝试 HSE 8MHz */
    RCC->CR |= RCC_CR_HSEON;
    if (wait_bits_set(&RCC->CR, RCC_CR_HSERDY, HSE_WAIT_LOOPS)) {
        s_hse_ok = true;
    } else {
        s_hse_ok = false;
        RCC->CR &= ~RCC_CR_HSEON;   /* 起振失败，关掉 HSE */
    }

    /* 3) PLL 参数：VCO 输入必须 1MHz
     *    HSE: 8MHz / PLLM(8)  = 1MHz，PLLN=336 -> 336MHz，PLLP=/2 -> 168MHz，PLLQ=/7 -> 48MHz
     *    HSI: 16MHz / PLLM(16) = 1MHz，同上
     */
    uint32_t pllm;
    uint32_t pllsrc;
    if (s_hse_ok) {
        pllm   = BOARD_HSE_HZ / 1000000U;
        pllsrc = RCC_PLLCFGR_PLLSRC_HSE;
    } else {
        pllm   = 16U;
        pllsrc = RCC_PLLCFGR_PLLSRC_HSI;
    }

    RCC->CR &= ~RCC_CR_PLLON;
    (void)wait_bits_clear(&RCC->CR, RCC_CR_PLLRDY, HSE_WAIT_LOOPS);

    RCC->PLLCFGR = ((pllm & 0x3FU) << RCC_PLLCFGR_PLLM_Pos) |
                   (336U << RCC_PLLCFGR_PLLN_Pos) |
                   (0U   << RCC_PLLCFGR_PLLP_Pos) |   /* PLLP=00 -> /2 */
                   pllsrc |
                   (7U << RCC_PLLCFGR_PLLQ_Pos);

    /* 4) 168MHz 需要 5 个 Flash 等待周期（VDD 2.7-3.6V）并打开预取/缓存 */
    FLASH->ACR = (FLASH->ACR & ~FLASH_ACR_LATENCY) |
                 FLASH_ACR_LATENCY_5WS |
                 FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN;

    /* 5) 总线分频：AHB=/1(168MHz)，APB1=/4(42MHz)，APB2=/2(84MHz) */
    RCC->CFGR = (RCC->CFGR & ~(RCC_CFGR_HPRE | RCC_CFGR_PPRE1 | RCC_CFGR_PPRE2)) |
                RCC_CFGR_HPRE_DIV1 | RCC_CFGR_PPRE1_DIV4 | RCC_CFGR_PPRE2_DIV2;

    /* 6) 启动 PLL 并切换 SYSCLK */
    RCC->CR |= RCC_CR_PLLON;
    if (!wait_bits_set(&RCC->CR, RCC_CR_PLLRDY, PLL_WAIT_LOOPS)) {
        fallback_hsi_direct();
        dwt_init();
        return;
    }

    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL;
    {
        uint32_t loops = PLL_WAIT_LOOPS;
        while (((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) && (loops-- > 0U)) {
            /* 等切换完成 */
        }
        if ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {
            fallback_hsi_direct();
            dwt_init();
            return;
        }
    }

    s_sysclk_hz = BOARD_SYSCLK_HZ;   /* 168MHz */
    s_apb1_hz   = BOARD_SYSCLK_HZ / 4U;   /* 42MHz */
    s_apb2_hz   = BOARD_SYSCLK_HZ / 2U;   /* 84MHz */
    SystemCoreClock = s_sysclk_hz;

    dwt_init();
    systick_start();
}
