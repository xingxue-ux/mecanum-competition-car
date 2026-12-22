/**
 * clock.h -- 系统时钟 / 毫秒节拍 / 微秒延时
 */
#ifndef CLOCK_H
#define CLOCK_H

#include <stdint.h>
#include <stdbool.h>

/** 初始化 168MHz 时钟（HSE 8MHz 优先，失败自动回退 HSI 16MHz）并启动 SysTick(1ms)。 */
void clock_init(void);

/** 上电以来的毫秒计数（SysTick 中断里递增，1ms 分辨率）。 */
uint32_t millis(void);

/** 毫秒级忙等延时。 */
void delay_ms(uint32_t ms);

uint32_t clock_sysclk_hz(void);
uint32_t clock_apb1_hz(void);
uint32_t clock_apb2_hz(void);
uint32_t clock_cycles(void);
uint32_t clock_cycles_to_us(uint32_t cycles);

/** HSE 是否成功起振；false 表示已回退 HSI。 */
bool clock_hse_ok(void);

#endif /* CLOCK_H */
