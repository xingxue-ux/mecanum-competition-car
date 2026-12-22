/* Hardware bring-up image: PC13 heartbeat LED + PE3 WS2812 fill-light ring.
 * Nothing else is initialised -- no motors, no UART, no stepper, no servos.
 * Flash this when a light does not come on and you need to separate a pin or
 * wiring fault from a fault in the rest of the firmware. */
#include "board_config.h"
#include "clock.h"
#include "panel.h"

/* clock.c's SysTick_Handler pokes servo_tick() on every millisecond, and the
 * C runtime expects _init/_fini even with -nostartfiles. This image links only
 * clock.c and panel.c, so supply the three symbols here instead of dragging in
 * the servo driver and its timer setup. */
void servo_tick(void) {}
void _init(void) {}
void _fini(void) {}

/* Same 800 kHz bit-bang as panel.c (168 MHz -> 210 core cycles per bit) but it
 * takes an arbitrary GRB word instead of panel.c's fixed dim white, so the walk
 * below actually exercises all three colour channels of every pixel. */
static void ring_write(uint32_t grb)
{
    enum { PIXELS = 16, BIT_CYCLES = 210, ZERO_HIGH = 52, ONE_HIGH = 113 };
    const uint32_t mask = __get_PRIMASK();
    for (unsigned pixel = 0; pixel < PIXELS; ++pixel) {
        __disable_irq();
        for (uint32_t bit = 1U << 23; bit; bit >>= 1) {
            const uint32_t high = (grb & bit) ? ONE_HIGH : ZERO_HIGH;
            const uint32_t start = DWT->CYCCNT;
            GPIOE->BSRR = GPIO_BSRR_BS3;
            while (DWT->CYCCNT - start < high) {}
            GPIOE->BSRR = GPIO_BSRR_BR3;
            while (DWT->CYCCNT - start < BIT_CYCLES - 16U) {}
        }
        __set_PRIMASK(mask);
    }
}

int main(void)
{
    /* GRB order: red, green, blue, white -- one second each, never dark, so the
     * ring is visibly lit for the whole run. */
    static const uint32_t colours[] = {
        0xFF0000U, 0x00FF00U, 0x0000FFU, 0xFFFFFFU
    };
    enum { COLOUR_MS = 1000, LATCH_MS = 2 };
    const unsigned count = sizeof(colours) / sizeof(colours[0]);

    clock_init();
    led_init();
    panel_init();

    unsigned step = 0;
    uint32_t since = millis();
    while (true) {
        /* PC13 is active low. Blink it at ~2 Hz for the whole run so a lit LED
         * alone proves the MCU is alive even if the ring stays dark. */
        GPIOC->BSRR = (millis() & 256U) ? GPIO_BSRR_BR13 : GPIO_BSRR_BS13;
        if (millis() - since >= COLOUR_MS) {
            since = millis();
            step = (step + 1U) % count;
        }
        ring_write(colours[step]);
        delay_ms(LATCH_MS);   /* >50 us low is all the latch needs; 2 ms is safe */
    }
}
