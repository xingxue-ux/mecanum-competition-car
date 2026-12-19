#define APP_VERSION "1.5.0-odo27"

#include <stdlib.h>

#include "board_config.h"
#include "clock.h"
#include "uart.h"
#include "log.h"
#include "motor.h"
#include "encoder.h"
#include "chassis.h"
#include "speed_ctrl.h"
#include "motion.h"
#include "imu.h"
#include "nav.h"
#include "config.h"
#include "console.h"
#include "stepper.h"
#include "servo.h"
#include "k230.h"
#include "teach.h"
#include "route11.h"
#include "mission.h"

/* PC13 板载 LED，低电平点亮。 */
static void led_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN;
    GPIOC->MODER = (GPIOC->MODER & ~(3UL << 26U)) | (1UL << 26U);
    GPIOC->OTYPER &= ~(1UL << 13U);
    GPIOC->OSPEEDR = (GPIOC->OSPEEDR & ~(3UL << 26U)) | (1UL << 26U);
    GPIOC->PUPDR &= ~(3UL << 26U);
    GPIOC->BSRR = 1UL << 13U;
}

/* PE2: normally open button to GND. PE3: 16-pixel WS2812 data input. */
static void panel_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOEEN;
    GPIOE->BSRR = GPIO_BSRR_BR3;
    GPIOE->OTYPER &= ~GPIO_OTYPER_OT_3;
    GPIOE->OSPEEDR |= GPIO_OSPEEDR_OSPEED3;
    GPIOE->PUPDR = (GPIOE->PUPDR & ~(GPIO_PUPDR_PUPDR2 | GPIO_PUPDR_PUPDR3)) |
                   GPIO_PUPDR_PUPDR2_0;
    GPIOE->MODER = (GPIOE->MODER & ~(GPIO_MODER_MODER2 | GPIO_MODER_MODER3)) |
                   GPIO_MODER_MODER3_0;
}

/* 168 MHz core, 800 kbit/s. Send one pixel per critical section (~30 us)
 * so a UART byte arriving at 115200 baud can be serviced between pixels. */
static void ring_frame(bool on)
{
    enum { PIXELS = 16, BIT_CYCLES = 210, ZERO_HIGH = 52, ONE_HIGH = 113 };
    const uint32_t grb = on ? 0x101010U : 0U;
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

/* Send a black frame on boot to clear a separately powered ring. Leave
 * PE3 low between frames for the latch, including after a quick cancel. */
static void ring_poll(bool on)
{
    static bool requested;
    static unsigned remaining = 3;
    static uint32_t last_frame;
    if (requested != on) {
        requested = on;
        remaining = 3;
    }
    if (!remaining || millis() - last_frame < 2U) return;
    if (clock_sysclk_hz() != 168000000U || !(DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) ||
        !(CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk)) return;
    ring_frame(on);
    last_frame = millis();
    --remaining;
}

static void led_poll(bool ready, bool fault)
{
    static bool on;
    const uint32_t interval = fault ? 125U : 500U;
    const bool want = (!fault && ready) || ((millis() / interval) & 1U) != 0U;
    if (want != on) {
        on = want;
        GPIOC->BSRR = on ? (1UL << 29U) : (1UL << 13U);
    }
}

static void print_banner(void)
{
    log_printf("\r\n四路麦轮控制固件 v%s\r\n", APP_VERSION);
    log_printf("控制台 USART1 PA9/PA10 115200；K230 USART3；X42S UART4\r\n");
    log_printf("电机 PWM=%luHz，编码器 %d 计数/圈\r\n", (unsigned long)PWM_FREQ_HZ, ENCODER_CPR);
}

/* 上电自跑前留 3 秒窗口；任意串口输入中止倒计时。 */
static bool autorun_countdown(uint32_t seconds)
{
    const uint32_t start = millis();
    uint32_t last_blink = start;
    bool on = false;
    while (millis() - start < seconds * 1000UL) {
        log_poll();
        stepper_poll();
        uint8_t byte;
        if (uart_read_byte(CONSOLE_UART, &byte)) {
            GPIOC->BSRR = 1UL << 13U;
            return false;
        }
        if (millis() - last_blink >= 120U) {
            last_blink = millis();
            on = !on;
            GPIOC->BSRR = on ? (1UL << 29U) : (1UL << 13U);
        }
    }
    GPIOC->BSRR = 1UL << 13U;
    return true;
}

static bool all_stopped(void)
{
    for (uint8_t i = 0; i < 4U; i++) {
        const int32_t rpm = (int32_t)encoder_get_rpm(i);
        if (speed_ctrl_get(i)->target || motor_get_duty(i) || abs(rpm) > 2) {
            return false;
        }
    }
    return true;
}

int main(void)
{
    clock_init();
    /* Brake immediately on reset. Buffer early READY and console STOP frames
     * while the supplies settle, before starting sensor initialization. */
    motor_init();
    led_init();
    panel_init();
    uart_init(CONSOLE_UART, BOARD_UART_BAUD);
    k230_init();
    stepper_init();
    print_banner();
    log_printf("[启动] 上电满 1 秒后初始化，等待 PE2 按键\r\n");
    while (millis() < 1000U) {
        log_poll();
        ring_poll(false);
        led_poll(false, false);
    }

    const bool config_ok = config_load();
    cfg_t *config = config_get();
    profile_config = config->profile;

    servo_init();
    encoder_init();
    speed_ctrl_init();
    speed_ctrl_set_gains(config->wheel_kp100, config->wheel_ki100);
    motion_init();
    bool imu_online = imu_init();
    for (unsigned retry = 0; !imu_online && retry < 2U; ++retry) {
        delay_ms(100U);
        imu_online = imu_init();
    }
    log_printf("[IMU] %s\r\n", imu_online ? "sensor online" : "sensor offline, pose disabled");
    nav_init();
    chassis_init();
    console_init();
    teach_init();
    if (imu_online && imu_restore_saved()) {
        teach_mark_restored();
        log_printf("[IMU] 已恢复 Flash 标定\r\n");
    }

    motion_set_cal(config->kx, config->ky, config->kw);
    nav_clear_path();
    for (uint8_t i = 0; i < config->path_len && i < CFG_MAX_POINTS; i++) {
        nav_add_point(config->pts[i].x_mm, config->pts[i].y_mm, config->pts[i].deg10,
                      (uint32_t)config->pts[i].dwell_ms);
    }
    log_printf("[配置] %s KX=%ld KY=%ld KW=%ld 路径=%u 点\r\n",
               config_ok ? "Flash" : "默认", (long)config->kx, (long)config->ky,
               (long)config->kw, (unsigned)config->path_len);
    log_printf("[启动] 电机已停止\r\n");
    mission_init(millis());

    bool autorun_active = false;
    if (!FIELD_TEST_BOOT && config->auto_run && config->path_len > 0U) {
        log_printf("[自动] 3 秒后执行路径，串口输入可中止\r\n");
        if (autorun_countdown(3U)) {
            nav_run_path();
            autorun_active = true;
        }
    } else {
        log_printf("[启动] 等待静止、航向和丝杆就绪\r\n");
    }

    uint32_t last_speed = millis();
    uint32_t last_brake_check = last_speed;
    uint32_t last_rearm = millis();

    while (true) {
        log_poll();
        bool neutral = true;
        for (unsigned i = 0; i < 4; i++) {
            if (speed_ctrl_get(i)->target || motor_get_duty(i)) neutral = false;
        }
        imu_poll(neutral);

        teach_poll();
        stepper_poll();
        console_poll();
        k230_poll();

        const uint32_t now = millis();
        const bool stationary = !nav_busy() && !teach_active() && all_stopped();
        const bool pressed = (GPIOE->IDR & GPIO_IDR_ID2) == 0U;
        mission_button_poll(now, pressed, stationary);
        if (route11_active()) {
            route11_poll(now, stationary);
        }
        const uint32_t elapsed = now - last_speed;
        if (now - last_brake_check >= 10U || elapsed >= SPEED_PERIOD_MS) {
            last_brake_check = now;
            motion_check_left_brake(elapsed);
        }
        if (elapsed >= SPEED_PERIOD_MS) {
            last_speed = now;
            encoder_poll(elapsed);
            motion_update(elapsed);
            nav_update(elapsed);
            speed_ctrl_update(elapsed);
            const bool stationary_after_update =
                !nav_busy() && !teach_active() && all_stopped();
            mission_poll(millis(), stationary_after_update);
            if (route11_active()) route11_poll(millis(), stationary_after_update);

            /* 姿态跟踪失效后，只允许在无动作、四轮静止时从 Flash 重新找平。 */
            if (!imu_ok() && !motion_busy() && !nav_busy() && !teach_active() &&
                !mission_active() &&
                all_stopped() && now - last_rearm >= 1500U) {
                last_rearm = now;
                if (imu_restore_saved()) {
                    teach_mark_restored();
                    log_printf("[IMU] 静止回正，已恢复 Flash 标定\r\n");
                }
            }
        }

        if (autorun_active && config->loop_run && !nav_busy() && !route11_active() &&
            nav_path_len() > 0U && nav_path_completed() == nav_path_len()) {
            static uint32_t idle_since;
            if (idle_since == 0U) {
                idle_since = millis();
            } else if (millis() - idle_since >= 2000U) {
                idle_since = 0U;
                nav_run_path();
            }
        }
        const bool active = mission_active() || route11_active();
        ring_poll(mission_camera_light() || route11_camera_light());
        const bool fault = mission_faulted() || route11_faulted() ||
                           (!active && now > 4000U &&
                           (!imu_ok() || !stepper_ready()));
        led_poll(!active && mission_button_ready(stationary), fault);
    }
}
