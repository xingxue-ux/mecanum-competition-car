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
#include "panel.h"
#include "scanner.h"

/* RAM debug mailbox for bench servo checks when no console UART is attached.
 * Write index, angle and a new request number through SWD. The request is
 * handled by the normal main loop so SysTick and the hardware I2C driver keep
 * their regular execution context. */
volatile uint8_t g_servo_debug_index;
volatile int16_t g_servo_debug_angle;
volatile uint32_t g_servo_debug_request;
volatile uint32_t g_servo_debug_done;

static void servo_debug_poll(void)
{
    static uint32_t seen;
    if (g_servo_debug_request == seen) return;
    seen = g_servo_debug_request;
    if (g_servo_debug_index < SERVO_COUNT) {
        servo_set_angle(g_servo_debug_index, g_servo_debug_angle);
    }
    g_servo_debug_done = seen;
}

/* 主程序负责“把各个模块接起来”，不直接在这里写路线细节：
 *   1. 上电先刹车并初始化串口；
 *   2. 读取 Flash 参数和标定；
 *   3. 主循环不断轮询电机、丝杆、K230、扫码器和任务状态机；
 *   4. 任务状态机决定车到底往哪里走、什么时候抓。 */
static void print_banner(void)
{
    log_printf("\r\n四路麦轮控制固件 v%s\r\n", APP_VERSION);
    log_printf("控制台 USART1；扫码 USART2；K230 USART3；X42S UART4\r\n");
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
        /* 保留旧的自动路径功能。测试模式下不会走到这里。 */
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
    /* 这里的“静止”既看电机输出，也看四个轮子的实际转速。
     * 不能只看目标速度，否则刚停车但轮子还在惯性转时会被误判为静止。 */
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
    /* 先让电机保持停止，再初始化显示、面板和各个串口。急停状态必须在
     * 传感器初始化之前建立，避免上电期间底盘意外动作。 */
    clock_init();
    /* Brake immediately on reset. Buffer early READY and console STOP frames
     * while the supplies settle, before starting sensor initialization. */
    motor_init();       /* 先把四路电机拉到安全停止状态。 */
    led_init();
    panel_init();
    uart_init(CONSOLE_UART, BOARD_UART_BAUD); /* USART1：命令/日志/BLE。 */
    /* USART3 接 K230，UART4 接 X42S 丝杆驱动器。 */
    k230_init();
    stepper_init();
    print_banner();
    log_printf("[启动] 上电满 1 秒后初始化，等待 PE2 按键\r\n");
    /* 电源刚上电时先空等 1 秒，不急着读 IMU 和参数，避免低压瞬间误动作。 */
    while (millis() < 1000U) {
        log_poll();
        ring_poll(false);
        led_poll(false, false);
    }

    /* 参数和高度检查点都保存在 Flash；标定值失效时使用安全默认值。 */
    const bool config_ok = config_load();
    cfg_t *config = config_get();
    profile_config = config->profile;

    /* 参数加载完成后再启动舵机、编码器和运动控制，避免使用未初始化参数。 */
    servo_init();
    encoder_init();
    speed_ctrl_init();
    speed_ctrl_set_gains(config->wheel_kp100, config->wheel_ki100);
    motion_init();
    bool imu_online = imu_init();
    /* IMU 有时上电第一次不应答，所以隔 100 ms 再试两次。
     * 如果三次都失败，主控和其他外设仍会启动，但航向、静止判断等依赖 IMU
     * 的功能会不可用，正式任务的安全检查不会放行，车辆不会带着未知姿态跑路线。 */
    for (unsigned retry = 0; !imu_online && retry < 2U; ++retry) {
        delay_ms(100U);
        imu_online = imu_init();
    }
    log_printf("[IMU] %s\r\n", imu_online ? "sensor online" : "sensor offline, pose disabled");
    nav_init();
    chassis_init();
    console_init();
    /* USART2 专用于 ADL615H，9600 8N1 连续输出二维码文本。 */
    scanner_init();
    teach_init();       /* 手动测线/示教模式初始化。 */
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
    /* 复位任务状态机。此时只初始化夹爪和载物台，云台与丝杆等待 PE2。 */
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
        /* 这是不返回的主循环。所有硬件都做非阻塞轮询，尽量不让车因为等待串口
         * 或屏幕上的一帧图像而失去电机控制。 */
        log_poll();
        bool neutral = true;
        for (unsigned i = 0; i < 4; i++) {
            if (speed_ctrl_get(i)->target || motor_get_duty(i)) neutral = false;
        }
        imu_poll(neutral); /* neutral=true 表示底盘当前没有主动驱动。 */

        teach_poll();
        /* 各串口均使用非阻塞轮询，不能让扫码或 K230 等待阻塞底盘控制。 */
        stepper_poll();
        console_poll();
        servo_debug_poll();
        scanner_poll();
        k230_poll();

        const uint32_t now = millis();
        const bool stationary = !nav_busy() && !teach_active() && all_stopped();
        const bool pressed = (GPIOE->IDR & GPIO_IDR_ID2) == 0U;
        /* PE2 是所有正式任务和训练流程的唯一启动入口。 */
        mission_button_poll(now, pressed, stationary);
        /* 旧 route11 任务仍保留兼容；完整比赛/训练主要由 mission_* 驱动。 */
        if (route11_active()) {
            route11_poll(now, stationary);
        }
        const uint32_t elapsed = now - last_speed;
        if (now - last_brake_check >= 10U || elapsed >= SPEED_PERIOD_MS) {
            last_brake_check = now;
            motion_check_left_brake(elapsed);
        }
        /* 每 50 ms 更新一次速度闭环和任务状态机，和电机控制周期保持一致。 */
        if (elapsed >= SPEED_PERIOD_MS) {
            last_speed = now;
            encoder_poll(elapsed);
            motion_update(elapsed);
            nav_update(elapsed);
            speed_ctrl_update(elapsed);
            const bool stationary_after_update =
                !nav_busy() && !teach_active() && all_stopped();
            /* 50 ms 控制周期推进路线、视觉、丝杆和舵机服务状态机。 */
            mission_poll(millis(), stationary_after_update);
            if (route11_active()) route11_poll(millis(), stationary_after_update);

            /* 姿态跟踪失效后，只允许在无动作、四轮静止时从 Flash 重新找平。
             * 车在移动时绝不重标 IMU，否则会把运动加速度当成重力。 */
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
        /* 灯环亮表示任务正在运行；故障时 LED 快闪，空闲就绪时慢闪/常亮。 */
        const bool active = mission_active() || route11_active();
        ring_poll(mission_camera_light() || route11_camera_light());
        const bool fault = mission_faulted() || route11_faulted() ||
                           (!active && now > 4000U &&
                           (!imu_ok() || !stepper_ready()));
        led_poll(!active && mission_button_ready(stationary), fault);
    }
}
