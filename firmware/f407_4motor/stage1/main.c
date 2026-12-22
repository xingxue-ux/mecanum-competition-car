/* STM32F407 first-stage image. Only PE2 may initiate a run. */
#include "board_config.h"
#include "chassis.h"
#include "clock.h"
#include "config.h"
#include "encoder.h"
#include "faultlog.h"
#include "imu.h"
#include "k230.h"
#include "log.h"
#include "motion.h"
#include "motor.h"
#include "panel.h"
#include "speed_ctrl.h"
#include "stage.h"
#include "stepper.h"
#include "uart.h"
#include <stdlib.h>

static bool stopped(void)
{
    for (unsigned i = 0; i < MOTOR_COUNT; ++i) {
        if (speed_ctrl_get(i)->target || motor_get_duty(i) || abs(encoder_get_rpm(i)) > 2)
            return false;
    }
    return true;
}

static void indicate(uint32_t now, bool stationary)
{
    static uint32_t last_report;
    stage_phase_t phase = stage_phase();
    ring_poll(stage_light());
    if (phase == ZONE2_STOP || phase == QR_READY) {
        unsigned pulse = now % 2000U;
        bool on = pulse < 150U || (pulse >= 300U && pulse < 450U) ||
                  (phase == QR_READY && pulse >= 600U && pulse < 750U);
        GPIOC->BSRR = on ? GPIO_BSRR_BR13 : GPIO_BSRR_BS13;
    } else {
        led_poll(stage_ready(stationary), phase == FAILED);
    }
    if (now - last_report >= 5000U && phase != STANDBY && phase != QR_READY &&
        phase != ZONE2_STOP && phase != FAILED) {
        last_report = now;
        stage_report(now);
    }
}

int main(void)
{
    clock_init();
    motor_init();
    led_init();
    panel_init();
    uart_init(CONSOLE_UART, BOARD_UART_BAUD);
    k230_init();
    stepper_init();
    log_printf("\r\n[BOOT] F407 stage1-qr v1\r\n");
    while (millis() < 1000U) {
        log_poll();
        ring_poll(false);
        led_poll(false, false);
    }

    bool loaded = config_load();
    const cfg_t *cfg = config_get();
    profile_config = cfg->profile;
    servo_init();
    encoder_init();
    speed_ctrl_init();
    speed_ctrl_set_gains(cfg->wheel_kp100, cfg->wheel_ki100);
    chassis_init();
    motion_init();
    motion_set_cal(cfg->kx, cfg->ky, cfg->kw);
    stage_serial_init();
    stage_init(millis());
    /* 上一轮如果是欠压/看门狗复位，在这里留下证据；正常上电不记。 */
    faultlog_record_reset(millis());
    if (!loaded || cfg->imu_cal.magic != CFG_IMU_MAGIC) {
        log_printf("[BOOT] missing Flash calibration\r\n");
    }

    uint32_t last_speed = millis();
    uint32_t last_brake = last_speed;
    uint32_t last_imu_try = last_speed - 1500U;
    while (true) {
        log_poll();
        stage_serial_poll();
        stepper_poll();
        k230_poll();
        const bool stationary = stopped();
        imu_poll(stationary);
        uint32_t now = millis();
        /* Re-level only at rest before zone acquisition, never during a leg.
         * Initialization can block for 280 ms, so restart the speed timebase. */
        if ((stage_phase() == STANDBY || stage_phase() == WAIT_IMU) &&
            stationary && !imu_ok() && now - last_imu_try >= 1500U) {
            last_imu_try = now;
            bool restored = imu_init() && imu_restore_saved();
            log_printf("[BOOT] IMU %s\r\n", restored ? "ready" : "retry");
            now = millis();
            last_speed = last_brake = now;
            continue;
        }
        uint32_t dt = now - last_speed;
        if (now - last_brake >= 10U || dt >= SPEED_PERIOD_MS) {
            last_brake = now;
            motion_check_left_brake(dt);
        }
        if (dt >= SPEED_PERIOD_MS) {
            last_speed = now;
            encoder_poll(dt);
            motion_update(dt);
            speed_ctrl_update(dt);
        }
        const bool still = stopped();
        stage_poll(now, (GPIOE->IDR & GPIO_IDR_ID2) == 0U, still);
        indicate(now, still);
    }
}
