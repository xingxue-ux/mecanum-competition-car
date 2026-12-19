/* Host model of the open-loop servo output and the local timer-paced ramp. */
#include "servo.h"
#include "servo_pwm.h"
#include "config.h"
#include <assert.h>
#include <stdio.h>

static cfg_t cfg;
static uint16_t hw[SERVO_COUNT];

cfg_t *config_get(void) { return &cfg; }
void servo_pwm_init(void) { for (unsigned i = 0; i < SERVO_COUNT; ++i) hw[i] = 0; }
void servo_pwm_write(uint8_t idx, uint16_t pulse) { assert(idx < SERVO_COUNT); hw[idx] = pulse; }

static void run_ms(unsigned ms)
{
    while (ms--) servo_tick();
}

int main(void)
{
    for (unsigned i = 0; i < SERVO_COUNT; ++i)
        cfg.servo[i] = (servo_limits_t)SERVO_DEFAULT_LIMITS;
    servo_init();
    for (unsigned i = 0; i < SERVO_COUNT; ++i) {
        assert(hw[i] == 0U && servo_is_released(i));
        assert(servo_get_pulse_us(i) == 0U);
    }

    /* A ramp starts only on a channel that is already energised. */
    assert(!servo_ramp_start(SERVO_GIMBAL, 500U, 10000U));
    assert(!servo_ramp_active());
    servo_set_pulse_us(SERVO_GIMBAL, 2500U);
    assert(hw[0] == 2500U && servo_get_angle(0) == 180);

    /* 2500 -> 500 us in 10 s: 500 hardware updates at exactly 20 ms. */
    assert(servo_ramp_start(SERVO_GIMBAL, 500U, 10000U));
    assert(servo_ramp_active());
    assert(hw[0] == 2500U);                    /* no jump before the first frame */
    int prev = 2500;
    unsigned moved = 0, max_step = 0;
    for (unsigned ms = 1; ms <= 10000U; ++ms) {
        servo_tick();
        if (ms % 20U == 0U) {
            int now = hw[0];
            assert(now <= prev);
            unsigned step = (unsigned)(prev - now);
            if (step > 0U) moved++;
            if (step > max_step) max_step = step;
            prev = now;
        } else {
            assert(hw[0] == prev);             /* only one write per PWM frame */
        }
    }
    assert(hw[0] == 500U && servo_get_pulse_us(SERVO_GIMBAL) == 500U);
    assert(servo_get_angle(SERVO_GIMBAL) == 0);
    assert(!servo_ramp_active());
    assert(moved > 400U);
    assert(max_step <= 8U);                    /* peak 400 us/s * 20 ms */
    run_ms(1000U);
    assert(hw[0] == 500U);

    /* Reverse travel and a manual write cancelling the active local ramp. */
    assert(servo_ramp_start(SERVO_GIMBAL, 2500U, 10000U));
    run_ms(2000U);
    assert(servo_ramp_active() && hw[0] > 500U && hw[0] < 2500U);
    servo_set_pulse_us(SERVO_GIMBAL, 1500U);
    assert(!servo_ramp_active() && hw[0] == 1500U);
    run_ms(1000U);
    assert(hw[0] == 1500U);

    /* Duration rounds up to whole 20 ms frames; invalid ranges are rejected. */
    assert(servo_ramp_start(SERVO_GIMBAL, 2500U, 1U));
    run_ms(19U);
    assert(hw[0] == 1500U);
    run_ms(1U);
    assert(hw[0] == 2500U && !servo_ramp_active());
    assert(!servo_ramp_start(SERVO_GIMBAL, 400U, 100U));
    assert(!servo_ramp_start(SERVO_GIMBAL, 500U, 60001U));
    assert(!servo_ramp_start(9U, 500U, 100U));

    /* J2/J3 share the implementation; a manual release cancels output. */
    servo_set_pulse_us(SERVO_STAGE, 1500U);
    assert(servo_ramp_start(SERVO_STAGE, 2000U, 1000U));
    run_ms(1000U);
    assert(hw[1] == 2000U && hw[0] == 2500U);

    /* Reconfiguring any channel is a manual takeover and cancels the ramp. */
    assert(servo_ramp_start(SERVO_GIMBAL, 500U, 10000U));
    run_ms(1000U);
    uint16_t before_override = hw[0];
    assert(servo_ramp_active() && before_override < 2500U);
    assert(servo_configure(SERVO_STAGE, 500U, 2500U, 1500U));
    run_ms(1000U);
    assert(!servo_ramp_active() && hw[0] == before_override);

    servo_release(SERVO_GIMBAL);
    assert(hw[0] == 0U && servo_is_released(SERVO_GIMBAL));

    printf("servo_test ok: outputs=3, ramp=20ms deterministic, max step=%u us\n", max_step);
    return 0;
}
