/**
 * servo.h -- three independent hobby-servo outputs
 *
 * Channel mapping:
 *   1 = gimbal servo    PE5 / TIM9_CH1, PE2 start target 180 degrees
 *   2 = stage servo     PB9 / TIM11_CH1
 *   3 = gripper servo   PB14 / TIM12_CH1
 *
 * The PCA9685 channel mapping is CH0=stage, CH1=gimbal, CH2=gripper.
 * If no board is detected, the direct PWM pins remain available as a fallback.
 * Both paths use a 50 Hz PWM frame.
 */
#ifndef SERVO_H
#define SERVO_H

#include <stdbool.h>
#include <stdint.h>

#define SERVO_COUNT             3U
#define SERVO_ANGLE_MAX         180

typedef enum {
    SERVO_GIMBAL = 0,
    SERVO_STAGE = 1,
    SERVO_GRIPPER = 2
} servo_id_t;

typedef struct {
    uint16_t min_us, max_us, center_us;
} servo_limits_t;

#define SERVO_DEFAULT_LIMITS {500U, 2500U, 1500U}
#define SERVO_BOOT_RELEASE (-1)
bool servo_limits_valid(const servo_limits_t *limits);
void servo_init(void);
void servo_center(uint8_t idx);
void servo_release(uint8_t idx);

/** Set an open-loop angle, clamped to 0..180 degrees. */
void servo_set_angle(uint8_t idx, int16_t angle_deg);
/** Set an angle in tenths of a degree, useful for calibrated half-degree stops. */
void servo_set_angle10(uint8_t idx, int16_t angle10);

/** Set a raw pulse width in microseconds, clamped to the channel limits. */
void servo_set_pulse_us(uint8_t idx, uint16_t pulse_us);

/** Set the per-channel safe pulse range and centre point. */
bool servo_configure(uint8_t idx, uint16_t min_us, uint16_t max_us,
                     uint16_t center_us);

int16_t servo_get_angle(uint8_t idx);
uint16_t servo_get_pulse_us(uint8_t idx);
bool servo_is_released(uint8_t idx);

/**
 * Start a local, deterministic 50 Hz (20 ms) jerk-limited ramp on an already
 * energised channel.  The channel must currently output a non-zero pulse.
 * duration_ms is rounded up to whole 20 ms PWM frames (1..60000 ms).
 * A manual servo command cancels an active ramp.
 */
bool servo_ramp_start(uint8_t idx, uint16_t target_us, uint32_t duration_ms);
void servo_ramp_cancel(void);
bool servo_ramp_active(void);

/** Advance the local ramp.  Called once per millisecond from SysTick_Handler. */
void servo_tick(void);

#endif /* SERVO_H */
