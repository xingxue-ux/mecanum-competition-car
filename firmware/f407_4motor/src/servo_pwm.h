#ifndef SERVO_PWM_H
#define SERVO_PWM_H
#include "servo.h"
/* PCA9685 is preferred automatically when present at 0x40. */
void servo_pwm_init(void);
void servo_pwm_write(uint8_t idx, uint16_t pulse_us);
bool servo_pwm_uses_pca9685(void);
#endif
