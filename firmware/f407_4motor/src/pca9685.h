#ifndef PCA9685_H
#define PCA9685_H

#include <stdbool.h>
#include <stdint.h>

/* Probe and configure a PCA9685 at 7-bit address 0x40 for 50 Hz servo PWM. */
bool pca9685_init(void);
bool pca9685_set_pulse_us(uint8_t channel, uint16_t pulse_us);
bool pca9685_uses_swapped_pins(void);
bool pca9685_uses_alternate_pins(void);
uint8_t pca9685_address(void);

#endif
