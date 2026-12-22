#ifndef STEPPER_H
#define STEPPER_H
#include <stdbool.h>
#include <stdint.h>

/* 1 mm lead screw, 3200 pulses per millimetre, usable stroke 279.84 mm.
 * A single command may cover the whole stroke. */
enum { STEPPER_PULSES_PER_MM = 3200, STEPPER_STROKE_100MM = 27984,
       STEPPER_MAX_PULSES = 895488 };
#define STEPPER_DEFAULT_RPM 300U

void stepper_init(void);
void stepper_poll(void);
bool stepper_ready(void);
bool stepper_move(int32_t pulses, uint16_t rpm);
bool stepper_mark_height(int32_t hundredths_mm);
bool stepper_prepare_camera(void);
/** Move to the saved camera height even when the live position differs. */
bool stepper_prepare_camera_from_saved(void);
bool stepper_camera_ready(void);
void stepper_stop(void);
void stepper_reset(void);
bool stepper_busy(void);
void stepper_report(void);
bool stepper_info(void);
#endif
