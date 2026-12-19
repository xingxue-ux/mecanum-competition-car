#ifndef MISSION_H
#define MISSION_H

#include <stdbool.h>
#include <stdint.h>

void mission_init(uint32_t now);
void mission_poll(uint32_t now, bool stationary);
void mission_button_poll(uint32_t now, bool pressed, bool stationary);
void mission_abort(const char *reason, uint32_t now);
bool mission_active(void);
bool mission_faulted(void);
bool mission_camera_light(void);
bool mission_button_ready(bool stationary);
void mission_report(uint32_t now);

#endif
