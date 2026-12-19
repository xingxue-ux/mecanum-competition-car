#ifndef ROUTE11_H
#define ROUTE11_H
#include <stdbool.h>
#include <stdint.h>
bool route11_active(void);
bool route11_start(uint32_t now, bool stationary);
bool route11_auto(uint32_t now, bool stationary);
bool route11_button_ready(bool stationary);
void route11_button_poll(uint32_t now, bool pressed, bool stationary);
bool route11_faulted(void);
bool route11_camera_light(void);
void route11_poll(uint32_t now, bool stationary);
void route11_abort(const char *why, uint32_t now);
void route11_report(uint32_t now);
#endif
