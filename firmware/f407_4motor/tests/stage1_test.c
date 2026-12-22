/* Exercise the production state machine, motion, K230 and QR wire protocols. */
#include <assert.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../stage1/stage.h"
#include "chassis.h"
#include "clock.h"
#include "competition.h"
#include "encoder.h"
#include "esp_reset.h"
#include "imu.h"
#include "k230.h"
#include "log.h"
#include "motion.h"
#include "servo.h"
#include "speed_ctrl.h"
#include "stepper.h"
#include "uart.h"

static uint32_t now;
static unsigned lifts, servo_count;
static bool online, height, low, moving_lift;
static int32_t counts[4];
static int16_t vx, vy;
static inertial_t imu;
static char camera[32], report[192];
static const char *rx[UART_ID_COUNT];

uint32_t millis(void) { return now; }
bool imu_ok(void) { return online; }
const inertial_t *imu_data(void) { return &imu; }
int32_t imu_rate_d10(void) { return 0; }
int32_t imu_yaw_cd(void) { return 0; }
void imu_reset_pose(void) {}
void imu_set_motion_phase(const char *p) { (void)p; }
void imu_set_translation_inhibit(bool b) { (void)b; }
const char *imu_heading_fault_name(void) { return "IMU"; }
bool speed_ctrl_is_enabled(void) { return true; }
void speed_ctrl_set_start_boost(bool b) { (void)b; }
int32_t encoder_get_count(uint8_t i) { return counts[i]; }
int32_t encoder_get_rpm(uint8_t i) { (void)i; return 0; }
int32_t encoder_pending_delta(uint8_t i) { (void)i; return 0; }
void chassis_set_velocity(int16_t x, int16_t y, int16_t w)
{
    assert(w == 0);
    vx = x;
    vy = y;
}
void chassis_stop(void) { vx = vy = 0; }
void esp_reset_init(void) { low = false; }
void esp_reset_assert(void) { low = true; }
void esp_reset_release(void) { low = false; }
void servo_set_angle(uint8_t id, int16_t deg)
{
    const int order[] = {SERVO_GIMBAL, SERVO_GRIPPER, SERVO_STAGE,
                         SERVO_GIMBAL, SERVO_STAGE, SERVO_GRIPPER};
    const int angles[] = {17, 110, 0, 180, 0, 110};
    assert(servo_count < 6 && id == order[servo_count] && deg == angles[servo_count]);
    ++servo_count;
}
void servo_release(uint8_t id) { (void)id; }
bool stepper_ready(void) { return !moving_lift; }
bool stepper_busy(void) { return moving_lift; }
bool stepper_prepare_camera(void)
{
    assert(servo_count == 4 && !lifts);
    ++lifts;
    moving_lift = true;
    return true;
}
bool stepper_camera_ready(void) { return height && !moving_lift; }
void stepper_stop(void) { moving_lift = false; }
void uart_init(uart_id_t id, uint32_t baud) { (void)id; (void)baud; }
void uart_rx_clear(uart_id_t id) { rx[id] = ""; }
uint32_t uart_rx_last_tick(uart_id_t id) { (void)id; return now; }
uint32_t uart_rx_drop_count(uart_id_t id) { (void)id; return 0; }
bool uart_read_byte(uart_id_t id, uint8_t *byte)
{
    if (!*rx[id]) return false;
    *byte = *rx[id]++;
    return true;
}
void uart_write_str(uart_id_t id, const char *s)
{
    assert(id == K230_UART && strlen(s) < sizeof camera);
    strcpy(camera, s);
}
void log_printf(const char *format, ...)
{
    va_list args;
    va_start(args, format);
    vsnprintf(report, sizeof report, format, args);
    va_end(args);
}

static void tick(unsigned dt, bool pressed)
{
    now += dt;
    stage_serial_poll();
    k230_poll();
    stage_poll(now, pressed, !vx && !vy);
}

static void boot(void)
{
    now = UINT32_MAX - 1500;
    servo_count = lifts = 0;
    height = moving_lift = false;
    online = true;
    imu.quiet_ms = 500;
    camera[0] = 0;
    rx[CONSOLE_UART] = rx[K230_UART] = rx[SCAN_UART] = "";
    motion_init();
    motion_set_cal(50, 50, 14);
    k230_init();
    stage_serial_init();
    stage_init(now);
    tick(799, true);
    assert(servo_count == 1);
    tick(1, true);
    tick(800, true);
    tick(800, true);
    tick(50, true);
    assert(stage_phase() == STANDBY && !stage_ready(true));
    assert(!moving_lift && !height && lifts == 0 && servo_count == 3);
    tick(1, false);
    tick(30, false);
    tick(1000, false);
    assert(stage_ready(true) && lifts == 0 && servo_count == 3);
}

static void reach_zone(const char *answer)
{
    boot();
    tick(1, true);
    tick(30, true);
    assert(servo_count == 4 && lifts == 0 && !moving_lift && stage_light());
    tick(799, true);
    assert(lifts == 0 && !moving_lift);
    tick(1, true);
    assert(lifts == 1 && moving_lift && stage_phase() == SET_HEIGHT);
    tick(800, true);
    assert(stage_light());
    tick(800, true);
    tick(800, true);
    assert(!motion_busy() && !camera[0]);
    tick(1, false);
    tick(30, false);
    tick(999, false);
    assert(stage_phase() == WAIT_RELEASE);
    moving_lift = false;
    height = true;
    tick(1, false);
    tick(1, false);
    assert(!strcmp(camera, "STOP\n"));
    rx[K230_UART] = "OK STOP\n";
    tick(10, false);
    assert(!strncmp(camera, "START ", 6) && servo_count == 6 && lifts == 1);
    rx[K230_UART] = "ZONE FFFFFFFF RIGHT\nLEFT\n";
    tick(50, false);
    assert(stage_phase() == READ_ZONE && !motion_busy());
    char zone[48];
    snprintf(zone, sizeof zone, "ZONE %.8s %s\n", camera + 6, answer);
    rx[K230_UART] = zone;
    tick(50, false);
    rx[K230_UART] = "";
    assert(!stage_light());
}

static void move(int x, int y)
{
    assert(stage_phase() == DRIVE && motion_busy());
    motion_update(50);
    assert((x < 0 && vx < 0) || (y > 0 && vy > 0));
    for (int left = abs(x) + abs(y); left > 0; left -= 10) {
        int dx = x < 0 ? -50 : 0;
        int dy = y > 0 ? 50 : 0;
        counts[0] += -dx + dy;
        counts[1] += dx + dy;
        counts[2] += dx - dy;
        counts[3] += -dx - dy;
        motion_update(50);
        tick(50, false);
    }
    assert(!vx && !vy);
    for (int i = 0; i < 6; ++i) {
        motion_update(50);
        tick(50, false);
    }
    assert(stage_phase() == SETTLE);
    tick(200, false);
}

static void reach_scan(void)
{
    reach_zone("RIGHT");
    move(0, 150);
    move(-1040, 0);
    move(0, 100);
    assert(stage_phase() == READ_QR);
}

static void reply(const char *code)
{
    static char packet[32];
    snprintf(packet, sizeof packet, "%s\r\n", code);
    rx[SCAN_UART] = packet;
    tick(10, false);
    rx[SCAN_UART] = "";
}

int main(void)
{
    task_code_t task;
    reach_zone("LEFT");
    assert(stage_phase() == ZONE2_STOP && !motion_busy() && strstr(report,"zone=2"));
    reach_zone("UNKNOWN");
    assert(stage_phase() == FAILED && !motion_busy());
    reach_zone("RIGHT");
    online = false;
    tick(1, false);
    assert(stage_phase() == FAILED && !motion_busy());

    reach_scan();
    reply("123+123");
    assert(stage_phase() == READ_QR && !competition_get_task(&task));
    reply("132+231+213+132");
    assert(stage_phase() == QR_READY && competition_get_task(&task));
    assert(task.batch[0][0].store_slot == 2 && task.batch[1][0].store_slot == 1);

    reach_scan();
    tick(29999, false);
    assert(stage_phase() == READ_QR);
    tick(1, false);
    assert(low && stage_phase() == RESET_LOW);
    tick(120, false);
    assert(!low);
    tick(1200, false);
    assert(stage_phase() == READ_QR);
    reply("132+231+213+132");
    assert(stage_phase() == QR_READY && competition_get_task(&task));
    rx[CONSOLE_UART] = "r11 auto\nG f 950\nqr\n";
    tick(50000, false);
    assert(strstr(report, "batch=2") && !motion_busy() && stage_phase() == QR_READY);

    reach_scan();
    tick(29999, false);
    assert(!low);
    tick(1, false);
    assert(low);
    rx[CONSOLE_UART] = "S\n";
    tick(1, false);
    assert(!low && stage_phase() == FAILED);
    reply("132+231+213+132");
    assert(!competition_get_task(&task));
    reach_zone("RIGHT");
    tick(1,true);
    tick(30,true);
    assert(stage_phase() == FAILED && !motion_busy());
    puts("PASS: stage1 boot, PE2 lift, tagged K230, zone 2 stop, ADL615H scan timeout and task ingest");
}
