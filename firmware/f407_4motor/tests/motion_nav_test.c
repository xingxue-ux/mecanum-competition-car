/* Host regression test. Build with src/{motion,nav,profile}.c, -Isrc,
 * -DBOARD_CONFIG_H -DSPEED_PERIOD_MS=50 -DENCODER_CPR=1320 (no STM32 peripherals). */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
#include <string.h>
#include "chassis.h"
#include "encoder.h"
#include "imu.h"
#include "motion.h"
#include "nav.h"
#include "profile.h"
#include "competition.h"
#include "stepper.h"
#include "k230.h"
#include "uart.h"

static inertial_t mock;
static bool gyro_connected;
static bool displacement_connected;
static int32_t gyro_total_cd;
static int16_t vx, vy, wz;
static uint32_t now;
static char report[180];
static bool lift_busy, lift_ready;
bool stepper_prepare_camera(void) { return !lift_busy; }
bool stepper_busy(void) { return lift_busy; }
bool stepper_ready(void) { return !lift_busy; }
bool stepper_camera_ready(void) { return lift_ready; }
void stepper_stop(void) { lift_busy = lift_ready = false; }
uint32_t millis(void) { return now; }
bool imu_ok(void) { return gyro_connected; }
bool imu_displacement_ok(void) { return gyro_connected && displacement_connected; }
const imu_health_t zero_health;
const imu_health_t *imu_health(void) { return &zero_health; }
const char *imu_heading_fault_name(void) { return "测试航向失效"; }
const char *imu_displacement_fault_name(void) { return "测试位移失效"; }
void imu_set_motion_phase(const char *phase) { (void)phase; }
const char *imu_motion_phase(void) { return "TEST"; }
void imu_set_translation_inhibit(bool inhibited) { (void)inhibited; }
int32_t imu_rate_d10(void) { return 0; }
bool speed_ctrl_is_enabled(void) { return true; }
void speed_ctrl_set_start_boost(bool enabled) { (void)enabled; }
static int32_t mock_wheel_rpm[4];
static int32_t pending_left, pending_forward;
static char camera_command[128];
static const char *camera_rx;
static unsigned yolo_requests;
void uart_init(uart_id_t id, uint32_t baud) { assert(id == K230_UART && baud == 115200); }
void uart_rx_clear(uart_id_t id)
{
    assert(id == K230_UART || id == SCAN_UART);
    if (id == K230_UART) camera_rx = "";
}
uint32_t uart_rx_last_tick(uart_id_t id) { assert(id == K230_UART); return now; }
uint32_t uart_rx_drop_count(uart_id_t id) { assert(id == K230_UART); return 0; }
bool uart_read_byte(uart_id_t id, uint8_t *out)
{
    assert(id == K230_UART);
    if (!*camera_rx) return false;
    *out = *camera_rx++;
    return true;
}
void uart_write_str(uart_id_t id, const char *text)
{
    assert(id == K230_UART && strlen(text) < sizeof camera_command);
    strcpy(camera_command, text);
    if (!strcmp(text,"YOLO\n")) ++yolo_requests;
}
static void camera_reply(const char *text)
{
    camera_rx = text;
    k230_poll();
    assert(!*camera_rx);
}
static void zone_reply(unsigned zone)
{
    assert(!strncmp(camera_command,"START ",6));
    const char *answer = zone == 2 ? "LEFT" : zone == 1 ? "RIGHT" : "UNKNOWN";
    char line[40];
    snprintf(line,sizeof line,"ZONE %.8s %s\n",camera_command+6,answer);
    camera_reply(line);
}
int32_t encoder_pending_delta(uint8_t i)
{
    const int32_t forward = i == 1 || i == 2 ? pending_forward : -pending_forward;
    return forward + (i < 2 ? pending_left : -pending_left);
}
int32_t encoder_get_rpm(uint8_t i) { return mock_wheel_rpm[i]; }
void log_printf(const char *fmt, ...)
{
    va_list args;
    va_start(args,fmt);
    vsnprintf(report,sizeof report,fmt,args);
    va_end(args);
}

const inertial_t *imu_data(void) {return &mock;}
void imu_reset_pose(void) { memset(&mock,0,sizeof mock); gyro_total_cd=0; }
int32_t imu_yaw_cd(void) {return gyro_total_cd;}
void chassis_set_velocity(int16_t x, int16_t y, int16_t w) { vx = x; vy = y; wz = w; }
void chassis_stop(void) { chassis_set_velocity(0, 0, 0); }

static void reset(void)
{
    lift_busy = false;
    lift_ready = true;
    chassis_stop();
    pending_left = pending_forward = 0;
    camera_rx = "";
    camera_command[0] = 0;
    yolo_requests = 0;
    k230_init();
    camera_reply("READY\n");
    memset(mock_wheel_rpm, 0, sizeof mock_wheel_rpm);
    motion_init();
    nav_init();
    motion_set_cal(50, 100, 25);
    gyro_connected = true;
    displacement_connected = true;
    mock.quiet_ms=500;
}

static int32_t counts[4];
int32_t encoder_get_count(uint8_t i) { return counts[i]; }

static void tick(int x, int y, int w, int yaw_cd)
{
    counts[0] += -x+y+w;
    counts[1] += x+y+w;
    counts[2] += x-y+w;
    counts[3] += -x-y+w;
    if(gyro_connected) {
        gyro_total_cd+=yaw_cd;
        float c=motion_cos_d10(gyro_total_cd/10)*.001f;
        float s=motion_sin_d10(gyro_total_cd/10)*.001f;
        mock.vx=x*.2f*c-y*.4f*s;
        mock.vy=x*.2f*s+y*.4f*c;
        mock.x+=mock.vx; mock.y+=mock.vy;
        mock.vx*=20; mock.vy*=20;
    }
    motion_update(50);
    now+=50;
    nav_update(50);
}

static void settle(void)
{
    for (int i = 0; i < 12; ++i) { tick(0, 0, 0, 0); }
}

static void run_turn_plant(int limit)
{
    for (int i = 0; i < limit && motion_busy(); ++i) {
        tick(0, 0, wz, wz * 12);
    }
}

static void relative_turn(int degrees, bool connected)
{
    reset();
    tick(0, 0, 0, 17900);
    gyro_connected = connected;
    motion_turn(degrees);
    tick(0, 0, 0, 0);
    int sign = degrees > 0 ? 1 : -1;
    assert(wz * sign > 0);
    (void)connected;
    run_turn_plant(600);
    assert(!motion_busy() && wz == 0);
    int32_t heading;
    motion_get_pose(NULL, NULL, &heading);
    int32_t turn_error = 0;
    bool turn_settled = false;
    motion_get_turn_record(&turn_error, NULL, &turn_settled);
    assert(turn_settled && abs(turn_error) <= 300);
    assert(!strcmp(motion_get_last_stop_reason(), "航向误差进入0.3度容差"));
    assert(abs(g_motion_done - degrees * 10) <= 5);
    assert(abs(heading - (1790 + degrees * 10)) <= 5);
}

static void dropout_and_overshoot(void)
{
    reset();
    motion_turn(90);
    tick(0, 0, 600, 3000);   /* gyro 30°, encoder 60° */
    assert(g_motion_done == 300);
    gyro_connected = false;
    tick(0, 0, 200, 0);      /* encoder +20° */
    assert(!g_motion_using_imu && !motion_busy() && !wz && g_motion_done==300);
    assert(!strcmp(motion_get_last_stop_reason(), "测试航向失效"));
    gyro_connected=true;
    tick(0,0,700,4200);
    assert(!motion_busy() && !wz);
    motion_turn(90);
    tick(0,0,0,9200);
    run_turn_plant(600);
    int32_t turn_error = 0;
    bool turn_settled = false;
    motion_get_turn_record(&turn_error, NULL, &turn_settled);
    assert(!motion_busy() && !wz && turn_settled && abs(turn_error)<=300);
    motion_turn(-90);
    for (int i = 0; i < 600; ++i) { tick(0, 0, -2, 0); }
    assert(!motion_busy() && g_motion_turn_timeout && wz == 0);
    assert(!strcmp(motion_get_last_stop_reason(), "航向闭环超时"));
}

static void translation(void)
{
    reset();
    for (int i = 0; i < 100; ++i) { tick(1, -1, 0, 0); }
    int32_t x, y;
    motion_get_pose(&x, &y, NULL);
    assert(x == 20 && y == -40);
    reset();
    motion_set_cal(48,47,14);
    counts[0]-=8289; counts[1]+=12173; counts[2]+=8134; counts[3]-=12571;
    mock.x=1150; mock.y=-1136;
    motion_update(6000);
    motion_get_pose(&x,&y,NULL);
    assert(x==1976 && y==391);
    reset();
    motion_move(0, -100);
    tick(50, -250, 0, 0);          /* right distance reached, 10 mm forward drift */
    settle();
    assert(!motion_busy() && !vx && !vy);
    tick(-50, 0, 0, 0);
    settle();
    assert(!motion_busy());
    reset();
    motion_move(100,0);
    tick(0,0,0,0);
    bool saw_left_bias = false;
    for (int i = 0; i < 6; ++i) {
        tick(50,0,0,0);
        if (vx > 0 && vy < 0) saw_left_bias = true;
    }
    assert(saw_left_bias); /* 前进时施加向左的 10 mm/m 前馈补偿 */
    settle();
    reset();
    motion_move(100,0);
    tick(550,0,0,0);
    assert(!vx && motion_busy() && g_motion_done==110);
    settle();
    assert(!motion_busy() && !vx && g_motion_done==110);
    reset();
    tick(0, 0, 0, 9000);
    motion_move(-1000, 0);
    tick(0, 25, 0, 0);
    assert(vx < 0 && vy < 0 && wz == 0);
    tick(0, 0, 0, 200);
    assert(wz < 0);

    reset();
    motion_move(1000, 0);
    tick(0, 0, 0, 0);
    gyro_connected = false;
    tick(0, 0, 0, 0);
    assert(!motion_busy() && !vx && !vy && !wz);

    reset();
    motion_move(1000, 0);
    tick(0, 0, 0, 0);
    motion_stop();
    assert(!motion_busy() && !vx && !vy && !wz);
}

static void turn_with_displacement_fault(void)
{
    reset();
    displacement_connected = false;
    motion_turn(90);
    tick(0, 0, 0, 0);
    assert(motion_busy() && wz > 0);
    run_turn_plant(600);
    int32_t turn_error = 0;
    bool turn_settled = false;
    motion_get_turn_record(&turn_error, NULL, &turn_settled);
    assert(!motion_busy() && turn_settled && abs(turn_error) <= 300);
}

static void run_relative_turn(int32_t degrees)
{
    motion_turn(degrees);
    tick(0, 0, 0, 0);
    run_turn_plant(600);
    int32_t turn_error = 0;
    bool turn_settled = false;
    motion_get_turn_record(&turn_error, NULL, &turn_settled);
    assert(!motion_busy() && turn_settled && abs(turn_error) <= 300);
}

static void continuous_turn_and_resume(void)
{
    reset();
    tick(0, 0, 0, 17000); /* Start at 170 degrees. */
    run_relative_turn(90);
    int32_t heading = 0;
    motion_get_pose(NULL, NULL, &heading);
    assert(abs(heading - 2600) <= 3); /* Cross +180 degrees without remapping. */
    run_relative_turn(-90);
    motion_get_pose(NULL, NULL, &heading);
    assert(abs(heading - 1700) <= 3);

    for (int i = 0; i < 4; ++i) { run_relative_turn(90); }
    for (int i = 0; i < 4; ++i) { run_relative_turn(i & 1 ? -90 : 90); }

    reset();
    run_relative_turn(90);
    motion_move(1000, 0);
    for (int i = 0; i < 100 && motion_busy(); ++i) { tick(50, 0, 0, 0); }
    settle();
    int32_t brake_mm = 0;
    bool recorded = false;
    motion_get_brake_record(&brake_mm, NULL, &recorded);
    assert(!motion_busy() && recorded && brake_mm >= 1000);
}

static void navigation(void)
{
    reset();
    tick(0, 0, 0, 9000);
    assert(nav_add_point(0, 1000, 1800, 0));
    nav_run_path();
    tick(0, 0, 0, 0);
    assert(vx == 7 && vy == 0 && wz == 0);
    tick(0, 25, 0, 0);
    assert(vx > 0 && vy < 0 && wz == 0);
    tick(0, 0, 0, 200);
    assert(wz < 0);  /* hold 90° in translation, final target is 180° */

    reset();
    assert(nav_goto(1000, 1000, false, 0));
    tick(0, 0, 0, 0);
    assert(vx > 0 && vx == vy);
    tick(0, 100, 0, 0);
    assert(vx > vy && vy > 0);
}

static void final_six_mm(int sign)
{
    reset();
    motion_move(sign * 2000, 0);
    tick(0, 0, 0, 0);
    assert(vx == sign * 7);
    /* 0.2 mm per tick unit at KX=50: replay the final six millimetres. */
    for (int i = 0; i < 196; ++i) { tick(sign * 50, 0, 0, 0); }
    for (int i = 0; i < 34; ++i) { tick(sign * 5, 0, 0, 0); }
    for (int i = 0; i < 20; ++i) { tick(0, 0, 0, 0); }
    if (sign > 0) {
        assert(motion_busy() && motion_remaining_mm() == 6 && vx == 96);
    } else {
        assert(motion_busy() && motion_remaining_mm() == 6 && vx * sign == 8);
    }
    tick(sign * 30, 0, 0, 0);
    settle();
    assert(!motion_busy() && !g_motion_move_stalled && vx == 0);
    if (sign > 0) {
        int32_t brake_mm = 0, settled_mm = 0;
        bool recorded = false;
        motion_get_brake_record(&brake_mm, &settled_mm, &recorded);
        assert(recorded && brake_mm == 2000 && settled_mm == 2000);
    }

    motion_move(sign * 6, 0);
    for (int i = 0; i < 55; ++i) { tick(0, 0, 0, 0); }
    assert(!motion_busy() && g_motion_move_stalled && vx == 0 && vy == 0 && wz == 0);
}

static void left_distance_braking(void)
{
    const int headings[] = {0, 3700, 9000, -12700};
    for (unsigned i = 0; i < sizeof headings / sizeof headings[0]; ++i) {
        reset();
        motion_set_cal(48, 47, 14);
        tick(0, 0, 0, headings[i]);
        tick(57, -37, 0, 0);  /* nonzero starting position */
        motion_move(0, 150);
        for (int n = 0; n < 10; ++n) tick(0, 60, 0, 0);
        tick(0, 35, 0, 0);  /* 635 counts each, 119.38 mm */
        assert(motion_busy() && g_motion_done == 119 && vy == 77);
        tick(0, 162, 0, 0); /* 149.836 mm */
        assert(motion_busy() && g_motion_done == 149 && vy == 84);
        tick(0, 1, 0, 0);   /* 150.024 mm */
        assert(motion_busy() && g_motion_done == 150 && !vx && !vy && !wz);
        int32_t brake, stopped;
        bool recorded;
        motion_get_brake_record(&brake, &stopped, &recorded);
        assert(brake == 150 && !recorded);
        tick(0, 55, 0, 0);  /* residual travel after braking */
        mock_wheel_rpm[2] = 6;
        settle();
        assert(motion_busy() && !vx && !vy && !wz);
        mock_wheel_rpm[2] = 0;
        for (int n = 0; n < 5; ++n) tick(0, 0, 0, 0);
        assert(motion_busy());
        tick(0, 0, 0, 0);
        motion_get_brake_record(&brake, &stopped, &recorded);
        assert(recorded && !motion_busy() && brake == 150 && stopped == 160);
        assert(!vx && !vy && !wz && motion_remaining_mm() == -10);
    }

    reset();
    motion_move(0, 150);
    tick(0, 355, 0, 0);
    tick(0, 30, 0, 0);  /* cross from 142 to 154 mm in a single tick */
    assert(!vx && !vy && !wz && g_motion_done == 154);
    settle();
    assert(!motion_busy() && !g_motion_move_stalled);

    reset();
    motion_set_cal(48, 47, 14);
    motion_move(0, 150);
    for (int i = 0; i < 51; ++i) tick(0, 0, 0, 0);
    assert(motion_busy() && !g_motion_move_stalled);
    for (int i = 0; i < 15; ++i) tick(0, 0, 0, 0);
    assert(!motion_busy() && !vx && !vy && !wz);
    assert(!strcmp(motion_get_last_stop_reason(), "左移执行超时"));

    motion_move(0, -150);
    for (int i = 0; i < 50; ++i) tick(0, 0, 0, 0);
    assert(g_motion_move_stalled && !motion_busy());

    motion_move(0, 150);
    tick(0, 20, 0, 0);
    assert(vy > 0);
    motion_stop();
    assert(!motion_busy() && !vx && !vy && !wz);
    motion_move(0, 150);
    tick(0, 20, 0, 0);
    gyro_connected = false;
    tick(0, 0, 0, 0);
    assert(!motion_busy() && !vx && !vy && !wz);
}

static void left_speed_braking(void)
{
    const int headings[] = {0, 3700, 9000, -12700};
    for (unsigned i = 0; i < sizeof headings / sizeof headings[0]; ++i) {
        reset();
        motion_set_cal(48, 47, 14);
        tick(0, 0, 0, headings[i]);
        motion_move(0, 150);
        for (int j = 0; j < 10; ++j) tick(0, 60, 0, 0);
        pending_left = 20;
        motion_check_left_brake(10);  /* 116.56 mm at 376 mm/s */
        assert(vy > 8);
        pending_left = 40;
        motion_check_left_brake(20);
        assert(vy > 8);
        pending_left = 60;
        motion_check_left_brake(30);  /* 124.08 mm */
        assert(vy > 8);
        pending_left = 80;
        motion_check_left_brake(40);  /* 127.84 mm */
        assert(!vx && !vy && !wz && motion_busy());
        pending_left = 98;
        motion_check_left_brake(50);
        tick(0, 98, 0, 0);  /* includes the same 80 counts */
        tick(0, 100, 0, 0);
        settle();
        int32_t brake, stopped;
        bool recorded;
        motion_get_brake_record(&brake, &stopped, &recorded);
        assert(recorded && brake == 127 && stopped == 150 && !motion_busy());
    }

    reset();
    motion_set_cal(48, 47, 14);
    motion_move(0, 150);
    tick(0, 675, 0, 0);
    pending_left = 3;
    motion_check_left_brake(10);  /* slow approach needs less lead */
    assert(vy > 0);
    pending_left = 0;
    motion_check_left_brake(20);
    assert(vy > 0);
    motion_stop();
    motion_move(0, 10);
    tick(0, 0, 0, 0);
    pending_left = 21;
    motion_check_left_brake(10);
    assert(vy > 0);
    motion_stop();
    motion_move(0, -150);
    tick(0, 0, 0, 0);
    pending_left = 900;
    motion_check_left_brake(10);
    assert(vy < 0);
    motion_stop();
    motion_move(150, 0);
    tick(0, 0, 0, 0);
    motion_check_left_brake(10);
    assert(vx > 0);
    motion_stop();
}

static void automatic_braking(void)
{
    for(int sign=-1;sign<=1;sign+=2) {
        reset();
        motion_move(sign*1000,0);
        for(int i=0;i<97;i++) tick(sign*50,0,0,0);
        if (sign > 0) {
            assert(motion_remaining_mm()==30 && motion_busy() && vx>8);
            for(int i=0;i<30 && vx;i++) tick(sign*8,0,0,0);
            int32_t brake_mm = 0, settled_mm = 0;
            bool recorded = false;
            motion_get_brake_record(&brake_mm, &settled_mm, &recorded);
            assert(!vx && motion_busy() && brake_mm==1000 && !recorded);
            tick(sign*10,0,0,0);  /* encoder-detected inertial travel */
            for(int i=0;i<6;i++) tick(0,0,0,0);
            motion_get_brake_record(&brake_mm, &settled_mm, &recorded);
            assert(!motion_busy() && recorded && brake_mm==1000 &&
                   settled_mm>brake_mm);
        } else {
            /* At the simulated 200 mm/s approach, the predictive stop is
             * reached with 30 mm left. Stop here instead of a forced crawl. */
            assert(motion_remaining_mm()==30 && !motion_busy() && !vx);
        }
        tick(sign*215,0,0,0);  /* residual travel past the stop command */
        for(int i=0;i<20;i++) {tick(0,0,0,0);assert(!vx && !vy && !wz);}
        reset();
        assert(nav_add_point(0,sign*500,0,0));
        assert(nav_add_point(1000,sign*500,0,0));
        nav_run_path();
        tick(0,0,0,0);
        assert(sign*vy>0);
        tick(0,sign*1280,0,0);
        for(int i=0;i<20;i++) { tick(0,0,0,0);assert(!vx && !vy && !wz); }
        assert(!nav_busy() && !nav_path_completed());
        reset();
        assert(nav_turn_to(sign*900));
        tick(0,0,0,0);assert(wz*sign>0);
        tick(0,0,0,sign*9200);
        for(int i=0;i<20;i++) { tick(0,0,0,0); assert(!wz); }
        assert(!nav_busy());
    }
    /* Same position, faster approach must start braking earlier. */
    for(int a=0;a<=1;a++) {
        approach_t slow={.rpm=36},fast={.rpm=36};
        int low=profile_approach(&slow,70,40,4.5f,96,8,50,a);
        int high=profile_approach(&fast,70,330,4.5f,96,8,50,a);
        assert(low>high && high>0);
        assert(!profile_approach(&fast,12,330,4.5f,96,8,50,a));
    }
    puts("PASS: predictive braking, both signs, waypoint and turn latches, no reverse after overshoot");
}

static void waypoint_dwell(void)
{
    reset();
    assert(nav_add_point(0, 0, 0, 2000));
    assert(nav_add_point(0, 0, 0, 1000));
    nav_run_path();
    for (int i = 0; i < 40; ++i) { tick(0, 0, 0, 0); }
    assert(nav_busy() && nav_path_completed() == 0);
    for (int i = 0; i < 10; ++i) { tick(0, 0, 0, 0); }
    assert(nav_busy() && nav_path_completed() == 1);
    for (int i = 0; i < 18; ++i) { tick(0, 0, 0, 0); }
    assert(nav_busy());
    for (int i = 0; i < 12; ++i) { tick(0, 0, 0, 0); }
    assert(!nav_busy() && nav_path_completed() == 2);
    nav_run_path();
    nav_stop();
    tick(0, 0, 0, 0);
    assert(!nav_busy() && nav_path_completed() == 0 && vx == 0 && vy == 0 && wz == 0);
}

static int travel_profile(float distance, int cap)
{
    float rpm = 0;
    const float scale = 4.2f;
    int peak = 0, last = 0, braking_samples = 0;
    for (int i=0; i<800 && distance > 0.5f; i++) {
        int current = profile_step(&rpm, distance, scale, cap, 0, 50);
        assert(current>=0 && current<=cap);
        assert(current-last <= 7 && last-current <= 11);
        if (current>peak) peak=current;
        if (current<last) braking_samples++;
        distance -= rpm*scale*0.05f;
        last=current;
    }
    assert(distance<=0.5f && braking_samples>1);
    return peak;
}


int main(void)
{
    automatic_braking();
    left_distance_braking();
    left_speed_braking();
    for (int sign = -1; sign <= 1; sign += 2) {
        relative_turn(sign * 90, true);
        relative_turn(sign * 360, true);

        relative_turn(sign, true);
    }
    assert(travel_profile(2000,96)==96);
    assert(travel_profile(80,96)<96);
    dropout_and_overshoot();
    turn_with_displacement_fault();
    continuous_turn_and_resume();
    translation();
    navigation();
    final_six_mm(1);
    final_six_mm(-1);
    waypoint_dwell();
    puts("PASS: relative turns, encoder + IMU, dropout stop, settling, timeout, X/Y odometry and line tracking");
    return 0;
}
