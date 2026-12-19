#include <assert.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../src/competition.h"
#include "../src/esp_reset.h"
#include "../src/imu.h"
#include "../src/k230.h"
#include "../src/log.h"
#include "../src/mission.h"
#include "../src/motion.h"
#include "../src/servo.h"
#include "../src/speed_ctrl.h"
#include "../src/stepper.h"
#include "../src/task_code.h"

int32_t g_motion_done;
bool g_motion_using_imu;
bool g_motion_turn_timeout;
bool g_motion_move_stalled;

static bool fake_motion_busy;
static bool fake_imu_ok;
static bool fake_speed_enabled;
static bool fake_stepper_busy;
static bool fake_stepper_ready;
static bool fake_stepper_camera_ready;
static int32_t fake_stepper_move;
static int16_t fake_gimbal_angle;
static int16_t fake_stage_angle;
static int16_t fake_gripper_angle;
static unsigned stepper_move_count;
static k230_state_t fake_k230_state;
static bool fake_k230_has_sample;
static bool fake_k230_missed;
static bool fake_k230_ready;
static unsigned fake_k230_zone;
static uint32_t fake_k230_zone_sequence;
static k230_sample_t fake_k230_sample;
static unsigned k230_request_count;
static int32_t fake_brake_distance;
static bool fake_brake_recorded;
static int32_t fake_turn_error;
static bool fake_turn_settled;
static bool fake_competition_task_available;
static task_code_t fake_competition_task;
static inertial_t fake_imu_data;

void motion_stop(void) { fake_motion_busy = false; }
bool motion_busy(void) { return fake_motion_busy; }
void motion_reset_pose(void) {}
void motion_route_move_at(int32_t x, int32_t y, int32_t heading)
{
    (void)x; (void)y; (void)heading;
}
void motion_route_turn_to(int32_t heading) { (void)heading; }
void motion_center_move(int32_t x, int32_t y, int32_t heading)
{
    fake_brake_distance = abs((int)x);
    fake_brake_recorded = true;
    (void)y; (void)heading;
}
void motion_get_brake_record(int32_t *brake, int32_t *settled, bool *recorded)
{
    if (brake) *brake = fake_brake_distance;
    if (settled) *settled = fake_brake_distance;
    if (recorded) *recorded = fake_brake_recorded;
}
void motion_get_turn_record(int32_t *error, uint32_t *cycles, bool *settled)
{
    if (error) *error = fake_turn_error;
    if (cycles) *cycles = 0;
    if (settled) *settled = fake_turn_settled;
}

bool imu_ok(void) { return fake_imu_ok; }
int32_t imu_rate_d10(void) { return 0; }
int32_t imu_yaw_cd(void) { return 0; }
const inertial_t *imu_data(void) { return &fake_imu_data; }
bool speed_ctrl_is_enabled(void) { return fake_speed_enabled; }

void servo_set_angle(uint8_t idx, int16_t angle)
{
    if (idx == SERVO_GIMBAL) fake_gimbal_angle = angle;
    if (idx == SERVO_STAGE) fake_stage_angle = angle;
    if (idx == SERVO_GRIPPER) fake_gripper_angle = angle;
}
void servo_set_angle10(uint8_t idx, int16_t angle10)
{
    (void)idx; (void)angle10;
}
void servo_release(uint8_t idx) { (void)idx; }

bool stepper_move(int32_t pulses, uint16_t rpm)
{
    fake_stepper_move = pulses;
    ++stepper_move_count;
    fake_stepper_busy = true;
    fake_stepper_ready = false;
    (void)rpm;
    return true;
}
void stepper_stop(void) { fake_stepper_busy = false; }
void stepper_reset(void) {}
bool stepper_busy(void) { return fake_stepper_busy; }
bool stepper_ready(void) { return fake_stepper_ready; }
bool stepper_prepare_camera(void)
{
    fake_stepper_camera_ready = true;
    return true;
}
bool stepper_camera_ready(void) { return fake_stepper_camera_ready; }

bool k230_request(const char *command)
{
    ++k230_request_count;
    if (strcmp(command, "YOLO")) fake_k230_state = K_WAIT_TRA;
    (void)command;
    return true;
}
k230_state_t k230_state(void) { return fake_k230_state; }
bool k230_latest(k230_sample_t *out)
{
    if (!fake_k230_has_sample || !out) return false;
    *out = fake_k230_sample;
    return true;
}
bool k230_yolo_missed(void) { return fake_k230_missed; }
bool k230_ready(void) { return fake_k230_ready; }
bool k230_zone_begin(void) { return fake_k230_ready; }
void k230_zone_end(void) {}
unsigned k230_zone(void) { return fake_k230_zone; }
uint32_t k230_zone_sequence(void) { return fake_k230_zone_sequence; }

bool competition_scan(void) { return true; }
bool competition_scan_pending(void) { return false; }
void competition_cancel(void) {}
bool competition_get_task(task_code_t *out)
{
    if (!fake_competition_task_available || !out) return false;
    *out = fake_competition_task;
    return true;
}

void esp_reset_init(void) {}
void esp_reset_assert(void) {}
void esp_reset_release(void) {}

void log_printf(const char *format, ...)
{
    (void)format;
}

/* Include the implementation so the test can drive its state transitions. */
#include "../src/mission.c"

static void reset_fixture(void)
{
    phase = PHASE_IDLE;
    area = AREA_NONE;
    service_kind = SERVICE_NONE;
    process_stage = PROCESS_PLACE;
    vision_kind = VISION_NONE;
    phase_at = 0;
    service_started = 0;
    leg_started = 0;
    vision_started = 0;
    vision_request_at = 0;
    color_stable_at = 0;
    button_released_at = 0;
    service_item = 0;
    service_step = 0;
    service_setup_step = 0;
    current_slot = 2;
    service_batch = 0;
    expected_color = 0;
    vision_step = 0;
    vision_moves = 0;
    reference_fallback = false;
    fake_motion_busy = false;
    fake_imu_ok = true;
    fake_speed_enabled = true;
    fake_stepper_busy = false;
    fake_stepper_ready = true;
    fake_stepper_camera_ready = true;
    fake_stepper_move = 0;
    fake_gimbal_angle = -1;
    fake_stage_angle = -1;
    fake_gripper_angle = -1;
    stepper_move_count = 0;
    fake_k230_state = K_IDLE;
    fake_k230_has_sample = false;
    fake_k230_missed = false;
    fake_k230_ready = true;
    fake_k230_zone = 0;
    fake_k230_zone_sequence = 0;
    fake_k230_sample = (k230_sample_t){0};
    k230_request_count = 0;
    fake_brake_distance = 0;
    fake_brake_recorded = true;
    fake_turn_error = 0;
    fake_turn_settled = true;
    fake_competition_task_available = false;
    fake_imu_data.quiet_ms = 1000;
    task = (task_code_t){0};
}

static void test_reference_sample_is_consumed(void)
{
    reset_fixture();
    phase = PHASE_ROUTE_ALIGN;
    area = AREA_PROCESS_1;
    vision_kind = VISION_REFERENCE;
    vision_started = 0;
    vision_request_at = 0;
    fake_k230_state = K_IDLE;
    fake_k230_has_sample = true;
    fake_k230_sample = (k230_sample_t){
        .dx10 = 0, .dy10 = 0, .color = 1, .coarse = false
    };

    poll_reference_alignment(300, true);

    assert(k230_request_count == 0);
    assert(phase == PHASE_SERVICE);
}

static void test_reference_fallback_uses_original_budget(void)
{
    reset_fixture();
    phase = PHASE_ROUTE_ALIGN;
    area = AREA_STORE_1;
    vision_kind = VISION_REFERENCE;
    vision_started = 0;
    vision_request_at = 0;
    fake_k230_state = K_IDLE;
    fake_k230_has_sample = false;
    fake_k230_missed = true;

    poll_reference_alignment(ALIGNMENT_FALLBACK_MS + 1U, true);

    assert(reference_fallback);
    assert(phase == PHASE_SERVICE);
}

static void test_raw_expected_color_is_loaded(void)
{
    reset_fixture();
    task.batch[0][0].color = 2;
    service_kind = SERVICE_RAW;
    service_batch = 0;
    service_item = 0;
    service_step = 0;
    expected_color = 0;

    raw_service_poll(0, true);

    assert(expected_color == 2);
    assert(service_step == 0);
    assert(service_setup_step == 1);
    assert(fake_stage_angle == 0);
    assert(fake_gripper_angle == -1);
    assert(fake_gimbal_angle == -1);

    raw_service_poll(SERVO_SETTLE_MS, true);
    assert(fake_gripper_angle == 110);
    assert(fake_gimbal_angle == -1);

    raw_service_poll(SERVO_SETTLE_MS * 2U, true);
    assert(fake_gimbal_angle == 180);

    raw_service_poll(SERVO_SETTLE_MS * 3U, true);
    assert(service_step == 1);
}

static void test_stepper_up_directions(void)
{
    reset_fixture();
    service_kind = SERVICE_RAW;
    task.batch[0][0].color = 1;

    phase_at = 0;
    service_step = 4;
    raw_service_poll(SERVO_SETTLE_MS, true);
    assert(fake_stepper_move == -RAW_LIFT_2_MM * STEPPER_PULSES_PER_MM);

    reset_fixture();
    task.batch[0][0].color = 1;
    phase_at = 0;
    service_step = 6;
    raw_service_poll(SERVO_SETTLE_MS, true);
    assert(fake_stepper_move == -RAW_LIFT_8_MM * STEPPER_PULSES_PER_MM);

    reset_fixture();
    service_kind = SERVICE_PROCESS;
    process_stage = PROCESS_PLACE;
    phase_at = 0;
    service_step = 5;
    process_place_poll(SERVO_SETTLE_MS, true);
    assert(fake_stepper_move == -CAMERA_GRIP_DOWN_MM * STEPPER_PULSES_PER_MM);

    reset_fixture();
    service_kind = SERVICE_STORE;
    phase_at = 0;
    service_step = 6;
    store_service_poll(SERVO_SETTLE_MS, true);
    assert(fake_stepper_move == -CAMERA_GRIP_DOWN_MM * STEPPER_PULSES_PER_MM);
}

static void test_boot_button_is_ignored(void)
{
    reset_fixture();
    phase = PHASE_BOOT_SERVO_WAIT;
    button_raw_down = true;
    button_down = true;

    mission_button_poll(100, false, true);
    mission_button_poll(131, false, true);
    mission_button_poll(200, true, true);
    mission_button_poll(231, true, true);

    assert(phase == PHASE_BOOT_SERVO_WAIT);
}

static void test_button_presses_gimbal_180_first(void)
{
    reset_fixture();
    phase = PHASE_IDLE;
    button_raw_down = true;
    button_down = true;
    start_requested = false;

    mission_button_poll(100, false, true);
    mission_button_poll(131, false, true);
    mission_button_poll(200, true, true);
    mission_button_poll(231, true, true);

    assert(phase == PHASE_START_GIMBAL_WAIT);
    assert(fake_gimbal_angle == 180);
    assert(fake_stepper_move == 0);
}

static void test_power_on_servo_pose(void)
{
    reset_fixture();

    mission_init(0);
    mission_poll(0, true);

    assert(phase == PHASE_BOOT_SERVO_WAIT);
    assert(fake_gimbal_angle == 30);
    assert(fake_stage_angle == -1);
    assert(fake_gripper_angle == -1);

    mission_poll(SERVO_SETTLE_MS, true);
    assert(fake_gimbal_angle == 30);
    assert(fake_stage_angle == -1);
    assert(fake_gripper_angle == 110);

    mission_poll(SERVO_SETTLE_MS * 2U, true);
    assert(fake_stage_angle == 0);

    mission_poll(SERVO_SETTLE_MS * 3U, true);
    assert(phase == PHASE_IDLE);
}

static void test_start_delay_and_route_launch(void)
{
    reset_fixture();
    phase = PHASE_START_SAFETY;
    button_down = false;
    button_released_at = 100;
    start_zone = 1;
    route_cycle = 0;
    route_leg = 0;

    poll_start(400, true);
    assert(phase == PHASE_START_SAFETY);

    poll_start(1101, true);
    assert(phase == PHASE_ROUTE_MOVE);
}

static void test_route_service_map(void)
{
    reset_fixture();
    route_cycle = 0;
    route_leg = 17;
    route_leg_finished(0);
    assert(route_leg == 18);
    assert(phase == PHASE_ROUTE_MOVE);

    reset_fixture();
    route_cycle = 1;
    route_leg = 4;
    route_leg_finished(0);
    assert(phase == PHASE_ROUTE_NUDGE);

    reset_fixture();
    route_cycle = 1;
    route_leg = 9;
    route_leg_finished(0);
    assert(phase == PHASE_ROUTE_ALIGN);
    assert(area == AREA_PROCESS_2);
}

static void test_stepper_fault_stops_service(void)
{
    reset_fixture();
    service_kind = SERVICE_PROCESS;
    process_stage = PROCESS_PLACE;
    service_step = 4;
    phase_at = 0;
    fake_stepper_busy = false;
    fake_stepper_ready = false;

    process_place_poll(0, true);

    assert(phase == PHASE_FAULT);
    assert(strcmp(fault_reason, "PROCESS_DOWN_10_FAULT") == 0);
}

static void test_preloaded_task_is_accepted(void)
{
    reset_fixture();
    for (unsigned batch = 0; batch < 2; batch++) {
        for (unsigned item = 0; item < 3; item++) {
            fake_competition_task.batch[batch][item] = (load_t){
                .color = (uint8_t)(item + 1U),
                .process_slot = (uint8_t)(item + 1U),
                .store_slot = (uint8_t)(item + 1U)
            };
        }
    }
    fake_competition_task_available = true;
    area = AREA_RAW_1;

    finish_reference_alignment(0);

    assert(phase == PHASE_SERVICE);
    assert(service_kind == SERVICE_RAW);
    assert(service_batch == 0);
}

int main(void)
{
    test_reference_sample_is_consumed();
    test_reference_fallback_uses_original_budget();
    test_raw_expected_color_is_loaded();
    test_stepper_up_directions();
    test_boot_button_is_ignored();
    test_button_presses_gimbal_180_first();
    test_power_on_servo_pose();
    test_start_delay_and_route_launch();
    test_route_service_map();
    test_stepper_fault_stops_service();
    test_preloaded_task_is_accepted();
    puts("PASS: mission reference, color, route, stepper, button and safety");
    return 0;
}
