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
static int16_t fake_gripper_angle10;
static unsigned stepper_move_count;
static unsigned center_move_count;
static unsigned servo_release_count;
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
    ++center_move_count;
    fake_brake_distance = abs((int)(x ? x : y));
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
    if (idx == SERVO_GRIPPER) {
        fake_gripper_angle10 = angle10;
        fake_gripper_angle = (int16_t)((angle10 + 5) / 10);
    }
}
void servo_release(uint8_t idx) { (void)idx; ++servo_release_count; }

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
bool stepper_prepare_camera_from_saved(void)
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
    raw_approach_color = 0;
    raw_approach_step = 0;
    raw_color_anchor_dx10 = 0;
    raw_color_anchor_dy10 = 0;
    raw_color_stable_at = 0;
    coarse_reversals = 0;
    coarse_recoveries = 0;
    coarse_previous_forward_mm = 0;
    coarse_previous_left_mm = 0;
    coarse_last_reversal_at = 0;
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
    fake_gripper_angle10 = -1;
    stepper_move_count = 0;
    center_move_count = 0;
    servo_release_count = 0;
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

static void test_raw_initial_color_locks_then_moves_20_after_one_second(void)
{
    reset_fixture();
    phase = PHASE_ROUTE_ALIGN;
    area = AREA_RAW_1;
    vision_kind = VISION_REFERENCE;
    vision_step = 1;
    vision_started = 0;
    vision_request_at = 0;
    fake_k230_state = K_IDLE;
    fake_k230_has_sample = true;
    fake_k230_sample = (k230_sample_t){
        .dx10 = -300, .dy10 = 0, .color = 2, .coarse = true
    };

    poll_reference_alignment(100, true);
    assert(raw_approach_color == 2);
    assert(raw_approach_step == 1);
    assert(center_move_count == 0);

    fake_k230_sample.color = 3;
    poll_reference_alignment(200, true);
    assert(vision_step == 1);
    assert(raw_approach_color == 2);
    assert(center_move_count == 0);

    fake_k230_sample.color = 2;
    poll_reference_alignment(1200, true);
    assert(vision_step == 2);
    assert(raw_approach_step == 2);
    assert(center_move_count == 1);
    assert(fake_brake_distance == RAW_APPROACH_STEP_MM);
    assert(!center_second_pending);
}

static void test_raw_initial_complete_circle_skips_20_mm_approach(void)
{
    reset_fixture();
    phase = PHASE_ROUTE_ALIGN;
    area = AREA_RAW_1;
    vision_kind = VISION_REFERENCE;
    vision_step = 1;
    vision_started = 0;
    vision_request_at = 0;
    fake_k230_state = K_IDLE;
    fake_k230_has_sample = true;
    fake_k230_sample = (k230_sample_t){
        .dx10 = -100, .dy10 = 0, .color = 2, .coarse = false
    };
    for (unsigned batch = 0; batch < 2; batch++) {
        for (unsigned item = 0; item < 3; item++) {
            task.batch[batch][item] = (load_t){
                .color = (uint8_t)(item + 1U),
                .process_slot = (uint8_t)(item + 1U),
                .store_slot = (uint8_t)(item + 1U)
            };
        }
    }

    poll_reference_alignment(100, true);
    assert(raw_approach_step == 1);
    assert(center_move_count == 0);

    poll_reference_alignment(1100, true);
    assert(raw_approach_step == 4);
    assert(vision_moves == 0);
    assert(center_move_count == 1);
    assert(fake_brake_distance == 10);
    assert(vision_step == 3);

    poll_reference_alignment(1200, true);
    assert(phase == PHASE_SERVICE);
    assert(service_kind == SERVICE_RAW);
}

static void test_raw_new_color_stabilizes_before_full_circle_alignment(void)
{
    reset_fixture();
    phase = PHASE_ROUTE_ALIGN;
    area = AREA_RAW_1;
    vision_kind = VISION_REFERENCE;
    vision_started = 0;
    vision_request_at = 0;
    fake_k230_state = K_IDLE;
    fake_k230_has_sample = true;
    fake_k230_sample = (k230_sample_t){
        .dx10 = -300, .dy10 = 0, .color = 1, .coarse = true
    };
    for (unsigned batch = 0; batch < 2; batch++) {
        for (unsigned item = 0; item < 3; item++) {
            task.batch[batch][item] = (load_t){
                .color = (uint8_t)(item + 1U),
                .process_slot = (uint8_t)(item + 1U),
                .store_slot = (uint8_t)(item + 1U)
            };
        }
    }

    poll_reference_alignment(100, true);
    poll_reference_alignment(1100, true);
    assert(vision_step == 2);
    assert(center_move_count == 1);
    poll_reference_alignment(1200, true);
    assert(vision_step == 1);

    fake_k230_sample = (k230_sample_t){
        .dx10 = -200, .dy10 = 0, .color = 3, .coarse = true
    };
    poll_reference_alignment(1300, true);
    assert(raw_approach_color == 3);
    assert(raw_approach_step == 3);
    poll_reference_alignment(1800, true);
    assert(raw_approach_step == 3);
    assert(center_move_count == 1);

    poll_reference_alignment(2300, true);
    assert(raw_approach_step == 2);
    assert(vision_step == 2);
    assert(center_move_count == 2);
    assert(fake_brake_distance == RAW_APPROACH_STEP_MM);

    poll_reference_alignment(2400, true);
    assert(raw_approach_step == 2);
    assert(vision_step == 1);
    assert(center_move_count == 2);

    fake_k230_sample.coarse = false;
    poll_reference_alignment(2500, true);
    assert(raw_approach_step == 3);

    poll_reference_alignment(3500, true);
    assert(raw_approach_step == 4);
    assert(vision_step == 3);
    assert(fake_brake_distance == 20);
    assert(center_move_count == 3);

    poll_reference_alignment(3600, true);
    assert(phase == PHASE_SERVICE);
    assert(service_kind == SERVICE_RAW);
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

#if !RAW_PICK_TRAINING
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
    assert(fake_gimbal_angle == START_GIMBAL_DEG);

    raw_service_poll(SERVO_SETTLE_MS * 3U, true);
    assert(service_step == 1);

    raw_service_poll(SERVO_SETTLE_MS * 4U, true);
    assert(service_step == 2);
    assert(fake_stepper_move == RAW_DOWN_MM * STEPPER_PULSES_PER_MM);
}

static void test_raw_full_color_grab_closes_gripper_immediately(void)
{
    reset_fixture();
    phase = PHASE_SERVICE;
    service_kind = SERVICE_RAW;
    expected_color = 1;
    service_step = 3;
    vision_started = 0;
    camera_light_on = true;
    fake_k230_state = K_TRACK;
    fake_k230_has_sample = true;
    fake_k230_sample = (k230_sample_t){
        .dx10 = 0, .dy10 = 0, .color = 1, .moving = false,
        .coarse = false, .grab_ready = true
    };

    raw_service_poll(100, true);

    assert(service_step == 4);
    assert(!camera_light_on);
    assert(fake_gripper_angle10 == 1250);
    assert(fake_gripper_angle == 125);
}
#endif

static void test_route_leg3_is_920_mm(void)
{
    assert(route[2].zone1 == FORWARD && route[2].zone2 == FORWARD);
    assert(route[2].amount1 == 920 && route[2].amount2 == 920);
}

#if RAW_PICK_TRAINING
static void test_raw_training_skips_camera_height_before_alignment(void)
{
    reset_fixture();
    fake_stepper_camera_ready = false;
    phase = PHASE_START_GIMBAL_WAIT;
    phase_at = 0;

    poll_start(START_GIMBAL_SETTLE_MS - 1U, true);
    assert(phase == PHASE_START_GIMBAL_WAIT);
    assert(k230_request_count == 0);

    poll_start(START_GIMBAL_SETTLE_MS, true);
    assert(phase == PHASE_ROUTE_ALIGN);
    assert(k230_request_count == 1);
    assert(center_move_count == 0);
    assert(stepper_move_count == 0);
}

static void test_raw_training_waits_indefinitely_for_first_target(void)
{
    reset_fixture();
    phase = PHASE_ROUTE_ALIGN;
    area = AREA_RAW_1;
    vision_kind = VISION_REFERENCE;
    vision_step = 1;
    raw_approach_step = 0;
    fake_k230_state = K_IDLE;
    fake_k230_has_sample = false;
    fake_k230_missed = true;

    poll_reference_alignment(VISION_TIMEOUT_MS + 1U, true);

    assert(phase == PHASE_ROUTE_ALIGN);
    assert(raw_approach_step == 0);
    assert(k230_request_count == 1);
}

static void test_raw_training_down_then_red_grabs_to_12_5(void)
{
    reset_fixture();
    phase = PHASE_SERVICE;
    service_kind = SERVICE_RAW;
    service_step = 1;
    phase_at = 0;

    raw_training_service_poll(SERVO_SETTLE_MS, true);
    assert(service_step == 2);
    assert(fake_stepper_move == RAW_DOWN_MM * STEPPER_PULSES_PER_MM);

    fake_stepper_busy = false;
    fake_stepper_ready = true;
    raw_training_service_poll(SERVO_SETTLE_MS + 1U, true);
    assert(service_step == 3);
    assert(camera_light_on);
    assert(k230_request_count == 1);

    fake_k230_state = K_FAULT;
    fake_k230_has_sample = false;
    raw_training_service_poll(SERVO_SETTLE_MS + 2U, true);
    assert(service_step == 5);
    assert(k230_request_count == 2);

    fake_k230_state = K_IDLE;
    raw_training_service_poll(SERVO_SETTLE_MS + 3U, true);
    assert(service_step == 3);
    assert(k230_request_count == 3);

    fake_k230_state = K_TRACK;
    fake_k230_has_sample = true;
    fake_k230_sample = (k230_sample_t){
        .dx10 = 0, .dy10 = 0, .color = 1, .moving = false,
        .coarse = false, .grab_ready = true
    };
    raw_training_service_poll(SERVO_SETTLE_MS + 4U, true);

    assert(service_step == 4);
    assert(fake_gripper_angle10 == 125);
    assert(fake_gripper_angle == 13);
    assert(!camera_light_on);

    raw_training_service_poll(SERVO_SETTLE_MS * 2U + 4U, true);
    assert(phase == PHASE_DONE);
    assert(!start_requested);
    assert(k230_request_count == 4);
}
#endif

static void test_route_leg4_is_850_mm(void)
{
    assert(route[3].zone1 == LEFT && route[3].zone2 == LEFT);
    assert(route[3].amount1 == 850 && route[3].amount2 == 850);
}

static void test_stepper_up_directions(void)
{
#if !RAW_PICK_TRAINING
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
#endif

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
    assert(fake_gimbal_angle == START_GIMBAL_DEG);
    assert(fake_stepper_move == 0);
    assert(camera_light_on);
    assert(fake_stage_angle == START_STAGE_DEG);
    assert(fake_gripper_angle == -1);

    poll_start(phase_at + START_GIMBAL_SETTLE_MS - 1U, true);
    assert(phase == PHASE_START_GIMBAL_WAIT);
    poll_start(phase_at + START_GIMBAL_SETTLE_MS, true);
#if RAW_PICK_TRAINING
    assert(phase == PHASE_ROUTE_ALIGN);
    assert(k230_request_count == 1);
#else
    assert(phase == PHASE_START_ZONE);
#endif
    assert(camera_light_on);
    assert(fake_stage_angle == START_STAGE_DEG);
    assert(fake_gripper_angle == -1);
    assert(stepper_move_count == 0);

#if !RAW_PICK_TRAINING
    poll_start(phase_at + 1U, true);
    assert(phase == PHASE_START_ZONE_WAIT);
    assert(stepper_move_count == 0);
#endif
}

static void test_power_on_support_pose_defers_gimbal_and_stepper(void)
{
    reset_fixture();

    mission_init(0);
    assert(!camera_light_on);
    mission_poll(0, true);

    assert(phase == PHASE_BOOT_SERVO_WAIT);
    assert(fake_gimbal_angle == -1);
    assert(fake_stage_angle == -1);
    assert(fake_gripper_angle == BOOT_GRIPPER_DEG);
    assert(stepper_move_count == 0);

    mission_poll(BOOT_SERVO_SETTLE_MS - 1U, true);
    assert(phase == PHASE_BOOT_SERVO_WAIT);
    assert(fake_gimbal_angle == -1);
    assert(fake_stage_angle == -1);
    assert(fake_gripper_angle == BOOT_GRIPPER_DEG);

    mission_poll(BOOT_SERVO_SETTLE_MS, true);
    assert(fake_stage_angle == BOOT_STAGE_DEG);
    assert(fake_gripper_angle == BOOT_GRIPPER_DEG);

    mission_poll(BOOT_SERVO_SETTLE_MS * 2U, true);
    assert(phase == PHASE_IDLE);
    assert(fake_gimbal_angle == -1);
    assert(fake_stage_angle == BOOT_STAGE_DEG);
    assert(fake_gripper_angle == BOOT_GRIPPER_DEG);
    assert(stepper_move_count == 0);
    assert(servo_release_count == 0);
}

static void test_start_delay_and_route_launch(void)
{
    reset_fixture();
    fake_stepper_camera_ready = false;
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
    assert(servo_release_count == 0);
}

static void test_final_servo_pose_holds_pwm(void)
{
    reset_fixture();
    phase = PHASE_FINAL_SERVO;
    final_servo_step = 0;
    phase_at = 0;

    poll_final(0);
    poll_final(SERVO_SETTLE_MS);
    poll_final(SERVO_SETTLE_MS * 2U);
    poll_final(SERVO_SETTLE_MS * 3U);

    assert(phase == PHASE_FINAL_HOLD);
    assert(fake_gimbal_angle == 30);
    assert(fake_stage_angle == 0);
    assert(fake_gripper_angle == BOOT_GRIPPER_DEG);
    assert(servo_release_count == 0);

    poll_final(SERVO_SETTLE_MS * 4U);
    assert(phase == PHASE_DONE);
    assert(fake_gimbal_angle == 30);
    assert(fake_stage_angle == 0);
    assert(fake_gripper_angle == 110);
    assert(servo_release_count == 0);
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

#if !QR_SCAN_ENABLED && !RAW_PICK_TRAINING
static void test_qr_bypass_joins_post_scan_route(void)
{
    reset_fixture();
    mission_init(0);
    assert(task_code_ready());

    phase = PHASE_ROUTE_MOVE;
    route_cycle = 0;
    start_zone = 1;
    route_leg = 1;

    route_leg_finished(0);

    assert(phase == PHASE_ROUTE_MOVE);
    assert(route_leg == 2);
}
#endif

int main(void)
{
    test_reference_sample_is_consumed();
    test_reference_fallback_uses_original_budget();
    test_raw_initial_color_locks_then_moves_20_after_one_second();
    test_raw_initial_complete_circle_skips_20_mm_approach();
    test_raw_new_color_stabilizes_before_full_circle_alignment();
#if !RAW_PICK_TRAINING
    test_raw_expected_color_is_loaded();
    test_raw_full_color_grab_closes_gripper_immediately();
#endif
    test_route_leg3_is_920_mm();
    test_route_leg4_is_850_mm();
    test_stepper_up_directions();
    test_boot_button_is_ignored();
    test_button_presses_gimbal_180_first();
    test_power_on_support_pose_defers_gimbal_and_stepper();
    test_start_delay_and_route_launch();
    test_route_service_map();
    test_stepper_fault_stops_service();
    test_final_servo_pose_holds_pwm();
    test_preloaded_task_is_accepted();
#if !QR_SCAN_ENABLED && !RAW_PICK_TRAINING
    test_qr_bypass_joins_post_scan_route();
#endif
#if RAW_PICK_TRAINING
    test_raw_training_skips_camera_height_before_alignment();
    test_raw_training_waits_indefinitely_for_first_target();
    test_raw_training_down_then_red_grabs_to_12_5();
#endif
    puts("PASS: mission reference, color, route, stepper, button and safety");
    return 0;
}
