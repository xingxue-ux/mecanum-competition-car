/*
 * Full competition mission coordinator.
 *
 * Every stage returns to the main loop. Motion, the stepper and serial camera
 * traffic stay non-blocking while the coordinator waits for measured results.
 */
#include "mission.h"

#include <stdlib.h>

#include "competition.h"
#include "esp_reset.h"
#include "imu.h"
#include "k230.h"
#include "log.h"
#include "motion.h"
#include "servo.h"
#include "speed_ctrl.h"
#include "stepper.h"
#include "task_code.h"

typedef enum { FORWARD, BACK, LEFT, RIGHT, TURN_LEFT, TURN_RIGHT } route_action_t;
typedef struct { route_action_t zone1, zone2; int16_t amount1, amount2; } route_leg_t;

/*
 * The existing field-tested route is one closed field lap. Run it twice: the
 * first lap carries batch one through raw/process/storage, and the second lap
 * skips QR then carries batch two through the same three service areas.
 */
static const route_leg_t route[] = {
    {LEFT, LEFT, 150, 150},
    {BACK, FORWARD, 1040, 1040},
    {FORWARD, FORWARD, 950, 800},
    {LEFT, LEFT, 900, 900},
    {TURN_LEFT, TURN_LEFT, 90, 90},
    {TURN_RIGHT, TURN_RIGHT, 180, 180},
    {RIGHT, RIGHT, 1680, 1740},
    {BACK, BACK, 850, 850},
    {LEFT, LEFT, 850, 850},
    {TURN_RIGHT, TURN_RIGHT, 90, 90},
    {BACK, BACK, 890, 890},
    {LEFT, LEFT, 850, 850},
    {TURN_RIGHT, TURN_RIGHT, 90, 90},
    {TURN_LEFT, TURN_LEFT, 180, 180},
    {RIGHT, RIGHT, 1740, 1740},
    {BACK, BACK, 850, 850},
    {LEFT, LEFT, 850, 850},
    {TURN_RIGHT, TURN_RIGHT, 90, 90},
    {TURN_LEFT, TURN_LEFT, 90, 90},
    {FORWARD, FORWARD, 1950, 1950},
    {LEFT, RIGHT, 1040, 1040}
};

enum {
    ROUTE_COUNT = sizeof route / sizeof route[0],
    BUTTON_DEBOUNCE_MS = 30,
    START_BUTTON_DELAY_MS = 1000,
    START_GATE_MS = 5000,
    K230_READY_MS = 15000,
    ZONE_RESULT_MS = 10000,
    QR_SHIFT_MM = 100,
    QR_SHIFT_TOL_MM = 15,
    ESP_RESET_LOW_MS = 120,
    ESP_BOOT_MS = 1200,
    SERVO_SETTLE_MS = 800,
    STEPPER_TIMEOUT_MS = 60000,
    SLOT_MOVE_TIMEOUT_MS = 15000,
    COLOR_STABLE_MS = 1000,
    VISION_TIMEOUT_MS = 60000,
    ALIGNMENT_FALLBACK_MS = 5000,
    SERVICE_TIMEOUT_MS = 300000,
    SLOT_PITCH_MM = 150,
    CENTER_TOL_MM = 5,
    CENTER_MAX_MM = 220,
    COARSE_STEP_MM = 10,
    RAW_DOWN_MM = 10,
    RAW_LIFT_2_MM = 2,
    RAW_LIFT_8_MM = 8,
    CAMERA_GRIP_DOWN_MM = 10,
    PROCESS_SLOT_DROP_MM = 125,
    /* Provisional from the 70 mm PDF material drawing. Measure the real
       placed height and leave 3-5 mm free travel before competition. */
    STACK_CLEARANCE_MM = 70
};

/*
 * These are the only field-dependent defaults in the coordinator. They are in
 * tenths of a millimetre and intentionally centralised for calibration.
 */
static const int32_t raw_offset_x10 = 0;
static const int32_t raw_offset_y10 = 0;
static const int32_t process_offset_x10 = 0;
static const int32_t process_offset_y10 = 0;
static const int32_t store_offset_x10 = 0;
static const int32_t store_offset_y10 = 0;

typedef enum {
    PHASE_BOOT_SERVO,
    PHASE_BOOT_SERVO_WAIT,
    PHASE_BOOT_STEPPER,
    PHASE_BOOT_STEPPER_WAIT,
    PHASE_IDLE,
    PHASE_START_OTHER_SERVO_WAIT,
    PHASE_START_STEPPER,
    PHASE_START_STEPPER_WAIT,
    PHASE_START_GIMBAL_WAIT,
    PHASE_START_ZONE,
    PHASE_START_ZONE_WAIT,
    PHASE_START_SAFETY,
    PHASE_ROUTE_MOVE,
    PHASE_ROUTE_NUDGE,
    PHASE_ROUTE_QR_LEFT,
    PHASE_ROUTE_QR_WAIT,
    PHASE_ROUTE_QR_RIGHT,
    PHASE_ROUTE_QR_RESET_LOW,
    PHASE_ROUTE_QR_RESET_WAIT,
    PHASE_ROUTE_ALIGN,
    PHASE_SERVICE,
    PHASE_SERVICE_VISION,
    PHASE_FINAL_STEPPER,
    PHASE_FINAL_SERVO,
    PHASE_FINAL_RELEASE,
    PHASE_DONE,
    PHASE_FAULT
} mission_phase_t;

typedef enum {
    AREA_NONE,
    AREA_RAW_1,
    AREA_PROCESS_1,
    AREA_STORE_1,
    AREA_RAW_2,
    AREA_PROCESS_2,
    AREA_STORE_2
} mission_area_t;

typedef enum {
    SERVICE_NONE,
    SERVICE_RAW,
    SERVICE_PROCESS,
    SERVICE_STORE
} service_kind_t;

typedef enum {
    VISION_NONE,
    VISION_REFERENCE,
    VISION_COLOR_CENTER
} vision_kind_t;

typedef enum {
    PROCESS_PLACE,
    PROCESS_PICK
} process_stage_t;

static mission_phase_t phase;
static mission_area_t area;
static service_kind_t service_kind;
static process_stage_t process_stage;
static vision_kind_t vision_kind;

static uint32_t phase_at;
static uint32_t service_started;
static uint32_t leg_started;
static uint32_t vision_started;
static uint32_t vision_request_at;
static uint32_t color_stable_at;
static uint32_t button_released_at;
static uint32_t qr_started;
static uint32_t zone_sequence_at;

static uint8_t service_item;
static uint8_t service_step;
static uint8_t service_setup_step;
static uint8_t boot_servo_step;
static uint8_t start_servo_step;
static uint8_t final_servo_step;
static uint8_t current_slot;
static uint8_t service_batch;
static uint8_t route_cycle;
static uint8_t route_leg;
static uint8_t resume_leg;
static uint8_t start_zone;
static uint8_t expected_color;
static uint8_t vision_step;
static uint8_t vision_moves;
static uint8_t qr_reset_count;
static uint8_t boot_stepper_attempts;

static int32_t planned_heading_deg;
static int32_t center_first_mm;
static int32_t center_second_mm;
static int32_t target_distance_mm;
static int32_t nudge_target_mm;
static int32_t vision_anchor_dx10;
static int32_t vision_anchor_dy10;

static bool center_second_forward;
static bool center_second_pending;
static bool vision_anchor_valid;
static bool start_requested;
static bool boot_restart_for_start;
static bool button_down = true;
static bool button_raw_down = true;
static bool camera_light_on;
static bool final_stepper_started;
static bool reference_fallback;
static const char *fault_reason = "NONE";
static task_code_t task;

static bool elapsed(uint32_t now, uint32_t since, uint32_t ms)
{
    return now - since >= ms;
}

static bool stationary_ready(bool stationary)
{
    return stationary && !motion_busy() && imu_ok() &&
           speed_ctrl_is_enabled() && stepper_ready() &&
           stepper_camera_ready() && imu_data()->quiet_ms >= 260U &&
           abs(imu_rate_d10()) <= 10;
}

static bool phaseless_active(void)
{
    return phase != PHASE_IDLE && phase != PHASE_DONE && phase != PHASE_FAULT;
}

static void set_phase(mission_phase_t next, uint32_t now)
{
    phase = next;
    phase_at = now;
}

void mission_abort(const char *reason, uint32_t now)
{
    if (phase == PHASE_FAULT) return;
    motion_stop();
    stepper_stop();
    k230_request("STOP");
    competition_cancel();
    servo_release(SERVO_GIMBAL);
    servo_release(SERVO_STAGE);
    servo_release(SERVO_GRIPPER);
    camera_light_on = false;
    start_requested = false;
    fault_reason = reason ? reason : "ABORT";
    set_phase(PHASE_FAULT, now);
    log_printf("[MISSION] FAULT %s\r\n", fault_reason);
}

static void command_servo(uint8_t index, int16_t angle, uint32_t now)
{
    servo_set_angle(index, angle);
    phase_at = now;
}

static void command_servo10(uint8_t index, int16_t angle10, uint32_t now)
{
    servo_set_angle10(index, angle10);
    phase_at = now;
}

static bool service_servo_setup(uint32_t now, int16_t stage_angle)
{
    if (service_setup_step == 0U) {
        command_servo(SERVO_STAGE, stage_angle, now);
        service_setup_step = 1;
        return false;
    }
    if (service_setup_step == 1U) {
        if (!elapsed(now, phase_at, SERVO_SETTLE_MS)) return false;
        command_servo(SERVO_GRIPPER, 110, now);
        service_setup_step = 2;
        return false;
    }
    if (service_setup_step == 2U) {
        if (!elapsed(now, phase_at, SERVO_SETTLE_MS)) return false;
        command_servo(SERVO_GIMBAL, 180, now);
        service_setup_step = 3;
        return false;
    }
    if (service_setup_step == 4U) {
        if (!elapsed(now, phase_at, SERVO_SETTLE_MS)) return false;
        service_setup_step = 0;
        return false;
    }
    if (!elapsed(now, phase_at, SERVO_SETTLE_MS)) return false;
    service_setup_step = 0;
    return true;
}

static bool start_stepper_mm(int32_t millimetres, uint32_t now)
{
    if (millimetres == 0) {
        phase_at = now;
        return true;
    }
    if (!stepper_move(millimetres * STEPPER_PULSES_PER_MM,
                      STEPPER_DEFAULT_RPM)) {
        return false;
    }
    phase_at = now;
    return true;
}

static bool stepper_wait_ok(uint32_t now, const char *fault)
{
    if (stepper_busy()) {
        if (elapsed(now, phase_at, STEPPER_TIMEOUT_MS))
            mission_abort(fault ? fault : "STEPPER_TIMEOUT", now);
        return false;
    }
    if (!stepper_ready()) {
        mission_abort(fault ? fault : "STEPPER_FAULT", now);
        return false;
    }
    return true;
}

static int32_t slot_delta(uint8_t from, uint8_t to)
{
    /* Slot 1 is in front, 2 at the reference and 3 behind. */
    return ((int32_t)from - (int32_t)to) * SLOT_PITCH_MM;
}

static route_action_t leg_action(uint8_t leg)
{
    return start_zone == 1U ? route[leg].zone1 : route[leg].zone2;
}

static int32_t leg_amount(uint8_t leg)
{
    return start_zone == 1U ? route[leg].amount1 : route[leg].amount2;
}

static bool is_turn(route_action_t action)
{
    return action == TURN_LEFT || action == TURN_RIGHT;
}

static void begin_route_leg(uint32_t now, uint8_t leg)
{
    const route_action_t action = leg_action(leg);
    const int32_t amount = leg_amount(leg);
    route_leg = leg;
    leg_started = now;

    if (action == TURN_LEFT || action == TURN_RIGHT) {
        planned_heading_deg += action == TURN_LEFT ? amount : -amount;
        motion_route_turn_to(planned_heading_deg);
    } else {
        int32_t x = 0;
        int32_t y = 0;
        switch (action) {
        case FORWARD: x = amount; break;
        case BACK: x = -amount; break;
        case LEFT: y = amount; break;
        case RIGHT: y = -amount; break;
        default: break;
        }
        motion_route_move_at(x, y, planned_heading_deg);
    }
    set_phase(PHASE_ROUTE_MOVE, now);
    log_printf("[MISSION] route cycle=%u leg=%u\r\n",
               (unsigned)(route_cycle + 1U), (unsigned)(leg + 1U));
}

static bool route_leg_complete(void)
{
    const route_action_t action = leg_action(route_leg);
    if (is_turn(action)) {
        int32_t error = 0;
        bool settled = false;
        motion_get_turn_record(&error, NULL, &settled);
        return settled && abs(error) <= 300;
    }
    bool recorded = false;
    int32_t distance = 0;
    motion_get_brake_record(NULL, &distance, &recorded);
    return recorded && abs(distance - leg_amount(route_leg)) <= 50;
}

static void start_reference_alignment(mission_area_t next_area, uint32_t now)
{
    area = next_area;
    vision_kind = VISION_REFERENCE;
    vision_step = 1;
    vision_moves = 0;
    vision_started = now;
    vision_request_at = now;
    reference_fallback = false;
    camera_light_on = true;
    if (!k230_request("YOLO")) {
        mission_abort("REFERENCE_BUSY", now);
        return;
    }
    set_phase(PHASE_ROUTE_ALIGN, now);
}

static void start_service_color_vision(uint8_t color, uint8_t resume_step,
                                       uint32_t now)
{
    char command[5];
    expected_color = color;
    vision_kind = VISION_COLOR_CENTER;
    vision_step = 1;
    vision_moves = 0;
    vision_started = now;
    vision_request_at = now;
    camera_light_on = true;
    command[0] = 'T';
    command[1] = 'R';
    command[2] = 'A';
    command[3] = (char)('0' + color);
    command[4] = 0;
    if (!k230_request(command)) {
        mission_abort("COLOR_CAMERA_BUSY", now);
        return;
    }
    service_step = resume_step;
    set_phase(PHASE_SERVICE_VISION, now);
}

static int32_t rounded_mm(int32_t tenths_mm)
{
    return tenths_mm >= 0 ? (tenths_mm + 5) / 10
                          : (tenths_mm - 5) / 10;
}

static bool task_code_ready(void)
{
    for (uint8_t batch = 0; batch < 2U; batch++) {
        for (uint8_t item = 0; item < 3U; item++) {
            const load_t *entry = &task.batch[batch][item];
            if (entry->color < 1U || entry->color > 3U ||
                entry->process_slot < 1U || entry->process_slot > 3U ||
                entry->store_slot < 1U || entry->store_slot > 3U) {
                return false;
            }
        }
    }
    return true;
}

static void request_reference_again(uint32_t now)
{
    if (!k230_request("YOLO")) {
        mission_abort("REFERENCE_BUSY", now);
        return;
    }
    vision_request_at = now;
}

static bool recorded_move_ok(int32_t target_mm, int32_t tolerance_mm)
{
    bool recorded = false;
    int32_t distance = 0;
    motion_get_brake_record(NULL, &distance, &recorded);
    return recorded && abs(abs(distance) - abs(target_mm)) <= tolerance_mm;
}

static void finish_reference_alignment(uint32_t now)
{
    servo_set_angle(SERVO_GIMBAL, 180);
    phase_at = now;
    service_setup_step = 4;
    camera_light_on = false;
    log_printf("[MISSION] aligned area=%u\r\n", (unsigned)area);
    if (area == AREA_RAW_1) {
        if (!task_code_ready()) {
            task_code_t preloaded;
            if (!competition_get_task(&preloaded)) {
                mission_abort("TASK_CODE_UNAVAILABLE", now);
                return;
            }
            task = preloaded;
            if (!task_code_ready()) {
                mission_abort("TASK_CODE_INVALID", now);
                return;
            }
        }
        service_kind = SERVICE_RAW;
        service_batch = 0;
    } else if (area == AREA_RAW_2) {
        service_kind = SERVICE_RAW;
        service_batch = 1;
    } else if (area == AREA_PROCESS_1) {
        service_kind = SERVICE_PROCESS;
        service_batch = 0;
    } else if (area == AREA_PROCESS_2) {
        service_kind = SERVICE_PROCESS;
        service_batch = 1;
    } else if (area == AREA_STORE_1) {
        service_kind = SERVICE_STORE;
        service_batch = 0;
    } else if (area == AREA_STORE_2) {
        service_kind = SERVICE_STORE;
        service_batch = 1;
    }
    service_item = 0;
    service_step = 0;
    process_stage = PROCESS_PLACE;
    current_slot = 2;
    service_started = now;
    set_phase(PHASE_SERVICE, now);
}

static void poll_reference_alignment(uint32_t now, bool stationary)
{
    if (stationary != true || abs(imu_rate_d10()) > 10) return;

    if (elapsed(now, vision_started, VISION_TIMEOUT_MS)) {
        mission_abort("REFERENCE_TIMEOUT", now);
        return;
    }

    if (vision_step == 2U) {
        if (motion_busy()) return;
        if (!recorded_move_ok(target_distance_mm, CENTER_TOL_MM)) {
            mission_abort("REFERENCE_COARSE_MOVE", now);
            return;
        }
        request_reference_again(now);
        vision_step = 1;
        return;
    }
    if (vision_step == 3U || vision_step == 4U) {
        if (motion_busy()) return;
        if (!recorded_move_ok(target_distance_mm, CENTER_TOL_MM)) {
            mission_abort("REFERENCE_TRIM_MOVE", now);
            return;
        }
        if (vision_step == 3U && center_second_pending) {
            center_second_pending = false;
            motion_center_move(center_second_forward ? center_second_mm : 0,
                               center_second_forward ? 0 : center_second_mm,
                               planned_heading_deg);
            target_distance_mm = center_second_mm;
            vision_step = 4;
            return;
        }
        finish_reference_alignment(now);
        return;
    }
    if (k230_state() == K_WAIT_YOLO) {
        return;
    }
    if (k230_state() == K_FAULT) {
        mission_abort("REFERENCE_CAMERA_FAULT", now);
        return;
    }
    k230_sample_t sample;
    if (!k230_latest(&sample)) {
        if (!k230_yolo_missed() &&
            !(elapsed(now, vision_request_at, 180U) &&
              k230_state() == K_IDLE)) {
            return;
        }
        if ((area == AREA_PROCESS_1 || area == AREA_PROCESS_2 ||
             area == AREA_STORE_1 || area == AREA_STORE_2) &&
            elapsed(now, vision_started, ALIGNMENT_FALLBACK_MS)) {
            reference_fallback = true;
            log_printf("[MISSION] ref2 fallback: no numeric target\r\n");
            finish_reference_alignment(now);
            return;
        }
        request_reference_again(now);
        return;
    }
    const int32_t offset_sign = area == AREA_RAW_1 || area == AREA_RAW_2 ? 1 : 0;
    int32_t forward = rounded_mm(-sample.dx10);
    int32_t left = rounded_mm(sample.dy10);
    if (offset_sign && vision_kind == VISION_REFERENCE) {
        forward -= rounded_mm(raw_offset_x10);
        left += rounded_mm(raw_offset_y10);
    } else if ((area == AREA_PROCESS_1 || area == AREA_PROCESS_2) &&
               !sample.coarse) {
        forward -= rounded_mm(process_offset_x10);
        left += rounded_mm(process_offset_y10);
    } else if ((area == AREA_STORE_1 || area == AREA_STORE_2) &&
               !sample.coarse) {
        forward -= rounded_mm(store_offset_x10);
        left += rounded_mm(store_offset_y10);
    }

    if (sample.coarse) {
        const bool forward_axis = abs(forward) >= abs(left);
        const int32_t error = forward_axis ? forward : left;
        if (error == 0 || ++vision_moves > 30U) {
            mission_abort("REFERENCE_COARSE_RANGE", now);
            return;
        }
        motion_center_move(forward_axis ? (error > 0 ? COARSE_STEP_MM : -COARSE_STEP_MM) : 0,
                           forward_axis ? 0 : (error > 0 ? COARSE_STEP_MM : -COARSE_STEP_MM),
                           planned_heading_deg);
        target_distance_mm = COARSE_STEP_MM;
        vision_step = 2;
        return;
    }

    if (abs(forward) > CENTER_MAX_MM || abs(left) > CENTER_MAX_MM) {
        mission_abort("REFERENCE_RANGE", now);
        return;
    }
    if (abs(forward) <= CENTER_TOL_MM && abs(left) <= CENTER_TOL_MM) {
        finish_reference_alignment(now);
        return;
    }

    const bool first_forward = abs(forward) >= abs(left);
    center_first_mm = first_forward ? forward : left;
    center_second_mm = first_forward ? left : forward;
    center_second_forward = !first_forward;
    center_second_pending = abs(center_second_mm) > CENTER_TOL_MM;
    motion_center_move(first_forward ? center_first_mm : 0,
                       first_forward ? 0 : center_first_mm,
                       planned_heading_deg);
    target_distance_mm = center_first_mm;
    vision_step = 3;
}

static void poll_service_color_vision(uint32_t now, bool stationary)
{
    if (!stationary || abs(imu_rate_d10()) > 10) return;
    if (motion_busy()) {
        vision_step = 3;
        return;
    }
    if (vision_step == 3U) {
        if (!recorded_move_ok(target_distance_mm, CENTER_TOL_MM)) {
            mission_abort("COLOR_TRIM_MOVE", now);
            return;
        }
        if (vision_moves >= 4U) {
            mission_abort("COLOR_NOT_CENTERED", now);
            return;
        }
        char command[5] = {'T', 'R', 'A', (char)('0' + expected_color), 0};
        if (!k230_request(command)) {
            mission_abort("COLOR_CAMERA_BUSY", now);
            return;
        }
        vision_request_at = now;
        vision_step = 1;
        return;
    }
    if (k230_state() == K_WAIT_TRA) return;
    k230_sample_t sample;
    if (!k230_latest(&sample) || sample.color != expected_color ||
        sample.moving) {
        if (elapsed(now, vision_request_at, 250U)) {
            char command[5] = {'T', 'R', 'A', (char)('0' + expected_color), 0};
            if (!k230_request(command)) {
                mission_abort("COLOR_CAMERA_BUSY", now);
                return;
            }
            vision_request_at = now;
        }
        if (elapsed(now, vision_started, VISION_TIMEOUT_MS)) {
            mission_abort("COLOR_TIMEOUT", now);
        }
        return;
    }

    int32_t forward = rounded_mm(-sample.dx10);
    int32_t left = rounded_mm(sample.dy10);
    if (service_kind == SERVICE_PROCESS) {
        forward -= rounded_mm(process_offset_x10);
        left += rounded_mm(process_offset_y10);
    } else if (service_kind == SERVICE_STORE) {
        forward -= rounded_mm(store_offset_x10);
        left += rounded_mm(store_offset_y10);
    }
    if (abs(forward) > CENTER_MAX_MM || abs(left) > CENTER_MAX_MM) {
        mission_abort("COLOR_RANGE", now);
        return;
    }
    if (abs(forward) <= CENTER_TOL_MM && abs(left) <= CENTER_TOL_MM) {
        camera_light_on = false;
        set_phase(PHASE_SERVICE, now);
        return;
    }
    if (++vision_moves > 2U) {
        camera_light_on = false;
        set_phase(PHASE_SERVICE, now);
        return;
    }
    const bool forward_axis = abs(forward) >= abs(left);
    target_distance_mm = forward_axis ? forward : left;
    motion_center_move(forward_axis ? forward : 0,
                       forward_axis ? 0 : left, planned_heading_deg);
    vision_step = 3;
}

static void finish_service(mission_area_t finished, uint32_t now);

static uint8_t process_target_slot(void)
{
    return task.batch[service_batch][service_item].process_slot;
}

static uint8_t store_target_slot(void)
{
    return task.batch[service_batch][service_item].store_slot;
}

static uint8_t item_color(void)
{
    return task.batch[service_batch][service_item].color;
}

static bool slot_move_complete(void)
{
    if (motion_busy()) return false;
    if (target_distance_mm == 0) return true;
    bool recorded = false;
    int32_t distance = 0;
    motion_get_brake_record(NULL, &distance, &recorded);
    return recorded && abs(abs(distance) - abs(target_distance_mm)) <= 15;
}

static bool begin_slot_move(uint8_t target, uint32_t now)
{
    target_distance_mm = slot_delta(current_slot, target);
    if (target_distance_mm == 0) {
        current_slot = target;
        phase_at = now;
        return true;
    }
    motion_route_move_at(target_distance_mm, 0, planned_heading_deg);
    phase_at = now;
    return false;
}

static void raw_service_poll(uint32_t now, bool stationary)
{
    (void)stationary;
    k230_sample_t sample;
    char command[5] = {'T', 'R', 'A', (char)('0' + item_color()), 0};

    switch (service_step) {
    case 0:
        expected_color = item_color();
        if (!service_servo_setup(now, (int16_t)(service_item * 90))) return;
        service_step = 1;
        return;
    case 1:
        if (!elapsed(now, phase_at, SERVO_SETTLE_MS)) return;
        if (!start_stepper_mm(RAW_DOWN_MM, now)) {
            mission_abort("RAW_DOWN", now);
            return;
        }
        service_step = 2;
        return;
    case 2:
        if (!stepper_wait_ok(now, "RAW_DOWN_FAULT")) return;
        vision_anchor_valid = false;
        vision_started = now;
        vision_request_at = now;
        if (!k230_request(command)) {
            mission_abort("RAW_COLOR_BUSY", now);
            return;
        }
        service_step = 3;
        return;
    case 3:
        if (elapsed(now, vision_started, VISION_TIMEOUT_MS)) {
            mission_abort("RAW_COLOR_TIMEOUT", now);
            return;
        }
        if (k230_state() == K_WAIT_TRA) return;
        if (!k230_latest(&sample)) {
            if (elapsed(now, vision_request_at, 500U)) {
                (void)k230_request(command);
                vision_request_at = now;
            }
            return;
        }
        if (sample.color != expected_color || sample.moving) {
            vision_anchor_valid = false;
            return;
        }
        if (!vision_anchor_valid) {
            vision_anchor_dx10 = sample.dx10;
            vision_anchor_dy10 = sample.dy10;
            vision_anchor_valid = true;
            color_stable_at = now;
            return;
        }
        if (abs(sample.dx10 - vision_anchor_dx10) > 30 ||
            abs(sample.dy10 - vision_anchor_dy10) > 30) {
            vision_anchor_dx10 = sample.dx10;
            vision_anchor_dy10 = sample.dy10;
            color_stable_at = now;
            return;
        }
        if (!elapsed(now, color_stable_at, COLOR_STABLE_MS)) return;
        command_servo10(SERVO_GRIPPER, 125, now);
        service_step = 4;
        return;
    case 4:
        if (!elapsed(now, phase_at, SERVO_SETTLE_MS)) return;
        if (!start_stepper_mm(-RAW_LIFT_2_MM, now)) {
            mission_abort("RAW_LIFT_2", now);
            return;
        }
        service_step = 5;
        return;
    case 5:
        if (!stepper_wait_ok(now, "RAW_LIFT_2_FAULT")) return;
        command_servo(SERVO_GIMBAL, 90, now);
        service_step = 6;
        return;
    case 6:
        if (!elapsed(now, phase_at, SERVO_SETTLE_MS)) return;
        if (!start_stepper_mm(-RAW_LIFT_8_MM, now)) {
            mission_abort("RAW_LIFT_8", now);
            return;
        }
        service_step = 7;
        return;
    case 7:
        if (!stepper_wait_ok(now, "RAW_LIFT_8_FAULT")) return;
        command_servo(SERVO_GIMBAL, 30, now);
        service_step = 8;
        return;
    case 8:
        if (!elapsed(now, phase_at, SERVO_SETTLE_MS)) return;
        command_servo(SERVO_GRIPPER, 110, now);
        service_step = 9;
        return;
    case 9:
        if (!elapsed(now, phase_at, SERVO_SETTLE_MS)) return;
        command_servo(SERVO_GIMBAL, 180, now);
        service_step = 10;
        return;
    case 10:
        if (!elapsed(now, phase_at, SERVO_SETTLE_MS)) return;
        if (++service_item < 3U) {
            service_setup_step = 0;
            service_step = 0;
            return;
        }
        command_servo(SERVO_STAGE, 0, now);
        service_step = 11;
        return;
    case 11:
        if (!elapsed(now, phase_at, SERVO_SETTLE_MS)) return;
        finish_service(area == AREA_RAW_1 ? AREA_RAW_1 : AREA_RAW_2, now);
        return;
    default:
        mission_abort("RAW_STATE", now);
    }
}

static void process_place_poll(uint32_t now, bool stationary)
{
    const uint8_t target = process_target_slot();
    switch (service_step) {
    case 0: {
        if (!service_servo_setup(now, (int16_t)(service_item * 90))) return;
        const bool already_there = begin_slot_move(target, now);
        service_step = already_there ? 2U : 1U;
        return;
    }
    case 1:
        if (motion_busy()) {
            if (elapsed(now, phase_at, SLOT_MOVE_TIMEOUT_MS)) {
                mission_abort("PROCESS_SLOT_MOVE", now);
            }
            return;
        }
        if (!stationary || !slot_move_complete()) {
            mission_abort(g_motion_move_stalled ? "PROCESS_STALL" :
                          "PROCESS_SLOT_DISTANCE", now);
            return;
        }
        current_slot = target;
        service_step = 2;
        return;
    case 2:
        command_servo(SERVO_GIMBAL, 30, now);
        service_step = 3;
        return;
    case 3:
        if (!elapsed(now, phase_at, SERVO_SETTLE_MS)) return;
        if (!start_stepper_mm(CAMERA_GRIP_DOWN_MM, now)) {
            mission_abort("PROCESS_DOWN_10", now);
            return;
        }
        service_step = 4;
        return;
    case 4:
        if (!stepper_wait_ok(now, "PROCESS_DOWN_10_FAULT")) return;
        command_servo10(SERVO_GRIPPER, 125, now);
        service_step = 5;
        return;
    case 5:
        if (!elapsed(now, phase_at, SERVO_SETTLE_MS)) return;
        if (!start_stepper_mm(-CAMERA_GRIP_DOWN_MM, now)) {
            mission_abort("PROCESS_UP_10", now);
            return;
        }
        service_step = 6;
        return;
    case 6:
        if (!stepper_wait_ok(now, "PROCESS_UP_10_FAULT")) return;
        command_servo(SERVO_GIMBAL, 180, now);
        service_step = 7;
        return;
    case 7:
        if (!elapsed(now, phase_at, SERVO_SETTLE_MS)) return;
        if (!start_stepper_mm(PROCESS_SLOT_DROP_MM, now)) {
            mission_abort("PROCESS_DOWN_125", now);
            return;
        }
        service_step = 8;
        return;
    case 8:
        if (!stepper_wait_ok(now, "PROCESS_DOWN_125_FAULT")) return;
        command_servo(SERVO_GRIPPER, 110, now);
        service_step = 9;
        return;
    case 9:
        if (!elapsed(now, phase_at, SERVO_SETTLE_MS)) return;
        if (!start_stepper_mm(-PROCESS_SLOT_DROP_MM, now)) {
            mission_abort("PROCESS_UP_125", now);
            return;
        }
        service_step = 10;
        return;
    case 10:
        if (!stepper_wait_ok(now, "PROCESS_UP_125_FAULT")) return;
        if (++service_item >= 3U) {
            command_servo(SERVO_STAGE, 0, now);
            process_stage = PROCESS_PICK;
            service_item = 0;
            service_setup_step = 0;
            service_step = 0;
        } else {
            service_setup_step = 0;
            service_step = 0;
        }
        return;
    default:
        mission_abort("PROCESS_PLACE_STATE", now);
    }
}

static void process_pick_poll(uint32_t now, bool stationary)
{
    const uint8_t target = process_target_slot();
    switch (service_step) {
    case 0: {
        if (!service_servo_setup(now, (int16_t)(service_item * 90))) return;
        const bool already_there = begin_slot_move(target, now);
        service_step = already_there ? 2U : 1U;
        return;
    }
    case 1:
        if (motion_busy()) {
            if (elapsed(now, phase_at, SLOT_MOVE_TIMEOUT_MS)) {
                mission_abort("PICK_SLOT_MOVE", now);
            }
            return;
        }
        if (!stationary || !slot_move_complete()) {
            mission_abort(g_motion_move_stalled ? "PICK_STALL" :
                          "PICK_SLOT_DISTANCE", now);
            return;
        }
        current_slot = target;
        service_step = 2;
        return;
    case 2:
        start_service_color_vision(item_color(), 3, now);
        return;
    case 3:
        if (!start_stepper_mm(PROCESS_SLOT_DROP_MM, now)) {
            mission_abort("PICK_DOWN_125", now);
            return;
        }
        service_step = 4;
        return;
    case 4:
        if (!stepper_wait_ok(now, "PICK_DOWN_125_FAULT")) return;
        command_servo10(SERVO_GRIPPER, 125, now);
        service_step = 5;
        return;
    case 5:
        if (!elapsed(now, phase_at, SERVO_SETTLE_MS)) return;
        if (!start_stepper_mm(-PROCESS_SLOT_DROP_MM, now)) {
            mission_abort("PICK_UP_125", now);
            return;
        }
        service_step = 6;
        return;
    case 6:
        if (!stepper_wait_ok(now, "PICK_UP_125_FAULT")) return;
        command_servo(SERVO_GIMBAL, 30, now);
        service_step = 7;
        return;
    case 7:
        if (!elapsed(now, phase_at, SERVO_SETTLE_MS)) return;
        if (!start_stepper_mm(CAMERA_GRIP_DOWN_MM, now)) {
            mission_abort("PICK_STAGE_DOWN", now);
            return;
        }
        service_step = 8;
        return;
    case 8:
        if (!stepper_wait_ok(now, "PICK_STAGE_DOWN_FAULT")) return;
        command_servo(SERVO_GRIPPER, 110, now);
        service_step = 9;
        return;
    case 9:
        if (!elapsed(now, phase_at, SERVO_SETTLE_MS)) return;
        if (!start_stepper_mm(-CAMERA_GRIP_DOWN_MM, now)) {
            mission_abort("PICK_STAGE_UP", now);
            return;
        }
        service_step = 10;
        return;
    case 10:
        if (!stepper_wait_ok(now, "PICK_STAGE_UP_FAULT")) return;
        command_servo(SERVO_GIMBAL, 180, now);
        service_step = 11;
        return;
    case 11:
        if (!elapsed(now, phase_at, SERVO_SETTLE_MS)) return;
        if (++service_item < 3U) {
            service_setup_step = 0;
            service_step = 0;
        } else {
            command_servo(SERVO_STAGE, 0, now);
            finish_service(area == AREA_PROCESS_1 ? AREA_PROCESS_1 :
                           AREA_PROCESS_2, now);
        }
        return;
    default:
        mission_abort("PROCESS_PICK_STATE", now);
    }
}

static void process_service_poll(uint32_t now, bool stationary)
{
    if (process_stage == PROCESS_PLACE) process_place_poll(now, stationary);
    else process_pick_poll(now, stationary);
}

static void store_service_poll(uint32_t now, bool stationary)
{
    const uint8_t target = store_target_slot();
    const int32_t drop_mm = service_batch == 0U ? PROCESS_SLOT_DROP_MM :
                            PROCESS_SLOT_DROP_MM - STACK_CLEARANCE_MM;
    switch (service_step) {
    case 0: {
        if (!service_servo_setup(now, (int16_t)(service_item * 90))) return;
        const bool already_there = begin_slot_move(target, now);
        service_step = already_there ? 2U : 1U;
        return;
    }
    case 1:
        if (motion_busy()) {
            if (elapsed(now, phase_at, SLOT_MOVE_TIMEOUT_MS)) {
                mission_abort("STORE_SLOT_MOVE", now);
            }
            return;
        }
        if (!stationary || !slot_move_complete()) {
            mission_abort(g_motion_move_stalled ? "STORE_STALL" :
                          "STORE_SLOT_DISTANCE", now);
            return;
        }
        current_slot = target;
        service_step = 2;
        return;
    case 2:
        if (service_batch == 1U) {
            start_service_color_vision(item_color(), 3, now);
        } else {
            command_servo(SERVO_GIMBAL, 30, now);
            service_step = 3;
        }
        return;
    case 3:
        command_servo(SERVO_GIMBAL, 30, now);
        service_step = 4;
        return;
    case 4:
        if (!elapsed(now, phase_at, SERVO_SETTLE_MS)) return;
        if (!start_stepper_mm(CAMERA_GRIP_DOWN_MM, now)) {
            mission_abort("STORE_DOWN_10", now);
            return;
        }
        service_step = 5;
        return;
    case 5:
        if (!stepper_wait_ok(now, "STORE_DOWN_10_FAULT")) return;
        command_servo10(SERVO_GRIPPER, 125, now);
        service_step = 6;
        return;
    case 6:
        if (!elapsed(now, phase_at, SERVO_SETTLE_MS)) return;
        if (!start_stepper_mm(-CAMERA_GRIP_DOWN_MM, now)) {
            mission_abort("STORE_UP_10", now);
            return;
        }
        service_step = 7;
        return;
    case 7:
        if (!stepper_wait_ok(now, "STORE_UP_10_FAULT")) return;
        command_servo(SERVO_GIMBAL, 180, now);
        service_step = 8;
        return;
    case 8:
        if (!elapsed(now, phase_at, SERVO_SETTLE_MS)) return;
        if (!start_stepper_mm(drop_mm, now)) {
            mission_abort("STORE_DROP", now);
            return;
        }
        service_step = 9;
        return;
    case 9:
        if (!stepper_wait_ok(now, "STORE_DROP_FAULT")) return;
        command_servo(SERVO_GRIPPER, 110, now);
        service_step = 10;
        return;
    case 10:
        if (!elapsed(now, phase_at, SERVO_SETTLE_MS)) return;
        if (!start_stepper_mm(-drop_mm, now)) {
            mission_abort("STORE_LIFT", now);
            return;
        }
        service_step = 11;
        return;
    case 11:
        if (!stepper_wait_ok(now, "STORE_LIFT_FAULT")) return;
        if (++service_item < 3U) {
            service_setup_step = 0;
            service_step = 0;
        } else {
            command_servo(SERVO_STAGE, 0, now);
            finish_service(area == AREA_STORE_1 ? AREA_STORE_1 :
                           AREA_STORE_2, now);
        }
        return;
    default:
        mission_abort("STORE_STATE", now);
    }
}

static void service_poll(uint32_t now, bool stationary)
{
    if (elapsed(now, service_started, SERVICE_TIMEOUT_MS)) {
        mission_abort("SERVICE_TIMEOUT", now);
        return;
    }
    if (service_kind == SERVICE_RAW) raw_service_poll(now, stationary);
    else if (service_kind == SERVICE_PROCESS) process_service_poll(now, stationary);
    else if (service_kind == SERVICE_STORE) store_service_poll(now, stationary);
    else mission_abort("SERVICE_KIND", now);
}

static void finish_service(mission_area_t finished, uint32_t now)
{
    log_printf("[MISSION] service complete area=%u\r\n", (unsigned)finished);
    camera_light_on = false;
    service_kind = SERVICE_NONE;
    area = AREA_NONE;
    if (resume_leg < ROUTE_COUNT) begin_route_leg(now, resume_leg);
    else set_phase(PHASE_FINAL_STEPPER, now);
}

static void begin_final_pose(uint32_t now)
{
    final_stepper_started = false;
    set_phase(PHASE_FINAL_STEPPER, now);
}

static void start_qr_scan(uint32_t now)
{
    competition_cancel();
    if (!competition_scan()) {
        mission_abort("QR_BUSY", now);
        return;
    }
    qr_started = now;
    set_phase(PHASE_ROUTE_QR_WAIT, now);
}

static void route_leg_finished(uint32_t now)
{
    if (route_cycle == 0U && start_zone == 1U && route_leg == 1U) {
        motion_route_move_at(0, QR_SHIFT_MM, planned_heading_deg);
        set_phase(PHASE_ROUTE_QR_LEFT, now);
        leg_started = now;
        return;
    }
    if (route_cycle == 0U && route_leg == 4U) {
        resume_leg = 5;
        nudge_target_mm = -50;
        motion_route_move_at(0, -50, planned_heading_deg);
        set_phase(PHASE_ROUTE_NUDGE, now);
        leg_started = now;
        return;
    }
    if (route_cycle == 0U && route_leg == 9U) {
        resume_leg = 10;
        start_reference_alignment(AREA_PROCESS_1, now);
        return;
    }
    if (route_cycle == 0U && route_leg == 12U) {
        resume_leg = 13;
        start_reference_alignment(AREA_STORE_1, now);
        return;
    }
    if (route_cycle == 0U && route_leg == 20U) {
        route_cycle = 1;
        route_leg = 0;
        begin_route_leg(now, 0);
        return;
    }
    if (route_cycle == 1U && route_leg == 4U) {
        resume_leg = 5;
        nudge_target_mm = -50;
        motion_route_move_at(0, -50, planned_heading_deg);
        set_phase(PHASE_ROUTE_NUDGE, now);
        leg_started = now;
        return;
    }
    if (route_cycle == 1U && route_leg == 9U) {
        resume_leg = 10;
        start_reference_alignment(AREA_PROCESS_2, now);
        return;
    }
    if (route_cycle == 1U && route_leg == 12U) {
        resume_leg = 13;
        start_reference_alignment(AREA_STORE_2, now);
        return;
    }
    if (route_cycle == 1U && route_leg == 20U) {
        begin_final_pose(now);
        return;
    }
    begin_route_leg(now, (uint8_t)(route_leg + 1U));
}

static void poll_route(uint32_t now, bool stationary)
{
    const uint32_t timeout = is_turn(leg_action(route_leg)) ? 32000U : 20000U;
    if (elapsed(now, leg_started, timeout)) {
        mission_abort("ROUTE_TIMEOUT", now);
        return;
    }
    if (!is_turn(leg_action(route_leg)) &&
        abs(imu_yaw_cd() - planned_heading_deg * 100) > 550) {
        mission_abort("ROUTE_ANGLE", now);
        return;
    }
    if (motion_busy()) return;
    if (!stationary) return;
    if (!route_leg_complete()) {
        mission_abort(g_motion_move_stalled ? "ROUTE_STALL" :
                      "ROUTE_INCOMPLETE", now);
        return;
    }
    route_leg_finished(now);
}

static bool qr_shift_complete(void)
{
    if (motion_busy()) return false;
    bool recorded = false;
    int32_t distance = 0;
    motion_get_brake_record(NULL, &distance, &recorded);
    return recorded && abs(abs(distance) - QR_SHIFT_MM) <= QR_SHIFT_TOL_MM;
}

static bool auxiliary_move_complete(void)
{
    if (motion_busy()) return false;
    bool recorded = false;
    int32_t distance = 0;
    motion_get_brake_record(NULL, &distance, &recorded);
    return recorded && abs(abs(distance) - abs(nudge_target_mm)) <= QR_SHIFT_TOL_MM;
}

static void poll_qr_shift(uint32_t now, bool stationary, bool left)
{
    if (elapsed(now, leg_started, SLOT_MOVE_TIMEOUT_MS)) {
        mission_abort(left ? "QR_LEFT_TIMEOUT" : "QR_RIGHT_TIMEOUT", now);
        return;
    }
    if (!stationary || !qr_shift_complete()) return;
    if (left) {
        start_qr_scan(now);
        return;
    }
    begin_route_leg(now, 2);
}

static void poll_qr(uint32_t now)
{
    if (competition_scan_pending()) return;
    task_code_t scanned;
    if (competition_get_task(&scanned)) {
        task = scanned;
        competition_cancel();
        log_printf("[MISSION] QR locked\r\n");
        motion_route_move_at(0, -QR_SHIFT_MM, planned_heading_deg);
        set_phase(PHASE_ROUTE_QR_RIGHT, now);
        leg_started = now;
        return;
    }

    if (qr_reset_count >= 5U) {
        mission_abort("QR_RETRY_LIMIT", now);
        return;
    }
    ++qr_reset_count;
    log_printf("[MISSION] QR timeout, reset ESP32 attempt=%u\r\n",
               (unsigned)qr_reset_count);
    competition_cancel();
    esp_reset_assert();
    set_phase(PHASE_ROUTE_QR_RESET_LOW, now);
}

static void restart_initial_pose(uint32_t now, bool for_pending_start)
{
    log_printf("[MISSION] restarting initial pose\r\n");
    boot_restart_for_start = for_pending_start;
    start_servo_step = 0;
    servo_set_angle(SERVO_GIMBAL, 180);
    set_phase(PHASE_START_GIMBAL_WAIT, now);
}

static void start_button_cycle(uint32_t now)
{
    start_requested = true;
    button_released_at = 0;
    qr_reset_count = 0;
    boot_stepper_attempts = 0;
    start_servo_step = 0;
    boot_restart_for_start = false;
    competition_cancel();
    servo_set_angle(SERVO_GIMBAL, 180);
    set_phase(PHASE_START_GIMBAL_WAIT, now);
    log_printf("[MISSION] start pressed, gimbal=180\r\n");
}

static void poll_boot(uint32_t now)
{
    switch (phase) {
    case PHASE_BOOT_SERVO:
        boot_servo_step = 0;
        servo_set_angle(SERVO_GIMBAL, 30);
        boot_servo_step = 1;
        set_phase(PHASE_BOOT_SERVO_WAIT, now);
        return;
    case PHASE_BOOT_SERVO_WAIT:
        if (!elapsed(now, phase_at, SERVO_SETTLE_MS)) return;
        if (boot_servo_step == 1U) {
            servo_set_angle(SERVO_GRIPPER, 110);
            boot_servo_step = 2;
            phase_at = now;
        } else if (boot_servo_step == 2U) {
            servo_set_angle(SERVO_STAGE, 0);
            boot_servo_step = 3;
            phase_at = now;
        } else {
            servo_release(SERVO_GIMBAL);
            servo_release(SERVO_STAGE);
            servo_release(SERVO_GRIPPER);
            log_printf("[MISSION] power-on servo pose complete\r\n");
            set_phase(PHASE_IDLE, now);
        }
        return;
    case PHASE_BOOT_STEPPER:
        if (!stepper_ready()) {
            if (stepper_busy()) {
                if (elapsed(now, phase_at, STEPPER_TIMEOUT_MS)) {
                    stepper_stop();
                    phase_at = now;
                }
            } else if (elapsed(now, phase_at, 1000U)) {
                stepper_reset();
                phase_at = now;
            }
            return;
        }
        if (!stepper_prepare_camera()) return;
        if (++boot_stepper_attempts > 5U) {
            mission_abort("HEIGHT_UNSET", now);
            return;
        }
        set_phase(PHASE_BOOT_STEPPER_WAIT, now);
        return;
    case PHASE_BOOT_STEPPER_WAIT:
        if (stepper_busy()) {
            if (elapsed(now, phase_at, STEPPER_TIMEOUT_MS)) {
                stepper_stop();
                phase_at = now;
            }
            return;
        }
        if (!stepper_camera_ready()) {
            if (elapsed(now, phase_at, 2000U)) {
                stepper_reset();
                set_phase(PHASE_BOOT_STEPPER, now);
            }
            return;
        }
        boot_stepper_attempts = 0;
        log_printf("[MISSION] initialization complete\r\n");
        if (boot_restart_for_start || start_requested) {
            servo_set_angle(SERVO_GIMBAL, 180);
            set_phase(PHASE_START_GIMBAL_WAIT, now);
        } else {
            set_phase(PHASE_IDLE, now);
        }
        return;
    default:
        return;
    }
}

static void poll_start(uint32_t now, bool stationary)
{
    switch (phase) {
    case PHASE_START_GIMBAL_WAIT:
        if (!elapsed(now, phase_at, SERVO_SETTLE_MS)) return;
        servo_set_angle(SERVO_STAGE, 0);
        start_servo_step = 1;
        set_phase(PHASE_START_OTHER_SERVO_WAIT, now);
        return;
    case PHASE_START_OTHER_SERVO_WAIT:
        if (!elapsed(now, phase_at, SERVO_SETTLE_MS)) return;
        if (start_servo_step == 1U) {
            servo_set_angle(SERVO_GRIPPER, 110);
            start_servo_step = 2;
            phase_at = now;
        } else {
            set_phase(PHASE_START_STEPPER, now);
        }
        return;
    case PHASE_START_STEPPER:
        if (!stepper_ready()) {
            if (elapsed(now, phase_at, 1000U)) {
                stepper_reset();
                phase_at = now;
            }
            return;
        }
        if (!stepper_prepare_camera()) {
            if (elapsed(now, phase_at, 1000U)) phase_at = now;
            return;
        }
        if (++boot_stepper_attempts > 5U) {
            mission_abort("HEIGHT_UNSET", now);
            return;
        }
        set_phase(PHASE_START_STEPPER_WAIT, now);
        return;
    case PHASE_START_STEPPER_WAIT:
        if (stepper_busy()) {
            if (elapsed(now, phase_at, STEPPER_TIMEOUT_MS)) {
                stepper_stop();
                phase_at = now;
            }
            return;
        }
        if (!stepper_camera_ready()) {
            if (elapsed(now, phase_at, 2000U)) {
                stepper_reset();
                set_phase(PHASE_START_STEPPER, now);
            }
            return;
        }
        set_phase(PHASE_START_ZONE, now);
        return;
    case PHASE_START_ZONE:
        if (k230_state() != K_IDLE && k230_state() != K_FAULT) {
            if (elapsed(now, phase_at, K230_READY_MS)) {
                restart_initial_pose(now, true);
            }
            return;
        }
        if (!k230_ready()) {
            if (elapsed(now, phase_at, 5000U) &&
                k230_state() != K_WAIT_STOP) {
                k230_request("STOP");
            }
            if (elapsed(now, phase_at, K230_READY_MS)) {
                restart_initial_pose(now, true);
            }
            return;
        }
        zone_sequence_at = k230_zone_sequence();
        if (!k230_zone_begin()) {
            if (elapsed(now, phase_at, 1000U)) phase_at = now;
            return;
        }
        set_phase(PHASE_START_ZONE_WAIT, now);
        return;
    case PHASE_START_ZONE_WAIT:
        if (elapsed(now, phase_at, ZONE_RESULT_MS)) {
            k230_zone_end();
            restart_initial_pose(now, true);
            return;
        }
        if (k230_zone_sequence() == zone_sequence_at) return;
        {
            const unsigned zone = k230_zone();
            k230_zone_end();
            if (zone != 1U && zone != 2U) {
                restart_initial_pose(now, true);
                return;
            }
            start_zone = (uint8_t)zone;
            log_printf("[MISSION] start zone=%u\r\n", (unsigned)zone);
            set_phase(PHASE_START_SAFETY, now);
        }
        return;
    case PHASE_START_SAFETY:
        if (!button_down && button_released_at == 0U) button_released_at = now;
        if (button_released_at == 0U) return;
        if (!elapsed(now, button_released_at, START_BUTTON_DELAY_MS)) return;
        if (stationary_ready(stationary)) {
            task.batch[0][0] = (load_t){0};
            planned_heading_deg = 0;
            route_cycle = 0;
            route_leg = 0;
            motion_reset_pose();
            log_printf("[MISSION] safety gate passed, route start\r\n");
            begin_route_leg(now, 0);
            return;
        }
        if (elapsed(now, button_released_at, START_GATE_MS)) {
            log_printf("[MISSION] START_NOT_READY, retrying initialization\r\n");
            restart_initial_pose(now, true);
        }
        return;
    default:
        return;
    }
}

static void poll_final(uint32_t now)
{
    switch (phase) {
    case PHASE_FINAL_STEPPER:
        if (!final_stepper_started) {
            if (!stepper_ready()) {
                if (!stepper_busy() && elapsed(now, phase_at, 1000U)) {
                    stepper_reset();
                    phase_at = now;
                }
                return;
            }
            if (!stepper_prepare_camera()) return;
            final_stepper_started = true;
            phase_at = now;
            return;
        }
        if (stepper_busy()) {
            if (elapsed(now, phase_at, STEPPER_TIMEOUT_MS)) {
                mission_abort("FINAL_HEIGHT_TIMEOUT", now);
            }
            return;
        }
        if (!stepper_camera_ready()) {
            mission_abort("FINAL_HEIGHT", now);
            return;
        }
        final_servo_step = 0;
        set_phase(PHASE_FINAL_SERVO, now);
        return;
    case PHASE_FINAL_SERVO:
        if (final_servo_step == 0U) {
            servo_set_angle(SERVO_GIMBAL, 30);
            final_servo_step = 1;
            phase_at = now;
        } else if (!elapsed(now, phase_at, SERVO_SETTLE_MS)) {
            return;
        } else if (final_servo_step == 1U) {
            servo_set_angle(SERVO_STAGE, 0);
            final_servo_step = 2;
            phase_at = now;
        } else if (final_servo_step == 2U) {
            servo_set_angle(SERVO_GRIPPER, 110);
            final_servo_step = 3;
            phase_at = now;
        } else {
            servo_release(SERVO_GIMBAL);
            servo_release(SERVO_STAGE);
            servo_release(SERVO_GRIPPER);
            set_phase(PHASE_FINAL_RELEASE, now);
        }
        return;
    case PHASE_FINAL_RELEASE:
        motion_stop();
        camera_light_on = false;
        start_requested = false;
        log_printf("[MISSION] complete at start zone=%u\r\n", (unsigned)start_zone);
        set_phase(PHASE_DONE, now);
        return;
    default:
        return;
    }
}

void mission_init(uint32_t now)
{
    phase = PHASE_BOOT_SERVO;
    area = AREA_NONE;
    service_kind = SERVICE_NONE;
    process_stage = PROCESS_PLACE;
    vision_kind = VISION_NONE;
    phase_at = now;
    service_started = now;
    leg_started = now;
    vision_started = now;
    vision_request_at = now;
    color_stable_at = now;
    button_released_at = 0;
    qr_started = 0;
    service_item = 0;
    service_step = 0;
    service_setup_step = 0;
    boot_servo_step = 0;
    start_servo_step = 0;
    final_servo_step = 0;
    current_slot = 2;
    service_batch = 0;
    route_cycle = 0;
    route_leg = 0;
    resume_leg = 0;
    start_zone = 0;
    expected_color = 0;
    vision_step = 0;
    vision_moves = 0;
    qr_reset_count = 0;
    boot_stepper_attempts = 0;
    planned_heading_deg = 0;
    target_distance_mm = 0;
    nudge_target_mm = 0;
    vision_anchor_valid = false;
    center_second_pending = false;
    start_requested = false;
    boot_restart_for_start = false;
    camera_light_on = false;
    final_stepper_started = false;
    fault_reason = "NONE";
    task = (task_code_t){0};
    esp_reset_init();
    log_printf("[MISSION] power-on servo pose pending\r\n");
}

void mission_poll(uint32_t now, bool stationary)
{
    switch (phase) {
    case PHASE_BOOT_SERVO:
    case PHASE_BOOT_SERVO_WAIT:
    case PHASE_BOOT_STEPPER:
    case PHASE_BOOT_STEPPER_WAIT:
        poll_boot(now);
        return;
    case PHASE_START_OTHER_SERVO_WAIT:
    case PHASE_START_STEPPER:
    case PHASE_START_STEPPER_WAIT:
    case PHASE_START_GIMBAL_WAIT:
    case PHASE_START_ZONE:
    case PHASE_START_ZONE_WAIT:
    case PHASE_START_SAFETY:
        poll_start(now, stationary);
        return;
    case PHASE_ROUTE_MOVE:
        poll_route(now, stationary);
        return;
    case PHASE_ROUTE_QR_LEFT:
        poll_qr_shift(now, stationary, true);
        return;
    case PHASE_ROUTE_QR_RIGHT:
        poll_qr_shift(now, stationary, false);
        return;
    case PHASE_ROUTE_QR_WAIT:
        poll_qr(now);
        return;
    case PHASE_ROUTE_QR_RESET_LOW:
        if (!elapsed(now, phase_at, ESP_RESET_LOW_MS)) return;
        esp_reset_release();
        set_phase(PHASE_ROUTE_QR_RESET_WAIT, now);
        return;
    case PHASE_ROUTE_QR_RESET_WAIT:
        if (elapsed(now, phase_at, ESP_BOOT_MS)) start_qr_scan(now);
        return;
    case PHASE_ROUTE_NUDGE:
        if (elapsed(now, leg_started, SLOT_MOVE_TIMEOUT_MS)) {
            mission_abort("NUDGE_TIMEOUT", now);
            return;
        }
        if (!stationary || !auxiliary_move_complete()) return;
        start_reference_alignment(route_cycle == 0U ? AREA_RAW_1 : AREA_RAW_2,
                                  now);
        return;
    case PHASE_ROUTE_ALIGN:
        poll_reference_alignment(now, stationary);
        return;
    case PHASE_SERVICE:
        service_poll(now, stationary);
        return;
    case PHASE_SERVICE_VISION:
        poll_service_color_vision(now, stationary);
        return;
    case PHASE_FINAL_STEPPER:
    case PHASE_FINAL_SERVO:
    case PHASE_FINAL_RELEASE:
        poll_final(now);
        return;
    case PHASE_IDLE:
    case PHASE_DONE:
    case PHASE_FAULT:
    default:
        return;
    }
}

void mission_button_poll(uint32_t now, bool pressed, bool stationary)
{
    static uint32_t changed_at;
    if (pressed != button_raw_down) {
        button_raw_down = pressed;
        changed_at = now;
    }
    if (pressed == button_down || elapsed(now, changed_at, BUTTON_DEBOUNCE_MS) == false)
        return;
    button_down = pressed;

    if (phase == PHASE_BOOT_SERVO || phase == PHASE_BOOT_SERVO_WAIT ||
        phase == PHASE_BOOT_STEPPER || phase == PHASE_BOOT_STEPPER_WAIT) {
        return;
    }
    if (!pressed) {
        if (start_requested && button_released_at == 0U)
            button_released_at = now;
        return;
    }
    if (phase == PHASE_IDLE && !start_requested) {
        start_button_cycle(now);
        return;
    }
    if (phaseless_active()) {
        mission_abort("BUTTON_STOP", now);
    } else if (stationary) {
        log_printf("[MISSION] start ignored, mission already used\r\n");
    }
}

bool mission_active(void)
{
    return phaseless_active();
}

bool mission_faulted(void)
{
    return phase == PHASE_FAULT;
}

bool mission_camera_light(void)
{
    return camera_light_on;
}

bool mission_button_ready(bool stationary)
{
    return phase == PHASE_IDLE && !start_requested && stationary &&
           !motion_busy() && imu_ok() && speed_ctrl_is_enabled() &&
           stepper_ready() && imu_data()->quiet_ms >= 260U &&
           abs(imu_rate_d10()) <= 10;
}

void mission_report(uint32_t now)
{
    static const char *const names[] = {
        "BOOT_SERVO", "BOOT_SERVO_WAIT", "BOOT_STEPPER",
        "BOOT_STEPPER_WAIT", "IDLE", "START_GIMBAL_WAIT",
        "START_OTHER_SERVO_WAIT", "START_STEPPER", "START_STEPPER_WAIT",
        "START_ZONE", "START_ZONE_WAIT", "START_SAFETY", "ROUTE", "NUDGE",
        "QR_LEFT", "QR_WAIT", "QR_RIGHT", "QR_RESET_LOW", "QR_RESET_WAIT",
        "ALIGN", "SERVICE", "SERVICE_ALIGN", "FINAL_STEPPER", "FINAL_SERVO",
        "FINAL_RELEASE", "DONE", "FAULT"
    };
    log_printf("#MISSION,%s,zone=%u,cycle=%u,leg=%u,area=%u,item=%u,step=%u,fallback=%u,fault=%s,now=%lu\r\n",
               names[phase], (unsigned)start_zone, (unsigned)(route_cycle + 1U),
               (unsigned)(route_leg + 1U), (unsigned)area,
               (unsigned)(service_item + 1U), (unsigned)service_step,
               (unsigned)reference_fallback, fault_reason, (unsigned long)now);
}
