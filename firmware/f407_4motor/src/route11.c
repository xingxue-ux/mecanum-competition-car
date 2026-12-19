/* R11 is the existing BLE protocol name for both start-zone routes. */
#include "route11.h"
#include "competition.h"
#include "motion.h"
#include "imu.h"
#include "speed_ctrl.h"
#include "k230.h"
#include "stepper.h"
#include "log.h"
#include <stdlib.h>

typedef enum { FORWARD, BACK, LEFT, RIGHT, TURN_LEFT, TURN_RIGHT } route_action_t;
typedef struct { route_action_t zone1, zone2; int16_t amount1, amount2; } leg_t;
static const leg_t legs[] = {
    /* Action 1    Action 2    Amount 1 / 2 (mm or degrees) */
    {LEFT,        LEFT,         150,  150},
    {BACK,        FORWARD,     1040, 1040},
    {FORWARD,     FORWARD,      950,  800},
    {LEFT,        LEFT,         900,  900},
    {TURN_LEFT,   TURN_LEFT,     90,   90},
    {TURN_RIGHT,  TURN_RIGHT,   180,  180},
    {RIGHT,       RIGHT,       1680, 1740},
    {BACK,        BACK,         850,  850},
    {LEFT,        LEFT,         850,  850},
    {TURN_RIGHT,  TURN_RIGHT,    90,   90},
    {BACK,        BACK,         890,  890},
    {LEFT,        LEFT,         850,  850},
    {TURN_RIGHT,  TURN_RIGHT,    90,   90},
    {TURN_LEFT,   TURN_LEFT,    180,  180},
    {RIGHT,       RIGHT,       1740, 1740},
    {BACK,        BACK,         850,  850},
    {LEFT,        LEFT,         850,  850},
    {TURN_RIGHT,  TURN_RIGHT,    90,   90},
    {TURN_LEFT,   TURN_LEFT,     90,   90},
    {FORWARD,     FORWARD,     1950, 1950},
    {LEFT,        RIGHT,       1040, 1040}
};
enum { COUNT = sizeof legs / sizeof legs[0], DWELL_MS = 2000, ZONE_TIMEOUT_MS = 10000,
       CAMERA_READY_MS = 15000, BUTTON_DEBOUNCE_MS = 30, BUTTON_DELAY_MS = 1000,
       START_RETRY_MS = 5000,
       LIFT_TIMEOUT_MS = 330000 }; /* 1 mm/s plus segment stop and verification time */
enum { CENTER_TOL_MM = 5, CENTER_MAX_MM = 200, CENTER_TIMEOUT_MS = 60000 };
/* Route 1 steps aside so the camera can frame the QR code off the line. */
enum { SCAN_SHIFT_MM = 100, SCAN_SHIFT_TOL_MM = 15, SCAN_SHIFT_TIMEOUT_MS = 15000 };
typedef enum { IDLE, ARMED, RUN, WAIT, DONE, FAULT, ALIGN, TRIM, LIFT, NUDGE, SCAN,
               CAMERA_SYNC, BUTTON_WAIT, SHIFT_LEFT, SHIFT_RIGHT } route_phase_t;
static route_phase_t phase;
static unsigned leg;
static uint32_t started, settled;
static uint32_t armed_at, zone_sequence;
static int32_t initial_yaw;
static int32_t planned_heading_deg;
static const char *reason = "IDLE";
static unsigned start_zone;
static bool button_down = true;
static bool raw_down = true;
static uint32_t center_started;
static unsigned center_color;
static int32_t trim_mm;
static int32_t center_second_mm;
static bool center_second_forward;
static bool center_second_pending;
static route_action_t trim_action;
static const char *reported_start_blocker;

static const char *start_blocker(bool stationary)
{
    if (!stationary) return "NOT_STATIONARY";
    if (motion_busy()) return "MOTION_BUSY";
    if (!imu_ok()) return "IMU";
    if (!speed_ctrl_is_enabled()) return "PI_DISABLED";
    if (!stepper_ready()) return "STEPPER";
    if (imu_data()->quiet_ms < 260U) return "IMU_QUIET";
    if (abs(imu_rate_d10()) > 10) return "IMU_RATE";
    return NULL;
}

static void report_start_blocker(const char *blocker)
{
    if (blocker && blocker != reported_start_blocker) {
        log_printf("[R11] WAIT_START source=%s\r\n", blocker);
    }
    reported_start_blocker = blocker;
}

static unsigned route_length(void)
{
    return COUNT + (start_zone == 1U ? 1U : 0U);
}

static unsigned reported_leg(void)
{
    if (phase == NUDGE || phase == ALIGN || phase == TRIM ||
        (phase == WAIT && start_zone == 1U && leg == 4U)) return leg + 2U;
    if (start_zone == 1U && leg >= 5U) return leg + 2U;
    return leg + 1U;
}

bool route11_active(void)
{
    return phase == LIFT || phase == ARMED || phase == RUN || phase == WAIT ||
           phase == ALIGN || phase == TRIM || phase == NUDGE || phase == SCAN ||
           phase == SHIFT_LEFT || phase == SHIFT_RIGHT ||
           phase == CAMERA_SYNC || phase == BUTTON_WAIT;
}

bool route11_faulted(void) { return phase == FAULT; }

bool route11_camera_light(void)
{
    return phase == ALIGN || phase == TRIM;
}

static int32_t current_amount(void)
{
    return start_zone == 1U ? legs[leg].amount1 : legs[leg].amount2;
}

static route_action_t current_action(void)
{
    return start_zone == 1U ? legs[leg].zone1 : legs[leg].zone2;
}

static bool is_turn(route_action_t action)
{
    return action == TURN_LEFT || action == TURN_RIGHT;
}

static const char *action_name(route_action_t action)
{
    switch (action) {
    case FORWARD: return "FORWARD";
    case BACK: return "BACK";
    case LEFT: return "LEFT";
    case RIGHT: return "RIGHT";
    case TURN_LEFT: return "TURN_LEFT";
    case TURN_RIGHT: return "TURN_RIGHT";
    default: return "NONE";
    }
}

void route11_report(uint32_t now)
{
    static const char *const names[] = {"IDLE","ARMED","RUN","WAIT","DONE","FAULT",
                                        "ALIGN","TRIM","ARMED","NUDGE","SCAN","ARMED","ARMED",
                                        "SHIFT_L","SHIFT_R"};
    uint32_t dt = now - settled;
    uint32_t left = (phase == WAIT || phase == SCAN) && dt < DWELL_MS ? DWELL_MS - dt : 0U;
    const bool valid = phase != LIFT && start_zone != 0 && leg < COUNT;
    const route_action_t action = valid ? current_action() : FORWARD;
    const char *unit = valid ? (is_turn(action) ? "mdeg" : "mm") : "-";
    long target = 0, actual = 0, remaining = 0;
    const char *name = valid ? action_name(action) : "NONE";
    if (phase == SCAN) {
        name = "QR";
        unit = "-";
    } else if (phase == SHIFT_LEFT || phase == SHIFT_RIGHT) {
        name = phase == SHIFT_LEFT ? "LEFT" : "RIGHT";
        unit = "mm";
        target = SCAN_SHIFT_MM;
        actual = labs(g_motion_done);
        remaining = target > actual ? target - actual : 0;
    } else if (phase == NUDGE) {
        name = "RIGHT";
        unit = "mm";
        target = 50;
        actual = labs(g_motion_done);
        remaining = target > actual ? target - actual : 0;
    } else if (phase == ALIGN) {
        name = "CENTER";
        unit = "-";
    } else if (phase == TRIM) {
        name = action_name(trim_action);
        unit = "mm";
        target = trim_mm;
        actual = labs(g_motion_done);
        remaining = target > actual ? target - actual : 0;
    } else if (valid && is_turn(action)) {
        int32_t target_mdeg = 0, actual_mdeg = 0, error_mdeg = 0;
        motion_get_turn_status(&target_mdeg, &actual_mdeg, &error_mdeg, NULL, NULL);
        target = labs(target_mdeg);
        actual = labs(actual_mdeg);
        remaining = labs(error_mdeg);
    } else if (valid) {
        target = current_amount();
        actual = labs(g_motion_done);
        remaining = target > actual ? target - actual : 0;
    }
    log_printf("#R11,%s,%u,%u,%s,%s,%ld,%ld,%ld,%ld,%lu,%lu,%u,%s\r\n",
               names[phase], valid ? reported_leg() : 0U, route_length(),
               name, unit, target, actual,
               (long)imu_yaw_cd(), remaining, (unsigned long)left,
               (unsigned long)now, start_zone, reason);
}

static void stop_route(route_phase_t final_phase, const char *why, uint32_t now)
{
    if (!route11_active()) return;
    if (phase == LIFT && stepper_busy()) stepper_stop();
    if (phase == SCAN) competition_cancel();
    if (phase == ALIGN && k230_state() == K_WAIT_YOLO) k230_request("STOP");
    k230_zone_end();
    phase = final_phase;
    reason = why;
    motion_stop();
    route11_report(now);
}

void route11_abort(const char *why, uint32_t now)
{
    stop_route(FAULT, why, now);
}

static void launch(uint32_t now)
{
    const int32_t amount = current_amount();
    const route_action_t action = current_action();
    if (leg == 0) planned_heading_deg = 0;
    started = now;
    initial_yaw = imu_yaw_cd();
    phase = RUN;
    reason = "RUN";
    switch (action) {
    case FORWARD: motion_route_move_at(amount, 0, planned_heading_deg); break;
    case BACK:    motion_route_move_at(-amount, 0, planned_heading_deg); break;
    case LEFT:    motion_route_move_at(0, amount, planned_heading_deg); break;
    case RIGHT:   motion_route_move_at(0, -amount, planned_heading_deg); break;
    case TURN_LEFT:
    case TURN_RIGHT:
        planned_heading_deg += action == TURN_LEFT ? amount : -amount;
        motion_route_turn_to(planned_heading_deg);
        break;
    }
    route11_report(now);
}

static bool prepare_route(uint32_t now, bool stationary, unsigned zone)
{
    if (start_blocker(stationary)) return false;
    if (!stepper_prepare_camera()) return false;
    leg = 0;
    start_zone = zone;
    phase = LIFT;
    reason = "WAIT_HEIGHT";
    armed_at = now;
    route11_report(now);
    return true;
}

bool route11_start(uint32_t now, bool stationary)
{
    return !route11_active() && prepare_route(now, stationary, 2);
}

bool route11_auto(uint32_t now, bool stationary)
{
    return !route11_active() && prepare_route(now, stationary, 0);
}

bool route11_button_ready(bool stationary)
{
    return start_blocker(stationary) == NULL;
}

/* Require a stable release even when PE2 is held during reset. Only a new
 * press can start a route. An edge seen while running can only stop it. */
void route11_button_poll(uint32_t now, bool pressed, bool stationary)
{
    static uint32_t changed;
    if (pressed != raw_down) {
        raw_down = pressed;
        changed = now;
    }
    if (pressed == button_down || now - changed < BUTTON_DEBOUNCE_MS) return;
    button_down = pressed;
    if (!pressed) {
        /* Start the retry window after release, not while the user is still
         * holding the button. */
        if (phase == BUTTON_WAIT) {
            armed_at = now;
            reason = "BUTTON_WAIT";
            route11_report(now);
        }
        return;
    }
    if (route11_active()) {
        stop_route(IDLE, "BUTTON_STOP", now);
        return;
    }

    /* A fresh press always arms the start gate. Live readiness is retried in
     * BUTTON_WAIT so a transient IMU or X42S startup delay cannot reject it. */
    leg = 0;
    start_zone = 0;
    phase = BUTTON_WAIT;
    reason = "BUTTON_WAIT";
    armed_at = now;
    reported_start_blocker = NULL;
    report_start_blocker(start_blocker(stationary));
    route11_report(now);
}

static void poll_lift(uint32_t now, bool stationary)
{
    if (!stationary || now - armed_at >= LIFT_TIMEOUT_MS) {
        route11_abort(stationary ? "HEIGHT_TIMEOUT" : "MOVED_IN_WAIT", now);
        return;
    }
    if (stepper_busy()) return;
    if (!stepper_camera_ready()) {
        route11_abort("HEIGHT_FAILED", now);
        return;
    }
    if (imu_data()->quiet_ms < 260U || abs(imu_rate_d10()) > 10) return;
    if (start_zone == 2U) {
        motion_reset_pose();
        launch(now);
        return;
    }
    phase = CAMERA_SYNC;
    armed_at = now;
    reason = "WAIT_K230";
}

static void poll_camera_sync(uint32_t now, bool stationary)
{
    if (!stationary || abs(imu_rate_d10()) > 10) {
        route11_abort("MOVED_IN_WAIT", now);
        return;
    }
    if (now - armed_at >= CAMERA_READY_MS) {
        route11_abort("K230_TIMEOUT", now);
        return;
    }
    if (!k230_ready()) {
        /* After an MCU-only reset the camera has already sent READY.
         * Resync using its existing STOP acknowledgement and 2 s timeout. */
        if (k230_state() != K_WAIT_STOP) k230_request("STOP");
        return;
    }
    if (!k230_zone_begin()) {
        route11_abort("ZONE_BUSY", now);
        return;
    }
    zone_sequence = k230_zone_sequence();
    armed_at = now;
    phase = ARMED;
    reason = "WAIT_ZONE";
    log_printf("[R11] 已请求 K230 识别起点\r\n");
    route11_report(now);
}

static bool completed(void)
{
    if (is_turn(current_action())) {
        bool verified;
        int32_t error;
        motion_get_turn_record(&error, NULL, &verified);
        return verified && abs(error) <= 300;
    }
    bool recorded;
    int32_t distance;
    motion_get_brake_record(NULL, &distance, &recorded);
    return recorded && abs(distance - current_amount()) <= 50;
}

static void request_center(uint32_t now)
{
    if (!k230_request("YOLO")) {
        route11_abort("CENTER_BUSY", now);
        return;
    }
    phase = ALIGN;
    reason = "WAIT_CENTER";
    route11_report(now);
}

static void poll_center_nudge(uint32_t now, bool stationary)
{
    if (now - started >= 15000U) {
        route11_abort("NUDGE_TIMEOUT", now);
        return;
    }
    if (motion_busy()) return;
    bool recorded;
    int32_t distance;
    motion_get_brake_record(NULL, &distance, &recorded);
    if (!recorded || abs(distance - 50) > 15) {
        route11_abort(g_motion_move_stalled ? "STALL" : "NUDGE_DISTANCE", now);
        return;
    }
    if (!stationary || abs(imu_rate_d10()) > 10) return;
    if (!settled) {
        settled = now;
        reason = "NUDGE_OK";
        route11_report(now);
        return;
    }
    if (now - settled < DWELL_MS) return;
    center_started = now;
    center_color = 0;
    center_second_mm = 0;
    center_second_forward = false;
    center_second_pending = false;
    request_center(now);
}

/* Route 1: back off, shift 100 mm left to frame the code, scan, shift back. */
static void poll_scan_shift(uint32_t now, bool stationary)
{
    if (now - started >= SCAN_SHIFT_TIMEOUT_MS) {
        route11_abort("SHIFT_TIMEOUT", now);
        return;
    }
    if (abs(imu_yaw_cd() - planned_heading_deg * 100) > 550) {
        route11_abort("ANGLE", now);
        return;
    }
    if (motion_busy()) return;
    bool recorded;
    int32_t distance;
    motion_get_brake_record(NULL, &distance, &recorded);
    if (!recorded || labs(labs(distance) - SCAN_SHIFT_MM) > SCAN_SHIFT_TOL_MM) {
        route11_abort(g_motion_move_stalled ? "STALL" : "SHIFT_DISTANCE", now);
        return;
    }
    if (!stationary || abs(imu_rate_d10()) > 10) return;
    if (phase == SHIFT_LEFT) {
        settled = now;
        phase = SCAN;
        reason = "WAIT_QR";
        if (!competition_scan()) {
            route11_abort("QR_BUSY", now);
            return;
        }
        route11_report(now);
        return;
    }
    settled = now;
    phase = WAIT;
    reason = "QR_OK";
    route11_report(now);
}

static int32_t center_mm(int32_t tenths_mm)
{
    return tenths_mm >= 0 ? (tenths_mm + 5) / 10 : (tenths_mm - 5) / 10;
}

static void finish_center(uint32_t now)
{
    phase = WAIT;
    settled = now;
    reason = "CENTERED";
    route11_report(now);
}

static void begin_center_move(int32_t distance, bool forward_move,
                              uint32_t now, const char *why)
{
    trim_mm = abs(distance);
    trim_action = forward_move ?
        (distance > 0 ? FORWARD : BACK) : (distance > 0 ? LEFT : RIGHT);
    motion_center_move(forward_move ? distance : 0,
                       forward_move ? 0 : distance, planned_heading_deg);
    phase = TRIM;
    reason = why;
    route11_report(now);
}

static void poll_center(uint32_t now, bool stationary)
{
    if (now - center_started >= CENTER_TIMEOUT_MS) {
        route11_abort("CENTER_TIMEOUT", now);
        return;
    }
    if (abs(imu_yaw_cd() - planned_heading_deg * 100) > 550) {
        route11_abort("ANGLE", now);
        return;
    }
    if (phase == TRIM) {
        if (motion_busy()) return;
        bool recorded;
        int32_t distance;
        motion_get_brake_record(NULL, &distance, &recorded);
        if (!recorded || abs(distance - trim_mm) > 15) {
            route11_abort(g_motion_move_stalled ? "STALL" : "CENTER_MOVE", now);
        } else if (stationary && abs(imu_rate_d10()) <= 10) {
            if (center_second_pending) {
                center_second_pending = false;
                begin_center_move(center_second_mm, center_second_forward,
                                  now, "CENTER_MOVE_2");
            } else {
                finish_center(now);
            }
        }
        return;
    }
    if (!stationary || abs(imu_rate_d10()) > 10) {
        route11_abort("MOVED_IN_WAIT", now);
        return;
    }
    if (k230_state() == K_WAIT_YOLO) return;
    if (k230_yolo_missed()) {
        route11_abort("CENTER_LOST", now);
        return;
    }
    k230_sample_t sample;
    if (k230_state() != K_IDLE || !k230_latest(&sample)) {
        route11_abort("CENTER_RX", now);
        return;
    }
    if (sample.color < 1U || sample.color > 3U) {
        route11_abort("CENTER_COLOR", now);
        return;
    }
    if (!center_color) center_color = sample.color;
    if (sample.color != center_color) {
        route11_abort("CENTER_COLOR_CHANGED", now);
        return;
    }
    /* The K230 latches only after the material is stationary for one second.
       Convert this one observation into a fixed chassis-frame target and never
       re-read the material while moving. */
    const int32_t forward = center_mm(-sample.dx10);
    const int32_t left = center_mm(sample.dy10);
    log_printf("[R11] CENTER LATCH color=%u dx10=%ld dy10=%ld forward=%ld left=%ld\r\n",
               (unsigned)sample.color, (long)sample.dx10, (long)sample.dy10,
               (long)forward, (long)left);
    if (abs(forward) > CENTER_MAX_MM || abs(left) > CENTER_MAX_MM) {
        route11_abort("CENTER_RANGE", now);
        return;
    }
    if (abs(forward) <= CENTER_TOL_MM && abs(left) <= CENTER_TOL_MM) {
        finish_center(now);
        return;
    }

    const bool first_forward = abs(forward) >= abs(left);
    const int32_t first = first_forward ? forward : left;
    const int32_t second = first_forward ? left : forward;
    center_second_mm = second;
    center_second_forward = !first_forward;
    center_second_pending = abs(second) > CENTER_TOL_MM;
    begin_center_move(first, first_forward, now, "CENTER_MOVE_1");
}

/* Called from the main loop, including while Bluetooth is silent. */
void route11_poll(uint32_t now, bool stationary)
{
    if (!route11_active()) return;
    if (phase != BUTTON_WAIT && (!imu_ok() || !speed_ctrl_is_enabled())) {
        route11_abort("HEADING_OR_PI", now);
        return;
    }
    if (phase == BUTTON_WAIT) {
        /* Wait for a real release before starting either the 1 s settle delay
         * or the 5 s readiness window. No motion is commanded in this phase. */
        if (raw_down) return;
        if (now - armed_at >= START_RETRY_MS) {
            const char *blocker = start_blocker(stationary);
            log_printf("[R11] START_TIMEOUT source=%s\r\n",
                       blocker ? blocker : "STEPPER_PREPARE");
            route11_abort("START_NOT_READY", now);
            return;
        }
        const char *blocker = start_blocker(stationary);
        report_start_blocker(blocker);
        if (blocker) return;
        if (!button_down && now - armed_at >= BUTTON_DELAY_MS) {
            /* IMU settling and X42S startup checks are transient. Keep retrying
             * without commanding motion until all live conditions are ready. */
            if (!prepare_route(now, stationary, 0)) {
                report_start_blocker("STEPPER_PREPARE");
            }
        }
        return;
    }
    if (phase == LIFT) {
        poll_lift(now, stationary);
        if (phase != CAMERA_SYNC) return;
    }
    if (phase == CAMERA_SYNC) {
        poll_camera_sync(now, stationary);
        return;
    }
    if (phase == NUDGE) {
        poll_center_nudge(now, stationary);
        return;
    }
    if (phase == SHIFT_LEFT || phase == SHIFT_RIGHT) {
        poll_scan_shift(now, stationary);
        return;
    }
    if (phase == ALIGN || phase == TRIM) {
        poll_center(now, stationary);
        return;
    }
    if (phase == ARMED) {
        if (!stationary || abs(imu_rate_d10()) > 10) {
            route11_abort("MOVED_IN_WAIT", now);
            return;
        }
        if (now - armed_at >= ZONE_TIMEOUT_MS) {
            route11_abort("ZONE_TIMEOUT", now);
            return;
        }
        if (k230_zone_sequence() != zone_sequence) {
            unsigned id = k230_zone();
            k230_zone_end();
            if (id == 1U || id == 2U) {
                start_zone = id;
                if (id == 1U) competition_cancel(); /* Discard any earlier manual scan. */
                log_printf("[R11] 识别到%u号启停区，启动路线%u\r\n", id, id);
                leg = 0;
                motion_reset_pose();
                launch(now);
                return;
            }
            phase = FAULT;
            reason = "ZONE_UNKNOWN";
            log_printf("[R11] 起点识别异常，保持停车\r\n");
            route11_report(now);
            return;
        }
        return;
    }
    if (phase == WAIT || phase == SCAN) {
        if (!stationary || abs(imu_rate_d10()) > 10) {
            route11_abort("MOVED_IN_WAIT", now);
            return;
        }
        if (phase == SCAN) {
            if (competition_scan_pending()) return;
            task_code_t task;
            if (!competition_get_task(&task)) {
                route11_abort("QR_TIMEOUT", now);
                return;
            }
            if (start_zone == 1U && leg == 1U) {
                started = now;
                settled = 0;
                phase = SHIFT_RIGHT;
                reason = "SHIFT_RIGHT";
                motion_route_move_at(0, -SCAN_SHIFT_MM, planned_heading_deg);
                route11_report(now);
                return;
            }
            phase = WAIT;
            reason = "QR_OK";
            route11_report(now);
        }
        if (now - settled >= DWELL_MS) {
            ++leg;
            launch(now);
        }
        return;
    }
    const route_action_t action = current_action();
    const bool turn = is_turn(action);
    if (now - started >= (turn ? 32000U : 15000U)) {
        route11_abort("TIMEOUT", now);
        return;
    }
    int32_t angle = imu_yaw_cd() - initial_yaw;
    if (action == TURN_RIGHT) angle = -angle;
    if ((!turn && abs(angle) > 550) ||
        (turn && (angle < -600 || angle > current_amount()*100 + 1400))) {
        route11_abort("ANGLE", now);
        return;
    }
    if (motion_busy()) return;
    if (!completed()) {
        route11_abort(g_motion_move_stalled && !turn ? "STALL" : "INCOMPLETE", now);
        return;
    }
    if (!stationary || abs(imu_rate_d10()) > 10) return;
    /* Route 1 leaves the line before reading the code; only a valid ticket
     * releases leg 3 once the car is back on it. */
    if (start_zone == 1U && leg == 1U) {
        started = now;
        settled = 0;
        phase = SHIFT_LEFT;
        reason = "SHIFT_LEFT";
        motion_route_move_at(0, SCAN_SHIFT_MM, planned_heading_deg);
        route11_report(now);
        return;
    }
    if (start_zone == 1U && leg == 4U) {
        started = now;
        settled = 0;
        phase = NUDGE;
        reason = "CENTER_NUDGE";
        motion_route_move_at(0, -50, planned_heading_deg);
        route11_report(now);
        return;
    }
    reason = "OK";
    settled = now;
    phase = leg + 1U == COUNT ? DONE : WAIT;
    route11_report(now);
}
