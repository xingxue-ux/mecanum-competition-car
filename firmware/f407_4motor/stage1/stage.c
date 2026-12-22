/* First stage: 起跑准备 → 完整路线一（21 段 + 扫码让位/回线）→ 读码。 */
#include "stage.h"
#include "competition.h"
#include "encoder.h"
#include "esp_reset.h"
#include "faultlog.h"
#include "imu.h"
#include "k230.h"
#include "log.h"
#include "motion.h"
#include "servo.h"
#include "speed_ctrl.h"
#include "stepper.h"
#include <stdlib.h>

enum {
    SERVO_MS = 800, DEBOUNCE_MS = 30, RELEASE_MS = 1000, STABLE_MS = 260,
    START_MS = 5000, CAMERA_MS = 15000, ZONE_MS = 10000,
    MOVE_MS = 20000, SETTLE_MS = 200, RESET_MS = 120, REBOOT_MS = 1200,
    /* 扫码窗有 30 秒，期间车身任何一次轻微抖动都不该作废整场。
     * 连续不静止超过这段时间才判 MOVED_WHILE_PARKED。 */
    PARK_GRACE_MS = 1000,
    /* 停车瞬间车身还在晃，陀螺会有尖峰。原来只等 200 ms 就按瞬时值判
     * ROTATING，刹车动作本身就会把它触发掉。给一段宽限期，持续在转才判死。 */
    ROTATE_GRACE_MS = 1000
};

/* 路线一（启停区 1 列）的完整 21 段，取自 mission.c 的 route[] zone-1 列，
 * 外加扫码让位/回线两段。转弯段必须单独表示：stage1 原来的 path[] 只能平移，
 * 而完整路线里有 5 个转弯。 */
typedef enum { LEG_X, LEG_Y, LEG_TURN } leg_kind_t;
typedef struct {
    uint8_t kind;
    int16_t amount;      /* LEG_X/LEG_Y: mm，正值＝前进/左移；LEG_TURN: 度 */
    int16_t tolerance;   /* mm，仅平移段使用 */
} leg_t;

static const leg_t route[] = {
    {LEG_Y,    150, 15},   /*  1 left 150        route[0] */
    {LEG_X,  -1040, 50},   /*  2 back 1040       route[1] */
    {LEG_Y,    100, 15},   /*  3 扫码让位 100     */
    {LEG_Y,   -100, 15},   /*  4 回线 -100        */
    {LEG_X,    920, 50},   /*  5 forward 920     route[2] */
    {LEG_Y,    850, 15},   /*  6 left 850        route[3] */
    {LEG_TURN,  90,  0},   /*  7 turn left 90    route[4] */
    {LEG_TURN,-180,  0},   /*  8 turn right 180  route[5] */
    {LEG_Y,  -1680, 50},   /*  9 right 1680      route[6] */
    {LEG_X,   -850, 50},   /* 10 back 850        route[7] */
    {LEG_Y,    850, 15},   /* 11 left 850        route[8] */
    {LEG_TURN, -90,  0},   /* 12 turn right 90   route[9] */
    {LEG_X,   -890, 50},   /* 13 back 890        route[10] */
    {LEG_Y,    850, 15},   /* 14 left 850        route[11] */
    {LEG_TURN, -90,  0},   /* 15 turn right 90   route[12] */
    {LEG_TURN, 180,  0},   /* 16 turn left 180   route[13] */
    {LEG_Y,  -1740, 50},   /* 17 right 1740      route[14] */
    {LEG_X,   -850, 50},   /* 18 back 850        route[15] */
    {LEG_Y,    850, 15},   /* 19 left 850        route[16] */
    {LEG_TURN, -90,  0},   /* 20 turn right 90   route[17] */
    {LEG_TURN,  90,  0},   /* 21 turn left 90    route[18] */
    {LEG_X,   1950, 50},   /* 22 forward 1950    route[19] */
    {LEG_Y,   1040, 50},   /* 23 left 1040       route[20] */
};
/* 走完第 3 段就开扫码窗；扫到码后从第 4 段（回线）继续跑完。 */
enum { SCAN_LEG = 3, TURN_TOL_MDEG = 3000 };

typedef struct {
    stage_phase_t phase;
    uint32_t since, button_changed, released, zone_seq, resets;
    unsigned leg, zone;
    bool raw, down, armed, released_once;
    const char *reason;
    int16_t heading;         /* 规划航向，度；转弯段累加 */
    bool scanned;            /* 任务码已拿到，后面只剩走完路线 */
} stage_state_t;

static stage_state_t state;
/* 起跑准备阶段允许自动重试一次丝杆：一次 RS485 抖动不该让整场比赛作废。 */
static uint8_t prepare_retries;
/* 判定“该停却在动”时，记录连续不静止的起点。 */
static uint32_t park_violation_since;

stage_phase_t stage_phase(void) { return state.phase; }

bool stage_light(void)
{
    return state.phase == OPEN_GIMBAL || state.phase == SET_TRAY || state.phase == OPEN_GRIP ||
           state.phase == WAIT_RELEASE || state.phase == SYNC_CAMERA ||
           state.phase == READ_ZONE;
}

/* stable() 不成立时给出具体原因，避免日志里只剩一个笼统的 START_NOT_READY。 */
static const char *stable_blocker(bool stationary)
{
    if (!stationary) return "STILL";
    if (motion_busy()) return "MOTION";
    if (!imu_ok()) return "IMU";
    if (!speed_ctrl_is_enabled()) return "LOOP";
    if (!stepper_camera_ready()) return "STEPPER";
    if (imu_data()->quiet_ms < STABLE_MS) return "QUIET";
    if (abs(imu_rate_d10()) > 10) return "RATE";
    return NULL;
}

static bool stable(bool stationary)
{
    return stable_blocker(stationary) == NULL;
}

bool stage_ready(bool stationary)
{
    (void)stationary;
    return state.phase == STANDBY && !state.down;
}

void stage_report(uint32_t now)
{
    static const char *const names[] = {
        "BOOT_GIMBAL", "BOOT_GRIP", "BOOT_TRAY", "WAIT_DRIVER", "SET_HEIGHT",
        "WAIT_IMU", "STANDBY", "OPEN_GIMBAL", "SET_TRAY", "OPEN_GRIP",
        "WAIT_RELEASE", "SYNC_CAMERA", "READ_ZONE", "DRIVE", "SETTLE",
        "READ_QR", "RESET_LOW", "RESET_WAIT", "QR_READY", "ZONE2_STOP", "FAILED"
    };
    log_printf("#MISSION,%s,zone=%u,leg=%u,mm=%ld,yaw_cd=%ld,resets=%lu,reason=%s,ms=%lu\r\n",
               names[state.phase], state.zone, state.leg, (long)g_motion_done,
               (long)imu_yaw_cd(), (unsigned long)state.resets, state.reason,
               (unsigned long)now);
}

static void enter(stage_phase_t phase, uint32_t now)
{
    state.phase = phase;
    state.since = now;
    stage_report(now);
}

static void release_servos(void)
{
    servo_release(SERVO_GIMBAL);
    servo_release(SERVO_GRIPPER);
    servo_release(SERVO_STAGE);
}

static bool finished(void)
{
    return state.phase == QR_READY || state.phase == ZONE2_STOP || state.phase == FAILED;
}

static void stop_with(stage_phase_t phase, const char *reason, uint32_t now)
{
    motion_stop();
    if (stepper_busy()) stepper_stop();
    esp_reset_release();
    k230_zone_end();
    release_servos();
    if (phase != QR_READY) competition_cancel();
    state.reason = reason;
    enter(phase, now);
    /* enter() 已经往日志里写了最后一条 #MISSION 记录，所以快照要放在它后面。
     * 这里必然处于终态且车辆已停，允许阻塞约 50 ms 写 Flash。 */
    faultlog_write(now, (uint32_t)phase, reason);
}

void stage_stop(uint32_t now)
{
    if (!finished()) stop_with(FAILED, "STOP", now);
}

void stage_init(uint32_t now)
{
    state = (stage_state_t){.raw=true, .down=true, .reason="NONE"};
    motion_stop();
    esp_reset_init();
    competition_cancel();
    servo_set_angle(SERVO_GIMBAL, 17);
    enter(BOOT_GIMBAL, now);
}

/* Latch eligibility at the first edge, so a press spanning boot cannot start. */
static void button_poll(uint32_t now, bool pressed, bool stationary)
{
    if (pressed != state.raw) {
        state.raw = pressed;
        state.button_changed = now;
        state.armed = pressed && stage_ready(stationary);
    }
    if (pressed == state.down || now - state.button_changed < DEBOUNCE_MS) return;
    state.down = pressed;
    if (!pressed) {
        state.released = now;
        state.released_once = true;
        return;
    }
    if (state.phase == STANDBY) {
        if (!state.armed) {
            log_printf("[MISSION] BUTTON_NOT_READY\r\n");
            return;
        }
        state.released_once = false;
        servo_set_angle(SERVO_GIMBAL, 180);
        enter(OPEN_GIMBAL, now);
    } else if (state.phase >= OPEN_GIMBAL) {
        stage_stop(now);
    }
}

static void drive_next(uint32_t now)
{
    const unsigned i = state.leg++;
    if (route[i].kind == LEG_TURN) {
        state.heading = (int16_t)(state.heading + route[i].amount);
        while (state.heading > 359) state.heading -= 360;
        while (state.heading < -359) state.heading += 360;
        motion_route_turn_to(state.heading);
    } else {
        motion_route_move_at(route[i].kind == LEG_X ? route[i].amount : 0,
                             route[i].kind == LEG_Y ? route[i].amount : 0,
                             state.heading);
    }
    if (!motion_busy()) {
        stop_with(FAILED, "MOVE_REJECTED", now);
        return;
    }
    enter(DRIVE, now);
}

static void check_move(uint32_t now, bool stationary)
{
    if (now - state.since >= MOVE_MS) {
        stop_with(FAILED, "MOVE_TIMEOUT", now);
        return;
    }
    if (motion_busy()) return;
    const unsigned i = state.leg - 1;
    if (route[i].kind == LEG_TURN) {
        int32_t err = 0;
        uint32_t fine = 0;
        bool settled = false;
        motion_get_turn_record(&err, &fine, &settled);
        if (!settled || abs(err) > TURN_TOL_MDEG) {
            log_printf("[TURN] #%u 目标=%d度 误差=%ldmdeg settled=%u\r\n",
                       i + 1U, state.heading, (long)err, settled ? 1U : 0U);
            stop_with(FAILED, "TURN_ERROR", now);
            return;
        }
        log_printf("[TURN] #%u 目标=%d度 误差=%ldmdeg OK\r\n",
                   i + 1U, state.heading, (long)err);
    } else {
        int32_t distance;
        bool recorded;
        motion_get_brake_record(NULL, &distance, &recorded);
        const int target = abs(route[i].amount);
        if (g_motion_move_stalled || !recorded ||
            distance < target - route[i].tolerance ||
            distance > target + route[i].tolerance) {
            stop_with(FAILED, g_motion_move_stalled ? "STALL" : "DISTANCE", now);
            return;
        }
    }
    if (stationary && abs(imu_rate_d10()) <= 10) {
        enter(SETTLE, now);
    }
}

static void begin_scan(uint32_t now)
{
    if (!competition_scan()) {
        stop_with(FAILED, "QR_BUSY", now);
        return;
    }
    enter(READ_QR, now);
}

void stage_poll(uint32_t now, bool pressed, bool stationary)
{
    if (finished()) return;
    button_poll(now, pressed, stationary);
    if (finished()) return;
    const uint32_t age = now - state.since;
    if (state.phase >= DRIVE) {
        if (!imu_ok() || !speed_ctrl_is_enabled() || !stepper_camera_ready()) {
            stop_with(FAILED, "DRIVE_NOT_READY", now);
            return;
        }
        /* 与规划航向比较，而不是"必须接近 0"：路线一里有 5 个 90°/180° 转弯，
         * 用绝对值判会把第一个转弯直接判死。 */
        if (abs(imu_yaw_cd() - (int32_t)state.heading * 100) > 550) {
            log_printf("[HEAD] 规划=%d度 实测=%ld 偏差=%ld\r\n", state.heading,
                       (long)imu_yaw_cd(),
                       (long)(imu_yaw_cd() - (int32_t)state.heading * 100));
            stop_with(FAILED, "HEADING", now);
            return;
        }
        if (state.phase != DRIVE && (!stationary || motion_busy())) {
            if (park_violation_since == 0U) park_violation_since = now;
            if (now - park_violation_since >= PARK_GRACE_MS) {
                log_printf("[PARK] 连续 %lums 不静止 still=%u motion=%u "
                           "rpm=%ld/%ld/%ld/%ld\r\n",
                           (unsigned long)(now - park_violation_since),
                           stationary ? 1U : 0U, motion_busy() ? 1U : 0U,
                           (long)encoder_get_rpm(0), (long)encoder_get_rpm(1),
                           (long)encoder_get_rpm(2), (long)encoder_get_rpm(3));
                stop_with(FAILED, "MOVED_WHILE_PARKED", now);
                return;
            }
        } else {
            park_violation_since = 0U;
        }
    }

    switch (state.phase) {
    case BOOT_GIMBAL:
        if (age < SERVO_MS) return;
        servo_set_angle(SERVO_GRIPPER, 110);
        enter(BOOT_GRIP, now);
        break;
    case BOOT_GRIP:
        if (age < SERVO_MS) return;
        servo_set_angle(SERVO_STAGE, 0);
        enter(BOOT_TRAY, now);
        break;
    case BOOT_TRAY:
        if (age < SERVO_MS) return;
        release_servos();
        enter(STANDBY, now);
        break;
    case WAIT_DRIVER:
    case WAIT_IMU:
        break;
    case STANDBY:
        break;
    case OPEN_GIMBAL:
        if (age < SERVO_MS) return;
        if (!stepper_prepare_camera()) {
            stepper_report();
            if (prepare_retries == 0U) {
                ++prepare_retries;
                log_printf("[STEP] 丝杆准备失败，复位后重试一次\r\n");
                stepper_reset();
                state.since = now;      /* 重新计时，再给一个 SERVO_MS */
                return;
            }
            stop_with(FAILED, "HEIGHT_FAILED", now);
            return;
        }
        prepare_retries = 0U;
        enter(SET_HEIGHT, now);
        break;
    case SET_HEIGHT:
        if (age < SERVO_MS) return;
        if (!stepper_busy() && !stepper_camera_ready()) {
            stop_with(FAILED, "HEIGHT_FAILED", now);
            return;
        }
        servo_set_angle(SERVO_STAGE, 0);
        enter(SET_TRAY, now);
        break;
    case SET_TRAY:
        if (age < SERVO_MS) return;
        servo_set_angle(SERVO_GRIPPER, 110);
        enter(OPEN_GRIP, now);
        break;
    case OPEN_GRIP:
        if (age >= SERVO_MS) enter(WAIT_RELEASE, now);
        break;
    case WAIT_RELEASE:
        /* 起跑闸门不成立时每秒打一行，把 stable() 的每一项摊开。
         * 只有 START_NOT_READY 一个结论不足以定位，实测就是因为重力漏进
         * 水平轴导致 quiet 永远起不来。 */
        {
            static uint32_t last_why;
            if (now - last_why >= 1000U) {
                last_why = now;
                log_printf("[WAIT] still=%u imu=%u head=%u quiet=%u rate=%ld "
                           "step=%u loop=%u rel=%u raw=%u why=%s\r\n",
                           stationary ? 1U : 0U, imu_ok() ? 1U : 0U,
                           imu_data()->heading_valid ? 1U : 0U,
                           (unsigned)imu_data()->quiet_ms, (long)imu_rate_d10(),
                           stepper_camera_ready() ? 1U : 0U,
                           speed_ctrl_is_enabled() ? 1U : 0U,
                           state.released_once ? 1U : 0U, state.raw ? 1U : 0U,
                           stable_blocker(stationary) ? stable_blocker(stationary) : "ready");
            }
        }
        if (stepper_busy()) return;
        if (!stepper_camera_ready()) {
            stop_with(FAILED, "HEIGHT_FAILED", now);
            return;
        }
        if (!state.released_once || state.raw || state.down || now - state.released < RELEASE_MS) return;
        if (stable(stationary)) {
            enter(SYNC_CAMERA, now);
        } else if (now - state.released >= START_MS) {
            stop_with(FAILED, "START_NOT_READY", now);
        }
        break;
    case SYNC_CAMERA:
        if (age >= CAMERA_MS) {
            stop_with(FAILED, "K230_TIMEOUT", now);
        } else if (!k230_ready()) {
            if (k230_state() != K_WAIT_STOP) k230_request("STOP");
        } else if (stable(stationary) && !state.raw) {
            state.zone_seq = k230_zone_sequence();
            if (k230_zone_begin()) enter(READ_ZONE, now);
        }
        break;
    case READ_ZONE:
        if (!stationary || motion_busy()) {
            stop_with(FAILED, "MOVED_IN_ZONE", now);
            return;
        }
        if (age >= ZONE_MS) {
            stop_with(FAILED, "ZONE_TIMEOUT", now);
            return;
        }
        if (k230_zone_sequence() == state.zone_seq) return;
        state.zone = k230_zone();
        k230_zone_end();
        if (state.zone == 2) {
            stop_with(ZONE2_STOP, "ZONE_2", now);
        } else if (state.zone != 1) {
            stop_with(FAILED, "ZONE_UNKNOWN", now);
        } else if (!stable(stationary) || state.raw) {
            const char *why = stable_blocker(stationary);
            log_printf("[ZONE] 判区完成但起跑条件不满足 why=%s raw=%u quiet=%u rate=%ld\r\n",
                       why ? why : "RAW", state.raw ? 1U : 0U,
                       (unsigned)imu_data()->quiet_ms, (long)imu_rate_d10());
            stop_with(FAILED, "START_NOT_READY", now);
        } else {
            motion_reset_pose();
            drive_next(now);
        }
        break;
    case DRIVE:
        check_move(now, stationary);
        break;
    case SETTLE:
        if (age < SETTLE_MS || state.raw) return;
        if (abs(imu_rate_d10()) > 10) {
            if (age >= ROTATE_GRACE_MS) {
                log_printf("[SETTLE] 停稳 %lums 后仍在转 rate=%ld\r\n",
                           (unsigned long)age, (long)imu_rate_d10());
                stop_with(FAILED, "ROTATING", now);
            }
        } else if (state.leg == SCAN_LEG && !state.scanned) {
            begin_scan(now);
        } else if (state.leg < sizeof route / sizeof route[0]) {
            drive_next(now);
        } else {
            stop_with(QR_READY, "ROUTE_DONE", now);
        }
        break;
    case READ_QR: {
        if (competition_scan_pending()) return;
        task_code_t task;
        if (competition_get_task(&task)) {
            /* 扫到码不再结束：回线后继续跑完路线一剩下的段。 */
            state.scanned = true;
            log_printf("[QR] 任务码已确认，继续路线（下一段 #%u/%u）\r\n",
                       state.leg + 1U, (unsigned)(sizeof route / sizeof route[0]));
            drive_next(now);
        } else {
            ++state.resets;
            esp_reset_assert();
            enter(RESET_LOW, now);
        }
        break;
    }
    case RESET_LOW:
        if (age < RESET_MS) return;
        esp_reset_release();
        enter(RESET_WAIT, now);
        break;
    case RESET_WAIT:
        if (age >= REBOOT_MS && !state.raw) begin_scan(now);
        break;
    case QR_READY:
    case ZONE2_STOP:
    case FAILED:
        break;
    }
}
