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
#include "faultlog.h"
#include "imu.h"
#include "k230.h"
#include "log.h"
#include "motion.h"
#include "servo.h"
#include "speed_ctrl.h"
#include "stepper.h"
#include "task_code.h"

#ifndef QR_SCAN_ENABLED
#define QR_SCAN_ENABLED 1
#endif

#ifndef QR_FIXED_TASK_CODE
#define QR_FIXED_TASK_CODE "123+132+231+321"
#endif

#ifndef RAW_PICK_TRAINING
#define RAW_PICK_TRAINING 0
#endif

typedef enum { FORWARD, BACK, LEFT, RIGHT, TURN_LEFT, TURN_RIGHT } route_action_t;
typedef struct { route_action_t zone1, zone2; int16_t amount1, amount2; } route_leg_t;

/* 场地路线是一圈闭合路线，完整任务连续行驶两圈。
 * 第一圈完成第一批原料、加工和仓储；第二圈使用同一任务码的第二批数据。
 * 每一行分别保存启停区 1、启停区 2 的动作以及对应毫米或角度。 */
static const route_leg_t route[] = {
    {LEFT, LEFT, 150, 150},             /* 起步左移，两区共用。 */
    {BACK, FORWARD, 1040, 1040},        /* 1区后退、2区前进。 */
    {FORWARD, FORWARD, 920, 920},       /* 扫码后继续回路线。 */
    {LEFT, LEFT, 850, 850},             /* 去原料区的横向段。 */
    {TURN_LEFT, TURN_LEFT, 90, 90},     /* 原料区前左转；随后插入50 mm右移和视觉。 */
    {TURN_RIGHT, TURN_RIGHT, 180, 180}, /* 原料处理完成后掉头。 */
    {RIGHT, RIGHT, 1680, 1740},         /* 两区右移距离不同。 */
    {BACK, BACK, 850, 850},             /* 加工区前段。 */
    {LEFT, LEFT, 850, 850},             /* 进入加工区前的横移。 */
    {TURN_RIGHT, TURN_RIGHT, 90, 90},   /* 加工区前右转；随后插入视觉。 */
    {BACK, BACK, 890, 890},             /* 加工完成后继续路线。 */
    {LEFT, LEFT, 850, 850},             /* 仓储区前段。 */
    {TURN_RIGHT, TURN_RIGHT, 90, 90},   /* 仓储区前右转；随后插入视觉。 */
    {TURN_LEFT, TURN_LEFT, 180, 180},   /* 仓储完成后大角度回转。 */
    {RIGHT, RIGHT, 1740, 1740},         /* 返回侧横移。 */
    {BACK, BACK, 850, 850},             /* 返回路线。 */
    {LEFT, LEFT, 850, 850},             /* 返回路线。 */
    {TURN_RIGHT, TURN_RIGHT, 90, 90},   /* 连续转角第一段。 */
    {TURN_LEFT, TURN_LEFT, 90, 90},     /* 连续转角第二段。 */
    {FORWARD, FORWARD, 1950, 1950},     /* 长直线回起点附近。 */
    {LEFT, RIGHT, 1040, 1040}           /* 第一圈结束动作，两区方向不同。 */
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
    BOOT_SERVO_SETTLE_MS = 500,
    START_GIMBAL_SETTLE_MS = 500,
    START_GIMBAL_DEG = 180,
    START_STAGE_DEG = 0,
    BOOT_STAGE_DEG = 0,
    BOOT_GRIPPER_DEG = 110,
    STEPPER_TIMEOUT_MS = 60000,
    SLOT_MOVE_TIMEOUT_MS = 15000,
    COLOR_STABLE_MS = 1000,
    VISION_TIMEOUT_MS = 60000,
    ALIGNMENT_FALLBACK_MS = 5000,
    SERVICE_TIMEOUT_MS = 300000,
    SLOT_PITCH_MM = 150,
    CENTER_TOL_MM = 5,
    CENTER_MAX_MM = 220,
    RAW_APPROACH_STEP_MM = 20,
    RAW_APPROACH_MAX_MOVES = 6,
    RAW_COLOR_STABLE_MS = 1000,
    RAW_COLOR_STABLE_TOL_D10 = 30,
    COARSE_MAX_SCANS = 6,
    COARSE_REACQUIRE_MS = 350,
    COARSE_REVERSAL_LIMIT = 2,
    COARSE_REVERSAL_WINDOW_MS = 6000,
    COARSE_RECOVERY_LIMIT = 3,
    RAW_DOWN_MM = 50,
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
    /* 上电初始化、待命和 PE2 启动序列。 */
    PHASE_BOOT_SERVO,
    PHASE_BOOT_SERVO_WAIT,
    PHASE_IDLE,
    PHASE_START_GIMBAL_WAIT,
    PHASE_START_ZONE,
    PHASE_START_ZONE_WAIT,
    PHASE_START_SAFETY,   /* 等待按键释放并确认车辆、IMU、丝杆均稳定。 */
    PHASE_ROUTE_MOVE,
    PHASE_ROUTE_NUDGE,
    PHASE_ROUTE_QR_LEFT,
    PHASE_ROUTE_QR_WAIT,
    PHASE_ROUTE_QR_RIGHT,
    PHASE_ROUTE_QR_RESET_LOW,
    PHASE_ROUTE_QR_RESET_WAIT,
    PHASE_ROUTE_ALIGN,    /* K230 寻找区域并完成二维对准。 */
    PHASE_SERVICE,        /* 当前区域的固定舵机、丝杆和夹爪流程。 */
    PHASE_SERVICE_VISION, /* 加工区或仓储区的颜色精对准。 */
    PHASE_FINAL_STEPPER,
    PHASE_FINAL_SERVO,
    PHASE_FINAL_HOLD,
    PHASE_DONE,
    PHASE_FAULT           /* 安全故障锁存，必须复位/重新上电。 */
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
static uint8_t raw_approach_color;
static uint8_t raw_approach_step;
static uint8_t raw_color_retries;
static uint8_t coarse_reversals;
static uint8_t coarse_recoveries;
static uint8_t qr_reset_count;

static int32_t planned_heading_deg;
static int32_t center_first_mm;
static int32_t center_second_mm;
static int32_t raw_color_anchor_dx10;
static int32_t raw_color_anchor_dy10;
static int32_t coarse_previous_forward_mm;
static int32_t coarse_previous_left_mm;
static int32_t target_distance_mm;
static int32_t nudge_target_mm;
static int32_t vision_anchor_dx10;
static int32_t vision_anchor_dy10;

static bool center_second_forward;
static bool center_second_pending;
static bool vision_anchor_valid;
static bool start_requested;
static bool button_down = true;
static bool button_raw_down = true;
static bool camera_light_on;
static bool final_stepper_started;
static bool reference_fallback;
static uint32_t raw_color_stable_at;
static uint32_t coarse_last_reversal_at;
static const char *fault_reason = "NONE";
static task_code_t task;

static bool elapsed(uint32_t now, uint32_t since, uint32_t ms)
{
    /* STM32 的 millis 会溢出；无符号减法让跨过 0xFFFFFFFF 时仍然得到正确间隔。 */
    return now - since >= ms;
}

static bool stationary_ready(bool stationary)
{
    /* 启动正式路线前的总安全条件。不只是“轮子没输出”，还要求：
     * IMU 正常、速度控制开启、丝杆空闲、车已静稳、角速度足够小。
     * PE2 启动流程保持当前丝杆高度，不再先移动到固定相机高度。 */
    return stationary && !motion_busy() && imu_ok() &&
           speed_ctrl_is_enabled() && stepper_ready() &&
           imu_data()->quiet_ms >= 260U &&
           abs(imu_rate_d10()) <= 10;
}

static bool phaseless_active(void)
{
    /* IDLE、DONE、FAULT 都不算“正在跑”；其余阶段都视为任务占用。
     * 这样主循环很容易判断是否可以接受新的 PE2 启动。 */
    return phase != PHASE_IDLE && phase != PHASE_DONE && phase != PHASE_FAULT;
}

static void set_phase(mission_phase_t next, uint32_t now)
{
    /* 每次换阶段都同时记下进入时间，后面的超时判断全部基于 phase_at。 */
    phase = next;
    phase_at = now;
}

void mission_abort(const char *reason, uint32_t now)
{
    /* 任一环节出错都走这里：停车、停丝杆、停 K230、关补光并锁存故障。
     * FAULT 不会自动恢复，避免车辆在原因没排除时再次动作。 */
    if (phase == PHASE_FAULT) return;
    motion_stop();
    stepper_stop();
    k230_request("STOP");
    competition_cancel();
    camera_light_on = false;
    start_requested = false;
    fault_reason = reason ? reason : "ABORT";
    set_phase(PHASE_FAULT, now);
    log_printf("[MISSION] FAULT %s\r\n", fault_reason);
    /* 车辆已停、相位已锁存，这里写 Flash 不会打断控制周期。 */
    faultlog_write(now, (uint32_t)PHASE_FAULT, fault_reason);
}

static void command_servo(uint8_t index, int16_t angle, uint32_t now)
{
    /* 发一个整数角度，并记住这条舵机命令从什么时候开始计时。 */
    servo_set_angle(index, angle);
    phase_at = now;
}

static void command_servo10(uint8_t index, int16_t angle10, uint32_t now)
{
    /* angle10 是十分之一度；例如 1250 表示 125.0°。 */
    servo_set_angle10(index, angle10);
    phase_at = now;
}

static bool service_servo_setup(uint32_t now, int16_t stage_angle)
{
    /* 服务动作前的统一姿态：先把载物台转到指定格位，再打开夹爪 110°，
     * 最后把云台转到 180°。每步隔 800 ms，避免三只舵机同时突然动作。 */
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
    /* 把毫米换成 X42S 的脉冲数。正数向下、负数向上。 */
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
    /* 等丝杆动作结束。若超时或驱动报错，就用调用者传入的故障名停车。 */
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
    /* 加工/仓储转盘三格间距固定 150 mm；1 在前、2 在基准、3 在后。 */
    /* Slot 1 is in front, 2 at the reference and 3 behind. */
    return ((int32_t)from - (int32_t)to) * SLOT_PITCH_MM;
}

static route_action_t leg_action(uint8_t leg)
{
    return start_zone == 1U ? route[leg].zone1 : route[leg].zone2;
}

static int32_t leg_amount(uint8_t leg)
{
    /* route 每一行同时有两个距离：根据 K230 识别出的 1/2 号启停区选一个。 */
    return start_zone == 1U ? route[leg].amount1 : route[leg].amount2;
}

static bool is_turn(route_action_t action)
{
    return action == TURN_LEFT || action == TURN_RIGHT;
}

static void begin_route_leg(uint32_t now, uint8_t leg)
{
    /* 开始一段路线。直线可能同时有 X/Y 分量；转弯则只改变规划航向。
     * 具体行驶和刹停由 motion 模块闭环完成，这里只负责下一段是哪一段。 */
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
    /* 直线段看制动记录距离；转弯看最终角度误差。过大误差不会假装成功。 */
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
    /* 进入区域视觉：清理上一区域留下的视觉状态，打开补光，向 K230 发 YOLO。
     * 这里的“参考点”是场地上的圆靶，不是原料本身的色块。 */
    area = next_area;
    vision_kind = VISION_REFERENCE;
    vision_step = 1;
    vision_moves = 0;
    raw_approach_color = 0;
    raw_approach_step = 0;
    raw_color_retries = 0;
    raw_color_anchor_dx10 = 0;
    raw_color_anchor_dy10 = 0;
    raw_color_stable_at = 0;
    coarse_reversals = 0;
    coarse_recoveries = 0;
    coarse_previous_forward_mm = 0;
    coarse_previous_left_mm = 0;
    coarse_last_reversal_at = 0;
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
    /* 加工/仓储阶段需要找具体颜色。先记录目标颜色和返回步骤，再让 K230 做 TRA。 */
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

#if !RAW_PICK_TRAINING
static bool task_code_ready(void)
{
    /* 扫码任务码必须能解析成两批、每批三种颜色，而且槽位都在 1..3。 */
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
#endif

static void request_reference_again(uint32_t now)
{
    /* 一次 YOLO 只代表当前画面的一帧；需要新一轮画面时重新发 YOLO。 */
    if (!k230_request("YOLO")) {
        mission_abort("REFERENCE_BUSY", now);
        return;
    }
    vision_request_at = now;
}

static void start_raw_approach(uint32_t now, int32_t forward, int32_t left)
{
    /* 颜色块还未形成完整圆时，仅沿较大误差轴移动；单步最多 20 mm，
     * 并限制总次数，避免噪声造成来回振荡。 */
    if (abs(forward) > CENTER_MAX_MM || abs(left) > CENTER_MAX_MM) {
        mission_abort("RAW_APPROACH_RANGE", now);
        return;
    }
    const bool forward_axis = abs(forward) >= abs(left);
    const int32_t error = forward_axis ? forward : left;
    if (error == 0) {
        raw_color_stable_at = now;
        request_reference_again(now);
        return;
    }
    if (vision_moves >= RAW_APPROACH_MAX_MOVES) {
        mission_abort("RAW_APPROACH_LIMIT", now);
        return;
    }
    const int32_t magnitude = abs(error) > RAW_APPROACH_STEP_MM ?
                              RAW_APPROACH_STEP_MM : abs(error);
    const int32_t distance = error > 0 ? magnitude : -magnitude;
    ++vision_moves;
    log_printf("[MISSION] raw color=%u stable, forward=%ld left=%ld move=%ld\r\n",
               (unsigned)raw_approach_color, (long)forward, (long)left,
               (long)distance);
    center_second_pending = false;
    motion_center_move(forward_axis ? distance : 0,
                       forward_axis ? 0 : distance,
                       planned_heading_deg);
    target_distance_mm = distance;
    raw_approach_step = 2;
    vision_step = 2;
}

static void restart_reference_measurement(uint32_t now, const char *why)
{
    /* 粗对准来回反向太多次时，先停车、清计数，再重新拍一张图。
     * 这是防止相机抖动或反光让车持续左右摆。 */
    motion_stop();
    if (++coarse_recoveries > COARSE_RECOVERY_LIMIT) {
        mission_abort("REFERENCE_COARSE_UNSTABLE", now);
        return;
    }
    coarse_reversals = 0;
    coarse_previous_forward_mm = 0;
    coarse_previous_left_mm = 0;
    vision_moves = 0;
    phase_at = now;
    vision_step = 5;
    log_printf("[MISSION] coarse reacquire %s attempt=%u/%u\r\n",
               why, (unsigned)coarse_recoveries, (unsigned)COARSE_RECOVERY_LIMIT);
}

static bool recorded_move_ok(int32_t target_mm, int32_t tolerance_mm)
{
    /* 检查运动模块记录的实际制动距离是否还在容差内。 */
    bool recorded = false;
    int32_t distance = 0;
    motion_get_brake_record(NULL, &distance, &recorded);
    return recorded && abs(abs(distance) - abs(target_mm)) <= tolerance_mm;
}

static void finish_reference_alignment(uint32_t now)
{
    /* 圆心对准结束：云台回到朝下位置，并按区域切换到原料、加工或仓储服务。 */
    servo_set_angle(SERVO_GIMBAL, START_GIMBAL_DEG);
    phase_at = now;
    service_setup_step = 4;
    camera_light_on = false;
    log_printf("[MISSION] aligned area=%u\r\n", (unsigned)area);
    if (area == AREA_RAW_1) {
#if !RAW_PICK_TRAINING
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
#endif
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
    /* 区域视觉的总调度。步骤含义：
     *   1 锁定颜色/等 K230 新结果
     *   2 完成粗移动后回来取图
     *   3/4 完成精移动并确认
     *   5 等待片刻后重新取图
     * 处理原则是“每次只走一个方向”，不要同时纠正 X/Y，避免短距离互相干扰。 */
    if (stationary != true || abs(imu_rate_d10()) > 10) return;

#if RAW_PICK_TRAINING
    /* Keep waiting while the operator places the first object in view. Once a
     * target has been accepted, retain the normal alignment timeout. */
    if (raw_approach_step != 0U &&
        elapsed(now, vision_started, VISION_TIMEOUT_MS)) {
        mission_abort("REFERENCE_TIMEOUT", now);
        return;
    }
#else
    if (elapsed(now, vision_started, VISION_TIMEOUT_MS)) {
        mission_abort("REFERENCE_TIMEOUT", now);
        return;
    }
#endif

    if (vision_step == 5U) {
        if (!elapsed(now, phase_at, COARSE_REACQUIRE_MS)) return;
        request_reference_again(now);
        vision_step = 1;
        return;
    }
    if (vision_step == 2U) {
        if (motion_busy()) return;
        if (!recorded_move_ok(target_distance_mm, CENTER_TOL_MM)) {
            mission_abort("REFERENCE_COARSE_MOVE", now);
            return;
        }
        if (center_second_pending) {
            center_second_pending = false;
            motion_center_move(center_second_forward ? center_second_mm : 0,
                               center_second_forward ? 0 : center_second_mm,
                               planned_heading_deg);
            target_distance_mm = center_second_mm;
            vision_step = 6;
            return;
        }
        request_reference_again(now);
        vision_step = 1;
        return;
    }
    if (vision_step == 6U) {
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
    const bool raw_reference = (area == AREA_RAW_1 || area == AREA_RAW_2) &&
                               vision_kind == VISION_REFERENCE;
    if (raw_reference) {
        if (sample.color < 1U || sample.color > 3U) {
            request_reference_again(now);
            return;
        }
    }

    const int32_t offset_sign = raw_reference ? 1 : 0;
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

    if (raw_reference) {
        if (raw_approach_step == 0U) {
            raw_approach_color = sample.color;
            raw_color_anchor_dx10 = sample.dx10;
            raw_color_anchor_dy10 = sample.dy10;
            raw_color_stable_at = now;
            raw_approach_step = 1;
            log_printf("[MISSION] raw color lock=%u, stability started\r\n",
                       (unsigned)raw_approach_color);
            request_reference_again(now);
            return;
        }
        if (raw_approach_step == 1U) {
            if (sample.color != raw_approach_color) {
                request_reference_again(now);
                return;
            }
            if (abs(sample.dx10 - raw_color_anchor_dx10) > RAW_COLOR_STABLE_TOL_D10 ||
                abs(sample.dy10 - raw_color_anchor_dy10) > RAW_COLOR_STABLE_TOL_D10) {
                raw_color_anchor_dx10 = sample.dx10;
                raw_color_anchor_dy10 = sample.dy10;
                raw_color_stable_at = now;
                request_reference_again(now);
                return;
            }
            if (!elapsed(now, raw_color_stable_at, RAW_COLOR_STABLE_MS)) {
                request_reference_again(now);
                return;
            }
            if (!sample.coarse) {
                raw_approach_step = 4;
                log_printf("[MISSION] raw initial circle complete color=%u, skip approach\r\n",
                           (unsigned)raw_approach_color);
            } else {
                start_raw_approach(now, forward, left);
                return;
            }
        }
        if (raw_approach_step == 2U) {
            raw_approach_color = sample.color;
            raw_color_anchor_dx10 = sample.dx10;
            raw_color_anchor_dy10 = sample.dy10;
            raw_color_stable_at = now;
            raw_approach_step = 3;
            log_printf("[MISSION] raw reacquire color=%u, stability started\r\n",
                       (unsigned)raw_approach_color);
            request_reference_again(now);
            return;
        }
        if (raw_approach_step == 3U) {
            if (sample.color != raw_approach_color) {
                raw_approach_color = sample.color;
                raw_color_anchor_dx10 = sample.dx10;
                raw_color_anchor_dy10 = sample.dy10;
                raw_color_stable_at = now;
                log_printf("[MISSION] raw new color=%u, stability restarted\r\n",
                           (unsigned)raw_approach_color);
                request_reference_again(now);
                return;
            }
            if (abs(sample.dx10 - raw_color_anchor_dx10) > RAW_COLOR_STABLE_TOL_D10 ||
                abs(sample.dy10 - raw_color_anchor_dy10) > RAW_COLOR_STABLE_TOL_D10) {
                raw_color_anchor_dx10 = sample.dx10;
                raw_color_anchor_dy10 = sample.dy10;
                raw_color_stable_at = now;
                request_reference_again(now);
                return;
            }
            if (!elapsed(now, raw_color_stable_at, RAW_COLOR_STABLE_MS)) {
                request_reference_again(now);
                return;
            }
            if (sample.coarse) {
                start_raw_approach(now, forward, left);
                return;
            }
            raw_approach_step = 4;
            log_printf("[MISSION] raw circle complete color=%u\r\n",
                       (unsigned)raw_approach_color);
        }
    }

    if (sample.coarse) {
        if (abs(forward) > CENTER_MAX_MM || abs(left) > CENTER_MAX_MM) {
            mission_abort("REFERENCE_COARSE_RANGE", now);
            return;
        }
        const bool forward_axis = abs(forward) >= abs(left);
        center_first_mm = forward_axis ? forward : left;
        center_second_mm = forward_axis ? left : forward;
        if (center_first_mm == 0) {
            restart_reference_measurement(now, "ZERO_OFFSET");
            return;
        }

        const int64_t dot = (int64_t)forward * coarse_previous_forward_mm +
                            (int64_t)left * coarse_previous_left_mm;
        if (vision_moves && dot < 0) {
            const bool recent = coarse_last_reversal_at != 0U &&
                !elapsed(now, coarse_last_reversal_at, COARSE_REVERSAL_WINDOW_MS);
            coarse_reversals = recent ? (uint8_t)(coarse_reversals + 1U) : 1U;
            coarse_last_reversal_at = now;
            log_printf("[MISSION] coarse reversal count=%u forward=%ld left=%ld\r\n",
                       (unsigned)coarse_reversals, (long)forward, (long)left);
            if (coarse_reversals >= COARSE_REVERSAL_LIMIT) {
                restart_reference_measurement(now, "REVERSAL");
                return;
            }
        } else {
            coarse_reversals = 0;
        }

        coarse_previous_forward_mm = forward;
        coarse_previous_left_mm = left;
        if (++vision_moves > COARSE_MAX_SCANS) {
            restart_reference_measurement(now, "SCAN_LIMIT");
            return;
        }

        log_printf("[MISSION] coarse lock forward=%ld left=%ld scan=%u\r\n",
                   (long)forward, (long)left, (unsigned)vision_moves);
        center_second_forward = !forward_axis;
        center_second_pending = center_second_mm != 0;
        motion_center_move(forward_axis ? center_first_mm : 0,
                           forward_axis ? 0 : center_first_mm,
                           planned_heading_deg);
        target_distance_mm = center_first_mm;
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
    /* 加工/仓储区找指定颜色：先取稳定结果，再沿误差较大的轴移动，
     * 最多做有限次修正；车辆停稳后若仍未进入容差范围就报错。 */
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

#if !RAW_PICK_TRAINING
static void raw_service_poll(uint32_t now, bool stationary)
{
    /* 完整比赛模式的原料区流程。每抓一个材料都按 service_item 前进：
     *   0 准备姿态 -> 1 下降前等待 -> 2 丝杆下降 50 mm
     *   3 用 K230 找任务颜色并判断能否夹 -> 4 夹爪关闭
     *   5-10 抬升、换向、把材料放到车内，载物台转下一格
     *  11 三个材料完成，回到路线。 */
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
        camera_light_on = true;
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
        if (sample.color == expected_color && sample.grab_ready) {
            camera_light_on = false;
            command_servo10(SERVO_GRIPPER, 1250, now);
            service_step = 4;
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
        camera_light_on = false;
        command_servo10(SERVO_GRIPPER, 1250, now);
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
#endif

#if RAW_PICK_TRAINING
static void raw_training_service_poll(uint32_t now, bool stationary)
{
    /* 单次原料训练只做一遍：
     *   准备载物台/夹爪/云台 -> 下降 50 mm -> TRA1 确认红色
     *   -> 夹爪 110° 关到 12.5° -> 等稳定 -> DONE。 */
    (void)stationary;
    k230_sample_t sample;

    switch (service_step) {
    case 0:
        expected_color = 1;
        if (!service_servo_setup(now, 0)) return;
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
        camera_light_on = true;
        if (!k230_request("TRA1")) {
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
        if (k230_state() == K_FAULT) {
            if (++raw_color_retries > 3U) {
                mission_abort("RAW_COLOR_LINK", now);
                return;
            }
            if (!k230_request("STOP")) {
                mission_abort("RAW_COLOR_BUSY", now);
                return;
            }
            phase_at = now;
            service_step = 5;
            return;
        }
        if (k230_state() == K_WAIT_TRA) return;
        if (!k230_latest(&sample)) {
            if (elapsed(now, vision_request_at, 500U)) {
                (void)k230_request("TRA1");
                vision_request_at = now;
            }
            return;
        }
        if (sample.color == 1U && sample.grab_ready) {
            camera_light_on = false;
            command_servo10(SERVO_GRIPPER, 125, now);
            service_step = 4;
            return;
        }
        if (sample.color != 1U || sample.moving) {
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
        camera_light_on = false;
        command_servo10(SERVO_GRIPPER, 125, now);
        service_step = 4;
        return;
    case 5:
        if (k230_state() == K_FAULT) {
            mission_abort("RAW_COLOR_LINK", now);
            return;
        }
        if (k230_state() != K_IDLE) {
            if (elapsed(now, phase_at, 5000U)) {
                mission_abort("RAW_COLOR_RESET", now);
            }
            return;
        }
        vision_anchor_valid = false;
        vision_request_at = now;
        camera_light_on = true;
        if (!k230_request("TRA1")) {
            mission_abort("RAW_COLOR_BUSY", now);
            return;
        }
        service_step = 3;
        return;
    case 4:
        if (!elapsed(now, phase_at, SERVO_SETTLE_MS)) return;
        (void)k230_request("STOP");
        start_requested = false;
        log_printf("[MISSION] raw training red grab complete\r\n");
        set_phase(PHASE_DONE, now);
        return;
    default:
        mission_abort("RAW_TRAINING_STATE", now);
    }
}
#endif

static void process_place_poll(uint32_t now, bool stationary)
{
    /* 加工区前半段：先把车上的材料放到指定加工槽。
     * 车辆先横移到目标槽，再下降 10 mm 夹住材料，抬升并转到放置方向，
     * 最后下降到槽位、松开夹爪。 */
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
        command_servo10(SERVO_GRIPPER, 1250, now);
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
    /* 加工完成后从加工槽取料，放回车载转盘。
     * 这里会先用 TRA 对准指定颜色，再下降夹取并回到车载姿态。 */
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
        command_servo10(SERVO_GRIPPER, 1250, now);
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
    /* 加工区包含“放进去”和“再拿出来”两段，用 process_stage 区分。 */
    if (process_stage == PROCESS_PLACE) process_place_poll(now, stationary);
    else process_pick_poll(now, stationary);
}

static void store_service_poll(uint32_t now, bool stationary)
{
    /* 仓储区分两种批次：第一批按固定高度放下，第二批要考虑已有材料的
     * 堆叠高度，下降距离会少 STACK_CLEARANCE_MM。 */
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
        command_servo10(SERVO_GRIPPER, 1250, now);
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
    /* 当前服务区只需要执行一种类型；每次只调用对应子状态机，避免并发控制。 */
    if (elapsed(now, service_started, SERVICE_TIMEOUT_MS)) {
        mission_abort("SERVICE_TIMEOUT", now);
        return;
    }
#if RAW_PICK_TRAINING
    if (service_kind == SERVICE_RAW) raw_training_service_poll(now, stationary);
#else
    if (service_kind == SERVICE_RAW) raw_service_poll(now, stationary);
#endif
    else if (service_kind == SERVICE_PROCESS) process_service_poll(now, stationary);
    else if (service_kind == SERVICE_STORE) store_service_poll(now, stationary);
    else mission_abort("SERVICE_KIND", now);
}

static void finish_service(mission_area_t finished, uint32_t now)
{
    /* 服务完成后关闭补光。完整模式从 resume_leg 继续路线；训练模式直接结束。 */
    log_printf("[MISSION] service complete area=%u\r\n", (unsigned)finished);
    camera_light_on = false;
    service_kind = SERVICE_NONE;
    area = AREA_NONE;
#if RAW_PICK_TRAINING
    if (finished == AREA_RAW_1 || finished == AREA_RAW_2) {
        motion_stop();
        (void)k230_request("STOP");
        start_requested = false;
        log_printf("[MISSION] raw pick training complete\r\n");
        set_phase(PHASE_DONE, now);
        return;
    }
#endif
    if (resume_leg < ROUTE_COUNT) begin_route_leg(now, resume_leg);
    else set_phase(PHASE_FINAL_STEPPER, now);
}

static void begin_final_pose(uint32_t now)
{
    /* 第二圈结束后的收尾入口：先回缩丝杆，再统一收舵机和停车。 */
    final_stepper_started = false;
    set_phase(PHASE_FINAL_STEPPER, now);
}

static void start_qr_scan(uint32_t now)
{
    /* 正式比赛只允许一个扫码窗口。开始前 competition_scan() 会清掉旧 UART
     * 数据，ADL615H 的下一行合法任务码才算本次扫码结果。 */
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
    /* 普通路线每完成一段都会进入这里。先判断有没有特殊地点需要插入
     * 扫码、区域视觉或服务动作；没有特殊动作就继续下一段。 */
    /* 特殊路点会暂停连续路线并插入服务动作：
     * leg 4=原料区，leg 9=加工区，leg 12=仓储区。服务完成后从 resume_leg
     * 继续。第一圈 leg 20 回到起点开始第二圈，第二圈 leg 20 进入回收姿态。 */
    if (route_cycle == 0U && start_zone == 1U && route_leg == 1U) {
#if QR_SCAN_ENABLED
        motion_route_move_at(0, QR_SHIFT_MM, planned_heading_deg);
        set_phase(PHASE_ROUTE_QR_LEFT, now);
        leg_started = now;
        return;
#else
        log_printf("[MISSION] QR bypass, task=%s, join route leg=3\r\n",
                   QR_FIXED_TASK_CODE);
        begin_route_leg(now, 2U);
        return;
#endif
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
    /* 行驶阶段只在 motion 已经停车、车身确实静止后检查是否到点。
     * 直线同时监控航向，角度偏太多立即报故障，避免越走越远。 */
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
    /* 扫码横移是 ±100 mm，允许 15 mm 的停位误差。 */
    if (motion_busy()) return false;
    bool recorded = false;
    int32_t distance = 0;
    motion_get_brake_record(NULL, &distance, &recorded);
    return recorded && abs(abs(distance) - QR_SHIFT_MM) <= QR_SHIFT_TOL_MM;
}

static bool auxiliary_move_complete(void)
{
    /* 区域附近的 50 mm 辅助移动使用同一套距离容差检查。 */
    if (motion_busy()) return false;
    bool recorded = false;
    int32_t distance = 0;
    motion_get_brake_record(NULL, &distance, &recorded);
    return recorded && abs(abs(distance) - abs(nudge_target_mm)) <= QR_SHIFT_TOL_MM;
}

static void poll_qr_shift(uint32_t now, bool stationary, bool left)
{
    /* 左移到扫码位后只负责开窗口；右移回路线后直接开始第 3 段。 */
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
    /* 扫码窗口还在等待就继续等；已经拿到合法码就写入任务并右移 100 mm。
     * 若窗口超时，最多重试 5 次，并且暂时复位 ESP32 清除异常状态。 */
    /* ADL615H 在扫码窗口内把完整任务码送入 competition_receive。
     * 收到任务后右移 100 mm 回路线；超时则复位扫码通道并重试。 */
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

static void restart_initial_pose(uint32_t now)
{
    /* 启动识别失败或安全条件未通过时，回到“云台朝下、灯亮”的等待状态，
     * 不直接放行路线。 */
    log_printf("[MISSION] restarting initial pose\r\n");
    servo_set_angle(SERVO_GIMBAL, START_GIMBAL_DEG);
    camera_light_on = true;
    set_phase(PHASE_START_GIMBAL_WAIT, now);
}

static void start_button_cycle(uint32_t now)
{
    /* 第一次按下 PE2：记录启动请求，云台立即到 180°、载物台到 0°并点亮补光。 */
    /* PE2 启动入口：清掉旧任务状态，云台立即到 180°，同时把载物台重发到 0°，
     * 避免舵机电源晚于上电初始化接通时载物台仍停在旧位置。丝杆保持当前
     * 高度，云台稳定后直接由 K230 识别启停区。 */
    start_requested = true;
    button_released_at = 0;
    qr_reset_count = 0;
    competition_cancel();
    servo_set_angle(SERVO_GIMBAL, START_GIMBAL_DEG);
    servo_set_angle(SERVO_STAGE, START_STAGE_DEG);
    camera_light_on = true;
    set_phase(PHASE_START_GIMBAL_WAIT, now);
    log_printf("[MISSION] start pressed, gimbal=180 stage=0\r\n");
}

static void poll_boot(uint32_t now)
{
    /* 上电舵机只做两个动作：先夹爪 110°，再载物台 0°。
     * 两个动作之间隔 500 ms；云台和丝杆故意留到 PE2 后再动。 */
    switch (phase) {
    case PHASE_BOOT_SERVO:
        boot_servo_step = 1;
        servo_set_angle(SERVO_GRIPPER, BOOT_GRIPPER_DEG);
        set_phase(PHASE_BOOT_SERVO_WAIT, now);
        return;
    case PHASE_BOOT_SERVO_WAIT:
        if (!elapsed(now, phase_at, BOOT_SERVO_SETTLE_MS)) return;
        if (boot_servo_step == 1U) {
            servo_set_angle(SERVO_STAGE, BOOT_STAGE_DEG);
            boot_servo_step = 2;
            phase_at = now;
        } else {
            log_printf("[MISSION] power-on support pose complete, gimbal waits for PE2\r\n");
            set_phase(PHASE_IDLE, now);
        }
        return;
    default:
        return;
    }
}

static void poll_start(uint32_t now, bool stationary)
{
    /* PE2 启动状态机，顺序固定：
     *   云台稳定 -> K230 找启停区
     *   -> 等待按钮松开 1 秒 -> 安全检查 -> 开始路线。
     * 启动过程不再移动丝杆，保持操作人员预先调整并记忆的当前高度。
     * 启动区 1/2 的区别只影响路线表中的方向和距离。 */
    switch (phase) {
    case PHASE_START_GIMBAL_WAIT:
        if (!elapsed(now, phase_at, START_GIMBAL_SETTLE_MS)) return;
        if (!stationary || abs(imu_rate_d10()) > 10) return;
#if RAW_PICK_TRAINING
        start_reference_alignment(AREA_RAW_1, now);
#else
        set_phase(PHASE_START_ZONE, now);
#endif
        return;
    case PHASE_START_ZONE:
        if (k230_state() != K_IDLE && k230_state() != K_FAULT) {
            if (elapsed(now, phase_at, K230_READY_MS)) {
                restart_initial_pose(now);
            }
            return;
        }
        if (!k230_ready()) {
            if (elapsed(now, phase_at, 5000U) &&
                k230_state() != K_WAIT_STOP) {
                k230_request("STOP");
            }
            if (elapsed(now, phase_at, K230_READY_MS)) {
                restart_initial_pose(now);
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
            camera_light_on = false;
            k230_zone_end();
            restart_initial_pose(now);
            return;
        }
        if (k230_zone_sequence() == zone_sequence_at) return;
        {
            const unsigned zone = k230_zone();
            camera_light_on = false;
            k230_zone_end();
            if (zone != 1U && zone != 2U) {
                restart_initial_pose(now);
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
#if QR_SCAN_ENABLED
            task.batch[0][0] = (load_t){0};
#endif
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
            restart_initial_pose(now);
        }
        return;
    default:
        return;
    }
}

static void poll_final(uint32_t now)
{
    /* 收尾：丝杆找相机高度，云台/载物台/夹爪依次回安全姿态，
     * 最后关灯并停车。 */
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
            log_printf("[MISSION] final servo pose complete, hold PWM\r\n");
            set_phase(PHASE_FINAL_HOLD, now);
        }
        return;
    case PHASE_FINAL_HOLD:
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
    /* 上电只初始化夹爪与载物台，云台和丝杆保持不动等待 PE2。 */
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
    planned_heading_deg = 0;
    target_distance_mm = 0;
    nudge_target_mm = 0;
    vision_anchor_valid = false;
    center_second_pending = false;
    start_requested = false;
    camera_light_on = false;
    final_stepper_started = false;
    fault_reason = "NONE";
    task = (task_code_t){0};
#if !QR_SCAN_ENABLED
    if (!task_parse(QR_FIXED_TASK_CODE, TASK_LENGTH, &task)) {
        fault_reason = "QR_FIXED_TASK_INVALID";
        phase = PHASE_FAULT;
        return;
    }
    log_printf("[MISSION] QR scan disabled, fixed task=%s\r\n",
               QR_FIXED_TASK_CODE);
#endif
    esp_reset_init();
    log_printf("[MISSION] power-on servo pose pending\r\n");
}

void mission_poll(uint32_t now, bool stationary)
{
    /* 非阻塞总状态机：每个控制周期只推进一步，不在这里等待硬件完成。 */
    switch (phase) {
    case PHASE_BOOT_SERVO:
    case PHASE_BOOT_SERVO_WAIT:
        poll_boot(now);
        return;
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
    case PHASE_FINAL_HOLD:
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
    /* PE2 是低电平按下。这里做 30 ms 消抖：
     *   IDLE + 新按下 -> 开始任务
     *   任务运行中再次按下 -> 立即停车并锁存安全故障
     *   上电时一直按着不会误启动，必须先松开再重新按。 */
    static uint32_t changed_at;
    if (pressed != button_raw_down) {
        button_raw_down = pressed;
        changed_at = now;
    }
    if (pressed == button_down || elapsed(now, changed_at, BUTTON_DEBOUNCE_MS) == false)
        return;
    button_down = pressed;

    if (phase == PHASE_BOOT_SERVO || phase == PHASE_BOOT_SERVO_WAIT) {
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
    /* 控制台 `mission` 命令打印的摘要。故障、区域、路线段和视觉步骤都能在这里看到。 */
    static const char *const names[] = {
        "BOOT_SERVO", "BOOT_SERVO_WAIT", "IDLE", "START_GIMBAL_WAIT",
        "START_ZONE", "START_ZONE_WAIT", "START_SAFETY", "ROUTE", "NUDGE",
        "QR_LEFT", "QR_WAIT", "QR_RIGHT", "QR_RESET_LOW", "QR_RESET_WAIT",
        "ALIGN", "SERVICE", "SERVICE_ALIGN", "FINAL_STEPPER", "FINAL_SERVO",
        "FINAL_HOLD", "DONE", "FAULT"
    };
    log_printf("#MISSION,%s,zone=%u,cycle=%u,leg=%u,area=%u,item=%u,step=%u,fallback=%u,fault=%s,now=%lu\r\n",
               names[phase], (unsigned)start_zone, (unsigned)(route_cycle + 1U),
               (unsigned)(route_leg + 1U), (unsigned)area,
               (unsigned)(service_item + 1U), (unsigned)service_step,
               (unsigned)reference_fallback, fault_reason, (unsigned long)now);
}
