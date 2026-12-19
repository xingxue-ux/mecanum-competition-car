#include <stddef.h>

#include "board_config.h"
#include "motion.h"
#include "imu.h"
#include "profile.h"
#include "chassis.h"
#include "speed_ctrl.h"
#include "log.h"
#include <math.h>
#include "encoder.h"

static uint32_t last_count[4];
static int64_t world_x_nm, world_y_nm;

/* 运动速度 */
typedef enum {
    MOTION_NONE = 0,
    MOTION_MOVE_X,
    MOTION_MOVE_Y,
    MOTION_TURN,
    MOTION_SETTLING,
} motion_kind_t;

static approach_t s_profile;
static float s_side_rpm;
#define TURN_RPM      35
#define TURN_CRAWL         3   /* 混控后每轮 6 RPM */
#define TURN_FINE_FAST_RPM 8
#define TURN_TOL_D10       3   /* 停稳容差 0.3° */
#define TURN_COARSE_MDEG 5000  /* 小角度直接进入微调 */
#define TURN_BRAKE_LEAD_MS 90U
#define TURN_LEAD_MIN_MDEG 1800
#define TURN_LEAD_MAX_MDEG 4500
#define TURN_FINE_FAST_MDEG 1200
#define TURN_SETTLE_MS   350U
#define TURN_TIMEOUT_MS 30000U

/* 运动速度与主动制动参数 */
#define MOVE_FINAL_RPM            8   /* 非路线逼近的速度下限 */
#define BRAKE_SETTLE_SPEED_MM_S   8
#define BRAKE_SETTLE_MS         300U
#define CENTER_MOVE_RPM          30


#define MOVE_STALL_MS  2500U
#define LEFT_TIMEOUT_MARGIN_MS 2000U
#define LEFT_SETTLE_RPM 2
/* Initial calibration: 25 mm at 96 RPM (~397 mm/s), plus half a 10 ms check. */
#define LEFT_BRAKE_LEAD_MS 68
#define LEFT_BRAKE_MAX_MM 27
#define CROSS_TOL_MM     2
#define CROSS_MAX_RPM   20
#define CROSS_CRAWL_RPM  6
#define HEAD_HOLD_K1K    200      /* 每 0.1 度误差 -> 0.2 RPM 修正 */
#define HEAD_HOLD_MAX     25      /* 修正量上限 RPM */
#define HEAD_HOLD_DEAD    5       /* 死区 0.5 度 */

/* 正向前进时每米向左补偿 10 mm，即横向速度的前进速度的 -1%。 */
#define FORWARD_LEFT_BIAS_MRPM_PER_RPM 10
/* 右移 1740 mm 后偏约 100 mm，扣除航向影响后的初始补偿约 45 mm。 */
#define RIGHT_FORWARD_MM_PER_M 26

/* 标定系数（x1000） */
static int32_t s_kx = 54;      /* 微米 / 车体 x 单位 */
static int32_t s_ky = 54;      /* 微米 / 车体 y 单位 */
static int32_t s_kw = 14;      /* 0.014 °/ 转向单位（实测标定） */

/* ---------------- 三角函数（sin 0..90 度表） ---------------- */
static const int16_t s_sin_tab[91] = {
       0,   17,   35,   52,   70,   87,  105,  122,  139,  156,
     174,  191,  208,  225,  242,  259,  276,  292,  309,  326,
     342,  358,  375,  391,  407,  423,  438,  454,  469,  485,
     500,  515,  530,  545,  559,  574,  588,  602,  616,  629,
     643,  656,  669,  682,  695,  707,  719,  731,  743,  755,
     766,  777,  788,  799,  809,  819,  829,  839,  848,  857,
     866,  875,  883,  891,  899,  906,  914,  921,  927,  934,
     940,  946,  951,  956,  961,  966,  970,  974,  978,  982,
     985,  988,  990,  993,  995,  996,  998,  999,  999, 1000,
    1000,
};

static int32_t sin_pos_0_1800(int32_t d10)
{
    if (d10 > 900) {
        d10 = 1800 - d10;
    }
    int32_t idx = d10 / 10;
    int32_t frac = d10 % 10;
    if (idx == 90) { return s_sin_tab[90]; }
    return s_sin_tab[idx] + ((s_sin_tab[idx + 1] - s_sin_tab[idx]) * frac) / 10;
}

/** sin(角度 x0.1°)，x1000 */
int32_t motion_sin_d10(int32_t d10)
{
    d10 %= 3600;
    if (d10 > 1800)  { d10 -= 3600; }
    if (d10 < -1800) { d10 += 3600; }
    if (d10 < 0) {
        return -sin_pos_0_1800(-d10);
    }
    return sin_pos_0_1800(d10);
}

/** cos(角度 x0.1°)，x1000 */
int32_t motion_cos_d10(int32_t d10)
{
    return motion_sin_d10(d10 + 900);
}

/* ---------------- 状态 ---------------- */
static motion_kind_t s_kind = MOTION_NONE;
static int32_t s_target;       /* 有符号的目标距离 mm */
static int32_t s_start_x_mm, s_start_y_mm;
static int32_t s_last_move_x, s_last_move_y;
static uint32_t s_still_ms;
/* The selected axis must survive the change to MOTION_SETTLING. */
static bool s_left_leg;
static uint32_t s_left_budget_ms;
static int64_t s_left_nm;
static bool s_route_leg, s_route_lateral;
static bool s_center_move;
static int64_t s_route_nm;
static int32_t s_turn_done_mdeg;
static uint32_t s_turn_settle_ms;
static uint32_t s_turn_elapsed_ms;
static uint32_t s_turn_fine_cycles;
static bool s_turn_fine;
static int32_t g_turn_target_mdeg;
static int32_t g_turn_actual_mdeg;
static int32_t g_turn_final_error_mdeg;
static bool g_turn_settled;
static const char *s_last_stop_reason = "无";
static uint32_t s_brake_settle_ms;
static int32_t g_motion_brake_distance_mm;
static int32_t g_motion_settled_distance_mm;
static bool g_motion_brake_recorded;

/* 世界坐标位姿 */

static int64_t s_heading_mdeg;
static int32_t s_pose_deg10;
static int32_t s_hdg_ref;         /* 平移的目标航向 0.1度 */
static int32_t s_vx_mm_s;         /* IMU 车体速度 mm/s*/
static int32_t s_vy_mm_s;
static int32_t s_remaining_mm;
static int32_t s_bias_mrpm; /* 保留不足 1 RPM 的前馈，按控制周期累积 */

int32_t g_motion_done   = 0;
bool g_motion_using_imu;
bool g_motion_turn_timeout;
bool g_motion_move_stalled;



/* 遥测：SWD/上位机可读 */
volatile int32_t g_pose_x_mm;
volatile int32_t g_pose_y_mm;
volatile int32_t g_pose_deg10;


static int32_t abs32(int32_t v) { return (v < 0) ? -v : v; }

/* ---------------- 接口 ---------------- */
void motion_init(void)
{
    s_kind = MOTION_NONE;
    motion_reset_pose();
}

void motion_get_body_speed(int32_t *vx_mm_s, int32_t *vy_mm_s)
{
    if (vx_mm_s != NULL) { *vx_mm_s = s_vx_mm_s; }
    if (vy_mm_s != NULL) { *vy_mm_s = s_vy_mm_s; }
}

void motion_resync_imu(void)
{
    s_heading_mdeg = (int64_t)imu_yaw_cd() * 10;
    s_pose_deg10 = (int32_t)(s_heading_mdeg / 100);
    g_pose_deg10 = s_pose_deg10;
}

void motion_reset_pose(void)
{
    imu_reset_pose();
    for (int i = 0; i < 4; ++i) last_count[i] = encoder_get_count(i);
    world_x_nm = world_y_nm = 0;
    motion_resync_imu();
    s_vx_mm_s=s_vy_mm_s=0;
    g_pose_x_mm = 0;
    g_pose_y_mm = 0;
    g_pose_deg10 = 0;

}

void motion_get_pose(int32_t *x_mm, int32_t *y_mm, int32_t *deg10)
{
    if (x_mm  != NULL) { *x_mm  = g_pose_x_mm; }
    if (y_mm  != NULL) { *y_mm  = g_pose_y_mm; }
    if (deg10 != NULL) { *deg10 = s_pose_deg10; }
}

void motion_set_cal(int32_t kx, int32_t ky, int32_t kw)
{
    if (kx > 0) { s_kx = kx; }
    if (ky > 0) { s_ky = ky; }
    if (kw > 0) { s_kw = kw; }
}

void motion_get_cal(int32_t *kx, int32_t *ky, int32_t *kw)
{
    if (kx != NULL) { *kx = s_kx; }
    if (ky != NULL) { *ky = s_ky; }
    if (kw != NULL) { *kw = s_kw; }
}

bool motion_busy(void) { return s_kind != MOTION_NONE; }
int32_t motion_remaining_mm(void) { return s_remaining_mm; }

void motion_get_brake_record(int32_t *brake_mm, int32_t *settled_mm, bool *recorded)
{
    if (brake_mm != NULL) { *brake_mm = g_motion_brake_distance_mm; }
    if (settled_mm != NULL) { *settled_mm = g_motion_settled_distance_mm; }
    if (recorded != NULL) { *recorded = g_motion_brake_recorded; }
}

void motion_get_turn_record(int32_t *error_mdeg, uint32_t *fine_cycles, bool *settled)
{
    if (error_mdeg != NULL) { *error_mdeg = g_turn_final_error_mdeg; }
    if (fine_cycles != NULL) { *fine_cycles = s_turn_fine_cycles; }
    if (settled != NULL) { *settled = g_turn_settled; }
}

void motion_get_turn_status(int32_t *target_mdeg, int32_t *actual_mdeg,
                            int32_t *error_mdeg, uint32_t *fine_cycles,
                            bool *settled)
{
    if (target_mdeg != NULL) { *target_mdeg = g_turn_target_mdeg; }
    if (actual_mdeg != NULL) { *actual_mdeg = g_turn_actual_mdeg; }
    motion_get_turn_record(error_mdeg, fine_cycles, settled);
}

const char *motion_get_last_stop_reason(void)
{
    return s_last_stop_reason;
}

static void stop_with_reason(const char *reason)
{
    if (s_kind == MOTION_TURN || s_center_move) {
        imu_set_translation_inhibit(false);
        speed_ctrl_set_start_boost(false);
    }
    if (s_kind != MOTION_NONE) {
        s_last_stop_reason = reason;
        log_printf("[停车] 原因=%s\r\n", reason);
    }
    s_kind = MOTION_NONE;
    s_bias_mrpm = 0;
    imu_set_motion_phase("IDLE");
    chassis_stop();
}

void motion_stop(void)
{
    stop_with_reason("外部停止/急停");
}

static int32_t bias_rpm(int32_t mrpm)
{
    s_bias_mrpm += mrpm;
    int32_t rpm = s_bias_mrpm / 1000;
    s_bias_mrpm -= rpm * 1000;
    return rpm;
}

int16_t motion_heading_hold(int32_t reference_d10)
{
    int32_t error = (reference_d10 - s_pose_deg10) % 3600;
    if (error > 1800) { error -= 3600; }
    if (error < -1800) { error += 3600; }
    if (abs32(error) <= HEAD_HOLD_DEAD) { return 0; }
    int32_t rpm = error * HEAD_HOLD_K1K / 1000;
    if (rpm > HEAD_HOLD_MAX) { rpm = HEAD_HOLD_MAX; }
    if (rpm < -HEAD_HOLD_MAX) { rpm = -HEAD_HOLD_MAX; }
    return (int16_t)rpm;
}

int16_t motion_cross_correction(int32_t offset_mm, int32_t velocity_mm_s)
{
    /* 正横偏 / 正横向速度均需要负向修正。 */
    if (abs32(offset_mm) <= CROSS_TOL_MM) { offset_mm = 0; }
    int32_t rpm = -offset_mm * 3 / 4 - velocity_mm_s / 5;
    if (offset_mm != 0 && abs32(velocity_mm_s) <= 4 && abs32(rpm) < CROSS_CRAWL_RPM) {
        rpm = offset_mm > 0 ? -CROSS_CRAWL_RPM : CROSS_CRAWL_RPM;
    }
    if (rpm > CROSS_MAX_RPM) { rpm = CROSS_MAX_RPM; }
    if (rpm < -CROSS_MAX_RPM) { rpm = -CROSS_MAX_RPM; }
    return (int16_t)rpm;
}

float motion_translation_scale(int32_t cos1000, int32_t sin1000)
{
    /* Only the motion profile uses these historical conversion constants. */
    float c = cos1000 * 0.001f, s = sin1000 * 0.001f;
    return (4.0f * ENCODER_CPR / 60000.0f) * (c*c*s_kx + s*s*s_ky);
}

float motion_turn_scale(void)
{
    /* Mixer sends two wheel RPM per chassis turning RPM; output in 0.1 deg/s. */
    return 8.0f * ENCODER_CPR * s_kw / 6000.0f;
}

void motion_move(int32_t mm_x, int32_t mm_y)
{
    if (mm_x == 0 && mm_y == 0) { return; }
    s_side_rpm = 0;
    s_bias_mrpm = 0;
    s_profile = (approach_t){0};
    s_kind = mm_x != 0 ? MOTION_MOVE_X : MOTION_MOVE_Y;
    s_target = mm_x != 0 ? mm_x : mm_y;
    s_hdg_ref = s_pose_deg10;
    s_route_leg = false;
    s_center_move = false;
    s_left_leg = s_kind == MOTION_MOVE_Y && s_target > 0;
    if (s_left_leg) {
        const float rpm = profile_config.move_rpm;
        const float ramp_s = rpm / profile_config.accel;
        const float cruise_s = s_target / (rpm * motion_translation_scale(0, 1000));
        s_left_budget_ms = LEFT_TIMEOUT_MARGIN_MS +
                           (uint32_t)ceilf(1000.0f * (ramp_s + cruise_s));
        s_left_nm = 0;
    }
    s_start_x_mm = g_pose_x_mm;
    s_start_y_mm = g_pose_y_mm;
    s_last_move_x = s_start_x_mm;
    s_last_move_y = s_start_y_mm;
    s_still_ms = 0;
    imu_set_motion_phase("LINE");
    s_brake_settle_ms = 0;
    g_motion_brake_distance_mm = 0;
    g_motion_settled_distance_mm = 0;
    g_motion_brake_recorded = false;
    g_motion_move_stalled = false;
    g_motion_done = 0;
}

static void begin_route_move(int32_t mm_x, int32_t mm_y, int32_t heading_d10)
{
    if (motion_busy() || (mm_x == 0) == (mm_y == 0)) return;
    motion_move(mm_x, mm_y);
    s_hdg_ref = heading_d10;
    s_route_leg = true;
    s_route_lateral = mm_y != 0;
    s_route_nm = 0;
}

void motion_route_move(int32_t mm_x, int32_t mm_y)
{
    begin_route_move(mm_x, mm_y, s_pose_deg10);
}

void motion_route_move_at(int32_t mm_x, int32_t mm_y, int32_t heading_deg)
{
    begin_route_move(mm_x, mm_y, heading_deg * 10);
}

void motion_center_move(int32_t mm_x, int32_t mm_y, int32_t heading_deg)
{
    if (motion_busy() || (mm_x == 0) == (mm_y == 0)) return;
    /* Center corrections use their normal correction speed. Seed the wheel PI
     * integral so that the short move does not spend seconds overcoming stiction. */
    speed_ctrl_set_start_boost(true);
    motion_route_move_at(mm_x, mm_y, heading_deg);
    s_center_move = true;
}

/* Signed projection along the actual direction of travel. */
static int64_t route_increment(int64_t dx, int64_t dy, int32_t mid)
{
    int32_t yaw = mid - s_hdg_ref;
    int32_t c = motion_cos_d10(yaw), s = motion_sin_d10(yaw);
    int64_t delta = s_route_lateral ? dx*s + dy*c : dx*c - dy*s;
    return s_target < 0 ? -delta : delta;
}

static void brake_at_distance_target(void)
{
    if (s_route_leg) g_motion_done = abs32(g_motion_done);
    g_motion_brake_distance_mm = g_motion_done;
    g_motion_settled_distance_mm = g_motion_done;
    s_brake_settle_ms = 0;
    s_kind = MOTION_SETTLING;
    chassis_stop();
    log_printf("[定距] 编码器到点，目标=%ld mm，制动里程=%ld mm\r\n",
               (long)s_target, (long)g_motion_brake_distance_mm);
}

static int64_t project_left_nm(int64_t dx_um, int64_t dy_um, int32_t mid_d10)
{
    const int32_t yaw = mid_d10 - s_hdg_ref;
    return dx_um * motion_sin_d10(yaw) + dy_um * motion_cos_d10(yaw);
}

void motion_check_left_brake(uint32_t elapsed_ms)
{
    if (s_kind != MOTION_MOVE_X && s_kind != MOTION_MOVE_Y) return;
    if ((!s_route_leg && !s_left_leg) || !elapsed_ms || !imu_ok()) return;

    int32_t d[4];
    for (uint8_t i = 0; i < 4; ++i) d[i] = encoder_pending_delta(i);
    const int64_t dx_um = (-d[0]+d[1]+d[2]-d[3]) * (int64_t)s_kx;
    const int64_t dy_um = ( d[0]+d[1]-d[2]-d[3]) * (int64_t)s_ky;
    const int32_t mid = (int32_t)((s_heading_mdeg + (int64_t)imu_yaw_cd()*10) / 200);
    const bool lateral = !s_route_leg || s_route_lateral;
    const int64_t pending = s_route_leg ? route_increment(dx_um, dy_um, mid)
                                        : project_left_nm(dx_um, dy_um, mid);
    const int64_t progress = (s_route_leg ? s_route_nm : s_left_nm) + pending;
    const int64_t target = (int64_t)abs32(s_target) * 1000000;
    /* Initial longitudinal estimate from 32-36 mm at about 390 mm/s. */
    const int lead_ms = lateral ? LEFT_BRAKE_LEAD_MS : 94;
    const int64_t cap = (lateral ? LEFT_BRAKE_MAX_MM : 40) * 1000000LL;
    int64_t lead = pending > 0 ? pending * lead_ms / elapsed_ms : 0;
    if (lead > cap) lead = cap;
    if (lead > target/4) lead = target/4;
    if (progress + lead < target) return;

    /* Only encoder_poll commits pending counts. */
    g_motion_done = (int32_t)(progress / 1000000);
    s_remaining_mm = abs32(s_target) - g_motion_done;
    brake_at_distance_target();
    log_printf("[%s] v=%ldmm/s lead=%ldmm dt=%lums\r\n",
               s_route_leg ? "R11" : "LEFT", (long)(pending / (1000 * elapsed_ms)),
               (long)(lead / 1000000), (unsigned long)elapsed_ms);
}

static void update_distance_settle(uint32_t elapsed_ms)
{
    bool still = abs32(s_vx_mm_s) + abs32(s_vy_mm_s) <= BRAKE_SETTLE_SPEED_MM_S;
    if (s_left_leg || s_route_leg) {
        /* Opposing wheel motions can cancel in the body velocity. */
        for (uint8_t i = 0; i < 4; ++i) {
            if (abs32(encoder_get_rpm(i)) > LEFT_SETTLE_RPM) still = false;
        }
    }
    if (still) {
        s_brake_settle_ms += elapsed_ms;
    } else {
        s_brake_settle_ms = 0;
    }
    if (s_brake_settle_ms < BRAKE_SETTLE_MS) { return; }

    g_motion_settled_distance_mm = g_motion_done;
    g_motion_brake_recorded = true;
    s_remaining_mm = (s_route_leg ? abs32(s_target) : s_target) - g_motion_done;
    log_printf("[定距] 停稳里程=%ld mm，惯性过冲=%ld mm\r\n",
               (long)g_motion_settled_distance_mm,
               (long)(g_motion_settled_distance_mm - g_motion_brake_distance_mm));
    stop_with_reason("定距停稳完成");
}

static void begin_turn(int32_t target_mdeg)
{
    imu_set_translation_inhibit(true);
    speed_ctrl_set_start_boost(true);
    s_side_rpm = 0;
    s_profile = (approach_t){0};
    s_kind = MOTION_TURN;
    s_turn_done_mdeg = 0;
    s_turn_settle_ms = 0;
    s_turn_elapsed_ms = 0;
    s_turn_fine = abs32(target_mdeg) <= TURN_COARSE_MDEG;
    imu_set_motion_phase(s_turn_fine ? "TURN_FINE" : "TURN_COARSE");
    s_turn_fine_cycles = s_turn_fine ? 1U : 0U;
    g_turn_final_error_mdeg = target_mdeg;
    g_turn_target_mdeg = target_mdeg;
    g_turn_actual_mdeg = 0;
    g_turn_settled = false;
    g_motion_done = 0;
    g_motion_turn_timeout = false;
}

void motion_turn(int32_t deg)
{
    begin_turn(deg * 1000);
}

void motion_route_turn_to(int32_t heading_deg)
{
    /* 与下一次 motion_update 的增量共用同一采样基准，避免重复计算角度。 */
    begin_turn(heading_deg * 1000 - (int32_t)s_heading_mdeg);
}

static void begin_turn_settle(const char *reason, int32_t error)
{
    s_profile.rpm = 0.0f;
    s_turn_settle_ms = TURN_SETTLE_MS;
    imu_set_motion_phase(s_turn_fine ? "TURN_SETTLE_FINE" : "TURN_SETTLE_COARSE");
    chassis_stop();
    log_printf("[航向] %s，误差=%ld mdeg\r\n", reason, (long)error);
}

static void update_turn(int32_t delta_mdeg, uint32_t elapsed_ms)
{
    s_turn_done_mdeg += delta_mdeg;
    g_turn_actual_mdeg = s_turn_done_mdeg;
    g_motion_done = s_turn_done_mdeg / 100;
    int32_t error = g_turn_target_mdeg - s_turn_done_mdeg;
    s_turn_elapsed_ms += elapsed_ms;
    if (s_turn_elapsed_ms >= TURN_TIMEOUT_MS) {
        g_motion_turn_timeout = true;
        stop_with_reason("航向闭环超时");
        return;
    }

    if (s_turn_settle_ms) {
        chassis_stop();
        if (elapsed_ms < s_turn_settle_ms) {
            s_turn_settle_ms -= elapsed_ms;
            return;
        }
        s_turn_settle_ms = 0;
        if (abs32(error) <= TURN_TOL_D10 * 100) {
            g_turn_final_error_mdeg = error;
            g_turn_actual_mdeg = s_turn_done_mdeg;
            g_turn_settled = true;
            int32_t target_mdeg = g_turn_target_mdeg;
            log_printf("[航向] 复核通过，目标=%s%ld.%02ld° 实际=%s%ld.%02ld° 误差=%ld mdeg\r\n",
                       target_mdeg < 0 ? "-" : "+",
                       (long)(abs32(target_mdeg) / 1000),
                       (long)((abs32(target_mdeg) % 1000) / 10),
                       s_turn_done_mdeg < 0 ? "-" : "+",
                       (long)(abs32(s_turn_done_mdeg) / 1000),
                       (long)((abs32(s_turn_done_mdeg) % 1000) / 10),
                       (long)error);
            stop_with_reason("航向误差进入0.3度容差");
            return;
        }
        s_turn_fine = true;
        s_turn_fine_cycles++;
        imu_set_motion_phase("TURN_FINE");
        s_profile = (approach_t){0};
        log_printf("[航向] 停稳复核未通过，误差=%ld mdeg，进入低速微调\r\n", (long)error);
    }
    if (!s_turn_fine) {
        int32_t rate_mdeg_s = elapsed_ms ?
            abs32(delta_mdeg) * 1000 / (int32_t)elapsed_ms : 0;
        int32_t lead_mdeg = rate_mdeg_s * (int32_t)TURN_BRAKE_LEAD_MS / 1000;
        if (lead_mdeg < TURN_LEAD_MIN_MDEG) lead_mdeg = TURN_LEAD_MIN_MDEG;
        if (lead_mdeg > TURN_LEAD_MAX_MDEG) lead_mdeg = TURN_LEAD_MAX_MDEG;
        if (abs32(error) <= lead_mdeg) {
            begin_turn_settle("粗转制动", error);
            return;
        }
        int32_t rpm = profile_slew(&s_profile.rpm, TURN_RPM, elapsed_ms);
        int32_t sign = error >= 0 ? 1 : -1;
        chassis_set_velocity(0, 0, (int16_t)(rpm * sign));
        return;
    }

    if (abs32(error) <= TURN_TOL_D10 * 100) {
        begin_turn_settle("低速微调制动", error);
        return;
    }
    int32_t sign = error >= 0 ? 1 : -1;
    int32_t fine_rpm = abs32(error) > TURN_FINE_FAST_MDEG ?
                       TURN_FINE_FAST_RPM : TURN_CRAWL;
    chassis_set_velocity(0, 0, (int16_t)(fine_rpm * sign));
}

static void update_move(uint32_t elapsed_ms, int32_t mid_d10,
                        int64_t dx_um, int64_t dy_um)
{
    /* 轨迹坐标系：沿线正方向为目标航向的 +x 或 +y，横向正方向为其左侧。 */
    int32_t line_heading = s_hdg_ref + (s_kind == MOTION_MOVE_Y ? 900 : 0);
    int32_t c = motion_cos_d10(line_heading), s = motion_sin_d10(line_heading);
    int32_t dx = g_pose_x_mm - s_start_x_mm, dy = g_pose_y_mm - s_start_y_mm;
    if (s_route_leg) {
        s_route_nm += route_increment(dx_um, dy_um, mid_d10);
        g_motion_done = (int32_t)(s_route_nm / 1000000);
        if (s_kind != MOTION_SETTLING && s_target < 0) g_motion_done = -g_motion_done;
    } else if (s_left_leg) {
        /* Project each encoder increment onto the initial left axis before rounding. */
        s_left_nm += project_left_nm(dx_um, dy_um, mid_d10);
        g_motion_done = (int32_t)(s_left_nm / 1000000);
    } else {
        g_motion_done = (dx * c + dy * s) / 1000;
    }
    if (s_kind == MOTION_SETTLING) {
        update_distance_settle(elapsed_ms);
        return;
    }
    int32_t cross_mm = (-dx * s + dy * c) / 1000;
    int32_t sign = s_target >= 0 ? 1 : -1;
    int32_t remain = (s_target - g_motion_done) * sign;
    s_remaining_mm = remain;

    /* 把实测速度投影到同一条线，输出再转回当前车体系。 */
    c = motion_cos_d10(line_heading - s_pose_deg10);
    s = motion_sin_d10(line_heading - s_pose_deg10);
    int32_t along_speed = (s_vx_mm_s * c + s_vy_mm_s * s) / 1000 * sign;
    int32_t cross_speed = (-s_vx_mm_s * s + s_vy_mm_s * c) / 1000;
    const bool route_right = s_route_leg && s_route_lateral && sign < 0;
    if (route_right) {
        /* 侧移时横偏正方向指向车尾。同步移动反馈参考线，避免抵消向前补偿。 */
        cross_mm -= g_motion_done * RIGHT_FORWARD_MM_PER_M / 1000;
        cross_speed += along_speed * RIGHT_FORWARD_MM_PER_M / 1000;
    }
    const bool brake_on_target = s_route_leg || s_target > 0;
    if (brake_on_target && remain <= 0) {
        brake_at_distance_target();
        return;
    }
    if (!brake_on_target && (remain <= 0 || (remain <= 2 && abs32(cross_mm) <= 3 &&
        abs32(along_speed) <= 12 && abs32(cross_speed) <= 12))) {
        stop_with_reason("定向量到点");
        return;
    }
    if (s_left_leg) {
        /* One deadline for the entire move, including acceleration. */
        if (elapsed_ms >= s_left_budget_ms) {
            stop_with_reason("左移执行超时");
            return;
        }
        s_left_budget_ms -= elapsed_ms;
    }
    if (s_route_leg || !s_left_leg) {
        if (abs32(g_pose_x_mm - s_last_move_x) >= 2 ||
            abs32(g_pose_y_mm - s_last_move_y) >= 2) {
            s_last_move_x = g_pose_x_mm;
            s_last_move_y = g_pose_y_mm;
            s_still_ms = 0;
        } else {
            s_still_ms += elapsed_ms;
            if (s_still_ms >= MOVE_STALL_MS && !s_center_move) {
                g_motion_move_stalled = true;
                stop_with_reason("失速保护");
                return;
            }
        }
    }
    int32_t rpm;
    if (brake_on_target) {
        /* Center corrections keep the normal correction speed until the
         * encoder-based active brake point. */
        int32_t limit = profile_config.move_rpm;
        if (s_center_move) {
            if (limit > CENTER_MOVE_RPM) limit = CENTER_MOVE_RPM;
        }
        rpm = profile_slew(&s_profile.rpm, (float)limit, elapsed_ms);
        s_profile.slowing = false;
    } else {
        rpm = profile_approach(&s_profile,remain,along_speed,
              motion_translation_scale(c,s),profile_config.move_rpm,MOVE_FINAL_RPM,elapsed_ms,false);
    }
    if(!rpm) { stop_with_reason("规划速度为零"); return; }
    int32_t side=motion_cross_correction(cross_mm,cross_speed);
    if(remain<=25) side=0;
    side = profile_slew(&s_side_rpm, side, elapsed_ms);
    if (s_kind == MOTION_MOVE_X && s_target > 0) {
        side -= bias_rpm(rpm * FORWARD_LEFT_BIAS_MRPM_PER_RPM);
    } else if (route_right) {
        /* 用 KX/KY 将实际距离比例换算成两个车体轴的轮速比例。 */
        side -= bias_rpm((int64_t)rpm * RIGHT_FORWARD_MM_PER_M * s_ky / s_kx);
    }
    int32_t speed = rpm * sign;
    int16_t vx = (int16_t)((speed * c - side * s) / 1000);
    int16_t vy = (int16_t)((speed * s + side * c) / 1000);
    chassis_set_velocity(vx, vy, motion_heading_hold(s_hdg_ref));
}

void motion_update(uint32_t elapsed_ms)
{
    int32_t delta[4];
    for (int i = 0; i < 4; ++i) {
        uint32_t count = encoder_get_count(i);
        delta[i] = (int32_t)(count - last_count[i]);
        last_count[i] = count;
    }
    g_motion_using_imu=imu_ok();
    if(!g_motion_using_imu) {
        if(motion_busy()) stop_with_reason(imu_heading_fault_name());
        s_vx_mm_s=s_vy_mm_s=0;
        return;
    }
    int32_t delta_mdeg=imu_yaw_cd()*10-(int32_t)s_heading_mdeg;
    int32_t mid = (s_heading_mdeg + delta_mdeg / 2) / 100;
    motion_resync_imu();
    // FL, FR, RR, RL. Calibration includes the four-wheel averaging factor.
    int64_t dx = (-delta[0]+delta[1]+delta[2]-delta[3]) * (int64_t)s_kx;
    int64_t dy = (delta[0]+delta[1]-delta[2]-delta[3]) * (int64_t)s_ky;
    int32_t c = motion_cos_d10(mid), s = motion_sin_d10(mid);
    world_x_nm += dx*c - dy*s;
    world_y_nm += dx*s + dy*c;
    g_pose_x_mm = world_x_nm / 1000000;
    g_pose_y_mm = world_y_nm / 1000000;
    s_vx_mm_s = elapsed_ms ? dx / elapsed_ms : 0;
    s_vy_mm_s = elapsed_ms ? dy / elapsed_ms : 0;
    if (s_kind == MOTION_TURN) {
        update_turn(delta_mdeg, elapsed_ms);
    } else if (s_kind != MOTION_NONE) {
        update_move(elapsed_ms, mid, dx, dy);
    }
}
