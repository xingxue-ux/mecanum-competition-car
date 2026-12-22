/* 串口/蓝牙命令适配层：只保留比赛控制、标定和现场配置入口。 */
#include <ctype.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#include "board_config.h"
#include "uart.h"
#include "log.h"
#include "motor.h"
#include "encoder.h"
#include "chassis.h"
#include "speed_ctrl.h"
#include "motion.h"
#include "nav.h"
#include "imu.h"
#include "teach.h"
#include "config.h"
#include "stepper.h"
#include "servo.h"
#include "servo_pwm.h"
#include "k230.h"
#include "competition.h"
#include "console.h"
#include "route11.h"
#include "mission.h"
#include "clock.h"

static char line_buffer[CONSOLE_LINE_MAX];
static uint8_t line_length;
static bool line_overflow;
static uint32_t previous_drops;
static uint32_t default_dwell_ms = 2000U;

static void echo(const char *text) { log_raw(text, (uint32_t)strlen(text)); }

static bool parse_long(const char *text, long minimum, long maximum, long *out)
{
    if (text == NULL || *text == '\0') {
        return false;
    }
    char *end = NULL;
    const long value = strtol(text, &end, 10);
    if (end == text || *end != '\0' || value < minimum || value > maximum) {
        return false;
    }
    *out = value;
    return true;
}

static const char *next_token(char **cursor)
{
    char *p = *cursor;
    while (*p == ' ' || *p == '\t') {
        p++;
    }
    if (*p == '\0') {
        *cursor = p;
        return NULL;
    }
    char *token = p;
    while (*p != '\0' && *p != ' ' && *p != '\t') {
        p++;
    }
    if (*p != '\0') {
        *p++ = '\0';
    }
    *cursor = p;
    return token;
}

static bool no_more_tokens(char **cursor) { return next_token(cursor) == NULL; }

static bool stationary(void)
{
    if (nav_busy() || motion_busy() || stepper_busy()) {
        return false;
    }
    for (int channel = 0; channel < 4; channel++) {
        if (speed_ctrl_get(channel)->target || motor_get_duty(channel) ||
            abs(encoder_get_rpm(channel)) > 2) {
            return false;
        }
    }
    return true;
}

static bool motion_ready(void)
{
    if (!imu_ok()) {
        echo("[IMU] 姿态未就绪\r\n");
        return false;
    }
    if (!stationary() || imu_data()->quiet_ms < 260U) {
        echo("[IMU] 请先停车并停稳\r\n");
        return false;
    }
    if (!speed_ctrl_is_enabled()) {
        speed_ctrl_enable(true);
    }
    return true;
}

static void help(char *args)
{
    (void)args;
    echo("\r\n=== 工训搬运小车 ===\r\n");
    echo(" S 急停 | t 状态 | pose/zero 位姿 | imu/imuinit IMU\r\n");
    echo(" ~0/~1/~2 水平/抬头/放平标定 | ~A/~E 开始/结束测线（RoutePad 自动发送）\r\n");
    echo(" G <f|b|l|r> <mm> 定距 | T <deg> 定角\r\n");
    echo(" goto <x> <y> [deg] | pt <x> <y> [deg] [dwell] | plist/pclear\r\n");
    echo(" prun/pstop 路径执行/停止 | dwell [ms] 默认停留\r\n");
    echo(" cal [kx ky kw] | prof [G path accel decel kp] | k <kp> <ki>\r\n");
    echo(" auto <0|1> | loop <0|1> | save/restore 配置\r\n");
    echo(" J <1..3> <0..180> | J S/C/R/U/M/P/B 舵机控制与标定\r\n");
    echo(" step [info|mark height_0.01mm|limit mA|move pulses [rpm=300]|stop|reset] X42S\r\n");
    echo(" qr [scan|plan] 任务码 | k230 [STOP|YOLO|TRA1..3] 视觉\r\n");
    echo(" r11 auto | r11 | r11? | r11 stop | S\r\n");
    echo(" ?/h 帮助\r\n> ");
}

static void status(char *args)
{
    (void)args;
    int16_t vx = 0, vy = 0, w = 0;
    chassis_get_velocity(&vx, &vy, &w);
    route11_report(millis());
    log_printf("[底盘] vx=%d vy=%d w=%d\r\n", (int)vx, (int)vy, (int)w);
    int32_t brake_mm = 0, settled_mm = 0;
    bool brake_recorded = false;
    motion_get_brake_record(&brake_mm, &settled_mm, &brake_recorded);
    log_printf("[定距] 制动=%ld mm 停稳=%ld mm 过冲=%ld mm%s\r\n",
               (long)brake_mm, (long)settled_mm,
               (long)(settled_mm - brake_mm), brake_recorded ? "" : "（等待停稳）");
    int32_t turn_error_mdeg = 0;
    uint32_t turn_fine_cycles = 0;
    bool turn_settled = false;
    motion_get_turn_record(&turn_error_mdeg, &turn_fine_cycles, &turn_settled);
    int32_t turn_abs = abs((int)turn_error_mdeg);
    log_printf("[航向] 最终误差=%s%ld.%02ld度 微调=%lu次 复核=%s\r\n",
               turn_error_mdeg < 0 ? "-" : "+", (long)(turn_abs / 1000),
               (long)((turn_abs % 1000) / 10), (unsigned long)turn_fine_cycles,
               turn_settled ? "通过" : "未完成");
    log_printf("[停车] 最近原因=%s\r\n", motion_get_last_stop_reason());
    log_printf("[日志] 队列=%u/%u 丢弃=%lu\r\n",
               (unsigned)log_queue_used(), (unsigned)log_queue_capacity(),
               (unsigned long)log_drop_count());
    const imu_health_t *health = imu_health();
    log_printf("[IMU] 航向=%s 位移=%s 最近采样=%lums 自动恢复=%s\r\n",
               imu_ok() ? "有效" : "失效",
               imu_displacement_ok() ? "有效" : "失效",
               (unsigned long)health->sample_interval_ms,
               health->recovered ? "是" : "否");
    log_printf("[IMU] 采样耗时=%lu/%lu/%luus 次数=%lu 延迟=%lu 跳帧=%lu\r\n",
               (unsigned long)health->sample_duration_us,
               (unsigned long)health->sample_duration_max_us,
               (unsigned long)health->sample_duration_avg_us,
               (unsigned long)health->sample_count,
               (unsigned long)health->delayed_intervals,
               (unsigned long)health->skipped_intervals);
    if (health->first_fault != INERTIAL_FAULT_NONE) {
        log_printf("[IMU] 首故障=%s 时间=%lums 间隔=%lums 阶段=%s 次数=%lu\r\n",
                   inertial_fault_name(health->first_fault),
                   (unsigned long)health->first_fault_ms,
                   (unsigned long)health->first_fault_interval_ms,
                   health->first_fault_phase ? health->first_fault_phase : "IDLE",
                   (unsigned long)health->fault_count);
    }
    int32_t target_mdeg = 0, actual_mdeg = 0;
    motion_get_turn_status(&target_mdeg, &actual_mdeg, &turn_error_mdeg,
                           &turn_fine_cycles, &turn_settled);
    log_printf("#M,%u,%u,%s,%ld,%ld,%ld,%lu,%s\r\n",
               (unsigned)imu_ok(), (unsigned)imu_displacement_ok(),
               imu_motion_phase(), (long)target_mdeg, (long)actual_mdeg,
               (long)turn_error_mdeg, (unsigned long)turn_fine_cycles,
               motion_get_last_stop_reason());
    int32_t kp = 0, ki = 0;
    speed_ctrl_get_gains(&kp, &ki);
    log_printf("[闭环] %s  Kp=%ld.%02ld Ki=%ld.%02ld\r\n",
               speed_ctrl_is_enabled() ? "开" : "关",
               (long)(kp / 100), (long)(kp % 100),
               (long)(ki / 100), (long)(ki % 100));
    echo("  轮子  目标RPM  实际RPM  占空比   计数\r\n");
    for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
        const speed_ctrl_t *control = speed_ctrl_get(i);
        log_printf("   %u    %6ld   %6ld   %6d  %8ld\r\n", (unsigned)(i + 1U),
                   (long)(control ? control->target : 0), (long)encoder_get_rpm(i),
                   control ? control->duty : 0, (long)encoder_get_count(i));
    }
}

static void imu_status(char *args)
{
    (void)args;
    int16_t raw[6];
    if (!imu_sample(raw)) {
        echo("[IMU] 读取失败\r\n");
        return;
    }
    const inertial_t *state = imu_data();
    const mounting_t *mount = imu_mount();
    log_printf("[IMU] heading=%u displacement=%u a=%d,%d,%d g=%d,%d,%d yaw=%ld up=%d,%d,%d\r\n",
               (unsigned)imu_ok(), (unsigned)imu_displacement_ok(),
               raw[0], raw[1], raw[2], raw[3], raw[4], raw[5],
               (long)imu_yaw_cd(), (int)(1000.0f * state->up[0]),
               (int)(1000.0f * state->up[1]), (int)(1000.0f * state->up[2]));
    if (mount) {
        log_printf("[IMU] fwd=%d,%d,%d\r\n", (int)(1000.0f * mount->forward[0]),
                   (int)(1000.0f * mount->forward[1]), (int)(1000.0f * mount->forward[2]));
    }
}

static void imu_reinit(char *args)
{
    (void)args;
    echo("[IMU] 重新初始化 ...\r\n");
    if (!imu_init()) {
        echo("[IMU] 初始化失败\r\n");
    } else if (imu_restore_saved()) {
        teach_mark_restored();
        echo("[IMU] 已恢复保存的标定\r\n");
    } else {
        echo("[IMU] 尚无有效标定，请执行 ~0 ~1 ~2\r\n");
    }
}

static void pose(char *args)
{
    (void)args;
    int32_t x = 0, y = 0, heading = 0, error = 0, angle_error = 0;
    nav_get_pose(&x, &y, &heading);
    nav_get_last_error(&error, &angle_error);
    const char *mode = "空闲";
    if (nav_mode() == NAV_GOTO) mode = "走向目标";
    else if (nav_mode() == NAV_TURN) mode = "纠正航向";
    else if (nav_mode() == NAV_PATH) mode = "执行路径";
    log_printf("[位姿] X=%ld Y=%ld 航向=%ld.%ld\r\n", (long)x, (long)y,
               (long)(heading / 10), (long)((heading < 0 ? -heading : heading) % 10));
    log_printf("[导航] %s 上次误差=%ldmm/%ld.%ld度 进度=%u/%u\r\n", mode,
               (long)error, (long)(angle_error / 10),
               (long)((angle_error < 0 ? -angle_error : angle_error) % 10),
               (unsigned)nav_path_completed(), (unsigned)nav_path_len());
}

static void zero_pose(char *args)
{
    (void)args;
    nav_zero();
    echo("[导航] 当前位置已设为原点\r\n");
}

static void calibration(char *args)
{
    char *cursor = args;
    const char *kx_arg = next_token(&cursor);
    if (kx_arg == NULL) {
        int32_t kx = 0, ky = 0, kw = 0;
        motion_get_cal(&kx, &ky, &kw);
        log_printf("[标定] KX=%ld KY=%ld KW=%ld（x1000）\r\n", (long)kx, (long)ky, (long)kw);
        return;
    }
    long kx = 0, ky = 0, kw = 0;
    if (!parse_long(kx_arg, 1, 100000, &kx) ||
        !parse_long(next_token(&cursor), 1, 100000, &ky) ||
        !parse_long(next_token(&cursor), 1, 100000, &kw) || !no_more_tokens(&cursor)) {
        echo("[错误] cal <kx> <ky> <kw>\r\n");
        return;
    }
    motion_set_cal((int32_t)kx, (int32_t)ky, (int32_t)kw);
    log_printf("[标定] 已设为 KX=%ld KY=%ld KW=%ld\r\n", kx, ky, kw);
}

static void save_config(char *args)
{
    (void)args;
    if (!stationary()) {
        echo("[错误] 请先停车并停稳\r\n");
        return;
    }
    cfg_t *config = config_get();
    config->profile = profile_config;
    speed_ctrl_get_gains(&config->wheel_kp100, &config->wheel_ki100);
    motion_get_cal(&config->kx, &config->ky, &config->kw);
    config->path_len = nav_path_len();
    for (uint8_t i = 0; i < config->path_len; i++) {
        uint32_t dwell = 0U;
        nav_path_get(i, &config->pts[i].x_mm, &config->pts[i].y_mm,
                     &config->pts[i].deg10, &dwell);
        config->pts[i].dwell_ms = (int32_t)dwell;
    }
    if (config_save()) {
        log_printf("[Flash] 已保存：路径 %u 点\r\n", (unsigned)config->path_len);
    } else {
        echo("[Flash] 保存失败\r\n");
    }
}

static void read_or_set_flag(char *args, uint8_t *flag, const char *label)
{
    char *cursor = args;
    const char *value_arg = next_token(&cursor);
    long value = -1;
    if (value_arg != NULL && parse_long(value_arg, 0, 1, &value) && no_more_tokens(&cursor)) {
        *flag = (uint8_t)value;
        log_printf("[配置] %s=%s（save 后持久化）\r\n", label, value ? "开" : "关");
    } else {
        log_printf("[配置] %s=%s\r\n", label, *flag ? "开" : "关");
    }
}

static void auto_run(char *args)
{
    read_or_set_flag(args, &config_get()->auto_run, "上电自跑");
}

static void loop_run(char *args)
{
    read_or_set_flag(args, &config_get()->loop_run, "循环运行");
}

static void reset_config(char *args)
{
    (void)args;
    if (!stationary()) {
        echo("[错误] 请先停车并停稳\r\n");
        return;
    }
    for (unsigned i = 0; i < SERVO_COUNT; i++) servo_release(i);
    config_reset_default();
    cfg_t *config = config_get();
    motion_set_cal(config->kx, config->ky, config->kw);
    profile_config = config->profile;
    speed_ctrl_set_gains(config->wheel_kp100, config->wheel_ki100);
    imu_init();
    nav_clear_path();
    echo("[配置] RAM 已恢复默认；保存后生效\r\n");
}

static void set_dwell(char *args)
{
    char *cursor = args;
    const char *value_arg = next_token(&cursor);
    long value = 0;
    if (value_arg == NULL) {
        log_printf("[路径] 默认停留 %lu ms\r\n", (unsigned long)default_dwell_ms);
    } else if (parse_long(value_arg, 0, 10000, &value) && no_more_tokens(&cursor)) {
        default_dwell_ms = (uint32_t)value;
        log_printf("[路径] 默认停留设为 %ld ms\r\n", value);
    } else {
        echo("[错误] dwell [0..10000 ms]\r\n");
    }
}

static void go_distance(char *args)
{
    if (!motion_ready()) return;
    char *cursor = args;
    const char *direction = next_token(&cursor);
    long millimetres = 0;
    if (direction == NULL || direction[1] != '\0' ||
        !parse_long(next_token(&cursor), 1, 20000, &millimetres)) {
        echo("[错误] G <f|b|l|r> <mm>\r\n");
        return;
    }
    switch (direction[0]) {
    case 'f': case 'F': motion_move(0, -(int32_t)millimetres); break;
    case 'b': case 'B': motion_move(0, (int32_t)millimetres); break;
    case 'l': case 'L': motion_move((int32_t)millimetres, 0); break;
    case 'r': case 'R': motion_move(-(int32_t)millimetres, 0); break;
    default: echo("[错误] 方向只能是 f/b/l/r\r\n"); return;
    }
    log_printf("[里程] 开始移动 %c %ldmm\r\n", direction[0], millimetres);
}

static void turn_degrees(char *args)
{
    if (!motion_ready()) return;
    char *cursor = args;
    long degrees = 0;
    if (!parse_long(next_token(&cursor), -360, 360, &degrees) || degrees == 0) {
        echo("[错误] T <deg>\r\n");
        return;
    }
    motion_turn((int32_t)degrees);
    log_printf("[里程] 开始转向 %ld 度\r\n", degrees);
}

static void go_to(char *args)
{
    if (!motion_ready()) return;
    char *cursor = args;
    long x = 0, y = 0, degrees = 0;
    if (!parse_long(next_token(&cursor), -20000, 20000, &x) ||
        !parse_long(next_token(&cursor), -20000, 20000, &y)) {
        echo("[错误] goto <x_mm> <y_mm> [deg]\r\n");
        return;
    }
    const char *angle_arg = next_token(&cursor);
    const bool has_angle = angle_arg != NULL;
    if (has_angle && (!parse_long(angle_arg, -360, 360, &degrees) || !no_more_tokens(&cursor))) {
        echo("[错误] 角度范围 -360..360\r\n");
        return;
    }
    if (!nav_goto((int32_t)x, (int32_t)y, has_angle, (int32_t)(degrees * 10))) {
        echo("[错误] 动作进行中\r\n");
        return;
    }
    log_printf("[导航] 目标 (%ld,%ld)mm%s", x, y, has_angle ? " + 转向" : "");
    if (has_angle) log_printf(" %ld度", degrees);
    echo("\r\n");
}

static void path_add(char *args)
{
    char *cursor = args;
    long x = 0, y = 0, degrees = 0;
    if (!parse_long(next_token(&cursor), -20000, 20000, &x) ||
        !parse_long(next_token(&cursor), -20000, 20000, &y)) {
        echo("[错误] pt <x_mm> <y_mm> [deg] [dwell_ms]\r\n");
        return;
    }
    const char *angle_arg = next_token(&cursor);
    if (angle_arg != NULL && !parse_long(angle_arg, -360, 360, &degrees)) {
        echo("[错误] 角度范围 -360..360\r\n");
        return;
    }
    long dwell = (long)default_dwell_ms;
    const char *dwell_arg = next_token(&cursor);
    if (dwell_arg != NULL &&
        (!parse_long(dwell_arg, 0, 10000, &dwell) || !no_more_tokens(&cursor))) {
        echo("[错误] 停留 0..10000 ms\r\n");
        return;
    }
    if (!nav_add_point((int32_t)x, (int32_t)y, (int32_t)(degrees * 10), (uint32_t)dwell)) {
        echo("[错误] 路径已满（16 点）\r\n");
        return;
    }
    log_printf("[路径] 第 %u 点 (%ld,%ld)mm %ld度 停%ldms\r\n",
               (unsigned)nav_path_len(), x, y, degrees, dwell);
}

static void path_list(char *args)
{
    (void)args;
    const uint8_t length = nav_path_len();
    if (length == 0U) {
        echo("[路径] 空\r\n");
        return;
    }
    for (uint8_t i = 0; i < length; i++) {
        int32_t x = 0, y = 0, degrees = 0;
        uint32_t dwell = 0U;
        nav_path_get(i, &x, &y, &degrees, &dwell);
        log_printf("  %u: (%ld,%ld)mm %ld.%ld度 停%lums%s\r\n", (unsigned)(i + 1U),
                   (long)x, (long)y, (long)(degrees / 10),
                   (long)((degrees < 0 ? -degrees : degrees) % 10),
                   (unsigned long)dwell, i == nav_path_index() && nav_busy() ? " *" : "");
    }
}

static void path_clear(char *args)
{
    (void)args;
    nav_clear_path();
    echo("[路径] 已清空\r\n");
}

static void path_run(char *args)
{
    (void)args;
    if (!motion_ready()) return;
    if (nav_path_len() == 0U) {
        echo("[错误] 路径为空\r\n");
        return;
    }
    nav_run_path();
    log_printf("[路径] 开始执行 %u 点\r\n", (unsigned)nav_path_len());
}

static void path_stop(char *args)
{
    (void)args;
    nav_stop();
    motion_stop();
    echo("[导航] 已停止\r\n");
}

static void set_gains(char *args)
{
    char *cursor = args;
    long kp = 0, ki = 0;
    if (!parse_long(next_token(&cursor), 0, 5000, &kp) ||
        !parse_long(next_token(&cursor), 0, 1000, &ki) || !no_more_tokens(&cursor)) {
        echo("[错误] k <kp x100> <ki x100>\r\n");
        return;
    }
    speed_ctrl_set_gains((int32_t)kp, (int32_t)ki);
    log_printf("[闭环] Kp=%ld.%02ld Ki=%ld.%02ld\r\n",
               (long)(kp / 100), (long)(kp % 100), (long)(ki / 100), (long)(ki % 100));
}

static void profile(char *args)
{
    char *cursor = args;
    const char *first = next_token(&cursor);
    if (first != NULL) {
        long value[5];
        for (int i = 0; i < 5; i++) {
            if (!parse_long(i == 0 ? first : next_token(&cursor), 1, 2000, &value[i])) {
                goto invalid;
            }
        }
        const profile_config_t candidate = {value[0], value[1], value[2], value[3], value[4]};
        if (!no_more_tokens(&cursor) || !profile_valid(&candidate)) goto invalid;
        profile_config = candidate;
    }
    int32_t kp = 0, ki = 0;
    speed_ctrl_get_gains(&kp, &ki);
    log_printf("[PROF] G=%ld path=%ld RPM accel=%ld decel=%ld kp100=%ld wheelPI=%ld,%ld\r\n",
               (long)profile_config.move_rpm, (long)profile_config.path_rpm,
               (long)profile_config.accel, (long)profile_config.decel,
               (long)profile_config.kp100, (long)kp, (long)ki);
    return;
invalid:
    echo("[错误] prof <5..240> <5..240> <10..800> <10..1000> <10..2000>\r\n");
}

static void stepper_command(char *args)
{
    char *cursor = args;
    const char *op = next_token(&cursor);
    if (op != NULL) {
        long a = 0, b = 0;
        if (!strcmp(op, "info") && no_more_tokens(&cursor)) {
            if (!stationary() || !stepper_info()) echo("[STEP INFO] 请先停稳并确认驱动已失能\r\n");
        } else if (!strcmp(op, "mark") && parse_long(next_token(&cursor), 0, 27984, &a) &&
                   no_more_tokens(&cursor)) {
            if (!stationary() || !stepper_mark_height((int32_t)a)) echo("[STEP] rejected\r\n");
        } else if (!strcmp(op, "limit") && parse_long(next_token(&cursor), 0, 5000, &a) &&
                   no_more_tokens(&cursor) && !stepper_busy()) {
            config_get()->step_limit_ma = (int32_t)a;
        } else if (!strcmp(op, "move") &&
                   parse_long(next_token(&cursor), -STEPPER_MAX_PULSES,
                              STEPPER_MAX_PULSES, &a)) {
            const char *rpm_text = next_token(&cursor);
            b = STEPPER_DEFAULT_RPM;
            if ((rpm_text && !parse_long(rpm_text, 1, STEPPER_DEFAULT_RPM, &b)) ||
                !no_more_tokens(&cursor)) {
                echo("[错误] step move <pulses> [rpm=300]\r\n");
                return;
            }
            if (!stepper_move((int32_t)a, (uint16_t)b)) echo("[STEP] rejected\r\n");
        } else if (!strcmp(op, "stop") && no_more_tokens(&cursor)) {
            stepper_stop();
        } else if (!strcmp(op, "reset") && no_more_tokens(&cursor)) {
            stepper_reset();
        } else {
            echo("[错误] step [info|mark height_0.01mm|limit mA|move pulses rpm|stop|reset]\r\n");
        }
    }
    stepper_report();
}

static void servo_status(void)
{
    static const char *const names[] = {"云台", "载物台", "夹爪"};
    echo(servo_pwm_uses_pca9685() ? "[SERVO] PCA9685 0x40\r\n"
                                  : "[SERVO] direct PWM\r\n");
    const cfg_t *config = config_get();
    for (unsigned i = 0; i < SERVO_COUNT; i++) {
        const servo_limits_t *limits = &config->servo[i];
        log_printf("[J%u %s] %ddeg %uus %u..%u C=%u %s\r\n", i + 1U, names[i],
                   servo_get_angle(i), servo_get_pulse_us(i), limits->min_us,
                   limits->max_us, limits->center_us, servo_is_released(i) ? "释放" : "输出");
    }
    log_printf("[J] boot=%d field_inhibit=%u\r\n", config->gimbal_boot_deg, FIELD_TEST_BOOT);
}

static void servo_command(char *args)
{
    char *cursor = args;
    const char *op = next_token(&cursor);
    if (op == NULL || op[0] == '\0' || op[1] != '\0') goto invalid;
    const int action = tolower((unsigned char)op[0]);
    long channel = 0, value = 0;
    if (action == 's' && no_more_tokens(&cursor)) {
        servo_status();
        return;
    }
    if (action == 'c' || action == 'r') {
        const char *which = next_token(&cursor);
        if (which != NULL && (!parse_long(which, 1, SERVO_COUNT, &channel) || !no_more_tokens(&cursor))) {
            goto invalid;
        }
        for (unsigned i = 0; i < SERVO_COUNT; i++) {
            if (channel && channel != (long)i + 1) continue;
            if (action == 'c') servo_center(i); else servo_release(i);
        }
        servo_status();
        return;
    }
    if (action == 'b') {
        if (!parse_long(next_token(&cursor), SERVO_BOOT_RELEASE, SERVO_ANGLE_MAX, &value) ||
            !no_more_tokens(&cursor)) goto invalid;
        config_get()->gimbal_boot_deg = (int16_t)value;
        log_printf("[J] boot=%ld；save 后下次上电生效\r\n", value);
        return;
    }
    if (action == 'm') {
        long target_us = 0, duration_ms = 0;
        if (!parse_long(next_token(&cursor), 1, SERVO_COUNT, &channel) ||
            !parse_long(next_token(&cursor), 500, 2500, &target_us) ||
            !parse_long(next_token(&cursor), 20, 60000, &duration_ms) ||
            !no_more_tokens(&cursor)) goto invalid;
        const uint8_t index = (uint8_t)(channel - 1);
        const servo_limits_t *limits = &config_get()->servo[index];
        if (target_us < limits->min_us || target_us > limits->max_us ||
            !servo_ramp_start(index, (uint16_t)target_us, (uint32_t)duration_ms)) goto invalid;
        log_printf("[J%ld] RAMP %ldus %ldms\r\n", channel, target_us, duration_ms);
        return;
    }

    const char *channel_arg = action == 'p' || action == 'u' ? next_token(&cursor) : op;
    if (!parse_long(channel_arg, 1, SERVO_COUNT, &channel)) goto invalid;
    const uint8_t index = (uint8_t)(channel - 1U);
    if (action == 'p') {
        long lo = 0, hi = 0, center = 0;
        if (!parse_long(next_token(&cursor), 500, 2500, &lo) ||
            !parse_long(next_token(&cursor), 500, 2500, &hi) ||
            !parse_long(next_token(&cursor), 500, 2500, &center) ||
            !no_more_tokens(&cursor) ||
            !servo_configure(index, (uint16_t)lo, (uint16_t)hi, (uint16_t)center)) goto invalid;
        log_printf("[J%ld] %ld..%ldus C=%ldus；save 保存\r\n", channel, lo, hi, center);
        return;
    }
    if (action == 'u') {
        const servo_limits_t *limits = &config_get()->servo[index];
        if (!parse_long(next_token(&cursor), limits->min_us, limits->max_us, &value) ||
            !no_more_tokens(&cursor)) goto invalid;
        servo_set_pulse_us(index, (uint16_t)value);
    } else {
        if (!parse_long(next_token(&cursor), 0, SERVO_ANGLE_MAX, &value) ||
            !no_more_tokens(&cursor)) goto invalid;
        servo_set_angle(index, (int16_t)value);
    }
    log_printf("[J%ld] %ddeg %uus\r\n", channel, servo_get_angle(index), servo_get_pulse_us(index));
    return;
invalid:
    echo("[错误] J 参数错误，J S 查状态，? 查用法\r\n");
}

static void qr_command(char *args)
{
    char *cursor = args;
    const char *op = next_token(&cursor);
    if (op == NULL) {
        competition_report();
    } else if (!strcmp(op, "plan") && no_more_tokens(&cursor)) {
        if (stationary()) competition_preview(); else echo("[QR] 请先停车\r\n");
    } else if (!strcmp(op, "scan") && no_more_tokens(&cursor)) {
        if (!stationary()) echo("[QR] 请先停车\r\n");
        else if (!competition_scan()) echo("[QR] WAIT\r\n");
    } else {
        echo("[QR] qr [scan|plan]\r\n");
    }
}

static void k230_command(char *args)
{
    char *cursor = args;
    const char *op = next_token(&cursor);
    if (op == NULL) {
        k230_report();
    } else if (!no_more_tokens(&cursor) || !k230_request(op)) {
        echo("[K230] 忙或命令无效；超时后可发 k230 STOP\r\n");
    } else {
        log_printf("[K230] TX %s\r\n", op);
    }
}

typedef void (*command_fn)(char *);
typedef struct {
    const char *name;
    command_fn run;
    bool query; /* 允许在运动/导航执行期间读取或停止。 */
} command_t;

static const command_t commands[] = {
    {"?", help, true}, {"h", help, true}, {"t", status, true},
    {"imu", imu_status, true}, {"pose", pose, true}, {"step", stepper_command, true},
    {"pstop", path_stop, true},
    {"imuinit", imu_reinit, false}, {"zero", zero_pose, false},
    {"cal", calibration, false}, {"prof", profile, false}, {"k", set_gains, false},
    {"save", save_config, false}, {"restore", reset_config, false},
    {"auto", auto_run, false}, {"loop", loop_run, false}, {"dwell", set_dwell, true},
    {"G", go_distance, false}, {"T", turn_degrees, false},
    {"goto", go_to, false}, {"pt", path_add, false}, {"plist", path_list, true},
    {"pclear", path_clear, false}, {"prun", path_run, false},
    {"J", servo_command, false}, {"j", servo_command, false},
    {"qr", qr_command, false}, {"k230", k230_command, false},
};

static const command_t *find_command(const char *name)
{
    for (size_t i = 0; i < sizeof commands / sizeof commands[0]; i++) {
        if (!strcmp(name, commands[i].name)) return &commands[i];
    }
    return NULL;
}

static void stop_all(void)
{
    if (mission_active()) mission_abort("CONSOLE_STOP", millis());
    route11_abort("STOP", millis());
    teach_stop("STOP");
    stepper_stop();
    nav_stop();
    motion_stop();
    competition_cancel();
    if (k230_state() != K_IDLE) k230_request("STOP");
    echo("[底盘] 停止\r\n");
}

static void execute(char *line)
{
    char *p = line;
    while (*p == ' ' || *p == '\t') p++;
    if (*p == '\0') return;

    if (!strcmp(p, "r11?")) {
        route11_report(millis());
        return;
    }
    if ((mission_active() || route11_active()) && !strcmp(p, "~X")) {
        stop_all();
        return;
    }
    if ((mission_active() || route11_active()) && *p == '~') {
        if (!strcmp(p, "~?")) teach_command(p);
        else echo("[R11] BUSY\r\n");
        return;
    }
    if (*p == '~') {
        if (!strcmp(p, "~X")) {
            nav_stop();
            motion_stop();
        }
        teach_command(p);
        return;
    }
    /* 任务码回包不是操作命令；测线期间不能被误判或打断。 */
    if (*p == '@') {
        if (!teach_active()) competition_receive(p);
        return;
    }

    const char *name = next_token(&p);
    if (!strcmp(name, "S") || !strcmp(name, "s")) {
        stop_all();
        return;
    }
    if (!strcmp(name, "mission") || !strcmp(name, "mis")) {
        mission_report(millis());
        return;
    }
    if (teach_active()) {
        teach_stop("CONFLICT");
        return;
    }
    if (!strcmp(name, "r11")) {
        const char *op = next_token(&p);
        if (op && !strcmp(op, "stop")) {
            stop_all();
        } else if (!op) {
            route11_report(millis());
        } else if (!no_more_tokens(&p)) {
            echo("[R11] REJECTED\r\n");
        } else if (!strcmp(op,"auto")) {
            if (!route11_auto(millis(), stationary())) echo("[R11] REJECTED\r\n");
        } else if (!strcmp(op,"start")) {
            if (!route11_start(millis(), stationary())) echo("[R11] REJECTED\r\n");
        } else {
            echo("[R11] REJECTED\r\n");
        }
        return;
    }
    if ((mission_active() || route11_active()) && !strcmp(name, "pstop")) {
        stop_all();
        return;
    }
    if ((mission_active() || route11_active()) && strcmp(name,"t") &&
        strcmp(name,"pose") &&
        strcmp(name,"?") && strcmp(name,"h")) {
        echo("[R11] BUSY\r\n");
        return;
    }
    const command_t *command = find_command(name);
    if (command == NULL) {
        log_printf("[控制台] 未知命令 %s\r\n", name);
        return;
    }
    if (!command->query && (motion_busy() || nav_busy())) {
        echo("[busy] 先发 pstop 或 S\r\n");
        return;
    }
    command->run(p);
}

void console_init(void)
{
    line_length = 0U;
    line_overflow = false;
    previous_drops = uart_rx_drop_count(CONSOLE_UART);
    echo("\r\n麦轮控制台就绪（? 帮助）\r\n> ");
}

void console_poll(void)
{
    uint8_t byte;
    while (uart_read_byte(CONSOLE_UART, &byte)) {
        const uint32_t drops = uart_rx_drop_count(CONSOLE_UART);
        if (drops != previous_drops) {
            previous_drops = drops;
            route11_abort("UART", millis());
            line_overflow = true;
        }
        if (byte == '\r' || byte == '\n') {
            echo("\r\n");
            if (line_overflow) {
                route11_abort("UART", millis());
                if (teach_active()) teach_stop("UART");
                if (line_length == 1U && (line_buffer[0] == 'S' || line_buffer[0] == 's')) {
                    line_buffer[1] = '\0';
                    execute(line_buffer);
                } else {
                    echo("[错误] 命令过长或串口丢包，整行丢弃\r\n");
                }
                line_overflow = false;
                line_length = 0U;
            } else if (line_length > 0U) {
                line_buffer[line_length] = '\0';
                line_length = 0U;
                execute(line_buffer);
            }
            echo("> ");
            return;
        }
        if (byte == 0x08U || byte == 0x7FU) {
            if (line_length > 0U) {
                line_length--;
                echo("\b \b");
            }
        } else if (byte >= 0x20U && byte <= 0x7EU) {
            if (line_length < CONSOLE_LINE_MAX - 1U) {
                line_buffer[line_length++] = (char)byte;
                const char output[2] = {(char)byte, '\0'};
                if (line_buffer[0] != '~') echo(output);
            } else {
                line_overflow = true;
            }
        }
    }
}
