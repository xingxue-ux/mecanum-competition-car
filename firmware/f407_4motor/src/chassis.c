/**
 * chassis.c -- 麦克纳姆轮四轮底盘（按实测力矢量推导的运动学）
 *
 * ======================== 轮子布局 ========================
 *
 *          车头(x+)
 *    ① 左前      ② 右前        y+ = 车左
 *    ④ 左后      ③ 右后
 *
 *    ① = 电机1（板1 A）   ② = 电机2（板1 B）
 *    ③ = 电机3（板2 A）   ④ = 电机4（板2 B）
 *
 * ==================== 单轮实测结果（正转时车移动方向）====================
 *
 *    ① 左前  ->  左后   力矢量 (-1, +1)
 *    ② 右前  ->  左前   力矢量 (+1, +1)
 *    ③ 右后  ->  右前   力矢量 (+1, -1)
 *    ④ 左后  ->  右后   力矢量 (-1, -1)
 *
 * ============================ 正运动学 ============================
 *
 *    vx = -w1 + w2 + w3 - w4
 *    vy = +w1 + w2 - w3 - w4
 *    wz = 2*(w1 + w2 + w3 + w4)
 *
 * ====================== 逆运动学（本文件实现）======================
 *
 *    w1 = -vx + vy + K*wz
 *    w2 = +vx + vy + K*wz
 *    w3 = +vx - vy + K*wz
 *    w4 = -vx - vy + K*wz
 *
 *   K 是转向增益（wz 的单位换算系数）
 *
 * 注意本布局的特殊性：四轮同向 -> 原地旋转；对角同向 -> 无运动（零空间）
 */
#include <stddef.h>

#include "board_config.h"
#include "chassis.h"
#include "motor.h"
#include "speed_ctrl.h"

/* --- 轮子 -> 电机索引 --- */
#define WHEEL_FL   0U   /* ① 左前 = 电机1 */
#define WHEEL_FR   1U   /* ② 右前 = 电机2 */
#define WHEEL_RR   2U   /* ③ 右后 = 电机3 */
#define WHEEL_RL   3U   /* ④ 左后 = 电机4 */

/* 转向增益：w 分量换算成轮速的系数（可调） */
#define TURN_GAIN  2        /* wz * 2 = 轮速增量 */

/* 三个轴的符号（运行时可改，用于现场校准） */
static int8_t s_sx = +1;
static int8_t s_sy = +1;
static int8_t s_sw = +1;

static int16_t s_vx, s_vy, s_w;

static int16_t clamp_rpm(int32_t v)
{
    if (v > MOTOR_DUTY_MAX) {
        return (int16_t)MOTOR_DUTY_MAX;
    }
    if (v < -MOTOR_DUTY_MAX) {
        return (int16_t)(-MOTOR_DUTY_MAX);
    }
    return (int16_t)v;
}

void chassis_init(void)
{
    s_vx = 0;
    s_vy = 0;
    s_w = 0;
    chassis_stop();
}

void chassis_set_velocity(int16_t vx, int16_t vy, int16_t w)
{
    s_vx = vx;
    s_vy = vy;
    s_w = w;

    int32_t x = (int32_t)vx * s_sx;
    int32_t y = (int32_t)vy * s_sy;
    int32_t r = (int32_t)w  * s_sw * TURN_GAIN;

    /* 按实测力矢量推导的逆运动学 */
    int32_t fl = -x + y + r;   /* ① 左前 */
    int32_t fr = +x + y + r;   /* ② 右前 */
    int32_t rr = +x - y + r;   /* ③ 右后 */
    int32_t rl = -x - y + r;   /* ④ 左后 */

    speed_ctrl_set_target(WHEEL_FL, clamp_rpm(fl));
    speed_ctrl_set_target(WHEEL_FR, clamp_rpm(fr));
    speed_ctrl_set_target(WHEEL_RR, clamp_rpm(rr));
    speed_ctrl_set_target(WHEEL_RL, clamp_rpm(rl));
}

void chassis_get_velocity(int16_t *vx, int16_t *vy, int16_t *w)
{
    if (vx != NULL) { *vx = s_vx; }
    if (vy != NULL) { *vy = s_vy; }
    if (w  != NULL) { *w  = s_w;  }
}

void chassis_stop(void)
{
    s_vx = 0;
    s_vy = 0;
    s_w = 0;
    speed_ctrl_stop_all();
}
