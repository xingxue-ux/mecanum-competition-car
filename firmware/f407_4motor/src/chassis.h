/**
 * chassis.h -- 麦克纳姆轮四轮底盘运动学
 *
 *          车头
 *    ① 左前      ② 右前
 *    ④ 左后      ③ 右后
 *
 *   ①=电机1  ②=电机2  ③=电机3  ④=电机4
 *
 *   速度向量：
 *     vx > 0  前进      vx < 0  后退
 *     vy > 0  左平移    vy < 0  右平移
 *     w  > 0  左转（逆时针）  w < 0  右转
 */
#ifndef CHASSIS_H
#define CHASSIS_H

#include <stdint.h>
#include <stdbool.h>

void chassis_init(void);

/** 设置底盘速度向量（RPM，各 -250 ~ +250） */
void chassis_set_velocity(int16_t vx, int16_t vy, int16_t w);

void chassis_get_velocity(int16_t *vx, int16_t *vy, int16_t *w);

void chassis_stop(void);

#endif /* CHASSIS_H */
