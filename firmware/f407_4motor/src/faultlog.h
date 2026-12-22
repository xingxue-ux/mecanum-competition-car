/**
 * faultlog.h -- 掉电不丢的故障快照（Flash 扇区 5）
 *
 * 用途：车停下之后（无论成功还是失败）把 RAM 里的日志尾巴写进 Flash，
 * 这样掉电、复位、被重新烧录之后仍然能查「上一次为什么停」。
 *
 * 位置：0x08020000，STM32F407 扇区 5（128 KB）。四个镜像都没用到这个扇区
 *（stage1 约 52 KB，--full 约 96 KB，都止于扇区 4 的范围内），配置区在
 * 扇区 11，所以擦除日志永远不会碰到代码或标定。
 *
 * 只能在车辆已经停稳的终态调用：写满 2 KB 需要约 50 ms 忙等，擦除扇区需要
 * 1~2 s。在运行路径上调用会打断 imu_poll() 的 10 ms 周期。
 */
#ifndef FAULTLOG_H
#define FAULTLOG_H

#include <stdint.h>

#define FAULTLOG_TEXT_MAX   2048U
#define FAULTLOG_REASON_MAX 32U

/** 记录一次快照。phase 用调用方自己的相位枚举取值，reason 可为空。 */
void faultlog_write(uint32_t ms, uint32_t phase, const char *reason);

/**
 * 读取 RCC->CSR 的复位标志，异常复位（欠压/看门狗/软件复位）时写一条快照，
 * 然后清标志，保证每次复位只记一次。上电和 NRST 引脚复位不记，避免烧录时刷屏。
 * 必须在所有初始化完成、日志已有若干行之后调用。
 */
void faultlog_record_reset(uint32_t ms);

/** 已写入的快照条数（0 表示扇区是空的）。 */
unsigned faultlog_count(void);

/** 清空整个日志扇区。耗时 1~2 s，仅限停车状态调用。 */
void faultlog_erase(void);

#endif /* FAULTLOG_H */
