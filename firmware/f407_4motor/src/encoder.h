/**
 * encoder.h -- 4 路增量式编码器（TIM2/TIM8/TIM5/TIM4 硬件编码器模式）
 */
#ifndef ENCODER_H
#define ENCODER_H

#include <stdint.h>
#include <stdbool.h>

void encoder_init(void);

/** 每 SPEED_PERIOD_MS 调用一次：读取计数增量并累计（处理 16/32 位回绕） */
void encoder_poll(uint32_t ms);

/* Signed counts since the last poll, without consuming the RPM sample. */
int32_t encoder_pending_delta(uint8_t idx);

/** 累计计数（四倍频，1320 计数/输出轴圈） */
int32_t encoder_get_count(uint8_t idx);

/** 最近一个周期的速度（RPM，带符号） */
int32_t encoder_get_rpm(uint8_t idx);

/** 清零 */

#endif /* ENCODER_H */
