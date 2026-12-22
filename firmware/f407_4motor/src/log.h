/** 控制台输出，只使用整型格式，不依赖 printf 浮点支持。 */
#ifndef LOG_H
#define LOG_H

#include <stdint.h>

/** 格式化打印到控制台（支持 %s/%c/%d/%u/%ld/%lu/%X 等整型格式；不支持 %f）。 */
void log_printf(const char *fmt, ...);

/** 打印原始字节。 */
void log_raw(const char *text, uint32_t len);

/** Drain queued console bytes without waiting for the UART. */
void log_poll(void);
uint32_t log_drop_count(void);
uint32_t log_queue_used(void);
uint32_t log_queue_capacity(void);

#endif /* LOG_H */
/* Non-draining copy of every byte written to the console.
 *
 * The TX ring below exists only to feed USART1 and is empty again within a
 * second of the last message, so it cannot answer "why did the run stop?".
 * This history keeps the tail of the log in RAM for post-mortem reading over
 * SWD. Rotate at g_log_history_head when reconstructing. */
#define LOG_HISTORY_SIZE 3072U
extern uint8_t g_log_history[LOG_HISTORY_SIZE];
extern uint32_t g_log_history_head;    /* next write index */
extern uint32_t g_log_history_total;   /* total bytes ever written */
