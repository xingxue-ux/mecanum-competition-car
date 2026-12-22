/**
 * log.c -- 控制台日志实现（newlib-nano vsnprintf，整型格式）
 */
#include <stdarg.h>
#include <stdio.h>
#include "board_config.h"
#include "uart.h"
#include "log.h"

#define LOG_LINE_BUF    192U
#define LOG_TX_RING     2048U
#define LOG_DRAIN_MAX     64U

static uint8_t tx_buf[LOG_TX_RING];
static uint16_t tx_head, tx_tail;
static uint32_t dropped;

uint8_t g_log_history[LOG_HISTORY_SIZE];
uint32_t g_log_history_head;
uint32_t g_log_history_total;

/* Recorded before the TX budget is checked, so a message dropped for lack of
 * console bandwidth still lands in the history. */
static void history_append(const char *text, uint32_t len)
{
    for (uint32_t i = 0U; i < len; i++) {
        g_log_history[g_log_history_head] = (uint8_t)text[i];
        g_log_history_head = (g_log_history_head + 1U) % LOG_HISTORY_SIZE;
    }
    g_log_history_total += len;
}

static uint16_t tx_used(void)
{
    return (uint16_t)((tx_head + LOG_TX_RING - tx_tail) % LOG_TX_RING);
}

void log_raw(const char *text, uint32_t len)
{
    if (text == NULL || len == 0U) {
        return;
    }
    history_append(text, len);
    log_poll();
    if (len > LOG_TX_RING - 1U - tx_used()) {
        dropped += len;
        return;
    }
    for (uint32_t i = 0U; i < len; i++) {
        tx_buf[tx_head] = (uint8_t)text[i];
        tx_head = (uint16_t)((tx_head + 1U) % LOG_TX_RING);
    }
    log_poll();
}

void log_poll(void)
{
    for (uint32_t count = 0U; count < LOG_DRAIN_MAX && tx_tail != tx_head; count++) {
        if (!uart_try_write_byte(CONSOLE_UART, tx_buf[tx_tail])) { break; }
        tx_tail = (uint16_t)((tx_tail + 1U) % LOG_TX_RING);
    }
}

uint32_t log_drop_count(void) { return dropped; }
uint32_t log_queue_used(void) { return tx_used(); }
uint32_t log_queue_capacity(void) { return LOG_TX_RING - 1U; }

void log_printf(const char *fmt, ...)
{
    char buf[LOG_LINE_BUF];
    va_list ap;

    if (fmt == NULL) {
        return;
    }

    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);

    if (n <= 0) {
        return;
    }
    if ((size_t)n >= sizeof(buf)) {
        n = (int)(sizeof(buf) - 1U);    /* 截断保护 */
    }
    log_raw(buf, (uint32_t)n);
}
