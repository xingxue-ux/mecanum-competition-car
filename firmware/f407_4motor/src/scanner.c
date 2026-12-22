#include "scanner.h"

#include "competition.h"
#include "uart.h"

/* ADL615H 以文本形式连续输出二维码，这里只保留当前尚未遇到 CR/LF 的一行。 */
static char line[24];
static unsigned used;

void scanner_init(void)
{
    used = 0U;
    /* ADL615H 连续输出模式：USART2，9600 8N1。 */
    uart_init(SCAN_UART, 9600U);
}

void scanner_poll(void)
{
    uint8_t byte;
    for (unsigned i = 0U; i < 32U && uart_read_byte(SCAN_UART, &byte); ++i) {
        /* 扫码窗口未开启时持续丢弃探测器输出，避免旧二维码拼进下一次结果。 */
        if (!competition_scan_pending()) {
            used = 0U;
            continue;
        }
        if (byte == '\r' || byte == '\n') {
            if (used) {
                line[used] = 0;
                /* competition_receive 会校验任务码，并只在扫码窗口内接受结果。 */
                competition_receive(line);
                used = 0U;
            }
        } else if (byte >= 0x20U && byte <= 0x7eU &&
                   used < sizeof(line) - 1U) {
            line[used++] = (char)byte;
        } else {
            used = 0U;
        }
    }
}
