/**
 * syscalls.c -- newlib-nano 最小系统调用桩
 *
 * 说明：
 *   - 链接使用 -nostartfiles，newlib 的 __libc_init_array 会引用 _init/_fini，
 *     这里提供空实现（与 toolchain/smoke 工程一致）；
 *   - _write 重定向到调试控制台（如果以后直接用 printf，也能输出到 USART1）；
 *   - 提供最简 _sbrk（整数格式 printf 通常不用 malloc，这里只是保证链接器/库不报错）。
 */
#include <errno.h>
#include <stddef.h>
#include <stdint.h>
#include <sys/stat.h>
#include <sys/types.h>

#include "board_config.h"
#include "uart.h"

void _init(void) { }
void _fini(void) { }

int _write(int fd, char *ptr, int len)
{
    (void)fd;
    if ((ptr != NULL) && (len > 0)) {
        uart_write(CONSOLE_UART, (const uint8_t *)ptr, (uint32_t)len);
    }
    return len;
}

/* 链接脚本提供的符号：堆起始 end，栈顶 _estack */
extern char end;
extern char _estack;

static char *s_heap_end;

void *_sbrk(ptrdiff_t incr)
{
    char *prev;

    if (s_heap_end == NULL) {
        s_heap_end = &end;
    }
    prev = s_heap_end;

    /* 堆不能长进栈：预留 4KB 栈空间 */
    if ((uintptr_t)(s_heap_end + incr) > ((uintptr_t)&_estack - 0x1000U)) {
        errno = ENOMEM;
        return (void *)-1;
    }
    s_heap_end += incr;
    return (void *)prev;
}
