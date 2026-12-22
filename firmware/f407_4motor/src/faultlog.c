/**
 * faultlog.c -- 追加式故障快照，见 faultlog.h 的说明与调用约束。
 */
#include "faultlog.h"

#include "board_config.h"
#include "clock.h"
#include "log.h"
#include <stddef.h>

#define FAULTLOG_ADDR    0x08020000UL   /* 扇区 5 起始 */
#define FAULTLOG_SECTOR  5U
#define FAULTLOG_SIZE    0x20000UL      /* 128 KB */
#define FAULTLOG_MAGIC   0x31474C46UL   /* "FLG1" */
#define FAULTLOG_EMPTY   0xFFFFFFFFUL

/* 头部 44 B + 日志尾巴 2048 B。crc 放在中间，校验时跳过它自己。 */
typedef struct {
    uint32_t magic;
    uint32_t ms;
    uint32_t phase;
    uint32_t len;
    uint32_t crc;
    char     reason[FAULTLOG_REASON_MAX];
    uint8_t  text[FAULTLOG_TEXT_MAX];
} fault_record_t;

_Static_assert(sizeof(fault_record_t) == 2100U, "faultlog record layout changed");

#define FAULTLOG_SLOTS (FAULTLOG_SIZE / sizeof(fault_record_t))
static const fault_record_t *const records = (const fault_record_t *)FAULTLOG_ADDR;

/* ---- Flash 原语：与 config.c 同一套时序（半字编程，PSIZE=x16） ---------- */
#define FLASH_ERR_BITS (FLASH_SR_PGSERR | FLASH_SR_PGPERR | FLASH_SR_PGAERR | \
                        FLASH_SR_WRPERR | FLASH_SR_OPERR)

static bool flash_wait(void)
{
    const uint32_t t0 = millis();
    while ((FLASH->SR & FLASH_SR_BSY) != 0U) {
        if ((millis() - t0) > 4000U) return false;
    }
    return ((FLASH->SR & FLASH_ERR_BITS) == 0U);
}

static bool erase_log_sector(void)
{
    if (!flash_wait()) return false;
    FLASH->CR &= ~(FLASH_CR_SNB | FLASH_CR_PSIZE);
    FLASH->CR |= FLASH_CR_SER | ((FAULTLOG_SECTOR << 3) & FLASH_CR_SNB);
    FLASH->CR |= FLASH_CR_STRT;
    const bool ok = flash_wait();          /* 128 KB 擦除通常 1~2 s */
    FLASH->CR &= ~FLASH_CR_SER;
    return ok;
}

static bool program(uint32_t addr, const void *data, uint32_t len)
{
    const uint16_t *src = (const uint16_t *)data;
    const uint32_t halfwords = (len + 1U) / 2U;
    FLASH->CR &= ~FLASH_CR_PSIZE;
    FLASH->CR |= FLASH_CR_PG | FLASH_CR_PSIZE_0;
    for (uint32_t i = 0U; i < halfwords; i++) {
        *(volatile uint16_t *)(addr + i * 2U) = src[i];
        if (!flash_wait()) {
            FLASH->CR &= ~FLASH_CR_PG;
            return false;
        }
    }
    FLASH->CR &= ~FLASH_CR_PG;
    return true;
}

/* ---- CRC32（按位，不占表） --------------------------------------------- */
static uint32_t crc_step(uint32_t crc, const uint8_t *p, uint32_t n)
{
    while (n--) {
        crc ^= *p++;
        for (unsigned k = 0U; k < 8U; k++) {
            crc = (crc >> 1) ^ (0xEDB88320UL & (0U - (crc & 1U)));
        }
    }
    return crc;
}

/* 跳过 crc 字段本身，其余全部参与校验。 */
static uint32_t crc_record(const fault_record_t *r)
{
    uint32_t crc = 0xFFFFFFFFUL;
    crc = crc_step(crc, (const uint8_t *)r, 16U);
    crc = crc_step(crc, (const uint8_t *)r + 20U, sizeof(*r) - 20U);
    return ~crc;
}

/* 第一条未写入的槽位；返回 FAULTLOG_SLOTS 表示已满。 */
unsigned faultlog_count(void)
{
    unsigned low = 0U, high = FAULTLOG_SLOTS;
    while (low < high) {
        const unsigned mid = low + (high - low) / 2U;
        if (records[mid].magic == FAULTLOG_EMPTY) high = mid;
        else low = mid + 1U;
    }
    return low;
}

void faultlog_erase(void)
{
    (void)erase_log_sector();
}

/* RCC_CSR 复位标志位。bit 25 是 PORRSTF，bit 24 保留。 */
#define CSR_BORRSTF   (1UL << 27)
#define CSR_PINRSTF   (1UL << 26)
#define CSR_SFTRSTF   (1UL << 28)
#define CSR_IWDGRSTF  (1UL << 29)
#define CSR_WWDGRSTF  (1UL << 30)
#define CSR_RMVF      (1UL << 23)

static void append_token(char *dst, unsigned *n, const char *token)
{
    for (unsigned i = 0U; token[i] != 0 && *n + 1U < FAULTLOG_REASON_MAX; i++) {
        dst[(*n)++] = token[i];
    }
    dst[*n] = 0;
}

void faultlog_record_reset(uint32_t ms)
{
    const uint32_t csr = RCC->CSR;
    char reason[FAULTLOG_REASON_MAX];
    unsigned n = 0U;

    reason[0] = 0;
    if ((csr & CSR_BORRSTF) != 0U)  append_token(reason, &n, "BOR.");
    if ((csr & CSR_IWDGRSTF) != 0U) append_token(reason, &n, "IWDG.");
    if ((csr & CSR_WWDGRSTF) != 0U) append_token(reason, &n, "WWDG.");
    if ((csr & CSR_SFTRSTF) != 0U)  append_token(reason, &n, "SFT.");
    if ((csr & CSR_PINRSTF) != 0U)  append_token(reason, &n, "PIN.");

    /* 只有异常复位才记快照；纯上电/NRST 不记，否则每次烧录都会占一个槽位。 */
    if ((csr & (CSR_BORRSTF | CSR_IWDGRSTF | CSR_WWDGRSTF | CSR_SFTRSTF)) != 0U) {
        static const char hex[] = "0123456789ABCDEF";
        append_token(reason, &n, " ");
        for (int shift = 28; shift >= 0 && n + 1U < FAULTLOG_REASON_MAX; shift -= 4) {
            reason[n++] = hex[(csr >> shift) & 0xFU];
        }
        reason[n] = 0;
        faultlog_write(ms, 0xFFFFU, reason);   /* phase 0xFFFF = 复位标记 */
    }

    RCC->CSR |= CSR_RMVF;                       /* 清标志，只记一次 */
}

void faultlog_write(uint32_t ms, uint32_t phase, const char *reason)
{
    static fault_record_t rec;             /* static: 2 KB 不进栈 */

    unsigned slot = faultlog_count();
    if (slot >= FAULTLOG_SLOTS) {
        /* 写满才回收。只擦扇区 5，配置区在扇区 11 不受影响。 */
        if (!erase_log_sector()) return;
        slot = 0U;
    }

    rec.magic = FAULTLOG_MAGIC;
    rec.ms = ms;
    rec.phase = phase;
    rec.crc = 0U;
    for (unsigned i = 0U; i < FAULTLOG_REASON_MAX; i++) rec.reason[i] = 0;
    if (reason != NULL) {
        for (unsigned i = 0U; i + 1U < FAULTLOG_REASON_MAX && reason[i] != 0; i++) {
            rec.reason[i] = reason[i];
        }
    }

    /* 取日志历史环的最后 FAULTLOG_TEXT_MAX 字节，按时间顺序排好。 */
    const uint32_t head = g_log_history_head;
    uint32_t len = g_log_history_total < FAULTLOG_TEXT_MAX
                       ? g_log_history_total : FAULTLOG_TEXT_MAX;
    if (len > LOG_HISTORY_SIZE) len = LOG_HISTORY_SIZE;
    rec.len = len;
    for (uint32_t i = 0U; i < len; i++) {
        const uint32_t src = (head + LOG_HISTORY_SIZE - len + i) % LOG_HISTORY_SIZE;
        rec.text[i] = g_log_history[src];
    }
    rec.crc = crc_record(&rec);

    /* 半字编程要求偶数长度，record 已是 2092 B（偶数）。 */
    (void)program(FAULTLOG_ADDR + slot * sizeof(fault_record_t), &rec, sizeof(rec));
}
