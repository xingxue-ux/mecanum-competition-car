#include "task_code.h"
#include <stdio.h>
#include <string.h>

bool task_parse(const char *s, size_t len, task_code_t *out)
{
    if (!s || len != TASK_LENGTH) return false;
    const char separator = s[3];
    if (separator != '+' && separator != '-') return false;
    for (unsigned g=0; g<4; g++) {
        unsigned seen = 0;
        if (g && s[g*4-1] != separator) return false;
        for (unsigned i=0; i<3; i++) {
            char c = s[g*4+i];
            if (c<'1' || c>'3') return false;
            seen |= 1u << (c-'1');
        }
        if (seen != 7) return false;
    }
    if (!out) return true;
    uint8_t base[4] = {0};
    for (unsigned batch=0; batch<2; batch++) {
        for (unsigned i=0; i<3; i++) {
            load_t *item = &out->batch[batch][i];
            item->color = s[8*batch+i]-'0';
            item->process_slot = s[8*batch+4+i]-'0';
            if (!batch) base[item->color] = item->process_slot;
            item->store_slot = base[item->color];
        }
    }
    return true;
}

static uint16_t crc16(const char *s, size_t n)
{
    uint16_t crc = 0xffff;
    for (size_t i=0; i<n; i++) {
        crc ^= (uint16_t)(uint8_t)s[i] << 8;
        for (int j=0; j<8; j++)
            crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0));
    }
    return crc;
}

bool scan_request_parse(const char *s, uint32_t *id)
{
    if (!s || !id || strlen(s)!=14 || memcmp(s,"@SCAN ",6)) return false;
    uint32_t n=0;
    for (int i=6; i<14; i++) {
        char c=s[i];
        if (c>='0' && c<='9') n = n*16 + (c-'0');
        else if (c>='A' && c<='F') n = n*16 + (c-'A'+10);
        else return false;
    }
    *id=n;
    return true;
}

bool scan_reply_format(char out[34], uint32_t id, const char code[TASK_LENGTH+1])
{
    if (!task_parse(code,TASK_LENGTH,NULL) || code[TASK_LENGTH]) return false;
    int n = snprintf(out,34,"@QR %08lX %s",(unsigned long)id,code);
    if (n != 28) return false;
    return snprintf(out+n,6," %04X",(unsigned)crc16(out,28))==5;
}

bool scan_reply_parse(const char *line, uint32_t expected_id, task_code_t *out)
{
    if (!line || strlen(line)!=33) return false;
    char code[TASK_LENGTH+1], canonical[34];
    memcpy(code,line+13,TASK_LENGTH);
    code[TASK_LENGTH]=0;
    if (!scan_reply_format(canonical,expected_id,code) || strcmp(canonical,line)) return false;
    return task_parse(code,TASK_LENGTH,out);
}
