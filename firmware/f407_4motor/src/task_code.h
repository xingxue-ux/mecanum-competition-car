#ifndef TASK_CODE_H
#define TASK_CODE_H
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#define TASK_LENGTH 15
typedef struct {
    uint8_t color, process_slot, store_slot; /* all 1..3 */
} load_t;
typedef struct {
    load_t batch[2][3]; /* each row stays in pick order */
} task_code_t;
bool task_parse(const char *s, size_t len, task_code_t *out);
/* STM32 and ESP32 share these functions. Pass complete lines WITHOUT CR/LF. */
bool scan_reply_format(char out[34], uint32_t id, const char code[TASK_LENGTH+1]);
bool scan_reply_parse(const char *line, uint32_t expected_id, task_code_t *out);
#endif
