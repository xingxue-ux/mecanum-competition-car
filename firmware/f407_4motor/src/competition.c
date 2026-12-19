#include "competition.h"
#include "clock.h"
#include "log.h"
#include <string.h>

static char code[TASK_LENGTH+1];
static task_code_t task;
static bool waiting;
static uint32_t ticket, started, last_sent;

enum { SCAN_TIMEOUT_MS = 20000, SCAN_RETRY_MS = 2000 };

static void send_scan_request(void)
{
    log_printf("\r\n@SCAN %08lX\r\n",(unsigned long)ticket);
    last_sent=millis();
}

bool competition_action(const task_code_t *plan, unsigned index, action_t *out)
{
    if (index>=ACTION_COUNT || !plan || !out) return false;
    unsigned batch=index/12, pos=index%3;
    operation_t op=(operation_t)((index/3)%4);
    load_t item=plan->batch[batch][pos];
    if (!item.color || item.color>3 || !item.process_slot || item.process_slot>3 ||
        !item.store_slot || item.store_slot>3) return false;
    static const char *const tra[]={"","TRA1","TRA2","TRA3"};
    bool stack=batch && op==PLACE_STORE;
    *out=(action_t){
        .batch=batch+1, .tray=pos+1, .color=item.color, .op=op, .stack=stack,
        .slot=op==PICK_RAW?0:(op==PLACE_STORE?item.store_slot:item.process_slot),
        .vision=(op==PICK_RAW || op==PICK_PROCESS || stack)?tra[item.color]:"YOLO"
    };
    return true;
}

bool competition_scan_pending(void)
{
    if (!waiting) return false;
    uint32_t now=millis();
    if (now-started>=SCAN_TIMEOUT_MS) {
        waiting=false;
        return false;
    }
    if (now-last_sent>=SCAN_RETRY_MS) send_scan_request();
    return waiting;
}

bool competition_scan(void)
{
    if (competition_scan_pending()) return false;
    code[0]=0;
    waiting=true;
    started=last_sent=millis();
    ticket+=started+1;
    send_scan_request();
    return true;
}

void competition_cancel(void)
{
    waiting=false;
    code[0]=0;
}

bool competition_get_task(task_code_t *out)
{
    if (!code[0] || !out) return false;
    *out=task;
    return true;
}

void competition_receive(const char *line)
{
    if (!competition_scan_pending() || !scan_reply_parse(line,ticket,&task)) {
        log_printf("[QR] REJECT\r\n");
        return;
    }
    waiting=false;
    memcpy(code,line+13,TASK_LENGTH);
    code[TASK_LENGTH]=0;
    competition_report();
}

void competition_report(void)
{
    if (!code[0]) {
        log_printf("[QR] %s\r\n",competition_scan_pending()?"WAIT":"NO_CODE");
        return;
    }
    log_printf("[QR] %s\r\n",code);
    for (unsigned b=0;b<2;b++) {
        const load_t *p=task.batch[b];
        log_printf("[QR] batch=%u color=%u%u%u process=%u%u%u store=%u%u%u\r\n",
            b+1,p[0].color,p[1].color,p[2].color,
            p[0].process_slot,p[1].process_slot,p[2].process_slot,
            p[0].store_slot,p[1].store_slot,p[2].store_slot);
    }
}

void competition_preview(void)
{
    static const char *const name[]={"RAW>TRAY","TRAY>PROCESS","PROCESS>TRAY","TRAY>STORE"};
    if (!code[0]) { competition_report(); return; }
    for (unsigned i=0; i<ACTION_COUNT; i+=3) {
        action_t a[3];
        for (unsigned j=0; j<3; j++)
            if (!competition_action(&task,i+j,&a[j])) return;
        log_printf("[PLAN] %u %s c=%u%u%u slot=%u%u%u %s %s %s\r\n",
                   a[0].batch,a[0].stack?"TRAY>STACK":name[a[0].op],
                   a[0].color,a[1].color,a[2].color,a[0].slot,a[1].slot,a[2].slot,
                   a[0].vision,a[1].vision,a[2].vision);
    }
}
