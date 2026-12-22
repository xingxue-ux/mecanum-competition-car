/* Host test. Simulated USART3 and monotonic millisecond counter. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <stdarg.h>
#include "competition.h"
#include "k230.h"
#include "uart.h"

static char sent[128], logline[256];
static const char *input="";
static uint32_t tick,drops,rx_time;
uint32_t millis(void) { return tick; }
uint32_t uart_rx_last_tick(uart_id_t id) { assert(id==UART_ID_USART3); return rx_time; }
uint32_t uart_rx_drop_count(uart_id_t id) { assert(id==UART_ID_USART3); return drops; }
void uart_init(uart_id_t id,uint32_t baud) { assert(id==UART_ID_USART3 && baud==115200); }
void uart_rx_clear(uart_id_t id)
{
    assert(id == UART_ID_USART3 || id == UART_ID_USART2);
    input = "";
}
void uart_write_str(uart_id_t id,const char *s)
{
    assert(id==UART_ID_USART3 && strlen(s)<sizeof(sent));
    strcpy(sent,s);
}
bool uart_read_byte(uart_id_t id,uint8_t *out)
{
    assert(id==UART_ID_USART3);
    if (!*input) return false;
    *out=(uint8_t)*input++;
    return true;
}
void motion_get_pose(int32_t *x,int32_t *y,int32_t *d) { *x=100; *y=250; *d=-900; }
void log_printf(const char *fmt,...)
{
    va_list args;
    va_start(args,fmt);
    vsnprintf(logline,sizeof(logline),fmt,args);
    va_end(args);
}
static void feed(const char *text)
{
    rx_time=tick;
    input=text;
    do k230_poll(); while (*input);
}
static void test_zones(void)
{
    drops = 0;
    k230_init();
    assert(k230_zone_sequence() == 0 && !k230_zone());
    assert(!k230_ready() && !k230_zone_begin());
    feed("READY\n");
    assert(k230_ready());
    assert(!k230_zone());
    feed("OK BLACK\n");
    assert(!k230_zone());
    feed("LEFT\n");
    assert(k230_zone() == 2);
    uint32_t sequence = k230_zone_sequence();
    feed("OK BLACK\n");
    assert(k230_zone_sequence() == sequence && k230_zone() == 2);
    feed("RIGHT\n");
    assert(k230_zone() == 1 && k230_zone_sequence() > sequence);
    feed("LEFT\nRIGHT\n");
    assert(!k230_zone() && k230_state() == K_IDLE);
    feed("RIGHT\n");
    assert(k230_zone() == 1);
    assert(k230_zone_begin());
    ++drops;
    feed("RIGHT\n");
    assert(!k230_zone());
    feed("BAD_VALUE\n");
    assert(!k230_zone());
    k230_zone_end();
    feed("READY\n");
    assert(!k230_zone());
    assert(!k230_request("START"));
    assert(k230_request("STOP"));
    feed("OK STOP\n");
    assert(k230_state() == K_IDLE);
}

static void test_requested_zones(void)
{
    tick = 100;
    k230_init();
    assert(!k230_zone_begin());
    feed("READY\n");
    feed("LE");
    assert(k230_zone_begin() && !strcmp(sent,"START 00000065\n"));
    assert(!k230_zone_begin());
    uint32_t seq = k230_zone_sequence();
    feed("LEFT\nRIGHT\nZONE 00000064 LEFT\n");
    assert(k230_zone_sequence() == seq && !k230_zone());
    feed("ZONE 00000065 RI");
    assert(k230_zone_sequence() == seq);
    feed("GHT\r\n");
    assert(k230_zone() == 1 && k230_zone_sequence() == seq + 1);
    k230_zone_end();
    assert(k230_zone_begin() && !strcmp(sent,"START 00000066\n"));
    feed("ZONE 00000066 LEFT\n");
    assert(k230_zone() == 2);
    k230_zone_end();
    assert(k230_zone_begin());
    k230_zone_end();
    assert(!strcmp(sent,"STOP\n"));
    assert(k230_zone_begin());
    feed("ZONE 00000067 LEFT\n");
    assert(!k230_zone());
    feed("ZONE 00000068 LEFT\nZONE 00000068 RIGHT\n");
    assert(!k230_zone());
    k230_zone_end();
    assert(k230_zone_begin());
    seq = k230_zone_sequence();
    feed("ZONE 00000069 UNKNOWN\nZONE 00000069 LEFT\n");
    assert(k230_zone_sequence() != seq && !k230_zone());
    k230_zone_end();
    assert(k230_zone_begin());
    ++drops;
    feed("\nZONE 0000006A LEFT\n");
    assert(!k230_zone());
    k230_zone_end();
    puts("PASS: requested zones, stale replies, cancellation, conflicts, invalid data");
}

static void test_camera(void)
{
    k230_sample_t s;
    k230_init();
    feed("READY\nCMD: TRA1/TRA2/TRA3 -> color ; YOLO -> target ; STOP\nBAD_LINE\n");
    assert(k230_ready());
    assert(!sent[0] && !k230_request("TRA") && !k230_request("TRA4") && !k230_request("S"));
    assert(k230_request("TRA2") && !strcmp(sent,"TRA2\n"));
    feed("COLOR 2 MOVE -12.5 8.0 STOP\nOK TRA1\n");
    assert(!k230_latest(&s) && k230_state()==K_WAIT_TRA);
    feed("OK TRA2\r\nCOLOR 2 MOVE -12.5 8.0 MOVING\n");
    assert(!k230_latest(&s));
    feed("COLOR 2 MOVE -12.");
    assert(!k230_latest(&s));
    feed("5 8.0 STOP\r\nINFO conf=0.89 cx=160 cy=160 w=175 h=90\n");
    assert(k230_latest(&s) && s.dx10==-125 && s.dy10==80 && s.color==2);
    feed("COLOR 2 MOVE 1 2 GRAB\n");
    assert(k230_latest(&s) && s.grab_ready && !s.moving);
    tick+=301;
    assert(!k230_latest(&s));
    input="COLOR 2 MOVE 0 0 STOP\n";
    k230_poll(); /* foreground was blocked while this sample waited in the ring */
    assert(!k230_latest(&s));
    feed("COLOR 3 MOVE 1 1 STOP\nCOLOR 2 MOVE 1.09 2 STOP\nCOLOR 2 MOVE 1 1 STOP!\n");
    assert(!k230_latest(&s));
    feed("COLOR 2 MOVE -0.1 0.0 STOP\n");
    assert(k230_latest(&s) && s.dx10==-1);
    feed("NO_TARGET\n");
    assert(!k230_latest(&s) && k230_state()==K_TRACK);
    assert(k230_request("STOP") && !strcmp(sent,"STOP\n"));
    feed("COLOR 2 MOVE 1 1 STOP\nOK STOP\n");
    assert(k230_state()==K_IDLE && !k230_latest(&s));
    assert(k230_request("YOLO") && !strcmp(sent,"YOLO\n"));
    assert(!k230_request("TRA1"));
    tick+=3100;
    feed("MOVE -8.0 3.5\nINFO demo\n");
    assert(k230_latest(&s) && s.dx10==-80 && s.dy10==35 && !s.color);
    assert(k230_request("YOLO"));
    feed("COARSE 2 -8.0 3.5\n");
    assert(k230_latest(&s) && s.color==2 && s.coarse && s.dx10==-80 && s.dy10==35);
    assert(k230_request("YOLO"));
    feed("CENTER 3 0.0 -2.5\n");
    assert(k230_latest(&s) && s.color==3 && !s.coarse && s.dy10==-25);
    assert(k230_request("YOLO"));
    feed("COARSE 0 1 2\n");
    assert(k230_state()==K_WAIT_YOLO && !k230_latest(&s));
    feed("NO_TARGET\n");
    assert(k230_request("YOLO") && !k230_latest(&s));
    feed("MOVE 12.0 2.0 STOP\nMOVE -1 0.01\nMOVE nan 1\nMOVE 999999999999 0\n");
    assert(!k230_latest(&s));
    tick+=6501;
    feed("MOVE 1 2\n");
    assert(k230_state()==K_FAULT && !k230_latest(&s) && !k230_request("YOLO"));
    assert(k230_request("STOP"));
    feed("OK STOP\n");
    assert(k230_request("YOLO"));
    feed("ERR_MODEL\n");
    assert(k230_state()==K_FAULT);
    feed("READY\n");
    assert(k230_request("TRA3"));
    feed("OK TRA3\nCOLOR 3 MOVE 2.5 3 STOP\n");
    assert(k230_latest(&s));
    drops++;
    assert(!k230_latest(&s));
    feed("COLOR 3 MOVE 2.5 3 STOP\n");
    assert(k230_state()==K_FAULT && !k230_latest(&s));
    feed("POSE\r\n");
    assert(!strcmp(sent,"POSE 100 250 -900\r\n"));
    puts("PASS: K230 framing, commands, units, STOP vs MOVING, stale data, timeouts, drops");
}
static const char *example="132+231+213+132";
static void test_plan(void)
{
    const char *orders[]={"123","132","213","231","312","321"};
    task_code_t plus_task, minus_task;
    assert(task_parse("132+231+213+132",15,&plus_task));
    assert(task_parse("132-231-213-132",15,&minus_task));
    assert(!memcmp(&plus_task,&minus_task,sizeof plus_task));
    for (unsigned n=0;n<1296;n++) {
        char text[16];
        snprintf(text,sizeof(text),"%s+%s+%s+%s",orders[n%6],orders[n/6%6],orders[n/36%6],orders[n/216]);
        task_code_t task;
        assert(task_parse(text,15,&task));
        action_t a;
        for (unsigned i=0;i<24;i++) {
            assert(competition_action(&task,i,&a));
            unsigned b=i/12, pos=i%3, op=i/3%4;
            unsigned color=text[b*8+pos]-'0';
            assert(a.batch==b+1 && a.color==color && a.tray==pos+1 && a.op==op);
            assert(a.stack==(i>=21));
            if (!op) assert(!a.slot);
            else if (op<3) assert(a.slot==text[b*8+4+pos]-'0');
            else {
                unsigned j=0;
                while (j<3 && color!=(unsigned)(text[j]-'0')) j++;
                assert(j<3 && a.slot==text[4+j]-'0');
            }
            if (op==0 || op==2 || a.stack) assert(!strncmp(a.vision,"TRA",3) && a.vision[3]=='0'+(int)color);
            else assert(!strcmp(a.vision,"YOLO"));
        }
        assert(!competition_action(&task,24,&a));
    }
    assert(!task_parse("123+123",7,NULL));
    assert(!task_parse("132+221+213+132",15,NULL));
    assert(!task_parse("123+231/213+132",15,NULL));
    assert(!task_parse("123+231-213+132",15,NULL));
    assert(!task_parse("123+231+213+13S",15,NULL));
    puts("PASS: 1296 task codes x 24 actions, plus/minus separators and same-color stacking");
}
static void test_bridge(void)
{
    task_code_t task;
    char packet[34];
    assert(scan_reply_format(packet,0xabc123,"123-132-231-321"));
    assert(scan_reply_parse(packet,0xabc123,&task));
    assert(task.batch[0][0].color==1 && task.batch[0][0].process_slot==1);
    assert(competition_scan() && !competition_scan());
    assert(!competition_get_task(&task));
    competition_receive("123+123");
    assert(!competition_get_task(&task));
    competition_receive(example);
    assert(competition_get_task(&task));
    assert(strstr(logline,"color=213 process=132 store=123"));
    competition_preview();
    assert(strstr(logline,"TRAY>STACK c=213 slot=123 TRA2 TRA1 TRA3"));
    assert(competition_scan());
    assert(!competition_get_task(&task));
    tick+=30001;
    competition_receive(example);
    assert(!competition_get_task(&task));
    puts("PASS: ADL615H task parsing, preview and scan-window timeout");
}
int main(void) { test_plan(); test_bridge(); test_camera(); test_zones(); test_requested_zones(); }
