/* Model the X42S UART at its public firmware interface; no motor or STM32 needed. */
#include "stepper.h"
#include "config.h"
#include "uart.h"
#include <assert.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

static cfg_t cfg;
static uint32_t tick, rx_tick;
static uint8_t rx[64], rx_head, rx_tail, flags, drop, drop_once;
static unsigned moves, stops, disables;
static bool info_only;
static int32_t pos;
static uint16_t current, drive_limit = 1400;
static char status[256];
static bool saved, write_failure;
static lift_checkpoint_t checkpoint;
static int32_t move_pulses;
bool config_lift_read(lift_checkpoint_t *out)
{
    if (!saved) return false;
    *out = checkpoint;
    return true;
}
bool config_lift_write(const lift_checkpoint_t *point)
{
    if (write_failure) return false;
    saved = point != NULL;
    if (point) checkpoint = *point;
    return true;
}

cfg_t *config_get(void) { return &cfg; }
uint32_t millis(void) { return tick; }
uint32_t uart_rx_last_tick(uart_id_t id) { (void)id; return rx_tick; }
void uart_init(uart_id_t id, uint32_t baud) { assert(id==ZDT_UART && baud==115200); }
bool uart_read_byte(uart_id_t id, uint8_t *v)
{
    assert(id==ZDT_UART);
    if (rx_head==rx_tail) return false;
    *v = rx[rx_tail++];
    return true;
}
void log_printf(const char *fmt,...)
{
    va_list ap;
    va_start(ap,fmt);
    vsnprintf(status,sizeof(status),fmt,ap);
    va_end(ap);
}
void uart_write(uart_id_t id, const uint8_t *tx, uint32_t n)
{
    assert(id==ZDT_UART && tx[0]==1 && tx[n-1]==0x6b);
    if (info_only) assert(tx[1]==0x42 || tx[1]==0x22 || tx[1]==0x3d);
    uint8_t p[33] = {1,tx[1],2};
    unsigned len = 4;
    switch (tx[1]) {
    case 0x22: assert(n==3); len=18; p[2]=3; break;
    case 0x3d: assert(n==3); p[2]=0x11; break;
    case 0x42:
        len=33; p[2]=33; p[3]=21; p[4]=0x19; p[5]=2; p[9]=16;
        p[14]=drive_limit>>8; p[15]=(uint8_t)drive_limit; p[22]=1; p[23]=1;
        break;
    case 0x45:
        assert(tx[2]==0x66 && tx[3]==0);
        drive_limit=(uint16_t)((tx[4]<<8)|tx[5]); break;
    case 0x27: len=5; p[2]=current>>8; p[3]=(uint8_t)current; break;
    case 0x3a: p[2]=flags; break;
    case 0x36: {
        uint32_t mag=pos<0?(uint32_t)-pos:(uint32_t)pos;
        len=8; p[2]=pos<0; p[3]=mag>>24; p[4]=mag>>16; p[5]=mag>>8; p[6]=mag;
        break;
    }
    case 0xf3:
        if (tx[3]) flags|=1; else { flags&=~1U; disables++; }
        break;
    case 0xfd:
        assert((flags&1) && drive_limit<=(cfg.step_limit_ma ? cfg.step_limit_ma : 1000) && n==13);
        /* 4-byte magnitude: the drive accepts the whole stroke in one command. */
        move_pulses = (tx[2] ? -1 : 1) * (int32_t)(((uint32_t)tx[6]<<24) |
                                                   ((uint32_t)tx[7]<<16) |
                                                   ((uint32_t)tx[8]<<8) | tx[9]);
        assert(tx[10]==2 && tx[11]==0); /* from actual position, immediate */
        moves++; break;
    case 0xfe: stops++; break;
    default: assert(0);
    }
    rx_tick=tick; rx_tail=rx_head=0;
    if (drop_once==tx[1]) { drop_once=0; return; }
    if (drop==tx[1]) return;
    p[len-1]=0x6b;
    memcpy(rx,tx,n); /* transceiver local echo */
    memcpy(rx+n,p,len); rx_head=(uint8_t)(n+len);
}
static void advance(int ms)
{
    for (int i=0; i<ms; ++i) { tick++; stepper_poll(); }
}
static void expect_fault(const char *why)
{
    stepper_report();
    assert(strstr(status,why) && !(flags&1) && !stepper_busy());
    assert(!stepper_move(3200,30));
    current=0; flags=0; drop=0;
    stepper_reset();
    advance(200);
    stepper_report();
    assert(strstr(status,"fault=none"));
}
static void test_camera_lift(void)
{
    stepper_reset(); advance(200);
    unsigned before = moves;
    flags = 0;
    pos = -8707421;
    cfg.step_limit_ma = 0;
    drive_limit = 1000;
    assert(stepper_prepare_camera()); advance(180);
    expect_fault("HEIGHT_UNSET");
    assert(!stepper_mark_height(27985) && stepper_mark_height(27484));
    advance(120);
    assert(saved && checkpoint.offset == 0 && checkpoint.position == pos);
    assert(stepper_prepare_camera()); advance(180);
    assert(stepper_camera_ready() && moves == before && !(flags&1));

    /* +-0.5 mm deadband: 0.3 mm off is still "at the camera height". */
    pos += 3*65536/10;
    assert(stepper_prepare_camera()); advance(180);
    assert(stepper_camera_ready() && moves == before && !(flags&1));
    pos -= 3*65536/10;

    /* The driver lost its count while the slide stayed at rest. */
    pos = 0;
    assert(stepper_prepare_camera()); advance(180);
    assert(stepper_camera_ready() && moves == before);
    cfg.step_limit_ma = 1000;
    assert(stepper_move(16000,60)); advance(150);
    assert(move_pulses == 16000 && saved);   /* the record survives the move */
    pos = 5*65536; flags |= 2; advance(350);
    assert(saved && checkpoint.offset == -5*65536 && !stepper_busy());
    pos = 0;
    assert(stepper_prepare_camera()); advance(150);
    assert(move_pulses == -16000 && !stepper_camera_ready());
    pos = -5*65536; flags |= 2; advance(350);
    assert(saved && stepper_camera_ready() && checkpoint.offset == 0);

    assert(stepper_mark_height(27984)); advance(80);
    assert(stepper_prepare_camera()); advance(150);
    assert(move_pulses == 16000);
    pos = 0; flags |= 2; advance(350);
    assert(stepper_camera_ready() && saved);

    /* The whole 12 mm correction leaves as one command; no 10 mm segmentation. */
    assert(stepper_mark_height(26284)); advance(80);
    assert(stepper_prepare_camera()); advance(150);
    assert(move_pulses == -38400);
    pos -= 12*65536; flags |= 2; advance(600);
    assert(stepper_camera_ready() && saved && checkpoint.offset == 0);

    /* A move that faulted leaves the record valid and the slide elsewhere:
     * drive back to the recorded height instead of demanding a fresh mark. */
    pos += 65536;
    assert(stepper_prepare_camera()); advance(150);
    assert(move_pulses == -3200 && !stepper_camera_ready());
    pos -= 65536; flags |= 2; advance(400);
    assert(stepper_camera_ready() && saved);

    /* A failed save at the end of a lift still trips HEIGHT_FLASH. */
    assert(stepper_mark_height(27384)); advance(80);
    write_failure = true;
    before = moves;
    assert(stepper_prepare_camera()); advance(150);
    assert(moves == before + 1);
    pos -= 65536; flags |= 2; advance(400);
    expect_fault("HEIGHT_FLASH");
    write_failure = false;
    assert(stepper_prepare_camera()); advance(150);
    stepper_stop(); advance(200);
    assert(saved && !stepper_camera_ready());
    assert(stepper_prepare_camera()); advance(180);
    assert(stepper_camera_ready());

    /* No 10 mm cap: a single command may cover the whole stroke. */
    flags = 0;
    pos = 0;
    before = moves;
    assert(!stepper_move(STEPPER_MAX_PULSES + 1, 60) &&
           !stepper_move(-STEPPER_MAX_PULSES - 1, 60) &&
           !stepper_move(3200, 0) &&
           !stepper_move(3200, STEPPER_DEFAULT_RPM + 1));
    assert(stepper_move(416000, 120)); advance(200);
    assert(moves == before + 1 && move_pulses == 416000 && (flags & 1));
    pos = (int32_t)(416000LL * 65536 / 3200); flags |= 2; advance(500);
    stepper_report();
    assert(!stepper_busy() && !(flags & 1) && strstr(status, "fault=none"));
    assert(stepper_move(-416000, 120)); advance(200);
    assert(move_pulses == -416000 && (flags & 1));
    pos = 0; flags |= 2; advance(500);
    stepper_report();
    assert(!stepper_busy() && strstr(status, "fault=none"));
    puts("PASS: camera height, reboot, both directions, one-shot trim, failed save, interrupted lift");
}

int main(void)
{
    drop=0x3a;
    stepper_init(); advance(250);
    stepper_report();
    assert(!stepper_ready() && strstr(status,"OFF_UNCONFIRMED"));
    drop=0;
    advance(600);
    assert(stepper_ready());
    assert(moves==0 && stops && disables && !stepper_move(3200,30));
    info_only=true;
    assert(stepper_info() && stepper_busy() && !stepper_info());
    advance(150);
    assert(!stepper_busy() && strstr(status,"EN=1 STP=0 DIR=1 DIR_OUT=0"));
    drop=0x22;
    assert(stepper_info()); advance(200);
    assert(!stepper_busy() && strstr(status,"no valid reply cmd=0x22"));
    assert(!moves && !(flags&1) && drive_limit==1400);
    info_only=false; drop=0;
    cfg.step_limit_ma=600;
    assert(stepper_move(3200,30)); advance(180);
    assert(moves==1 && drive_limit==600 && flags&1);
    flags|=2; /* false "arrived" with a stationary encoder */
    advance(550);
    expect_fault("NO_ENCODER_PROGRESS");

    assert(stepper_move(3200,30)); advance(140);
    current=700; advance(160);
    expect_fault("PHASE_OVERCURRENT");

    drop=0xfd; assert(stepper_move(3200,30)); advance(500);
    assert(moves==3); /* no duplicate move on a lost ACK */
    expect_fault("RS485_OR_ACK");

    /* A single lost read-only position reply is retried without stopping motion. */
    stepper_report();
    assert(strstr(status,"retries=0"));
    drop_once=0x36; assert(stepper_move(3200,30)); advance(300);
    stepper_report();
    assert(!strstr(status,"fault=RS485_OR_ACK") && strstr(status,"retries=1"));
    assert(moves==4 && stepper_busy());
    advance(600);
    expect_fault("NO_ENCODER_PROGRESS"); /* no position feedback was injected */

    /* Repeated loss of a read-only reply still latches and disables. */
    drop=0x36; assert(stepper_move(-3200,30)); advance(700);
    stepper_report();
    assert(moves==4); /* failed during position read, before ST_MOVE */
    assert(strstr(status,"retries=3")); /* one earlier + two exhausted here */
    expect_fault("RS485_OR_ACK");

    assert(stepper_move(-3200,30)); advance(150);
    pos=-65536; flags|=2; advance(200);
    stepper_report();
    assert(strstr(status,"fault=none") && !(flags&1) && !stepper_busy());

    flags=4; assert(stepper_move(3200,30)); advance(200);
    expect_fault("DRIVER_FAULT_OR_LIMIT");

    /* Replay the measured 1 mm move. A stable +98 counts is acceptable. */
    pos=6643;
    assert(stepper_move(3200,30)); advance(150);
    pos=72277; flags|=2; advance(30);
    assert(stepper_busy());
    advance(160); stepper_report();
    assert(!stepper_busy() && !(flags&1) && strstr(status,"fault=none"));
    assert(strstr(status,"start=6643 target=72179"));

    /* Ignore an early reached bit while still drifting through the window. */
    flags=0;
    assert(stepper_move(-3200,30)); advance(150);
    flags|=2;
    for(int delta=240; delta>=-240; delta-=80) {
        pos=6741+delta; advance(28); assert(stepper_busy());
    }
    flags=1; pos=6741; advance(80); assert(stepper_busy());
    flags=3; advance(180); stepper_report();
    assert(!stepper_busy() && !(flags&1) && strstr(status,"fault=none"));

    flags=0; assert(stepper_move(8,10)); advance(150);
    flags|=2; advance(550); /* a stationary 8-pulse move must still fail */
    expect_fault("NO_ENCODER_PROGRESS");
    assert(stepper_move(3200,30)); advance(150);
    pos+=65536+257; flags|=2; advance(700);
    expect_fault("NO_ENCODER_PROGRESS");
    assert(stepper_move(-3200,30)); advance(150);
    /* The drive never raises "reached", but the encoder agrees with the
     * target and the slide stays motionless: finish instead of stalling. */
    pos-=65536; advance(700);
    stepper_report();
    assert(!stepper_busy() && !(flags&1) && strstr(status,"fault=none"));

    /* Mid-move RS485 loss: stop/disable is confirmed first; after the link
     * returns, the firmware reads actual position and moves only the remainder. */
    drop=0; drop_once=0; flags=0; current=0; pos=0;
    unsigned before_recover=moves;
    assert(stepper_move(3200,30));
    advance(150+60+50); /* receive/verify config, enable, issue MOVE */
    assert(moves==before_recover+1 && stepper_busy());
    pos=40000;
    drop=0x36;
    int guard=0;
    do { advance(1); stepper_report(); } while(!strstr(status,"fault=RS485_OR_ACK") && ++guard<1000);
    assert(strstr(status,"fault=RS485_OR_ACK"));
    /* Driver may still have been moving during the failed status reads. */
    pos=40000;
    drop=0;               /* link comes back during shutdown/recovery */
    advance(500);
    stepper_report();
    assert(strstr(status,"fault=none") && strstr(status,"auto=1") && stepper_busy());
    assert(moves==before_recover+2); /* one original, one remainder-only resume */
    assert(strstr(status,"start=40000 target=65538"));
    pos=65538; flags|=2; advance(220);
    stepper_report();
    assert(!stepper_busy() && strstr(status,"fault=none") && strstr(status,"auto=1"));

    /* If the link remains down through the bounded reconnect attempts, it
     * stays latched and never emits another motion command. */
    stepper_reset(); advance(200);
    flags=0; pos=0; drop=0; drop_once=0;
    before_recover=moves;
    assert(stepper_move(3200,30));
    advance(260);
    assert(moves==before_recover+1);
    pos=12345;
    drop=0x36;
    guard=0;
    do { advance(1); stepper_report(); } while(!strstr(status,"fault=RS485_OR_ACK") && ++guard<1000);
    assert(strstr(status,"fault=RS485_OR_ACK"));
    advance(2200); /* keep read position replies lost through all reconnect tries */
    stepper_report();
    assert(strstr(status,"state=latched") && strstr(status,"fault=RS485_OR_ACK"));
    assert(!stepper_busy() && moves==before_recover+1);
    drop=0;
    test_camera_lift();
    puts("PASS: startup, current cap, stall, overcurrent, lost ACK, timeout, signed moves, settling and fault reset");
}
