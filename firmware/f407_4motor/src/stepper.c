/* X42S Emm5.0, address 1, fixed 6B checksum, auto-direction RS485.
 * One outstanding request. Movement is never retried, including on lost ACK.
 * Angle feedback is independent of the driver's "reached" and "stall" bits. */
#include "stepper.h"
#include "uart.h"
#include "clock.h"
#include "config.h"
#include "log.h"
#include <string.h>
#include <stdlib.h>

/* Allow slow screw moves and delayed X42S completion replies up to 60 s. */
#define MOVE_COMPLETION_TIMEOUT_MS 60000U

typedef enum {
    ST_IDLE, ST_CONFIG, ST_LIMIT, ST_VERIFY_LIMIT, ST_STATUS, ST_CURRENT, ST_POSITION, ST_ENABLE,
    ST_MOVE, ST_MONITOR, ST_STOP, ST_DISABLE, ST_CHECK_OFF, ST_LATCHED,
    ST_RECOVER_STATUS, ST_RECOVER_POSITION,
    ST_MARK, ST_RECHECK, ST_INFO_CFG, ST_INFO_HOME, ST_INFO_IO
} phase_t;
static phase_t phase;
static const char *fault;
static uint8_t tx[16], rx[64], tx_len, rx_len, expected;
static bool waiting, running, reset_requested, energized;
static bool startup_check;
static uint32_t sent, delay_start, delay_ms_next, started, last_progress, timeout_ms;
static int32_t pulses;
static int64_t position, target, best_error;
static int64_t start_position, settle_anchor, tolerance;
static uint8_t settled;
static bool in_band;
static uint32_t band_start;
static uint16_t speed, limit_ma, actual_ma;
static uint8_t flags;
/* Camera height deadband is +-0.5 mm: focus and framing do not care about a
 * few tenths of a millimetre, and a wide band keeps the lift from chasing
 * counts it cannot repeat. */
enum { CAMERA_HEIGHT_100 = 27484, COUNTS_MM = 65536, PULSES_MM = 3200,
       CAMERA_TOLERANCE = COUNTS_MM / 2, CAMERA_MAX_MA = 1000 };
static bool camera_move, camera_ready, tracking_height, segment_done;
static bool camera_from_saved;
static int64_t camera_position;
static int32_t mark_height;
/* A read-only telemetry frame may be dropped without invalidating motion.
 * Retry only these idempotent queries; never retry MOVE/ENABLE/LIMIT writes. */
#define IO_RETRY_LIMIT   2U
#define IO_RETRY_DELAY_MS 4U
static uint8_t io_retry_count;
static uint32_t io_retries_total;
/* After a mid-move RS485 timeout the drive is stopped and disabled first.
 * Only a confirmed-disabled, responding driver may be asked to finish the
 * remaining relative distance. Writes are never blindly replayed. */
#define RECOVER_INITIAL_DELAY_MS 60U
#define RECOVER_RETRY_MS         25U
#define RECOVER_MAX_ATTEMPTS      8U
#define AUTO_RESUME_MAX           3U
#define RESUME_MAX_RPM           60U
static bool auto_resume_eligible;
static uint8_t recover_attempts, auto_resume_count;

static uint16_t be16(const uint8_t *p) { return (uint16_t)((p[0]<<8) | p[1]); }

static void schedule(phase_t next, uint32_t delay)
{
    phase = next;
    waiting = false;
    delay_start = millis();
    delay_ms_next = delay;
}

static void trip(const char *why)
{
    if (!fault) {
        fault = why;
        auto_resume_eligible = running && !strcmp(why,"RS485_OR_ACK") &&
                               auto_resume_count < AUTO_RESUME_MAX;
        log_printf("[STEP] fault=%s; stopping and disabling drive\r\n", why);
    }
    running = false;
    reset_requested = false;
    schedule(ST_STOP, 0);
}

static void request(uint8_t code, const uint8_t *data, uint8_t count, uint8_t reply_length)
{
    uint8_t stale;
    while (uart_read_byte(ZDT_UART, &stale)) {}
    tx[0] = 1; tx[1] = code;
    if (count) memcpy(tx+2, data, count);
    tx[2+count] = 0x6b;
    tx_len = 3+count;
    rx_len = 0;
    expected = reply_length;
    uart_write(ZDT_UART, tx, tx_len);
    sent = millis();
    waiting = true;
}

static void issue(void)
{
    uint32_t mag = (uint32_t)labs(pulses);
    switch (phase) {
    case ST_CONFIG: case ST_VERIFY_LIMIT: case ST_INFO_CFG:
        request(0x42, (uint8_t[]){0x6c}, 1, 33); break;
    case ST_INFO_HOME: request(0x22, NULL, 0, 18); break;
    case ST_INFO_IO: request(0x3d, NULL, 0, 4); break;
    case ST_LIMIT: request(0x45, (uint8_t[]){0x66,0,limit_ma>>8,limit_ma}, 4, 4); break;
    case ST_STATUS: case ST_CHECK_OFF: request(0x3a, NULL, 0, 4); break;
    case ST_CURRENT: request(0x27, NULL, 0, 5); break;
    case ST_MARK: case ST_RECHECK: case ST_POSITION: request(0x36, NULL, 0, 8); break;
    case ST_ENABLE: case ST_DISABLE:
        request(0xf3, (uint8_t[]){0xab,phase==ST_ENABLE,0}, 3, 4); break;
    case ST_MOVE:
        /* Emm FD mode 02: relative to the live position, like our encoder
           target. Mode 00 uses the last commanded point even after release. */
        request(0xfd, (uint8_t[]){pulses<0,speed>>8,speed,80,
                mag>>24,mag>>16,mag>>8,mag,2,0}, 10, 4); break;
    case ST_STOP: request(0xfe, (uint8_t[]){0x98,0}, 2, 4); break;
    case ST_RECOVER_STATUS: request(0x3a, NULL, 0, 4); break;
    case ST_RECOVER_POSITION: request(0x36, NULL, 0, 8); break;
    default: break;
    }
}

/* X42S 状态字节的故障位。bit0 使能、bit1 到位、bit6 编码器错误不在此列。 */
static void log_driver_fault(uint8_t f)
{
    if (!(f & 0xbcU)) return;
    log_printf("[STEP] 驱动器故障 flags=0x%02X%s%s%s%s%s\r\n", f,
               (f & 0x04U) ? " 堵转" : "",
               (f & 0x08U) ? " 堵转保护" : "",
               (f & 0x10U) ? " 过热" : "",
               (f & 0x20U) ? " 过流" : "",
               (f & 0x80U) ? " 过压" : "");
}

/* A stop ACK alone does not establish loss of holding current. Read ENS as well. */
static void failed_reply(void)
{
    if (phase>=ST_INFO_CFG) {
        log_printf("[STEP INFO] no valid reply cmd=0x%02X\r\n",tx[1]);
        schedule(fault ? ST_LATCHED : ST_IDLE,0);
        return;
    }
    if (phase==ST_STATUS || phase==ST_CURRENT || phase==ST_POSITION ||
        phase==ST_MARK || phase==ST_RECHECK) {
        if (io_retry_count < IO_RETRY_LIMIT) {
            io_retry_count++;
            io_retries_total++;
            log_printf("[STEP] read retry %u/%u cmd=0x%02X\r\n",
                       (unsigned)io_retry_count,(unsigned)IO_RETRY_LIMIT,(unsigned)tx[1]);
            schedule(phase,IO_RETRY_DELAY_MS);
            return;
        }
    }
    if (phase==ST_RECOVER_STATUS || phase==ST_RECOVER_POSITION) {
        if (++recover_attempts < RECOVER_MAX_ATTEMPTS) {
            log_printf("[STEP] reconnect retry %u/%u\r\n",
                       (unsigned)recover_attempts,(unsigned)RECOVER_MAX_ATTEMPTS);
            schedule(ST_RECOVER_STATUS,RECOVER_RETRY_MS);
        } else {
            auto_resume_eligible=false;
            schedule(ST_LATCHED,0);
        }
        return;
    }
    if (phase == ST_STOP) { schedule(ST_DISABLE, 0); return; }
    if (phase == ST_DISABLE) { schedule(ST_CHECK_OFF, 0); return; }
    if (phase == ST_CHECK_OFF) {
        if (!fault) {
            /* 这条以前是静默设置的：日志里只看到一个笼统的 HEIGHT_FAILED，
             * 完全看不出是读不到驱动器回包。 */
            fault = "OFF_UNCONFIRMED";
            log_printf("[STEP] 驱动器未确认停机（ENS 无回包），检查 24V 与 RS485\r\n");
        }
        schedule(ST_STOP, 400);
        return;
    }
    trip("RS485_OR_ACK");
}

static void save_height(void)
{
    /* 标定高度的核心：把“驱动器当前位置”和“它相对 274.84 mm 的修正量”
     * 一起写进 Flash。以后恢复高度时使用 position + offset。 */
    int64_t offset = camera_position - position;
    if (position < INT32_MIN || position > INT32_MAX ||
        offset < INT32_MIN || offset > INT32_MAX) {
        trip("HEIGHT_RANGE");
        return;
    }
    lift_checkpoint_t point = {(int32_t)position, (int32_t)offset};
    if (!config_lift_write(&point)) {
        trip("HEIGHT_FLASH");
        return;
    }
    int64_t correction = (offset * 100 + (offset < 0 ? -32768 : 32768)) / COUNTS_MM;
    log_printf("[STEP] height_100=%ld pos=%ld saved\r\n",
               (long)(CAMERA_HEIGHT_100 + correction), (long)position);
    camera_ready = camera_move && llabs(offset) <= CAMERA_TOLERANCE;
    tracking_height = false;
    schedule(ST_IDLE, 0);
}

/* Use the live position, including after a drive-only restart. A reset
 * counter is meaningful only when the last shutdown was stationary and
 * the self-locking screw has not been moved while power was off. */
static bool prepare_segment(void)
{
    /* 丝杆运动前的准备流程。对于相机高度，不再直接猜绝对行程，
     * 而是从 Flash 读取上次保存的坐标检查点。 */
    lift_checkpoint_t last;
    if (!tracking_height) {
        if (!config_lift_read(&last)) {
            if (camera_move) {
                log_printf("[STEP] 相机高度未标定，先执行 step mark <高度_0.01mm>\r\n");
                trip("HEIGHT_UNSET");
            }
            return !camera_move;
        }
        /* 训练/完整任务启动允许从已知实时位置返回 Flash 中保存的相机高度。
         * position+offset 是实际目标；当前 position 用于计算剩余相对脉冲。 */
        if (camera_from_saved) {
            camera_position = (int64_t)last.position + last.offset;
            camera_from_saved = false;
        } else if (llabs(position - last.position) <= CAMERA_TOLERANCE)
            camera_position = (int64_t)last.position + last.offset;
        else if (llabs(position) <= CAMERA_TOLERANCE)
            camera_position = position + last.offset;
        else {
            trip("HEIGHT_UNKNOWN");
            return false;
        }
    }
    if (camera_move) {
        int64_t delta = camera_position - position;
        if (llabs(delta) <= CAMERA_TOLERANCE) {
            if (tracking_height) save_height();
            else {
                camera_ready = true;
                schedule(ST_IDLE, 0);
            }
            return false;
        }
        if (delta > 5LL * COUNTS_MM + CAMERA_TOLERANCE ||
            delta < -(int64_t)CAMERA_HEIGHT_100 * COUNTS_MM / 100) {
            trip("HEIGHT_RANGE");
            return false;
        }
        /* Positive pulses lower the slide. The whole remaining travel goes out
         * as one command; only the physical stroke bound above limits it. */
        pulses = (int32_t)((delta * PULSES_MM + (delta > 0 ? 32768 : -32768)) / COUNTS_MM);
        speed = STEPPER_DEFAULT_RPM;
        timeout_ms = MOVE_COMPLETION_TIMEOUT_MS;
        log_printf("[STEP] camera trim pulses=%ld\r\n", (long)pulses);
    }
    if (!tracking_height && !config_lift_write(NULL)) {
        trip("HEIGHT_FLASH");
        return false;
    }
    tracking_height = true;
    return true;
}

static void handle_position(const uint8_t *p)
{
    uint32_t mag = ((uint32_t)p[3]<<24) | ((uint32_t)p[4]<<16) | ((uint32_t)p[5]<<8) | p[6];
    position = p[2] ? -(int64_t)mag : (int64_t)mag;
    if (phase == ST_MARK) {
        camera_position = position + (int64_t)(mark_height - CAMERA_HEIGHT_100) * COUNTS_MM / 100;
        save_height();
        return;
    }
    if (phase == ST_RECHECK) {
        if (llabs(target - position) > CAMERA_TOLERANCE) {
            trip("HEIGHT_DRIFT");
        } else if (camera_move && llabs(camera_position - position) > CAMERA_TOLERANCE) {
            auto_resume_count = 0;
            schedule(ST_CONFIG, 0);
        } else {
            save_height();
        }
        return;
    }
    if (!running) {
        if (tracking_height && !auto_resume_count && llabs(position - target) > CAMERA_TOLERANCE) {
            trip("HEIGHT_DRIFT");
            return;
        }
        if (!auto_resume_count && !prepare_segment()) return;
        start_position = position;
        target = position + (int64_t)pulses*65536/3200;
        best_error = llabs(target-position);
        /* Limit to 1/256 turn and 10% of the requested distance. Even
           the shortest jog must move before it can qualify as reached. */
        tolerance = best_error/10;
        if (tolerance > 256) tolerance = 256;
        settled = 0;
        energized = true;  /* Even a missing enable ACK must be treated as energized. */
        schedule(ST_ENABLE, 0);
        return;
    }
    int64_t error = llabs(target-position);
    uint32_t now = millis();
    /* A 1-turn test settled 98 counts beyond target with reached set.
       Require three consecutive in-band readings with little motion.
       Waiting for the samples must not extend the stall watchdog. The driver
       sometimes raises "reached" a few samples late, so an in-band slide that
       stays motionless for 300 ms also counts as finished. */
    if (error > tolerance) {
        in_band = false;
        settled = 0;
    } else if (!in_band) {
        in_band = true;
        band_start = now;
        settle_anchor = position;
        settled = 1;
    } else if (llabs(position-settle_anchor) > 40) {
        band_start = now;
        settle_anchor = position;
        settled = 1;
    } else {
        ++settled;
    }
    if (settled >= 3 && ((flags & 2U) || (in_band && now - band_start >= 300U))) {
        running = false;
        segment_done = true;
        schedule(ST_STOP, 0);
    } else if (now - started >= timeout_ms) {
        trip("MOVE_TIMEOUT");
    } else if (now - last_progress >= 500U && error > tolerance) {
        /* A slide that already sits within the settle band is finished, not
         * stalled; the drive often reports "reached" a few samples late. */
        trip("NO_ENCODER_PROGRESS");
    } else {
        if (best_error-error >= 12) {
            best_error = error;
            last_progress = now;
        }
        schedule(ST_MONITOR, 15);
    }
}

static void reply(const uint8_t *p)
{
    io_retry_count = 0U;
    switch (phase) {
    /* Diagnostic requests never enter the configuration/enable/move path.
       A reported current limit is not a motor nameplate rating. */
    case ST_INFO_CFG:
        if (p[2]!=33 || p[3]!=21) { failed_reply(); return; }
        log_printf("[STEP INFO] pul=%u serial=%u micro=%u driver_max_ma=%u clog=%u rpm=%u ma=%u ms=%u\r\n",
                   p[5],p[6],p[9],be16(p+14),p[23],be16(p+24),be16(p+26),be16(p+28));
        schedule(ST_INFO_HOME,0);
        break;
    case ST_INFO_HOME:
        if (p[2]>5 || p[3]>1 || p[16]>1) { failed_reply(); return; }
        log_printf("[STEP INFO] home=%u dir=%u rpm=%u auto_home=%u\r\n",
                   p[2],p[3],be16(p+4),p[16]);
        schedule(ST_INFO_IO,0);
        break;
    case ST_INFO_IO:
        if (p[2]&0xcaU) { failed_reply(); return; }
        log_printf("[STEP INFO] EN=%u STP=%u DIR=%u DIR_OUT=%u\r\n",
                   p[2]&1U,(p[2]>>2)&1U,(p[2]>>4)&1U,(p[2]>>5)&1U);
        schedule(fault ? ST_LATCHED : ST_IDLE,0);
        break;
    case ST_CONFIG: case ST_VERIFY_LIMIT: {
        /* 33-byte Emm config, 1.8 deg, 16 microsteps, Receive/Both ACK,
         * and driver-local stall protection enabled for loss of the cable. */
        if (p[2]!=33 || p[3]!=21 || p[4]!=0x19 || p[5]!=2 || p[9]!=16 ||
            (p[22]!=1 && p[22]!=3) || (p[23]!=1 && p[23]!=2)) {
            trip("DRIVER_CONFIG"); return;
        }
        uint16_t driver_limit = be16(p+14);
        if (!driver_limit || (phase == ST_VERIFY_LIMIT && driver_limit > limit_ma)) {
            trip("DRIVER_LIMIT"); return;
        }
        if (driver_limit > limit_ma) schedule(ST_LIMIT, 0);
        else { limit_ma = driver_limit; schedule(ST_STATUS, 0); }
        break;
    }
    case ST_LIMIT: schedule(ST_VERIFY_LIMIT, 0); break;
    case ST_STATUS:
        flags = p[2];
        /* 只保留两条真实故障判定：
         *   ① 驱动器报堵转/过热/过流/过压
         *   ② 固件认为在走，驱动器却说未使能
         *
         * 原来还有第三条「camera_move && !running && 已使能」，本意是“空闲时
         * 驱动器不该使能”。但闭环步进保持力矩时本来就处于使能态，而 ST_CONFIG
         * 之后会直接跳到 ST_STATUS（running 仍为 false），于是拍照高度动作
         * 每次都必然被判成故障：flags=0x03 run=0 → DRIVER_FAULT_OR_LIMIT。
         * 丝杆因此永远得不到运动指令。该前提不成立，故删除。 */
        if ((flags & 0xbcU) || (running && !(flags & 1U))) {
            /* 打印是哪一条判定命中：堵转类故障位、使能状态不符、还是拍照
             * 状态机不一致。以前只有一个笼统的 DRIVER_FAULT_OR_LIMIT。 */
            log_printf("[STEP] status trip flags=0x%02X run=%u cam=%u "
                       "limit=%ldmA actual=%umA\r\n", flags,
                       running ? 1U : 0U, camera_move ? 1U : 0U,
                       (long)limit_ma, (unsigned)actual_ma);
            log_driver_fault(flags);
            trip("DRIVER_FAULT_OR_LIMIT");
        } else schedule(ST_CURRENT, 0);
        break;
    case ST_CURRENT:
        actual_ma = be16(p+2);
        if (actual_ma > limit_ma) trip("PHASE_OVERCURRENT");
        else schedule(ST_POSITION, 0);
        break;
    case ST_MARK: case ST_RECHECK: case ST_POSITION:
        if (p[2] > 1) trip("BAD_POSITION");
        else handle_position(p);
        break;
    case ST_ENABLE: schedule(ST_MOVE, 0); break;
    case ST_MOVE:
        running = true;
        started = last_progress = millis();
        schedule(ST_STATUS, 0); break;
    case ST_STOP: schedule(ST_DISABLE, 0); break;
    case ST_DISABLE: schedule(ST_CHECK_OFF, 0); break;
    case ST_CHECK_OFF:
        flags = p[2];
        if (flags == 0xE2 || flags == 0xEE) { failed_reply(); return; }
        /* A separately powered drive can answer late. Only recover the initial
         * missing confirmation, never a fault from an actual move. */
        if (startup_check && fault && !strcmp(fault, "OFF_UNCONFIRMED")) {
            if (flags & 0xbcU) { log_driver_fault(flags); fault = "DRIVER_FAULT_OR_LIMIT"; }
            else if (!(flags & 1U)) fault = NULL;
        }
        if ((flags & 0xbcU) && !fault) {
            log_driver_fault(flags);
            fault = "DRIVER_FAULT_OR_LIMIT";
        }
        if (flags & 1U) { failed_reply(); return; }
        startup_check = false;
        energized = false;
        if (reset_requested && !(flags & 0xbcU)) fault = NULL;
        reset_requested = false;
        if (fault) {
            if (auto_resume_eligible && !strcmp(fault,"RS485_OR_ACK") &&
                auto_resume_count < AUTO_RESUME_MAX) {
                recover_attempts = 0U;
                schedule(ST_RECOVER_STATUS,RECOVER_INITIAL_DELAY_MS);
            } else {
                schedule(ST_LATCHED,0);
            }
        } else if (tracking_height && segment_done) {
            segment_done = false;
            schedule(ST_RECHECK, 100);
        } else schedule(ST_IDLE,0);
        break;
    case ST_RECOVER_STATUS:
        flags = p[2];
        if ((flags & 0xbcU) || (flags & 1U)) {
            log_printf("[STEP] reconnect rejected: flags=0x%02X\r\n",flags);
            auto_resume_eligible=false;
            schedule(ST_LATCHED,0);
        } else {
            schedule(ST_RECOVER_POSITION,1);
        }
        break;
    case ST_RECOVER_POSITION: {
        if (p[2] > 1U) {
            auto_resume_eligible=false;
            schedule(ST_LATCHED,0);
            break;
        }
        uint32_t mag=((uint32_t)p[3]<<24)|((uint32_t)p[4]<<16)|((uint32_t)p[5]<<8)|p[6];
        position=p[2]?-(int64_t)mag:(int64_t)mag;
        int64_t delta=target-position;
        int64_t scaled=delta*3200;
        int64_t rem64=(scaled>=0)?(scaled+32768)/65536:(scaled-32768)/65536;
        if (llabs(delta)<=tolerance) {
            log_printf("[STEP] auto-recovered: already at target, error=%ld counts\r\n",(long)delta);
            fault=NULL;
            auto_resume_eligible=false;
            energized=false;
            schedule(tracking_height ? ST_RECHECK : ST_IDLE, 100);
            break;
        }
        if (!auto_resume_eligible || !fault || strcmp(fault,"RS485_OR_ACK") ||
            auto_resume_count>=AUTO_RESUME_MAX || (rem64!=0 && (rem64>0)!=(pulses>0)) ||
            llabs(rem64)>llabs((int64_t)pulses) || llabs(rem64)>STEPPER_MAX_PULSES ||
            (rem64!=0 && llabs(rem64)<8)) {
            log_printf("[STEP] reconnect valid, remaining=%ld pulses not auto-resumed\r\n",(long)rem64);
            auto_resume_eligible=false;
            schedule(ST_LATCHED,0);
            break;
        }
        pulses=(int32_t)rem64;
        if (speed>RESUME_MAX_RPM) speed=RESUME_MAX_RPM;
        timeout_ms=MOVE_COMPLETION_TIMEOUT_MS;
        auto_resume_count++;
        fault=NULL;
        running=false;
        io_retry_count=0U;
        energized=true;
        log_printf("[STEP] auto-resume remaining=%ld pulses at %u RPM attempt=%u/%u\r\n",
                   (long)pulses,(unsigned)speed,(unsigned)auto_resume_count,(unsigned)AUTO_RESUME_MAX);
        schedule(ST_CONFIG,0);
        break;
    }
    default: break;
    }
}

void stepper_poll(void)
{
    uint32_t now = millis();
    if (phase == ST_IDLE || phase == ST_LATCHED) return;
    if (!waiting) {
        if (now-delay_start < delay_ms_next) return;
        if (phase == ST_MONITOR) phase = ST_STATUS;
        issue();
        return;
    }
    uint8_t b;
    while (uart_read_byte(ZDT_UART, &b)) {
        if (rx_len == sizeof(rx)) { failed_reply(); return; }
        rx[rx_len++] = b;
    }
    if (rx_len && millis()-uart_rx_last_tick(ZDT_UART) >= 3U) {
        const uint8_t *p = rx;
        unsigned n = rx_len;
        if (n >= tx_len && !memcmp(p,tx,tx_len)) { p += tx_len; n -= tx_len; }
        rx_len = 0;
        /* Both-ACK mode can interleave a four-byte completion notification. */
        while (n >= 4 && p[0]==1 && p[1]==0xfd && p[2]==0x9f && p[3]==0x6b) {
            p += 4; n -= 4;
        }
        if (n == expected+4U && p[expected]==1 && p[expected+1]==0xfd &&
            p[expected+2]==0x9f && p[expected+3]==0x6b) n -= 4;
        if (n == expected && p[0] == 1 && p[1] == tx[1] && p[n-1] == 0x6b) {
            if (expected == 4 && phase != ST_STATUS && phase != ST_RECOVER_STATUS && phase != ST_CHECK_OFF &&
                phase != ST_INFO_IO && p[2] != 2) failed_reply();
            else reply(p);
            return;
        }
        /* An unrelated completion notification may accompany the next response.
         * Keep waiting for a valid frame until its bounded deadline. */
    }
    if (now-sent >= 100U) failed_reply();
}

void stepper_init(void)
{
    uart_init(ZDT_UART, BOARD_UART_BAUD);
    camera_from_saved = false;
    startup_check = true;
    schedule(ST_STOP, 0);  /* Also covers an MCU-only reset while the drive is powered. */
    stepper_poll();
}

bool stepper_ready(void)
{
    return phase == ST_IDLE && !energized && !fault;
}

bool stepper_busy(void)
{
    return energized || (phase != ST_IDLE && phase != ST_LATCHED);
}

bool stepper_info(void)
{
    if (energized || (phase!=ST_IDLE && phase!=ST_LATCHED)) return false;
    schedule(ST_INFO_CFG,0);
    return true;
}

bool stepper_mark_height(int32_t hundredths_mm)
{
    if (phase != ST_IDLE || fault || hundredths_mm < 0 || hundredths_mm > 27984) return false;
    camera_ready = camera_move = tracking_height = segment_done = false;
    mark_height = hundredths_mm;
    io_retry_count = 0;
    schedule(ST_MARK, 0);
    return true;
}

bool stepper_camera_ready(void)
{
    return camera_ready && phase == ST_IDLE && !fault;
}

static bool begin_move(int32_t requested, uint16_t rpm, bool camera)
{
    int32_t ma = config_get()->step_limit_ma;
    /* The calibrated camera lift has its own cap even on legacy configs. */
    if (camera && (ma == 0 || ma > CAMERA_MAX_MA)) ma = CAMERA_MAX_MA;
    if (phase != ST_IDLE || fault || ma < 1 || ma > 5000) return false;
    camera_move = camera;
    camera_ready = tracking_height = segment_done = false;
    limit_ma = (uint16_t)ma;
    pulses = requested; speed = rpm;
    io_retry_count = 0U;
    auto_resume_count = 0U;
    auto_resume_eligible = false;
    recover_attempts = 0U;
    timeout_ms = MOVE_COMPLETION_TIMEOUT_MS;
    schedule(ST_CONFIG, 0);
    return true;
}

bool stepper_prepare_camera(void)
{
    /* 保守入口：只有当前位置和保存点足够接近时才直接恢复。 */
    camera_from_saved = false;
    return begin_move(0, STEPPER_DEFAULT_RPM, true);
}

bool stepper_prepare_camera_from_saved(void)
{
    /* 允许从当前已知位置回到 Flash 保存高度；完整比赛和训练都使用这个入口。 */
    /* 与普通相机高度恢复的区别：允许当前位置与上次标定点不同，
     * 但目标仍必须来自带 CRC 的 Flash 检查点。 */
    camera_from_saved = true;
    if (begin_move(0, STEPPER_DEFAULT_RPM, true)) return true;
    camera_from_saved = false;
    return false;
}

bool stepper_move(int32_t requested, uint16_t rpm)
{
    if (!rpm || rpm > STEPPER_DEFAULT_RPM || requested < -STEPPER_MAX_PULSES ||
        requested > STEPPER_MAX_PULSES ||
        labs(requested) < 8) return false;
    return begin_move(requested, rpm, false);
}

void stepper_stop(void)
{
    camera_move = camera_ready = tracking_height = segment_done = false;
    camera_from_saved = false;
    running = false;
    auto_resume_eligible = false;
    schedule(ST_STOP, 0);
}

void stepper_reset(void)
{
    /* 清除锁存故障并把状态机强行拉回 IDLE；不会改变物理高度。
     *
     * 这里不能用 stepper_busy() 当闸门：通信中断时状态机会卡在 ST_DISABLE
     * 一直等回包，busy 恒为真，复位永远进不来，丝杆就此锁死到断电为止。
     * 复位只清软件状态，所以强行清是安全的。 */
    waiting = false;
    running = false;
    energized = false;
    fault = NULL;
    io_retry_count = 0U;
    camera_move = camera_ready = tracking_height = segment_done = false;
    camera_from_saved = false;
    auto_resume_eligible = false;
    auto_resume_count = 0U;
    reset_requested = true;
    schedule(ST_IDLE, 0);
}

void stepper_report(void)
{
    static const char *const names[] = {"idle","config","limit","verify_limit","status","current",
        "position","enable","move","monitor","stop","disable","check_off","latched",
        "recover_status","recover_position",
        "mark","recheck","read_cfg","read_home","read_io"};
    log_printf("[STEP] state=%s busy=%u fault=%s flags=0x%02X current=%u mA limit=%ld effective=%u mA pos=%ld raw start=%ld target=%ld retries=%lu auto=%u\r\n",
        names[phase], (unsigned)stepper_busy(), fault ? fault : "none", flags, actual_ma,
        (long)config_get()->step_limit_ma, limit_ma, (long)position, (long)start_position, (long)target,
        (unsigned long)io_retries_total,(unsigned)auto_resume_count);
}
