/* IMU stability probe v2 -- re-levels the mount to the current pose, then
 * records 180 one-second buckets so a two-minute run can be judged.
 *
 * Why re-level instead of imu_zero_yaw():
 *   inertial_relevel() refuses to touch a mount that is more than 5 deg away
 *   from the stored one (inertial.c:143), so imu_restore_saved() fails, so
 *   heading_valid stays false, so imu_poll() returns on its first line and no
 *   sample is ever taken. Zeroing yaw alone would change nothing.
 *
 * This image therefore rebuilds the mount itself:
 *   up      = normalise(measured gravity in the current pose)
 *   forward = stored forward, projected perpendicular to the new up
 * and installs it with inertial_restore(), which has no angle gate.
 *
 * RAM ONLY. Nothing is written to Flash -- the stored calibration is left
 * untouched so a bad pose cannot be persisted by accident. */
#include "board_config.h"
#include "clock.h"
#include "config.h"
#include "imu.h"
#include "inertial.h"
#include "log.h"
#include "panel.h"
#include "servo.h"
#include "uart.h"
#include <math.h>
#include <string.h>

/* clock.c's SysTick handler pokes servo_tick(), and config_load() consults the
 * servo limits. Neither matters here, so satisfy both instead of linking the
 * servo driver and its PCA9685/TIM setup. */
void servo_tick(void) {}
bool servo_limits_valid(const servo_limits_t *limits) { (void)limits; return true; }

#ifndef IMU_PROBE_STORE
#define IMU_PROBE_STORE 0
#endif
#ifndef IMU_PROBE_BREAK
#define IMU_PROBE_BREAK 0
#endif

enum { BUCKETS = 180, CAL_FRAMES = 32 };

typedef struct {
    uint32_t ms;
    int32_t  yaw_cd;
    int32_t  rate_min, rate_max;
    int32_t  rate_sum;
    int64_t  rate_sq_sum;
    uint32_t n;
    uint32_t over10, over30, over100;
} probe_second_t;

typedef struct {
    uint32_t magic;
    uint32_t ms;
    uint32_t hse_ok;
    uint32_t init_ok;
    uint32_t restore_ok;
    uint32_t sensor_ok;
    uint32_t heading_valid;
    uint32_t fault_count;
    uint32_t first_fault;
    uint32_t first_fault_ms;
    uint32_t last_fault;
    uint32_t last_fault_ms;
    uint32_t delayed;
    uint32_t skipped;
    uint32_t interval_ms;
    uint32_t dur_us;
    uint32_t dur_us_max;
    uint32_t dur_us_avg;
    uint32_t samples;
    int32_t  yaw_start_cd;
    int32_t  yaw_now_cd;
    int32_t  gravity_x1000;
    int32_t  up_x1000[3];
    int32_t  bias_x1000[3];
    uint32_t quiet_ms;
    uint32_t repeated_ms;
    uint32_t buckets;
    probe_second_t bucket[BUCKETS];
    /* --- tail, after bucket[] so its offset stays 0x80 --- */
    uint32_t cfg_loaded;
    uint32_t cal_magic;
    uint32_t cal_gravity_mg;
    int32_t  cal_up_x1000[3];
    int32_t  cal_bias_x1000[3];
    uint32_t raw_ok;
    int32_t  raw[6];
    int32_t  raw_g_mg;
    uint32_t restore_tries;
    uint32_t relevel_ok;
    uint32_t angle_mdeg;        /* |saved up - measured up| in 0.001 deg */
    int32_t  fwd_x1000[3];      /* forward axis derived for the new mount */
    uint32_t quiet_max;
    uint32_t startable_sec;     /* seconds meeting quiet>=260 && |rate|<=10 */
    uint32_t stored;            /* IMU_PROBE_STORE build: 1 = config_save() OK */
} probe_t;

probe_t g_imu_probe;

static int32_t scaled(float v)
{
    return (int32_t)(v * 1000.0f);
}

static void snapshot_calibration(void)
{
    const cfg_imu_t *cal = &config_get()->imu_cal;
    g_imu_probe.cal_magic = cal->magic;
    g_imu_probe.cal_gravity_mg = scaled(cal->gravity);
    for (unsigned k = 0; k < 3U; ++k) {
        g_imu_probe.cal_up_x1000[k] = scaled(cal->up[k]);
        g_imu_probe.cal_bias_x1000[k] = scaled(cal->bias[k]);
    }
}

/* Measure the chassis pose as it stands right now and derive a mount from it.
 * Keeps the stored heading axis, only re-levels its vertical component. */
static bool measure_pose(mounting_t *out, float *mag_out)
{
    int16_t v[6];
    int32_t sum[3] = {0, 0, 0};
    uint32_t got = 0;

    for (unsigned n = 0; n < CAL_FRAMES; ++n) {
        if (imu_sample(v)) {
            for (unsigned k = 0; k < 3U; ++k) sum[k] += v[k];
            ++got;
        }
        delay_ms(5);
    }
    if (got == 0U) return false;

    const cfg_imu_t *cal = &config_get()->imu_cal;
    if (cal->magic != CFG_IMU_MAGIC) return false;

    float mean[3];
    for (unsigned k = 0; k < 3U; ++k) mean[k] = (float)sum[k] / (float)got;
    const float mag = sqrtf(mean[0]*mean[0] + mean[1]*mean[1] + mean[2]*mean[2]);
    if (!isfinite(mag) || mag < 7400.0f || mag > 9000.0f) return false;

    float up[3], fwd[3];
    for (unsigned k = 0; k < 3U; ++k) up[k] = mean[k] / mag;
    for (unsigned k = 0; k < 3U; ++k) fwd[k] = cal->forward[k];
    float d = fwd[0]*up[0] + fwd[1]*up[1] + fwd[2]*up[2];
    for (unsigned k = 0; k < 3U; ++k) fwd[k] -= d * up[k];
    const float nf = sqrtf(fwd[0]*fwd[0] + fwd[1]*fwd[1] + fwd[2]*fwd[2]);
    if (!isfinite(nf) || nf < 0.5f) return false;
    for (unsigned k = 0; k < 3U; ++k) fwd[k] /= nf;

    /* How far the current pose is from the stored one, for the report. */
    float su = sqrtf(cal->up[0]*cal->up[0] + cal->up[1]*cal->up[1] +
                     cal->up[2]*cal->up[2]);
    if (su > 0.5f) {
        float c = (cal->up[0]*up[0] + cal->up[1]*up[1] + cal->up[2]*up[2]) / su;
        if (c > 1.0f) c = 1.0f;
        if (c < -1.0f) c = -1.0f;
        g_imu_probe.angle_mdeg = (uint32_t)(acosf(c) * 57295.78f);  /* 180000/pi */
    }

    for (unsigned k = 0; k < 3U; ++k) {
        out->up[k] = up[k];
        out->forward[k] = fwd[k];
        g_imu_probe.fwd_x1000[k] = scaled(fwd[k]);
    }
    *mag_out = mag;
    return true;
}

/* Install the derived mount.
 *
 * imu_init() is called first on purpose: it is the only public way to refresh
 * imu.c's internal last_sample/next_sample_ms. Without that refresh the first
 * imu_poll() sees dt = (time spent measuring) > IMU_SAMPLE_STALE_MS and latches
 * INERTIAL_FAULT_SAMPLE_INTERVAL, which clears heading_valid permanently again.
 * That latch, not the chip, is what keeps the field unit from ever starting. */
static bool install_relevel(void)
{
    mounting_t m;
    float mag = 0.0f;
    if (!measure_pose(&m, &mag)) return false;
    if (!imu_init()) return false;

    /* Zero-initialised so pose/yaw start clean; inertial_restore() copies the
     * incoming x/y/yaw when they are finite, which garbage would not be. */
    inertial_t tmp = {0};
    if (!inertial_restore(&tmp, &m, mag, config_get()->imu_cal.bias)) return false;

    /* imu_data() is const in the API; the cast is deliberate -- bring-up image. */
    *(inertial_t *)imu_data() = tmp;
    imu_zero_yaw();

#if IMU_PROBE_STORE
    /* Persist exactly what store_calibration() would have written, so the
     * shipped firmware's imu_restore_saved() finds a mount that matches the
     * pose the car is actually sitting in. */
    cfg_imu_t *dst = &config_get()->imu_cal;
    memset(dst, 0, sizeof(*dst));
    dst->magic = CFG_IMU_MAGIC;
    for (unsigned k = 0; k < 3U; ++k) {
        dst->up[k] = m.up[k];
        dst->forward[k] = m.forward[k];
        dst->bias[k] = imu_data()->bias[k];
    }
    dst->gravity = mag;
    g_imu_probe.stored = config_save() ? 1U : 0U;
    snapshot_calibration();
#endif
    return true;
}

int main(void)
{
    clock_init();
    led_init();
    panel_init();
    uart_init(CONSOLE_UART, BOARD_UART_BAUD);

    g_imu_probe.cfg_loaded = config_load() ? 1U : 0U;

#if IMU_PROBE_BREAK
    /* Verification aid: tilt the stored up by ~9 degrees so that
     * imu_restore_saved() must reject it, proving the new failure diagnostic
     * reaches imu_health()->fault_count. Only up is touched -- forward stays
     * valid, so the --imu-store build can rebuild a correct mount from gravity
     * alone and recover without a manual recalibration. */
    {
        cfg_imu_t *c = &config_get()->imu_cal;
        const float cs = 0.98769f, sn = 0.15643f;   /* cos/sin of 9 deg */
        const float x = c->up[0], y = c->up[1];
        c->up[0] = x * cs - y * sn;
        c->up[1] = x * sn + y * cs;
        (void)config_save();
    }
#endif

    snapshot_calibration();

    g_imu_probe.hse_ok = clock_hse_ok() ? 1U : 0U;
    g_imu_probe.init_ok = imu_init() ? 1U : 0U;
    if (g_imu_probe.init_ok) {
        g_imu_probe.restore_ok = imu_restore_saved() ? 1U : 0U;
        if (!g_imu_probe.restore_ok) {
            g_imu_probe.relevel_ok = install_relevel() ? 1U : 0U;
        }
    }
    g_imu_probe.yaw_start_cd = imu_yaw_cd();
    g_imu_probe.magic = 0x494D5531U;

    const imu_health_t *h = imu_health();
    uint32_t seen = h->sample_count;
    uint32_t bucket_start = millis();
    uint32_t n = 0, o10 = 0, o30 = 0, o100 = 0;
    int32_t rmin = 0, rmax = 0, rsum = 0;
    int64_t rsq = 0;
    unsigned idx = 0;
    bool quiet_ok_this_second = false;

    while (true) {
        log_poll();
        imu_poll(true);
        ring_poll(g_imu_probe.relevel_ok != 0U);
        GPIOC->BSRR = (millis() & 128U) ? GPIO_BSRR_BR13 : GPIO_BSRR_BS13;

        if (h->sample_count != seen) {
            seen = h->sample_count;
            const int32_t rate = imu_rate_d10();
            if (n == 0U) { rmin = rmax = rate; }
            if (rate < rmin) rmin = rate;
            if (rate > rmax) rmax = rate;
            const int32_t mag = rate < 0 ? -rate : rate;
            rsum += mag;
            rsq += (int64_t)rate * rate;
            ++n;
            if (mag > 10) ++o10;
            if (mag > 30) ++o30;
            if (mag > 100) ++o100;
            const inertial_t *s = imu_data();
            if (s->quiet_ms >= 260U && mag <= 10) quiet_ok_this_second = true;
        }

        const uint32_t now = millis();
        if (now - bucket_start >= 1000U) {
            if (idx < BUCKETS) {
                probe_second_t *b = &g_imu_probe.bucket[idx];
                b->ms = now;
                b->yaw_cd = imu_yaw_cd();
                b->rate_min = rmin;
                b->rate_max = rmax;
                b->rate_sum = rsum;
                b->rate_sq_sum = rsq;
                b->n = n;
                b->over10 = o10;
                b->over30 = o30;
                b->over100 = o100;
                ++idx;
                g_imu_probe.buckets = idx;
            }
            if (quiet_ok_this_second) ++g_imu_probe.startable_sec;
            quiet_ok_this_second = false;
            bucket_start = now;
            n = 0; o10 = 0; o30 = 0; o100 = 0;
            rsum = 0; rsq = 0;
        }

        g_imu_probe.ms = now;
        g_imu_probe.sensor_ok = h->sensor_ok ? 1U : 0U;
        g_imu_probe.heading_valid = h->heading_valid ? 1U : 0U;
        g_imu_probe.fault_count = h->fault_count;
        g_imu_probe.first_fault = (uint32_t)h->first_fault;
        g_imu_probe.first_fault_ms = h->first_fault_ms;
        g_imu_probe.last_fault = (uint32_t)h->last_fault;
        g_imu_probe.last_fault_ms = h->last_fault_ms;
        g_imu_probe.delayed = h->delayed_intervals;
        g_imu_probe.skipped = h->skipped_intervals;
        g_imu_probe.interval_ms = h->sample_interval_ms;
        g_imu_probe.dur_us = h->sample_duration_us;
        g_imu_probe.dur_us_max = h->sample_duration_max_us;
        g_imu_probe.dur_us_avg = h->sample_duration_avg_us;
        g_imu_probe.samples = h->sample_count;

        const inertial_t *s = imu_data();
        g_imu_probe.yaw_now_cd = imu_yaw_cd();
        g_imu_probe.gravity_x1000 = scaled(s->gravity);
        for (unsigned k = 0; k < 3U; ++k) {
            g_imu_probe.up_x1000[k] = scaled(s->up[k]);
            g_imu_probe.bias_x1000[k] = scaled(s->bias[k]);
        }
        g_imu_probe.quiet_ms = s->quiet_ms;
        g_imu_probe.repeated_ms = s->repeated_ms;
        if (s->quiet_ms > g_imu_probe.quiet_max) g_imu_probe.quiet_max = s->quiet_ms;
    }
}
