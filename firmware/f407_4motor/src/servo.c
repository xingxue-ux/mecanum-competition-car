/* Open-loop servo commands. The angle and pulse values are setpoints. */
#include "servo.h"
#include "board_config.h"
#include "servo_pwm.h"
#include "config.h"

volatile int16_t g_servo_angle[SERVO_COUNT];
volatile uint16_t g_servo_pulse_us[SERVO_COUNT];

bool servo_limits_valid(const servo_limits_t *p)
{
    return p->min_us >= 500U && p->max_us <= 2500U && p->min_us < p->max_us &&
           p->center_us >= p->min_us && p->center_us <= p->max_us;
}

void servo_init(void)
{
    servo_pwm_init();
    /* 初始化时先把三路脉冲清零，避免上电瞬间舵机乱跳。
     * 正式姿态由任务状态机随后一条一条下发。 */
    for (unsigned i = 0; i < SERVO_COUNT; i++) {
        g_servo_angle[i] = SERVO_ANGLE_MAX / 2;
        servo_release(i);
    }
    /* Competition startup owns the first commanded pose. PE2 commands the
       gimbal to its configured start angle without an earlier PWM pulse. */
}

void servo_release(uint8_t idx)
{
    if (idx >= SERVO_COUNT) return;
    servo_ramp_cancel();
    servo_pwm_write(idx, 0);
    g_servo_pulse_us[idx] = 0;
}

void servo_set_angle(uint8_t idx, int16_t angle)
{
    /* 把 0..180° 按 Flash 中每路的最小/最大脉宽换算成 PWM 高电平时间。
     * 例如默认 500..2500 us 时，90°就是 1500 us。 */
    if (idx >= SERVO_COUNT) return;
    servo_ramp_cancel();
    if (angle < 0) angle = 0;
    if (angle > SERVO_ANGLE_MAX) angle = SERVO_ANGLE_MAX;
    const servo_limits_t *p = &config_get()->servo[idx];
    uint32_t span = p->max_us - p->min_us;
    uint16_t pulse = p->min_us + (span * angle + SERVO_ANGLE_MAX/2) / SERVO_ANGLE_MAX;
    servo_pwm_write(idx, pulse);
    g_servo_pulse_us[idx] = pulse;
    g_servo_angle[idx] = angle;
}

void servo_set_angle10(uint8_t idx, int16_t angle10)
{
    /* 需要 12.5°这类非整数角度时使用十分之一度，125 就表示 12.5°。 */
    if (idx >= SERVO_COUNT) return;
    servo_ramp_cancel();
    if (angle10 < 0) angle10 = 0;
    if (angle10 > SERVO_ANGLE_MAX * 10) angle10 = SERVO_ANGLE_MAX * 10;
    const servo_limits_t *p = &config_get()->servo[idx];
    const uint32_t span = p->max_us - p->min_us;
    const uint16_t pulse = p->min_us +
        (span * (uint32_t)angle10 + (SERVO_ANGLE_MAX * 10U) / 2U) /
        (SERVO_ANGLE_MAX * 10U);
    servo_pwm_write(idx, pulse);
    g_servo_pulse_us[idx] = pulse;
    g_servo_angle[idx] = (int16_t)((angle10 + 5) / 10);
}

void servo_set_pulse_us(uint8_t idx, uint16_t pulse)
{
    if (idx >= SERVO_COUNT) return;
    servo_ramp_cancel();
    const servo_limits_t *p = &config_get()->servo[idx];
    if (pulse < p->min_us) pulse = p->min_us;
    if (pulse > p->max_us) pulse = p->max_us;
    uint32_t span = p->max_us - p->min_us;
    servo_pwm_write(idx, pulse);
    g_servo_pulse_us[idx] = pulse;
    g_servo_angle[idx] = ((pulse - p->min_us) * SERVO_ANGLE_MAX + span/2) / span;
}

bool servo_configure(uint8_t idx, uint16_t min_us, uint16_t max_us, uint16_t center_us)
{
    servo_limits_t limits = {min_us, max_us, center_us};
    if (idx >= SERVO_COUNT || !servo_limits_valid(&limits)) return false;
    servo_ramp_cancel();
    config_get()->servo[idx] = limits;
    if (!servo_is_released(idx)) servo_set_angle(idx, g_servo_angle[idx]);
    return true;
}

void servo_center(uint8_t idx)
{
    if (idx < SERVO_COUNT) servo_set_pulse_us(idx, config_get()->servo[idx].center_us);
}

int16_t servo_get_angle(uint8_t idx)
{
    return idx < SERVO_COUNT ? g_servo_angle[idx] : 0;
}

uint16_t servo_get_pulse_us(uint8_t idx)
{
    return idx < SERVO_COUNT ? g_servo_pulse_us[idx] : 0;
}

bool servo_is_released(uint8_t idx)
{
    return servo_get_pulse_us(idx) == 0;
}

/* ---- Local deterministic servo ramp ---------------------------------------
 * The BLE link delivers host-generated steps unevenly (roughly 15 ms median
 * with multi-millisecond jitter).  This ramp is advanced from the 1 ms SysTick
 * and changes the PWM compare value every 20 ms, matching the 50 Hz servo
 * frame.  Position is a jerk-limited S curve with triangular acceleration:
 *   first half:  p'(u) = 16u^2 (0..0.25), -16u^2+16u-2 (0.25..0.5)
 *   second half: p(u) = 1 - p(1-u)
 * Peak pulse speed is 2 * average, peak acceleration 8D/T^2.
 */
#define SERVO_RAMP_PERIOD_MS      20U
#define SERVO_RAMP_MAX_DURATION   60000U
#define SERVO_RAMP_MAX_STEPS      (SERVO_RAMP_MAX_DURATION / SERVO_RAMP_PERIOD_MS)

static uint16_t s_ramp_pulses[SERVO_RAMP_MAX_STEPS + 1U];
static uint16_t s_ramp_steps;
static uint16_t s_ramp_index;
static uint8_t s_ramp_channel;
static uint8_t s_ramp_div;
static volatile bool s_ramp_active;

void servo_ramp_cancel(void)
{
    s_ramp_active = false;
}

bool servo_ramp_active(void)
{
    return s_ramp_active;
}

static double ramp_half(double x)
{
    if (x <= 0.25) return (16.0 / 3.0) * x * x * x;
    return -(16.0 / 3.0) * x * x * x + 8.0 * x * x - 2.0 * x + 1.0 / 6.0;
}

static double ramp_position(double u)
{
    if (u <= 0.5) return ramp_half(u);
    return 1.0 - ramp_half(1.0 - u);
}

bool servo_ramp_start(uint8_t idx, uint16_t target_us, uint32_t duration_ms)
{
    if (idx >= SERVO_COUNT || duration_ms < 1U || duration_ms > SERVO_RAMP_MAX_DURATION)
        return false;
    uint16_t start = g_servo_pulse_us[idx];
    if (start == 0U) return false;                 /* energise first with J or J U */
    const servo_limits_t *p = &config_get()->servo[idx];
    if (target_us < p->min_us || target_us > p->max_us) return false;
    servo_ramp_cancel();

    uint32_t steps = (duration_ms + SERVO_RAMP_PERIOD_MS - 1U) / SERVO_RAMP_PERIOD_MS;
    if (steps < 1U || steps > SERVO_RAMP_MAX_STEPS) return false;
    double delta = (double)target_us - (double)start;
    for (uint32_t k = 0U; k <= steps; ++k) {
        double value = (double)start + delta * ramp_position((double)k / (double)steps);
        int32_t rounded = (int32_t)(value + 0.5);
        if (rounded < (int32_t)p->min_us) rounded = (int32_t)p->min_us;
        if (rounded > (int32_t)p->max_us) rounded = (int32_t)p->max_us;
        s_ramp_pulses[k] = (uint16_t)rounded;
    }
    s_ramp_pulses[0] = start;
    s_ramp_pulses[steps] = target_us;

    s_ramp_channel = idx;
    s_ramp_steps = (uint16_t)steps;
    s_ramp_index = 1U;
    s_ramp_div = 0U;
    s_ramp_active = true;
    return true;
}

void servo_tick(void)
{
    if (!s_ramp_active) return;
    if (++s_ramp_div < SERVO_RAMP_PERIOD_MS) return;
    s_ramp_div = 0U;
    if (s_ramp_index > s_ramp_steps) {
        s_ramp_active = false;
        return;
    }
    uint16_t pulse = s_ramp_pulses[s_ramp_index];
    uint8_t idx = s_ramp_channel;
    servo_pwm_write(idx, pulse);
    g_servo_pulse_us[idx] = pulse;
    const servo_limits_t *p = &config_get()->servo[idx];
    uint32_t span = p->max_us - p->min_us;
    if (span != 0U && pulse >= p->min_us && pulse <= p->max_us) {
        g_servo_angle[idx] = (int16_t)(((uint32_t)(pulse - p->min_us) * SERVO_ANGLE_MAX + span / 2U) / span);
    }
    if (s_ramp_index >= s_ramp_steps) s_ramp_active = false;
    else s_ramp_index++;
}
