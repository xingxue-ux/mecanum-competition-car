/**
 * imu.c -- MPU-6050 (GY-521) 软件 I2C 驱动 + 车体竖直轴陀螺积分
 *
 * 引脚：PB10 = SCL, PB11 = SDA（开漏输出，内部上拉 + 模块 4.7k 上拉）
 * 器件地址：0x68（AD0 接地）
 * 陀螺量程 ±500°/s -> 65.5 LSB/(°/s)
 *
 * 用软件模拟 I2C：STM32F4 的硬件 I2C 外设对总线状态很敏感，
 * 主循环以约 100 Hz 整帧读取加速度和陀螺仪。
 */
#include <stddef.h>
#include "imu.h"
#include "clock.h"
#include "config.h"
#include "log.h"
#include <math.h>
#include <string.h>
#include "imu_mount.h"

/* ---------------- RCC / GPIO ---------------- */
#define RCC_BASE            0x40023800UL
#define RCC_AHB1ENR         (*(volatile uint32_t *)(RCC_BASE + 0x30U))
#define RCC_AHB1ENR_GPIOBEN (1UL << 1)

#define GPIOB_BASE          0x40020400UL
#define GPIOB_MODER         (*(volatile uint32_t *)(GPIOB_BASE + 0x00U))
#define GPIOB_OTYPER        (*(volatile uint32_t *)(GPIOB_BASE + 0x04U))
#define GPIOB_OSPEEDR       (*(volatile uint32_t *)(GPIOB_BASE + 0x08U))
#define GPIOB_PUPDR         (*(volatile uint32_t *)(GPIOB_BASE + 0x0CU))
#define GPIOB_IDR           (*(volatile uint32_t *)(GPIOB_BASE + 0x10U))
#define GPIOB_ODR           (*(volatile uint32_t *)(GPIOB_BASE + 0x14U))

#define PIN_SCL             10U
#define PIN_SDA             11U

/* ---------------- MPU6050 寄存器 ---------------- */
#define REG_SMPLRT_DIV      0x19U
#define REG_CONFIG          0x1AU
#define REG_GYRO_CONFIG     0x1BU
#define REG_ACCEL_CONFIG    0x1CU
#define REG_ACCEL_XOUT_H    0x3BU
#define REG_PWR_MGMT_1      0x6BU
#define REG_PWR_MGMT_2      0x6CU
#define REG_WHO_AM_I        0x75U

#define MPU_ADDR            0x68U
static inertial_t state;
static uint32_t last_sample;
static mounting_t mount;
static float level[3];
static bool have_level, have_mount, s_ok;
static imu_health_t health;
static bool had_fault;
static inertial_fault_t active_fault;
static const char *motion_phase = "IDLE";
static uint32_t next_sample_ms;
static uint64_t sample_total_us;
static uint32_t sample_count;
static uint8_t delayed_streak;

#define IMU_SAMPLE_PERIOD_MS 10U
#define IMU_SAMPLE_STALE_MS  35U
#define IMU_DELAY_TRANSIENT_MS 100U
#define IMU_DELAY_FAULT_COUNT   3U

static void invalidate_state(inertial_fault_t fault)
{
    state.ready = false;
    state.heading_valid = false;
    state.displacement_valid = false;
    state.last_fault = fault;
}

/* Fault bookkeeping shared by imu_poll() and imu_restore_saved().
 *
 * imu_poll() cannot report a rejected restore on its own: it returns on its
 * very first line while heading_valid is false, so every counter it owns stays
 * at zero. The car then refuses to start with nothing in the log and nothing in
 * imu_health(). Recording here makes that latch countable and visible. */
static void record_fault(inertial_fault_t fault, uint32_t dt)
{
    if (health.first_fault == INERTIAL_FAULT_NONE) {
        health.first_fault = fault;
        health.first_fault_ms = millis();
        health.first_fault_interval_ms = dt;
        health.first_fault_phase = motion_phase;
    }
    health.last_fault = fault;
    health.last_fault_ms = millis();
    health.fault_count++;
    health.recovered = false;
    had_fault = true;
    active_fault = fault;
}

/* Angle between two direction vectors in degrees; NAN if either is degenerate. */
static float angle_between_deg(const float a[3], const float b[3])
{
    const float na = sqrtf(a[0]*a[0] + a[1]*a[1] + a[2]*a[2]);
    const float nb = sqrtf(b[0]*b[0] + b[1]*b[1] + b[2]*b[2]);
    if (!(na > 1e-6f) || !(nb > 1e-6f)) return NAN;
    float c = (a[0]*b[0] + a[1]*b[1] + a[2]*b[2]) / (na * nb);
    if (c > 1.0f) c = 1.0f;
    if (c < -1.0f) c = -1.0f;
    return acosf(c) * 57.295780f;
}

/* Latch a failed restore and say why. This build has no float printf
 * (newlib-nano without _printf_float), so the angle is printed as 0.1 degree
 * units split into integer parts. */
static bool restore_failed(const char *why, float angle_deg)
{
    invalidate_state(INERTIAL_FAULT_ATTITUDE);
    have_mount = false;
    record_fault(INERTIAL_FAULT_ATTITUDE, 0U);
    if (isfinite(angle_deg)) {
        const long a10 = (long)(angle_deg * 10.0f);
        const long whole = a10 / 10;
        const long frac = (a10 < 0 ? -a10 : a10) % 10;
        log_printf("[IMU] 标定恢复失败(%s)，与标定姿态相差 %ld.%ld 度(上限 5.0)\r\n",
                   why, whole, frac);
    } else {
        log_printf("[IMU] 标定恢复失败(%s)\r\n", why);
    }
    return false;
}

/* ---------------- 位操作 ---------------- */
static inline void scl_hi(void) { GPIOB_ODR |=  (1UL << PIN_SCL); }
static inline void scl_lo(void) { GPIOB_ODR &= ~(1UL << PIN_SCL); }
static inline void sda_hi(void) { GPIOB_ODR |=  (1UL << PIN_SDA); }
static inline void sda_lo(void) { GPIOB_ODR &= ~(1UL << PIN_SDA); }
static inline int  sda_rd(void) { return (int)((GPIOB_IDR >> PIN_SDA) & 1U); }

static void bb_delay(void)
{
    for (volatile uint32_t i = 0; i < 60U; i++) { __asm volatile ("nop"); }
}

/* ---------------- 软件 I2C ---------------- */
static void bb_init(void)
{
    RCC_AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    (void)RCC_AHB1ENR;

    /* PB10/PB11：通用开漏输出 */
    GPIOB_MODER &= ~((3UL << (PIN_SCL * 2)) | (3UL << (PIN_SDA * 2)));
    GPIOB_MODER |=  ((1UL << (PIN_SCL * 2)) | (1UL << (PIN_SDA * 2)));
    GPIOB_OTYPER |= ((1UL << PIN_SCL) | (1UL << PIN_SDA));   /* 开漏 */
    GPIOB_OSPEEDR |= ((3UL << (PIN_SCL * 2)) | (3UL << (PIN_SDA * 2)));
    GPIOB_PUPDR &= ~((3UL << (PIN_SCL * 2)) | (3UL << (PIN_SDA * 2)));
    GPIOB_PUPDR |=  ((1UL << (PIN_SCL * 2)) | (1UL << (PIN_SDA * 2)));  /* 上拉 */

    scl_hi();
    sda_hi();
    bb_delay();
    bb_delay();
}

/* 总线解锁：SDA 低时给 SCL 打 9 个脉冲，再产生 STOP */
static void i2c_recover(void)
{
    sda_hi();
    scl_hi();
    bb_delay();

    for (int i = 0; i < 9; i++) {
        scl_lo(); bb_delay();
        scl_hi(); bb_delay();
    }

    /* STOP：SCL 高时 SDA 低->高 */
    scl_lo(); bb_delay();
    sda_lo(); bb_delay();
    scl_hi(); bb_delay();
    sda_hi(); bb_delay();
}

static void bb_start(void)
{
    sda_hi();
    scl_hi();
    bb_delay();
    sda_lo();
    bb_delay();
    scl_lo();
    bb_delay();
}

static void bb_stop(void)
{
    sda_lo();
    bb_delay();
    scl_hi();
    bb_delay();
    sda_hi();
    bb_delay();
}

/* 返回 0=收到 ACK, 1=NACK */
static int bb_write(uint8_t b)
{
    for (int i = 0; i < 8; i++) {
        if (b & 0x80U) { sda_hi(); } else { sda_lo(); }
        b <<= 1;
        bb_delay();
        scl_hi();
        bb_delay();
        scl_lo();
        bb_delay();
    }
    /* 第 9 个时钟读 ACK */
    sda_hi();               /* 释放 SDA 给从机 */
    bb_delay();
    scl_hi();
    bb_delay();
    int nack = sda_rd();    /* 1 = 未应答 */
    scl_lo();
    bb_delay();
    return nack;
}

static uint8_t bb_read(int ack)
{
    uint8_t v = 0U;
    sda_hi();               /* 释放 */
    for (int i = 0; i < 8; i++) {
        bb_delay();
        scl_hi();
        bb_delay();
        v = (uint8_t)((v << 1) | (uint8_t)sda_rd());
        scl_lo();
        bb_delay();
    }
    /* 第 9 个时钟：主机发 ACK/NACK */
    if (ack) { sda_lo(); } else { sda_hi(); }
    bb_delay();
    scl_hi();
    bb_delay();
    scl_lo();
    sda_hi();
    bb_delay();
    return v;
}

static int mpu_write_reg(uint8_t reg, uint8_t val)
{
    bb_start();
    if (bb_write((uint8_t)(MPU_ADDR << 1)) != 0 ||
        bb_write(reg) != 0 || bb_write(val) != 0) {
        bb_stop();
        return 0;
    }
    bb_stop();
    return 1;
}

static int mpu_read_regs(uint8_t reg, uint8_t *buf, uint8_t len)
{
    if (len == 0U) { return 0; }

    bb_start();
    if (bb_write((uint8_t)(MPU_ADDR << 1)) != 0 || bb_write(reg) != 0) {
        bb_stop();
        return 0;
    }

    bb_start();                                  /* 重复起始 */
    if (bb_write((uint8_t)((MPU_ADDR << 1) | 1U)) != 0) {
        bb_stop();
        return 0;
    }

    for (uint8_t i = 0U; i < len; i++) {
        buf[i] = bb_read(i < (uint8_t)(len - 1U));
    }
    bb_stop();
    return 1;
}

/* ---------------- 对外接口 ---------------- */
static int mpu_whoami(void)
{
    uint8_t w = 0U;
    if (!mpu_read_regs(REG_WHO_AM_I, &w, 1U)) { return -1; }
    return (int)w;
}

bool imu_init(void)
{
    s_ok = false;
    invalidate_state(INERTIAL_FAULT_SAMPLE_IO);
    imu_zero_yaw();

    bb_init();
    i2c_recover();

    int who = mpu_whoami();
    if (who < 0) {
        /* 重试一次（首次上电模块可能未就绪）*/
        i2c_recover();
        who = mpu_whoami();
    }
    if (who != 0x68 && who != 0x70) {
        return false;
    }

    /* 复位 */
    if (!mpu_write_reg(REG_PWR_MGMT_1, 0x80U)) return false;
    delay_ms(100);

    /* 唤醒，时钟源 X 轴陀螺 PLL */
    if (!mpu_write_reg(REG_PWR_MGMT_1, 0x01U) || !mpu_write_reg(REG_PWR_MGMT_2, 0x00U) ||
        !mpu_write_reg(REG_SMPLRT_DIV, 4U) || !mpu_write_reg(REG_CONFIG, 3U) ||
        !mpu_write_reg(REG_GYRO_CONFIG, 0x08U) || !mpu_write_reg(REG_ACCEL_CONFIG, 0x08U))
        return false;

    delay_ms(100);

    /* 回读校验 */
    uint8_t gcfg[2];
    if (!mpu_read_regs(REG_GYRO_CONFIG, gcfg, 2U) ||
        (gcfg[0] & 0x18U) != 0x08U || (gcfg[1] & 0x18U) != 0x08U) {
        return false;
    }

    s_ok = true;
    health.sensor_ok = true;
    last_sample=millis();
    next_sample_ms=last_sample+IMU_SAMPLE_PERIOD_MS;
    return true;
}

static int16_t be16(const uint8_t *b)
{
    return (int16_t)(((uint16_t)b[0] << 8) | b[1]);
}

bool imu_sample(int16_t axes[6])
{
    uint8_t buf[14];
    if (!s_ok || !mpu_read_regs(REG_ACCEL_XOUT_H,buf,sizeof buf)) return false;
    for(int k=0;k<3;k++) {
        axes[k]=be16(buf+2*k);
        axes[k+3]=be16(buf+8+2*k);
    }
    return true;
}

void imu_set_mount(const mounting_t *m) {
    have_mount=m!=NULL;
    if(m) mount=*m;
    have_level=false;
    invalidate_state(INERTIAL_FAULT_ATTITUDE);
}
const mounting_t *imu_mount(void) { return have_mount ? &mount : NULL; }
const inertial_t *imu_data(void) { return &state; }

static bool store_calibration(void)
{
    cfg_imu_t *dst=&config_get()->imu_cal;
    if(!have_mount || !state.ready || !s_ok) return false;
    memset(dst,0,sizeof(*dst));
    dst->magic=CFG_IMU_MAGIC;
    memcpy(dst->up,state.mount.up,sizeof(dst->up));
    memcpy(dst->forward,state.mount.forward,sizeof(dst->forward));
    dst->gravity=state.gravity;
    memcpy(dst->bias,state.bias,sizeof(dst->bias));
    return config_save();
}

bool imu_restore_saved(void)
{
    const cfg_imu_t *src=&config_get()->imu_cal;
    mounting_t saved,adjusted;
    inertial_t probe={0};
    float bias[3],mean[3],mag;
    int32_t sum[3]={0,0,0};
    if(!s_ok || src->magic!=CFG_IMU_MAGIC) {
        invalidate_state(INERTIAL_FAULT_ATTITUDE);
        have_mount=false;
        return false;
    }
    memcpy(saved.up,src->up,sizeof(saved.up));
    memcpy(saved.forward,src->forward,sizeof(saved.forward));
    memcpy(bias,src->bias,sizeof(bias));
    if(!inertial_restore(&probe,&saved,src->gravity,bias)) {
        invalidate_state(INERTIAL_FAULT_ATTITUDE);
        have_mount=false;
        return false;
    }
    for(int n=0;n<16;n++) {
        int16_t raw[6];
        if(!imu_sample(raw)) {
            invalidate_state(INERTIAL_FAULT_SAMPLE_IO);
            have_mount=false;
            return false;
        }
        for(int k=0;k<3;k++) sum[k]+=raw[k];
        delay_ms(5);
    }
    for(int k=0;k<3;k++) {
        mean[k]=(float)sum[k]/16.0f;
    }
    mag=sqrtf(mean[0]*mean[0]+mean[1]*mean[1]+mean[2]*mean[2]);
    /* Keep the learned forward axis, but re-level it to the surface where the
       car is resting now. Otherwise a small floor change leaks gravity into
       body acceleration and the quiet detector can never engage. */
    if(!isfinite(mag)) {
        return restore_failed("重力非法", NAN);
    }
    if(!inertial_relevel(&adjusted,&saved,mean)) {
        return restore_failed("姿态超差", angle_between_deg(saved.up,mean));
    }
    if(!inertial_restore(&state,&adjusted,mag,bias)) {
        return restore_failed("参数越界", angle_between_deg(saved.up,mean));
    }
    mount=state.mount;
    have_mount=true;
    have_level=false;
    last_sample=millis();
    next_sample_ms=last_sample+IMU_SAMPLE_PERIOD_MS;
    return true;
}

bool imu_setup(unsigned stage)
{
    invalidate_state(INERTIAL_FAULT_ATTITUDE);
    if(stage==0) have_mount=have_level=false;
    if(stage>2 || (stage==1&&!have_level) || (stage==2&&!have_mount)) return false;
    if(!imu_init()) return false;
    imu_samples_t samples={0};
    for(int n=0;n<IMU_CAL_SAMPLES;n++) {
        int16_t v[6];
        if(!imu_sample(v)) return false;
        imu_samples_add(&samples,v);
        delay_ms(5);
    }
    int32_t up[3],bias[3];
    if(!imu_mount_fit(&samples,up,bias)) return false;
    float mean[3], gyro[3];
    for(int i=0;i<3;i++) {
        if(samples.low[i]==samples.high[i] || samples.low[i+3]==samples.high[i+3]) return false;
        mean[i]=samples.sum[i]/(float)samples.count;
        gyro[i]=samples.sum[i+3]/(float)samples.count;
    }
    if(stage==0) {
        memcpy(level,mean,sizeof level);
        have_level=true;
        return true;
    }
    if(stage==1) {
        have_mount=inertial_mount(&mount,level,mean);
        if(have_mount) have_level=false;
        return have_mount;
    }
    last_sample=millis();
    next_sample_ms=last_sample+IMU_SAMPLE_PERIOD_MS;
    if(!inertial_level(&state,&mount,mean,gyro)) return false;
    if(stage==2) {
        bool saved=store_calibration();
        last_sample=millis();
        log_printf(saved ? "[IMU] calibration saved to Flash\r\n"
                         : "[IMU] calibration save failed\r\n");
    }
    return true;
}

void imu_poll(bool neutral) {
    if(!state.heading_valid) return;
    uint32_t now=millis();
    if((int32_t)(now-next_sample_ms)<0) return;
    next_sample_ms=now+IMU_SAMPLE_PERIOD_MS;

    uint32_t sample_start=clock_cycles();
    int16_t v[6];
    uint32_t dt=now-last_sample;
    health.sample_interval_ms=dt;
    bool frame_ok=false;
    if(dt>IMU_SAMPLE_STALE_MS) {
        bool transient=dt<=IMU_DELAY_TRANSIENT_MS &&
                       delayed_streak+1U<IMU_DELAY_FAULT_COUNT;
        if(transient) {
            delayed_streak++;
            health.delayed_intervals++;
            health.skipped_intervals++;
            last_sample=now;
            if(health.delayed_intervals==1U) {
                log_printf("[IMU] 偶发采样延迟=%lums，跳过一帧\r\n",
                           (unsigned long)dt);
            }
        } else {
            invalidate_state(INERTIAL_FAULT_SAMPLE_INTERVAL);
        }
    } else {
        delayed_streak=0;
        frame_ok=imu_sample(v);
        if(!frame_ok) {
            invalidate_state(INERTIAL_FAULT_SAMPLE_IO);
        } else {
            frame_ok=inertial_step(&state,v,dt,neutral);
        }
        last_sample=now;
    }

    uint32_t sample_us=clock_cycles_to_us(clock_cycles()-sample_start);
    health.sample_duration_us=sample_us;
    if(sample_us>health.sample_duration_max_us) health.sample_duration_max_us=sample_us;
    sample_total_us+=sample_us;
    sample_count++;
    health.sample_duration_avg_us=sample_total_us/sample_count;
    health.sample_count=sample_count;

    inertial_fault_t fault=state.last_fault;
    /* 只把航向失效当故障上报。本车不用惯性位移（定距靠编码器），
     * 位移越界只影响 displacement_valid，不应刷"失效"日志干扰排查。 */
    bool faulted=!state.heading_valid;
    if(faulted && (!had_fault || active_fault!=fault)) {
        record_fault(fault,dt);
        log_printf("[IMU] %s失效，原因=%s 采样=%lums 阶段=%s\r\n",
                   state.heading_valid ? "位移" : "航向", inertial_fault_name(fault),
                   (unsigned long)dt, motion_phase);
    }
    if(faulted) {
        had_fault=true;
        active_fault=fault;
    } else if(had_fault) {
        health.recovered=true;
        had_fault=false;
        active_fault=INERTIAL_FAULT_NONE;
        log_printf("[IMU] 已自动恢复，采样=%lums 阶段=%s\r\n",
                   (unsigned long)dt, motion_phase);
    }
    health.sensor_ok=s_ok && (frame_ok || (!faulted && dt>IMU_SAMPLE_STALE_MS));
    health.heading_valid=state.heading_valid;
    health.displacement_valid=state.displacement_valid;
}

int32_t imu_yaw_cd(void) { return (int32_t)lroundf(state.yaw*100); }
int32_t imu_yaw_d10(void) { return imu_yaw_cd()/10; }
int32_t imu_rate_d10(void) { return (int32_t)lroundf(state.rate*10); }
bool imu_ok(void) { return s_ok && state.heading_valid && millis()-last_sample<=35; }
bool imu_displacement_ok(void) { return imu_ok() && state.displacement_valid; }
const imu_health_t *imu_health(void) {
    health.sensor_ok = s_ok;
    health.heading_valid = imu_ok();
    health.displacement_valid = imu_displacement_ok();
    return &health;
}
const char *imu_heading_fault_name(void) {
    if (!state.heading_valid) {
        return state.last_fault != INERTIAL_FAULT_NONE ?
               inertial_fault_name(state.last_fault) : "航向不可用";
    }
    return millis()-last_sample>35 ? "采样间隔超限" : "航向有效";
}
const char *imu_displacement_fault_name(void) {
    if (!state.displacement_valid) {
        return state.last_fault != INERTIAL_FAULT_NONE ?
               inertial_fault_name(state.last_fault) : "惯性位移不可用";
    }
    return millis()-last_sample>35 ? "采样间隔超限" : "位移有效";
}
void imu_set_motion_phase(const char *phase) { motion_phase=phase ? phase : "IDLE"; }
const char *imu_motion_phase(void) { return motion_phase; }
void imu_zero_yaw(void) { state.yaw=0; }
void imu_reset_pose(void) { inertial_zero(&state); }
void imu_begin_leg(void) { inertial_begin(&state); }
void imu_set_translation_inhibit(bool inhibited) { inertial_set_translation_inhibit(&state, inhibited); }
