/* PCA9685 driver over I2C1 PB8/PB9, I2C3 PA8/PC9, or a bit-banged fallback.
 *
 * The project already bit-bangs the IMU on a separate GPIO pair. Keeping this
 * bus independent avoids sharing a bus lock between 100 Hz IMU sampling and
 * servo writes. Hardware I2C is tried first. The bit-banged path remains for
 * boards whose pull-ups or wire routing do not work with the peripheral. */
#include "pca9685.h"

#include "clock.h"
#include "stm32f4xx.h"

static uint8_t pca_addr = 0x40U;
static uint8_t pin_scl = 8U;
static uint8_t pin_sda = 9U;
static bool swapped_pins;
static bool hardware_i2c;
static bool alternate_pins;
static unsigned bus_delay_loops = 600U;
static I2C_TypeDef *hardware_bus = I2C1;

#define REG_MODE1 0x00U
#define REG_MODE2 0x01U
#define REG_LED0_ON_L 0x06U
#define REG_PRESCALE 0xFEU
/* This PCA9685 module uses an approximately 28.7 MHz oscillator. */
#define PCA_PRESCALE_VALUE 139U

static void scl_hi(void) { GPIOB->BSRR = 1UL << pin_scl; }
static void scl_lo(void) { GPIOB->BSRR = 1UL << (pin_scl + 16U); }
static void sda_hi(void) { GPIOB->BSRR = 1UL << pin_sda; }
static void sda_lo(void) { GPIOB->BSRR = 1UL << (pin_sda + 16U); }
static unsigned sda_read(void) { return (GPIOB->IDR >> pin_sda) & 1U; }

static void bus_delay(void)
{
    /* 轻微的软件延时，把总线控制在约 100 kHz。PCA9685 虽然支持高速
     * I2C，但杜邦线和模块上拉下使用较慢时序更稳。 */
    for (volatile unsigned i = 0U; i < bus_delay_loops; ++i) __asm volatile("nop");
}

static void bus_init(uint8_t scl, uint8_t sda)
{
    pin_scl = scl;
    pin_sda = sda;
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    (void)RCC->AHB1ENR;

    /* Drive the output latches high before switching to open drain so neither
     * line glitches low while the pins are reconfigured. */
    scl_hi();
    sda_hi();
    GPIOB->OTYPER |= (1UL << pin_scl) | (1UL << pin_sda);
    GPIOB->OSPEEDR = (GPIOB->OSPEEDR & ~((3UL << (pin_scl * 2U)) |
                                        (3UL << (pin_sda * 2U)))) |
                     (3UL << (pin_scl * 2U)) | (3UL << (pin_sda * 2U));
    GPIOB->PUPDR = (GPIOB->PUPDR & ~((3UL << (pin_scl * 2U)) |
                                     (3UL << (pin_sda * 2U)))) |
                   (1UL << (pin_scl * 2U)) | (1UL << (pin_sda * 2U));
    GPIOB->MODER = (GPIOB->MODER & ~((3UL << (pin_scl * 2U)) |
                                     (3UL << (pin_sda * 2U)))) |
                   (1UL << (pin_scl * 2U)) | (1UL << (pin_sda * 2U));
    bus_delay();
}

static void bus_recover(void)
{
    sda_hi();
    scl_hi();
    bus_delay();
    for (unsigned i = 0U; i < 9U; ++i) {
        scl_lo();
        bus_delay();
        scl_hi();
        bus_delay();
    }
    scl_lo();
    bus_delay();
    sda_lo();
    bus_delay();
    scl_hi();
    bus_delay();
    sda_hi();
    bus_delay();
}

static void bus_start(void)
{
    sda_hi();
    scl_hi();
    bus_delay();
    sda_lo();
    bus_delay();
    scl_lo();
    bus_delay();
}

static void bus_stop(void)
{
    sda_lo();
    bus_delay();
    scl_hi();
    bus_delay();
    sda_hi();
    bus_delay();
}

static bool write_byte(uint8_t value)
{
    for (unsigned bit = 0U; bit < 8U; ++bit) {
        if (value & 0x80U) sda_hi(); else sda_lo();
        value <<= 1;
        bus_delay();
        scl_hi();
        bus_delay();
        scl_lo();
        bus_delay();
    }
    sda_hi();
    bus_delay();
    scl_hi();
    bus_delay();
    const bool nack = sda_read() != 0U;
    scl_lo();
    bus_delay();
    return !nack;
}

static uint8_t read_byte(bool acknowledge)
{
    uint8_t value = 0U;
    sda_hi();
    for (unsigned bit = 0U; bit < 8U; ++bit) {
        bus_delay();
        scl_hi();
        bus_delay();
        value = (uint8_t)((value << 1U) | (uint8_t)sda_read());
        scl_lo();
        bus_delay();
    }
    if (acknowledge) sda_lo(); else sda_hi();
    bus_delay();
    scl_hi();
    bus_delay();
    scl_lo();
    sda_hi();
    bus_delay();
    return value;
}

static bool write_reg(uint8_t reg, uint8_t value)
{
    bus_start();
    const bool ok = write_byte((uint8_t)(pca_addr << 1U)) &&
                    write_byte(reg) && write_byte(value);
    bus_stop();
    return ok;
}

static bool read_reg(uint8_t reg, uint8_t *value)
{
    if (!value) return false;
    bus_start();
    bool ok = write_byte((uint8_t)(pca_addr << 1U)) && write_byte(reg);
    if (ok) {
        bus_start();
        ok = write_byte((uint8_t)((pca_addr << 1U) | 1U));
        if (ok) *value = read_byte(false);
    }
    bus_stop();
    return ok;
}

static bool write_channel(uint8_t channel, uint16_t off_count)
{
    if (channel >= 16U) return false;
    const uint8_t reg = (uint8_t)(REG_LED0_ON_L + channel * 4U);
    bus_start();
    bool ok = write_byte((uint8_t)(pca_addr << 1U)) && write_byte(reg);
    if (ok) ok = write_byte(0U) && write_byte(0U);
    if (ok) ok = write_byte((uint8_t)(off_count & 0xFFU)) &&
                 write_byte((uint8_t)(off_count >> 8U));
    bus_stop();
    return ok;
}

static void pca_general_call_reset(void)
{
    /* The PCA9685 software-reset sequence uses general-call address 0x00
     * followed by 0x06. Clock both bytes even when the address is NACKed so a
     * slave left mid-transaction can still consume the reset command. */
    bus_init(8U, 9U);
    bus_recover();
    bus_start();
    (void)write_byte(0x00U);
    (void)write_byte(0x06U);
    bus_stop();
    delay_ms(5U);
}

static bool wait_sr1(uint32_t mask, uint32_t timeout)
{
    while (timeout--) {
        if (hardware_bus->SR1 & mask) return true;
    }
    return false;
}

static void hardware_stop(void)
{
    hardware_bus->CR1 |= I2C_CR1_STOP;
    uint32_t timeout = 20000U;
    while (timeout-- && (hardware_bus->SR2 & I2C_SR2_BUSY)) {
    }
}

static bool hardware_start(void)
{
    uint32_t timeout = 20000U;
    hardware_bus->CR1 |= I2C_CR1_START;
    if (!wait_sr1(I2C_SR1_SB, timeout)) return false;
    return true;
}

static bool hardware_address(uint8_t address, bool read)
{
    hardware_bus->DR = (uint8_t)((address << 1U) | (read ? 1U : 0U));
    uint32_t timeout = 20000U;
    while (timeout--) {
        const uint32_t status = hardware_bus->SR1;
        if (status & I2C_SR1_AF) {
            hardware_bus->SR1 &= ~I2C_SR1_AF;
            hardware_stop();
            return false;
        }
        if (status & I2C_SR1_ADDR) {
            (void)hardware_bus->SR2;
            return true;
        }
    }
    hardware_stop();
    return false;
}

static bool hardware_write_regs(uint8_t address, uint8_t reg,
                                const uint8_t *data, unsigned count)
{
    if (!hardware_start() || !hardware_address(address, false)) return false;
    if (!wait_sr1(I2C_SR1_TXE, 20000U)) { hardware_stop(); return false; }
    hardware_bus->DR = reg;
    for (unsigned i = 0U; i < count; ++i) {
        if (!wait_sr1(I2C_SR1_TXE, 20000U)) { hardware_stop(); return false; }
        hardware_bus->DR = data[i];
    }
    if (!wait_sr1(I2C_SR1_BTF, 20000U)) { hardware_stop(); return false; }
    hardware_stop();
    return true;
}

static bool hardware_read_reg(uint8_t address, uint8_t reg, uint8_t *value)
{
    if (!value) return false;
    if (!hardware_start() || !hardware_address(address, false)) return false;
    if (!wait_sr1(I2C_SR1_TXE, 20000U)) { hardware_stop(); return false; }
    hardware_bus->DR = reg;
    if (!wait_sr1(I2C_SR1_BTF, 20000U)) { hardware_stop(); return false; }

    /* A one-byte receive is a special STM32 sequence: disable ACK before
     * clearing ADDR, then program STOP and read the received byte. Clearing
     * ADDR first would let the peripheral acknowledge and clock another byte. */
    if (!hardware_start()) return false;
    hardware_bus->DR = (uint8_t)((address << 1U) | 1U);
    uint32_t timeout = 20000U;
    while (timeout--) {
        const uint32_t status = hardware_bus->SR1;
        if (status & I2C_SR1_AF) {
            hardware_bus->SR1 &= ~I2C_SR1_AF;
            hardware_stop();
            return false;
        }
        if (status & I2C_SR1_ADDR) break;
    }
    if (!(hardware_bus->SR1 & I2C_SR1_ADDR)) { hardware_stop(); return false; }
    hardware_bus->CR1 &= ~I2C_CR1_ACK;
    (void)hardware_bus->SR1;
    (void)hardware_bus->SR2;
    hardware_bus->CR1 |= I2C_CR1_STOP;
    if (!wait_sr1(I2C_SR1_RXNE, 20000U)) {
        uint32_t idle_timeout = 20000U;
        while (idle_timeout-- && (hardware_bus->SR2 & I2C_SR2_BUSY)) {
        }
        return false;
    }
    *value = (uint8_t)hardware_bus->DR;
    uint32_t idle_timeout = 20000U;
    while (idle_timeout-- && (hardware_bus->SR2 & I2C_SR2_BUSY)) {
    }
    return true;
}

static void hardware_i2c_clock_init(I2C_TypeDef *bus)
{
    hardware_bus = bus;
    bus->CR1 &= ~I2C_CR1_PE;
    bus->CR1 |= I2C_CR1_SWRST;
    bus->CR1 &= ~I2C_CR1_SWRST;
    uint32_t pclk_mhz = clock_apb1_hz() / 1000000U;
    bus->CR2 = pclk_mhz;
    bus->CCR = clock_apb1_hz() / 200000U; /* 100 kHz standard mode. */
    bus->TRISE = pclk_mhz + 1U;
    bus->CR1 = I2C_CR1_PE | I2C_CR1_ACK;
    delay_ms(1U);
}

static void hardware_i2c_init_primary(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    RCC->APB1ENR |= RCC_APB1ENR_I2C1EN;
    (void)RCC->AHB1ENR;
    (void)RCC->APB1ENR;

    GPIOB->OTYPER |= (1UL << 8U) | (1UL << 9U);
    GPIOB->PUPDR = (GPIOB->PUPDR & ~((3UL << 16U) | (3UL << 18U))) |
                   (1UL << 16U) | (1UL << 18U);
    GPIOB->MODER = (GPIOB->MODER & ~((3UL << 16U) | (3UL << 18U))) |
                   (2UL << 16U) | (2UL << 18U);
    GPIOB->AFR[1] = (GPIOB->AFR[1] & ~0x000000FFUL) | 0x00000044UL;
    alternate_pins = false;
    hardware_i2c_clock_init(I2C1);
}

static void hardware_i2c_init_alternate(void)
{
    /* I2C3 alternate mapping: PA8=SCL and PC9=SDA, both AF4. */
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOCEN;
    RCC->APB1ENR |= RCC_APB1ENR_I2C3EN;
    (void)RCC->AHB1ENR;
    (void)RCC->APB1ENR;

    GPIOA->OTYPER |= 1UL << 8U;
    GPIOA->PUPDR = (GPIOA->PUPDR & ~(3UL << 16U)) | (1UL << 16U);
    GPIOA->MODER = (GPIOA->MODER & ~(3UL << 16U)) | (2UL << 16U);
    GPIOA->AFR[1] = (GPIOA->AFR[1] & ~0x0000000FUL) | 0x00000004UL;

    GPIOC->OTYPER |= 1UL << 9U;
    GPIOC->PUPDR = (GPIOC->PUPDR & ~(3UL << 18U)) | (1UL << 18U);
    GPIOC->MODER = (GPIOC->MODER & ~(3UL << 18U)) | (2UL << 18U);
    GPIOC->AFR[1] = (GPIOC->AFR[1] & ~(0xFUL << 4U)) | (4UL << 4U);
    alternate_pins = true;
    hardware_i2c_clock_init(I2C3);
}

static void hardware_i2c_deinit(void)
{
    /* Switch back through PE=0 so a failed scan cannot leave the hardware
     * peripheral owning the pins while the bit-banged fallback recovers. */
    hardware_bus->CR1 &= ~I2C_CR1_PE;
    hardware_bus->CR1 |= I2C_CR1_SWRST;
    hardware_bus->CR1 &= ~I2C_CR1_SWRST;
}

static bool configure_hardware_address(uint8_t address)
{
    pca_addr = address;
    uint8_t mode = 0U;
    if (!hardware_read_reg(address, REG_MODE1, &mode)) return false;
    const uint8_t sleep = 0x10U;
    const uint8_t mode2 = 0x04U;
    const uint8_t prescale = PCA_PRESCALE_VALUE;
    const uint8_t wake = 0x20U;
    const uint8_t off[] = {0U, 0U, 0U, 0x10U};
    if (!hardware_write_regs(address, REG_MODE1, &sleep, 1U)) return false;
    if (!hardware_write_regs(address, REG_MODE2, &mode2, 1U)) return false;
    if (!hardware_write_regs(address, REG_PRESCALE, &prescale, 1U)) return false;
    delay_ms(2U);
    if (!hardware_write_regs(address, REG_MODE1, &wake, 1U)) return false;
    delay_ms(2U);
    for (uint8_t channel = 0U; channel < 16U; ++channel) {
        const uint8_t reg = (uint8_t)(REG_LED0_ON_L + channel * 4U);
        if (!hardware_write_regs(address, reg, off, sizeof(off))) return false;
    }
    hardware_i2c = true;
    swapped_pins = false;
    return true;
}

static bool configure_device(uint8_t scl, uint8_t sda, bool swapped,
                             uint8_t address)
{
    bus_init(scl, sda);
    bus_recover();
    pca_addr = address;

    /* Reading MODE1 proves that the scanned address actually ACKed. */
    uint8_t mode = 0U;
    if (!read_reg(REG_MODE1, &mode)) return false;

    /* Put the outputs to sleep while changing the 50 Hz prescaler. */
    if (!write_reg(REG_MODE1, 0x10U)) return false;
    if (!write_reg(REG_MODE2, 0x04U)) return false; /* Totem-pole outputs. */
    if (!write_reg(REG_PRESCALE, PCA_PRESCALE_VALUE)) return false;
    delay_ms(2U);
    if (!write_reg(REG_MODE1, 0x20U)) return false; /* Auto-increment, wake. */
    delay_ms(2U);

    for (uint8_t channel = 0U; channel < 16U; ++channel) {
        if (!write_channel(channel, 0x1000U)) return false;
    }
    alternate_pins = false;
    swapped_pins = swapped;
    return true;
}

bool pca9685_init(void)
{
    swapped_pins = false;
    alternate_pins = false;
    hardware_i2c = false;
    pca_general_call_reset();
    /* Prefer the I2C3 mapping PA8=SCL / PC9=SDA first: the servo header is
     * wired there and PB8/PB9 may already belong to encoder or PWM outputs.
     * Hardware I2C is less sensitive to software-loop timing than the legacy
     * bit-banged fallback below. */
    hardware_i2c_init_alternate();
    for (uint8_t address = 0x40U; address < 0x80U; ++address) {
        if (configure_hardware_address(address)) return true;
    }

    hardware_i2c_deinit();
    alternate_pins = false;

    bus_init(8U, 9U);
    bus_recover();
    hardware_i2c_init_primary();
    for (uint8_t address = 0x40U; address < 0x80U; ++address) {
        if (configure_hardware_address(address)) return true;
    }

    hardware_i2c_deinit();

    for (unsigned speed = 0U; speed < 2U; ++speed) {
        bus_delay_loops = speed == 0U ? 600U : 3000U;
        for (unsigned orientation = 0U; orientation < 2U; ++orientation) {
            const uint8_t scl = orientation == 0U ? 8U : 9U;
            const uint8_t sda = orientation == 0U ? 9U : 8U;
            for (uint8_t address = 0x40U; address < 0x80U; ++address) {
                if (configure_device(scl, sda, orientation != 0U, address)) return true;
            }
        }
    }
    return false;
}

bool pca9685_uses_swapped_pins(void)
{
    return swapped_pins;
}

bool pca9685_uses_alternate_pins(void)
{
    return alternate_pins;
}

uint8_t pca9685_address(void)
{
    return pca_addr;
}

bool pca9685_set_pulse_us(uint8_t channel, uint16_t pulse_us)
{
    if (hardware_i2c) {
        if (channel >= 16U) return false;
        uint16_t counts = 0x1000U;
        if (pulse_us) {
            uint32_t value = ((uint32_t)pulse_us * 4096U + 10000U) / 20000U;
            counts = value > 0x0FFFU ? 0x0FFFU : (uint16_t)value;
        }
        const uint8_t data[] = {0U, 0U, (uint8_t)counts, (uint8_t)(counts >> 8U)};
        return hardware_write_regs(pca_addr,
            (uint8_t)(REG_LED0_ON_L + channel * 4U), data, sizeof(data));
    }
    if (pulse_us == 0U) return write_channel(channel, 0x1000U);
    uint32_t counts = ((uint32_t)pulse_us * 4096U + 10000U) / 20000U;
    if (counts > 0x0FFFU) counts = 0x0FFFU;
    return write_channel(channel, (uint16_t)counts);
}
