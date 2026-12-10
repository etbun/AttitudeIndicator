// i2c_bus.cpp - see i2c_bus.h for why there are two implementations.
#include "i2c_bus.h"
#include <initializer_list>
#include "pico/stdlib.h"

// =============================================================================
// HardwareI2C
// =============================================================================

// Every call gets a timeout so a loose wire makes the read fail instead of
// hanging the whole program forever.
static constexpr unsigned I2C_TIMEOUT_US = 5000;

HardwareI2C::HardwareI2C(i2c_inst_t* i2c, int sda, int scl, unsigned baud) : i2c_(i2c) {
    i2c_init(i2c_, baud);
    gpio_set_function(sda, GPIO_FUNC_I2C);
    gpio_set_function(scl, GPIO_FUNC_I2C);
    // Internal pull-ups (~50k) - weak, but most breakout boards add their own.
    gpio_pull_up(sda);
    gpio_pull_up(scl);
}

bool HardwareI2C::write_reg(uint8_t addr, uint8_t reg, uint8_t value) {
    // A register write is just two bytes: [register number, value].
    uint8_t buf[2] = {reg, value};
    return i2c_write_timeout_us(i2c_, addr, buf, 2, false, I2C_TIMEOUT_US) == 2;
}

bool HardwareI2C::read_regs(uint8_t addr, uint8_t reg, uint8_t* out, size_t len) {
    // Step 1: write the register number we want to start from.
    //         nostop=true keeps the bus claimed ("repeated start") so nobody
    //         can sneak in between the two halves.
    if (i2c_write_timeout_us(i2c_, addr, &reg, 1, true, I2C_TIMEOUT_US) != 1) return false;
    // Step 2: read len bytes. The chip auto-increments the register address.
    return i2c_read_timeout_us(i2c_, addr, out, len, false, I2C_TIMEOUT_US) == int(len);
}

bool HardwareI2C::probe(uint8_t addr) {
    uint8_t dummy;
    return i2c_read_timeout_us(i2c_, addr, &dummy, 1, false, I2C_TIMEOUT_US) >= 0;
}

// =============================================================================
// SoftI2C - the I2C protocol done by hand
// =============================================================================
//
// Quick protocol refresher:
//   - SCL is the clock, SDA is data. Data may only change while SCL is LOW;
//     the receiver samples SDA while SCL is HIGH.
//   - START = SDA falls while SCL is high.  STOP = SDA rises while SCL is high.
//     (Those are the only times SDA changes with SCL high, which is how every
//     device on the bus recognises them.)
//   - Each byte is 8 bits MSB-first, then a 9th clock where the RECEIVER
//     pulls SDA low to ACK ("got it").

// Half a clock period. 3 us high + 3 us low ~= 150 kHz (plus GPIO overhead).
static inline void half_bit() { sleep_us(3); }

SoftI2C::SoftI2C(int sda, int scl) : sda_(sda), scl_(scl) {
    for (int pin : {sda_, scl_}) {
        gpio_init(pin);
        gpio_pull_up(pin);         // pull-up makes "released" read as HIGH
        gpio_put(pin, 0);          // when we DO drive the pin, drive it LOW
        gpio_set_dir(pin, GPIO_IN);  // start released (bus idle = both high)
    }
}

void SoftI2C::sda_release() { gpio_set_dir(sda_, GPIO_IN); }
void SoftI2C::sda_low()     { gpio_set_dir(sda_, GPIO_OUT); }
void SoftI2C::scl_release() { gpio_set_dir(scl_, GPIO_IN); }
void SoftI2C::scl_low()     { gpio_set_dir(scl_, GPIO_OUT); }
bool SoftI2C::sda_read()    { return gpio_get(sda_); }

void SoftI2C::start() {
    sda_release(); scl_release(); half_bit();  // make sure both are high
    sda_low();  half_bit();                    // SDA falls while SCL high = START
    scl_low();  half_bit();                    // ready to clock out data
}

void SoftI2C::stop() {
    sda_low();     half_bit();
    scl_release(); half_bit();
    sda_release(); half_bit();                 // SDA rises while SCL high = STOP
}

bool SoftI2C::write_byte(uint8_t b) {
    for (int i = 7; i >= 0; --i) {             // MSB first
        if (b & (1 << i)) sda_release(); else sda_low();  // set bit while SCL low
        half_bit();
        scl_release(); half_bit();             // clock high: device samples bit
        scl_low();
    }
    // 9th clock: let go of SDA and see if the device pulls it low (ACK).
    sda_release(); half_bit();
    scl_release(); half_bit();
    bool ack = !sda_read();
    scl_low();
    return ack;
}

uint8_t SoftI2C::read_byte(bool send_ack) {
    uint8_t b = 0;
    sda_release();                             // the DEVICE drives SDA now
    for (int i = 0; i < 8; ++i) {
        half_bit();
        scl_release(); half_bit();             // clock high: sample the bit
        b = (b << 1) | (sda_read() ? 1 : 0);
        scl_low();
    }
    // 9th clock: WE answer. ACK (low) = keep going, NACK (high) = last byte.
    if (send_ack) sda_low(); else sda_release();
    half_bit();
    scl_release(); half_bit();
    scl_low();
    sda_release();
    return b;
}

bool SoftI2C::write_reg(uint8_t addr, uint8_t reg, uint8_t value) {
    start();
    // First byte of any transfer: 7-bit address shifted left, + R/W bit (0 = write).
    bool ok = write_byte(addr << 1) && write_byte(reg) && write_byte(value);
    stop();
    return ok;
}

bool SoftI2C::read_regs(uint8_t addr, uint8_t reg, uint8_t* out, size_t len) {
    // Same shape as the hardware version: write register number, then a
    // "repeated start" (start again without a stop) and read.
    start();
    if (!write_byte(addr << 1) || !write_byte(reg)) { stop(); return false; }
    start();
    if (!write_byte((addr << 1) | 1)) { stop(); return false; }  // R/W bit 1 = read
    for (size_t i = 0; i < len; ++i) {
        out[i] = read_byte(i + 1 < len);       // ACK every byte except the last
    }
    stop();
    return true;
}

bool SoftI2C::probe(uint8_t addr) {
    start();
    bool ack = write_byte(addr << 1);
    stop();
    return ack;
}
