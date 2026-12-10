// i2c_bus.h - one small interface, two ways to talk I2C.
//
// Why two? On the RP2040, GP2/3 and GP6/7 are BOTH wired to the I2C1
// peripheral. One peripheral can't drive two pin pairs at once, so:
//   - MPU6050 on GP6/7 uses the real hardware I2C1     -> HardwareI2C
//   - MPU9250 on GP2/3 uses a bit-banged (software) I2C -> SoftI2C
// The MPU driver only sees the I2CBus interface, so it doesn't care which.
#pragma once
#include <cstdint>
#include <cstddef>
#include "hardware/i2c.h"

class I2CBus {
public:
    virtual ~I2CBus() = default;
    // Write one byte to register `reg` of the device at `addr`.
    virtual bool write_reg(uint8_t addr, uint8_t reg, uint8_t value) = 0;
    // Read `len` consecutive registers starting at `reg` into `out`.
    virtual bool read_regs(uint8_t addr, uint8_t reg, uint8_t* out, size_t len) = 0;
    // True if a device acknowledges at `addr`.
    virtual bool probe(uint8_t addr) = 0;
};

// Uses the RP2040's built-in I2C peripheral. Fast and does the timing for us.
class HardwareI2C : public I2CBus {
public:
    HardwareI2C(i2c_inst_t* i2c, int sda, int scl, unsigned baud = 400'000);
    bool write_reg(uint8_t addr, uint8_t reg, uint8_t value) override;
    bool read_regs(uint8_t addr, uint8_t reg, uint8_t* out, size_t len) override;
    bool probe(uint8_t addr) override;

private:
    i2c_inst_t* i2c_;
};

// "Bit-banged" I2C: we wiggle the two GPIO pins by hand, following the I2C
// protocol step by step. Slower than hardware (~150 kHz here) but works on
// any pins. Plenty for reading 14 bytes per frame.
class SoftI2C : public I2CBus {
public:
    SoftI2C(int sda, int scl);
    bool write_reg(uint8_t addr, uint8_t reg, uint8_t value) override;
    bool read_regs(uint8_t addr, uint8_t reg, uint8_t* out, size_t len) override;
    bool probe(uint8_t addr) override;

private:
    // I2C lines are "open drain": a device may only pull a line LOW or let
    // go of it, and a pull-up resistor makes it HIGH. We mimic that by
    // switching the pin between output-low (pull down) and input (let go).
    void sda_release();
    void sda_low();
    void scl_release();
    void scl_low();
    bool sda_read();

    void start();
    void stop();
    bool write_byte(uint8_t b);         // returns true if the device ACKed
    uint8_t read_byte(bool send_ack);   // ACK = "send me another byte"

    int sda_, scl_;
};
