// mpu.h - accelerometer + gyro from an MPU6050 or MPU9250.
//
// The MPU9250 is basically an MPU6500 (successor to the MPU6050) with a
// magnetometer bolted on, and the accel/gyro registers we use are identical
// on both chips - so one class handles both. The magnetometer is ignored:
// it's only needed for heading, not for pitch/roll.
#pragma once
#include "i2c_bus.h"

// One sample, already converted to real units.
struct ImuSample {
    float ax, ay, az;  // acceleration in g (1.0 = gravity)
    float gx, gy, gz;  // rotation rate in degrees/second
};

class Mpu {
public:
    Mpu(I2CBus& bus, const char* name) : bus_(bus), name_(name) {}

    // Find the chip, wake it up, configure ranges/filter. False = not found.
    bool begin();

    // Read a sample with the gyro bias subtracted. False = I2C error.
    bool read(ImuSample& s);

    // Average the gyro while the board is still; that average is the bias.
    // Every MEMS gyro reads a small non-zero rate at rest; if we don't
    // subtract it, the integrated angle slowly drifts away.
    void calibrate(int samples = 200);

    const char* name() const { return name_; }

private:
    bool read_raw(ImuSample& s);

    I2CBus& bus_;
    const char* name_;
    uint8_t addr_ = 0x68;
    float bias_x_ = 0, bias_y_ = 0, bias_z_ = 0;
};
