// mpu.cpp - see mpu.h.
#include "mpu.h"
#include <cstdio>
#include "pico/stdlib.h"

namespace {
// Register addresses (same on MPU6050 and MPU9250).
constexpr uint8_t PWR_MGMT_1   = 0x6B;  // power: the chip boots ASLEEP, we must wake it
constexpr uint8_t CONFIG       = 0x1A;  // digital low-pass filter
constexpr uint8_t GYRO_CONFIG  = 0x1B;  // gyro full-scale range
constexpr uint8_t ACCEL_CONFIG = 0x1C;  // accel full-scale range
constexpr uint8_t ACCEL_XOUT_H = 0x3B;  // start of 14 bytes: accel xyz, temp, gyro xyz
constexpr uint8_t WHO_AM_I     = 0x75;  // 0x68 = MPU6050, 0x71 = MPU9250, 0x73 = MPU9255

// Conversion from raw counts to real units, for the ranges set in begin():
//   accel +-2 g       -> 16384 counts per g
//   gyro  +-250 deg/s -> 131 counts per deg/s
constexpr float ACCEL_LSB_PER_G = 16384.0f;
constexpr float GYRO_LSB_PER_DPS = 131.0f;
}  // namespace

bool Mpu::begin() {
    // The chip answers at 0x68 if its AD0 pin is low, 0x69 if high. Try both.
    if (bus_.probe(0x68))      addr_ = 0x68;
    else if (bus_.probe(0x69)) addr_ = 0x69;
    else {
        printf("%s: not found at 0x68/0x69\n", name_);
        return false;
    }

    uint8_t who = 0;
    bus_.read_regs(addr_, WHO_AM_I, &who, 1);
    printf("%s: addr 0x%02X, WHO_AM_I = 0x%02X\n", name_, addr_, who);

    bus_.write_reg(addr_, PWR_MGMT_1, 0x80);   // bit 7 = full reset
    sleep_ms(100);
    bus_.write_reg(addr_, PWR_MGMT_1, 0x01);   // wake; clock from gyro PLL (more stable)
    sleep_ms(50);
    bus_.write_reg(addr_, CONFIG, 0x03);       // low-pass ~44 Hz: kills vibration noise
    bus_.write_reg(addr_, GYRO_CONFIG, 0x00);  // +-250 deg/s
    bus_.write_reg(addr_, ACCEL_CONFIG, 0x00); // +-2 g
    return true;
}

bool Mpu::read_raw(ImuSample& s) {
    // One 14-byte burst read gets all six values from the SAME instant.
    // Layout: AX AY AZ TEMP GX GY GZ, each a 16-bit signed number sent
    // high byte first ("big-endian").
    uint8_t b[14];
    if (!bus_.read_regs(addr_, ACCEL_XOUT_H, b, 14)) return false;

    // Glue each pair of bytes back into a signed 16-bit value.
    auto word = [&](int i) { return int16_t((b[i] << 8) | b[i + 1]); };

    s.ax = word(0)  / ACCEL_LSB_PER_G;
    s.ay = word(2)  / ACCEL_LSB_PER_G;
    s.az = word(4)  / ACCEL_LSB_PER_G;
    // bytes 6-7 are temperature - not needed
    s.gx = word(8)  / GYRO_LSB_PER_DPS;
    s.gy = word(10) / GYRO_LSB_PER_DPS;
    s.gz = word(12) / GYRO_LSB_PER_DPS;
    return true;
}

bool Mpu::read(ImuSample& s) {
    if (!read_raw(s)) return false;
    s.gx -= bias_x_;
    s.gy -= bias_y_;
    s.gz -= bias_z_;
    return true;
}

void Mpu::calibrate(int samples) {
    float sx = 0, sy = 0, sz = 0;
    int good = 0;
    for (int i = 0; i < samples; ++i) {
        ImuSample s;
        if (read_raw(s)) {
            sx += s.gx; sy += s.gy; sz += s.gz;
            ++good;
        }
        sleep_ms(5);
    }
    if (good > 0) {
        bias_x_ = sx / good;
        bias_y_ = sy / good;
        bias_z_ = sz / good;
    }
    printf("%s: gyro bias (dps) = %.2f %.2f %.2f\n", name_, bias_x_, bias_y_, bias_z_);
}
