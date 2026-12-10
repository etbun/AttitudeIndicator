// main.cpp - artificial horizon on a Raspberry Pi Pico (C++ / Pico SDK).
//
// The same program as the MicroPython version, step for step:
//   1. read accel + gyro from both IMUs and average them
//   2. fuse them with a complementary filter -> pitch & roll angles
//   3. draw sky/ground, pitch ladder and aircraft symbol into a RAM framebuffer
//   4. send the framebuffer to the ST7789 over SPI
//
// Differences from the MicroPython version: there is no text on the screen
// (no font included, to keep things short). The angles and frame rate are
// printed over USB serial instead.

#include <cmath>
#include <cstdio>
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "hardware/spi.h"

#include "st7789.h"
#include "i2c_bus.h"
#include "mpu.h"
#include "horizon.h"

// =============================================================================
// CONFIG - everything you're likely to need to tweak lives here
// =============================================================================

// --- Display (ST7789 on SPI0) ---
// GP18/GP19 are SCK/MOSI. DC, RST, CS and backlight weren't specified, so
// these are GUESSES - change them to match your wiring (-1 = not connected).
constexpr int TFT_SCK = 18;
constexpr int TFT_MOSI = 19;
constexpr int TFT_DC = 20;
constexpr int TFT_RST = 21;
constexpr int TFT_CS = 17;
constexpr int TFT_BL = 22;
constexpr int TFT_W = 240;
constexpr int TFT_H = 240;
constexpr int TFT_X_OFF = 0;  // RAM offset; 135x240 panels want 52, 40
constexpr int TFT_Y_OFF = 0;

// --- IMUs ---
constexpr bool USE_MPU6050 = true;  // set either false to test one sensor alone
constexpr bool USE_MPU9250 = true;

// --- Orientation fixes ---
// Tilt the board nose-up and right-wing-down. If the display moves the wrong
// way, flip the matching sign. If pitch and roll are swapped (sensor mounted
// rotated 90 deg), set SWAP_AXES.
constexpr float PITCH_SIGN = 1.0f;
constexpr float ROLL_SIGN = 1.0f;
constexpr bool SWAP_AXES = false;

// --- Filter ---
// Time constant (seconds). Short = trust the accelerometer more (snappy but
// jittery). Long = trust the gyro more (smooth, slower to fix drift).
constexpr float FILTER_TAU = 0.5f;

// =============================================================================
// Globals
// =============================================================================

// The framebuffer: 240*240 pixels * 2 bytes = 115,200 bytes. That's too big
// for the stack, so it's a global (static RAM). The RP2040 has 264 KB total.
static uint16_t framebuffer[TFT_W * TFT_H];

constexpr float RAD_TO_DEG = 180.0f / 3.14159265f;

// =============================================================================
// Helper functions
// =============================================================================

// Pitch & roll (degrees) from gravity alone.
// When the board isn't accelerating, the accelerometer only sees gravity,
// so the direction of (ax, ay, az) tells us which way is down.
//   roll  = rotation about X = angle of gravity in the Y-Z plane
//   pitch = rotation about Y = how much gravity leaks into X, compared to
//           the rest of the vector (sqrt(ay^2+az^2) keeps it sane when rolled)
// The signs make these agree with the gyro's right-hand-rule rates
// (gx = roll rate, gy = pitch rate), which the filter needs.
static void accel_angles(float ax, float ay, float az, float& pitch, float& roll) {
    roll = std::atan2(ay, az) * RAD_TO_DEG;
    pitch = std::atan2(-ax, std::sqrt(ay * ay + az * az)) * RAD_TO_DEG;
}

// Wrap an angle into [-180, 180), so 179 -> -179 counts as a 2 deg step.
static float wrap180(float a) {
    a = std::fmod(a + 180.0f, 360.0f);
    if (a < 0) a += 360.0f;
    return a - 180.0f;
}

// Average one sample from every working IMU.
// Averaging two independent sensors cuts random noise by about sqrt(2).
// It only makes sense if both are mounted the same way round.
static bool read_average(Mpu* imus[], int count, ImuSample& avg) {
    avg = {0, 0, 0, 0, 0, 0};
    int good = 0;
    for (int i = 0; i < count; ++i) {
        ImuSample s;
        if (!imus[i]->read(s)) continue;   // skip a sensor that hiccupped
        avg.ax += s.ax; avg.ay += s.ay; avg.az += s.az;
        avg.gx += s.gx; avg.gy += s.gy; avg.gz += s.gz;
        ++good;
    }
    if (good == 0) return false;
    avg.ax /= good; avg.ay /= good; avg.az /= good;
    avg.gx /= good; avg.gy /= good; avg.gz /= good;
    return true;
}

// =============================================================================
// main
// =============================================================================

int main() {
    stdio_init_all();   // USB serial for printf
    sleep_ms(500);      // give the USB serial a moment to connect

    // --- Display ---
    ST7789 tft(spi0, TFT_SCK, TFT_MOSI, TFT_DC, TFT_CS, TFT_RST, TFT_BL,
               TFT_W, TFT_H, TFT_X_OFF, TFT_Y_OFF);
    tft.init();
    Framebuffer fb(framebuffer, TFT_W, TFT_H);

    // Status colours instead of text: grey = calibrating, red = no IMU found.
    const uint16_t GREY = rgb565(60, 60, 60);
    const uint16_t RED = rgb565(200, 0, 0);
    fb.fill(GREY);
    tft.show(fb.data());

    // --- IMUs ---
    // GP6/7 and GP2/3 are both I2C1 pins, so only one can use the hardware
    // block: the MPU6050 gets hardware I2C1, the MPU9250 gets software I2C.
    // (`static` so these objects live for the whole program.)
    static HardwareI2C bus6050(i2c1, 6, 7);
    static SoftI2C bus9250(2, 3);
    static Mpu mpu6050(bus6050, "MPU6050");
    static Mpu mpu9250(bus9250, "MPU9250");

    Mpu* imus[2];
    int imu_count = 0;
    if (USE_MPU6050 && mpu6050.begin()) imus[imu_count++] = &mpu6050;
    if (USE_MPU9250 && mpu9250.begin()) imus[imu_count++] = &mpu9250;

    if (imu_count == 0) {
        fb.fill(RED);
        tft.show(fb.data());
        while (true) {
            printf("No IMU found - check wiring\n");
            sleep_ms(1000);
        }
    }

    // Keep the board still while this runs (~1 s per sensor).
    for (int i = 0; i < imu_count; ++i) imus[i]->calibrate();

    // Start the filter at the accelerometer's answer, so the display doesn't
    // sweep in from zero.
    ImuSample s;
    float pitch = 0, roll = 0;
    if (read_average(imus, imu_count, s)) accel_angles(s.ax, s.ay, s.az, pitch, roll);

    absolute_time_t last = get_absolute_time();
    absolute_time_t fps_start = last;
    int frames = 0;

    // --- Main loop ---
    while (true) {
        // dt = real time since the last update, in seconds. We measure it
        // instead of assuming a fixed rate because frame time varies.
        absolute_time_t now = get_absolute_time();
        float dt = absolute_time_diff_us(last, now) / 1e6f;
        last = now;

        if (!read_average(imus, imu_count, s)) continue;

        // ---- Complementary filter ----
        // Gyro: precise short-term, but integrating it drifts forever.
        // Accel: noisy and fooled by acceleration, but never drifts.
        // So: integrate the gyro to predict the new angle, then nudge it a
        // small fraction k of the way toward the accelerometer's answer.
        // k = dt/(tau+dt) gives a filter with time constant tau, whatever
        // the loop speed.
        roll += s.gx * dt;
        pitch += s.gy * dt;

        // Only trust the accelerometer when it reads about 1 g. Otherwise
        // the board is accelerating or shaking, and "down" is wrong - so
        // just ride on the gyro for this step.
        float a_mag = std::sqrt(s.ax * s.ax + s.ay * s.ay + s.az * s.az);
        if (a_mag > 0.85f && a_mag < 1.15f) {
            float acc_pitch, acc_roll;
            accel_angles(s.ax, s.ay, s.az, acc_pitch, acc_roll);
            float k = dt / (FILTER_TAU + dt);
            // wrap180 on the error so blending across the +-180 seam of roll
            // goes the short way round instead of spinning through 0.
            roll = wrap180(roll + k * wrap180(acc_roll - roll));
            pitch = pitch + k * (acc_pitch - pitch);
        }

        // ---- Map sensor axes -> display axes, then draw ----
        float p = SWAP_AXES ? roll : pitch;
        float r = SWAP_AXES ? pitch : roll;
        draw_horizon(fb, PITCH_SIGN * p, ROLL_SIGN * r);
        tft.show(fb.data());

        // Print the frame rate and angles once a second.
        ++frames;
        if (absolute_time_diff_us(fps_start, now) >= 1'000'000) {
            printf("fps %d  pitch %.1f  roll %.1f\n", frames, pitch, roll);
            frames = 0;
            fps_start = now;
        }
    }
}
