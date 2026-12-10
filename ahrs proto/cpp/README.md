# Pico artificial horizon in C++ (Pico SDK)

This does the same job as `../micropython`, in C++ on the Pico SDK. It reads two IMUs, runs a complementary filter and draws the horizon on an ST7789.

## Reading order

| File | What it does |
|---|---|
| `main.cpp` | Start here. Holds the config, the setup and the main loop with the complementary filter. |
| `horizon.h/.cpp` | A small framebuffer (fill, lines, rectangles) and the horizon geometry. It has no Pico-specific code. |
| `mpu.h/.cpp` | MPU6050 and MPU9250 driver: wake the chip, burst-read 14 bytes, convert to g and deg/s, calibrate the gyro bias. |
| `i2c_bus.h/.cpp` | Hardware I2C for the MPU6050, plus a bit-banged software I2C for the MPU9250. GP2/3 and GP6/7 are both I2C1 pins, which is why two kinds are needed. |
| `st7789.h/.cpp` | Display init sequence, plus sending the framebuffer over SPI0. |

## Build and flash

```bash
cmake -S . -B build
```

```bash
make -C build -j8
```

Hold BOOTSEL while plugging in the Pico, then drag `build/ahrs_horizon.uf2` onto the drive. Or:

```bash
picotool load -x build/ahrs_horizon.uf2 -f
```

The VS Code Pico extension also works: open this `cpp/` folder.

## Differences from the MicroPython version

- **No text on screen.** No font is included. Pitch, roll and FPS are printed over USB serial instead.
- **Ladder lines have no numbers.** Each 20° line is longer than the 10° lines.
- **Status colours.** The screen is grey while calibrating and red if no IMU was found.

## Wiring and tweaks

Same as the MicroPython README. All pins and settings are at the top of `main.cpp`. The display's DC, RST, CS and BL pins (GP20, GP21, GP17, GP22) are guesses.
