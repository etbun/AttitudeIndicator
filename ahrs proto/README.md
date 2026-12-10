# Pico AHRS prototype: artificial horizon

This repo has two versions of the same program, for comparing side by side. Both read an MPU6050 and an MPU9250 and draw an artificial horizon on an ST7789 TFT.

| Folder | Language | Notes |
|---|---|---|
| [`micropython/`](micropython/) | MicroPython | Copy the files over and it runs at boot. Shows a numeric readout. |
| [`cpp/`](cpp/) | C++ / Pico SDK | Build a `.uf2` with CMake. Faster, and has no on-screen text. |

Both versions use the same pins, the same filter and the same drawing maths, and their functions line up roughly one-to-one.

| Device | Pins |
|---|---|
| MPU6050 | GP6 (SDA) / GP7 (SCL) |
| MPU9250 | GP2 (SDA) / GP3 (SCL) |
| ST7789 | GP18 (SCK) / GP19 (MOSI). DC, RST, CS and BL are guessed as GP20, GP21, GP17 and GP22. |
