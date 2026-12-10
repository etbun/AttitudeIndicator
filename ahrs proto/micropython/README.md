# Pico artificial horizon (prototype)

This is a MicroPython artificial horizon for the Raspberry Pi Pico. It averages an MPU6050 and an MPU9250, runs the readings through a complementary filter and draws the result on an ST7789 TFT.

| File | What it does |
|---|---|
| `main.py` | Config, sensor fusion and horizon drawing. Runs automatically on boot. |
| `imu.py` | One driver that handles both the MPU6050 and the MPU9250, because their accel and gyro registers are identical. |
| `st7789.py` | A minimal display driver. The frame is drawn into a RAM framebuffer and sent to the screen in one SPI transfer. |

## Wiring assumed

| Device | Pins | Bus |
|---|---|---|
| MPU6050 | SDA GP6, SCL GP7 | hardware I2C1 |
| MPU9250 | SDA GP2, SCL GP3 | SoftI2C (GP2/3 are also I2C1 pins, and I2C1 is already in use) |
| ST7789 | screen **SCL → GP18 (pin 24)**, screen **SDA → GP19 (pin 25)** | SPI0 |
| ST7789 | DC GP20 (pin 26), RES GP21 (pin 27), CS GP17 (pin 22), BLK GP22 (pin 29) | plain GPIO; change at the top of `main.py` if you wire differently |
| All three | VCC → 3V3(OUT) (pin 36), GND → any GND | |

The screen labels its SPI pins "SCL" and "SDA", but it is not an I2C device. Wire them by the Pico's **SPI** labels (SCL is the clock, so it goes to SPI0 SCK on pin 24) and not by the Pico's I2C labels, which point the other way on those pins. Swapping them leaves the screen black.

The display is assumed to be 240x240. For other panel sizes, change `TFT_W`, `TFT_H` and the offsets.

## Getting it onto the board

You need exactly two things on the Pico:

1. **The MicroPython firmware.** You install it once, and it stays until you flash something else, such as a C++ `.uf2`.
2. **The three `.py` files:** `main.py`, `imu.py` and `st7789.py`.

No other drivers are needed. `imu.py` and `st7789.py` *are* the drivers. Everything else they use (`machine`, `framebuf`, `math`, `struct`) is built into MicroPython.

### Step 1: Install MicroPython (once)

Skip this step if the board already runs MicroPython. If you've flashed the C++ version, you need to do it again.

1. Download the latest **Raspberry Pi Pico** `.uf2` from <https://micropython.org/download/RPI_PICO/>. Use the `RPI_PICO_W` build for a Pico W.
2. Hold the **BOOTSEL** button and plug the Pico into USB, then let go. A drive called **RPI-RP2** appears.
3. Drag the `.uf2` file onto **RPI-RP2**. The drive disappears and the Pico restarts running MicroPython.

The RPI-RP2 drive only accepts `.uf2` firmware files. Dragging `.py` files onto it does nothing. They go on in step 2.

### Step 2: Copy the three files

Use whichever tool you prefer.

**With MicroPico in VS Code:** open this `micropython/` folder, connect to the Pico, then run **MicroPico: Upload project to Pico**. The files must land at the top level of the board, not in a subfolder.

**With mpremote from a terminal:** install it once:

```bash
python3 -m pip install mpremote
```

Then, from this `micropython/` folder:

```bash
mpremote cp main.py imu.py st7789.py :
```

### Step 3: Run it

MicroPython runs `main.py` automatically every time the board powers up. Copying the files does **not** restart it, so do one of these:

- Unplug the Pico and plug it back in, without holding BOOTSEL. Holding BOOTSEL starts the firmware installer instead of your program.
- Or run `mpremote reset`.

Keep the board still for about a second after power-up while the gyros calibrate, then the horizon appears.

**MicroPico interrupts your program.** It connects automatically whenever it sees the Pico, and connecting stops the running `main.py`. To see the program run on its own, quit VS Code (Cmd+Q) and then replug the Pico.

To see the program's printed output (frame rate, angles, sensor errors), run `mpremote` with no arguments to open the board's console, then press Ctrl+D to restart the program while watching.

## If something's off

- **Colours inverted:** pass `invert=False` to `ST7789`, or remove `_INVON`.
- **Image shifted or garbled at the edges:** adjust `TFT_X_OFF` and `TFT_Y_OFF`.
- **The horizon moves the wrong way:** flip `PITCH_SIGN` or `ROLL_SIGN`. If pitch and roll are swapped, set `SWAP_AXES`.
- **The two sensors disagree:** set `USE_MPU6050` or `USE_MPU9250` to `False` and test each sensor alone. The averaging assumes both sensors are mounted in the same orientation.

## Known prototype limits

- There's no heading yet. The MPU9250's magnetometer is unused.
- Roll becomes unreliable near ±90° pitch. This is the usual Euler-angle gimbal lock.
- Gyro bias is measured only once, at boot.
