# main.py - artificial horizon on a Raspberry Pi Pico (MicroPython).
#
# MicroPython runs main.py automatically on boot, so once this + st7789.py +
# imu.py are on the Pico it just starts.
#
# The pipeline every frame:
#   1. read accel + gyro from both IMUs and average them
#   2. fuse them with a complementary filter -> pitch & roll angles
#   3. draw sky/ground split by a rotated horizon line, a pitch ladder, and a
#      fixed aircraft symbol into a RAM framebuffer
#   4. push the framebuffer to the ST7789 over SPI

import math
import time
from machine import Pin, I2C, SoftI2C

import st7789
from imu import MPU

# =============================================================================
# CONFIG - everything you're likely to need to tweak lives here
# =============================================================================

# --- Display (ST7789, SPI0) ---
# GP18/GP19 are SCK/MOSI.
TFT_SCK = 18
TFT_MOSI = 19
TFT_DC = 20
TFT_RST = 21
TFT_CS = 17
TFT_BL = 22
TFT_W = 240
TFT_H = 240
TFT_X_OFF = 0       # RAM offset; e.g. 135x240 panels want X_OFF=52, Y_OFF=40
TFT_Y_OFF = 0

# --- IMUs ---
# Pin map quirk: on the RP2040 GP2/3 and GP6/7 are BOTH hardware I2C1 pins.
# One peripheral can't run on two pin pairs at once, so the MPU6050 gets real
# hardware I2C1 and the MPU9250 gets a bit-banged SoftI2C. Both are plenty
# fast for 14-byte reads at 400 kHz.
USE_MPU6050 = True  # set either False to test one sensor on its own
USE_MPU9250 = True

# --- Orientation fixes ---
# The maths assumes both sensors are mounted the same way, chip flat, Z up.
# Tilt the board nose-up and right-wing-down: if the display moves the wrong
# way, flip the matching sign. If pitch and roll are swapped (sensor mounted
# rotated 90 deg), set SWAP_AXES.
PITCH_SIGN = 1
ROLL_SIGN = 1
SWAP_AXES = False

# --- Filter ---
# Time constant (seconds) of the complementary filter. Short = trusts the
# accelerometer more (snappier but jittery and fooled by acceleration).
# Long = trusts the gyro more (smooth, but slower to correct gyro drift).
FILTER_TAU = 0.5

# --- Drawing ---
PX_PER_DEG = 4      # vertical pixels the horizon moves per degree of pitch
SKY = st7789.color565(40, 120, 220)
GROUND = st7789.color565(140, 80, 30)
WHITE = st7789.color565(255, 255, 255)
YELLOW = st7789.color565(255, 210, 0)
BLACK = 0

# =============================================================================
# Setup
# =============================================================================

tft = st7789.make_display(TFT_SCK, TFT_MOSI, TFT_DC, TFT_CS, TFT_RST, TFT_BL,
                          TFT_W, TFT_H, TFT_X_OFF, TFT_Y_OFF)
fb = tft.fb
CX = TFT_W // 2
CY = TFT_H // 2


def splash(msg):
    """Show a one-line status message (useful while calibrating / on errors)."""
    fb.fill(BLACK)
    fb.text(msg, max(0, CX - len(msg) * 4), CY - 4, WHITE)  # built-in font is 8x8 px
    tft.show()


imus = []
if USE_MPU6050:
    try:
        imus.append(MPU(I2C(1, sda=Pin(6), scl=Pin(7), freq=400_000), "MPU6050"))
    except OSError as e:
        print(e)  # carry on with whatever sensors did come up
if USE_MPU9250:
    try:
        imus.append(MPU(SoftI2C(sda=Pin(2), scl=Pin(3), freq=400_000), "MPU9250"))
    except OSError as e:
        print(e)

if not imus:
    splash("NO IMU FOUND")
    raise SystemExit

splash("CALIBRATING - HOLD STILL")
for m in imus:
    m.calibrate()


def read_fused_sensors():
    """Average accel and gyro across all working IMUs.

    Averaging two independent sensors cuts random noise by ~sqrt(2). It only
    makes sense because both are mounted in the same orientation - if they
    weren't, you'd rotate each one into a common frame first.
    """
    ax = ay = az = gx = gy = gz = 0.0
    for m in imus:
        a, g = m.read()
        ax += a[0]; ay += a[1]; az += a[2]
        gx += g[0]; gy += g[1]; gz += g[2]
    n = len(imus)
    return ax / n, ay / n, az / n, gx / n, gy / n, gz / n


def accel_angles(ax, ay, az):
    """Pitch & roll (deg) from gravity alone.

    When the board isn't accelerating, the accelerometer only sees gravity,
    so the direction of the (ax, ay, az) vector tells us which way is down.
      roll  = rotation about X = angle of gravity in the Y-Z plane
      pitch = rotation about Y = how much gravity leaks into X, relative to
              the rest of the vector (using sqrt(ay^2+az^2) instead of just
              az keeps it well-behaved when also rolled)
    These signs are chosen so that the accel angles agree with the gyro's
    right-hand-rule rates (gx for roll, gy for pitch), which the filter needs.
    """
    roll = math.degrees(math.atan2(ay, az))
    pitch = math.degrees(math.atan2(-ax, math.sqrt(ay * ay + az * az)))
    return pitch, roll


def wrap180(a):
    """Wrap an angle into [-180, 180) so 179 -> -179 is a 2 deg step, not 358."""
    return (a + 180.0) % 360.0 - 180.0


# Start the filter at the accelerometer's answer so we don't sweep in from 0.
ax, ay, az, _, _, _ = read_fused_sensors()
pitch, roll = accel_angles(ax, ay, az)
last_us = time.ticks_us()

# =============================================================================
# Drawing
# =============================================================================


def draw_horizon(pitch_deg, roll_deg):
    """Render the attitude indicator into the framebuffer.

    Geometry, in screen coords (x right, y DOWN, origin at the screen centre):

      u = (-sin r, -cos r)   unit vector pointing "world up" on the screen.
                             Roll = 0 -> (0, -1), straight up. Banking right
                             tilts it left, so the world appears to rotate
                             counter-clockwise - exactly what a real horizon does.
      v = ( cos r, -sin r)   unit vector ALONG the horizon (perpendicular to u).

    "Height" of a screen point p above the horizon, in pixels:
        h(p) = dot(p, u) + pitch * PX_PER_DEG
    Nose-up pitch pushes the horizon down the screen, i.e. adds height to
    everything. A pixel is sky if h > 0, ground if h < 0.
    """
    r = math.radians(roll_deg)
    s = math.sin(r)
    c = math.cos(r)
    P = pitch_deg * PX_PER_DEG

    # ---- 1. sky / ground fill, one vertical line per column ----------------
    # Solve h = 0 for y in each column x:
    #     -s*dx - c*dy + P = 0   ->   dy = (P - s*dx) / c
    # If c > 0 (upright) sky is ABOVE that y; if c < 0 (inverted) sky is BELOW.
    # Filling the screen with one colour then drawing one vline per column in
    # the other is ~240 fast framebuf calls - far cheaper than per-pixel tests.
    if c >= 0:
        top, bottom = SKY, GROUND
    else:
        top, bottom = GROUND, SKY
    # Avoid dividing by ~0 at exactly 90 deg bank. A tiny c just makes the
    # split land far off-screen, which then gets clamped below - which is the
    # correct result (the whole column is one colour).
    if abs(c) < 1e-4:
        c = 1e-4 if c >= 0 else -1e-4

    fb.fill(bottom)
    for x in range(TFT_W):
        y_split = int(CY + (P - s * (x - CX)) / c)
        if y_split > 0:
            fb.vline(x, 0, min(y_split, TFT_H), top)

    # ---- 2. horizon line + pitch ladder ------------------------------------
    # The line for "theta degrees above the horizon" is where h = theta*PPD.
    # Its midpoint is the point straight up (along u) from the screen centre
    # by (theta - pitch)*PPD pixels; the line itself runs along v.
    for theta in (0, -30, -20, -10, 10, 20, 30):
        d = (theta - pitch_deg) * PX_PER_DEG
        mx = CX + (-s) * d    # midpoint = centre + u * d
        my = CY + (-c) * d
        if theta == 0:
            half = 400        # horizon: way longer than the screen; framebuf clips
        elif theta % 20 == 0:
            half = 30
        else:
            half = 18
        x0 = int(mx - c * half)   # endpoints = midpoint -/+ v * half
        y0 = int(my + s * half)
        x1 = int(mx + c * half)
        y1 = int(my - s * half)
        fb.line(x0, y0, x1, y1, WHITE)
        if theta and 0 <= x1 < TFT_W - 16 and 4 <= y1 < TFT_H - 4:
            fb.text(str(abs(theta)), x1 + 4, y1 - 4, WHITE)

    # ---- 3. fixed aircraft symbol (doesn't move - the world moves around it)
    fb.fill_rect(CX - 50, CY - 1, 35, 3, YELLOW)   # left wing
    fb.fill_rect(CX + 15, CY - 1, 35, 3, YELLOW)   # right wing
    fb.fill_rect(CX - 2, CY - 2, 5, 5, YELLOW)     # centre dot

    # ---- 4. numeric readout ------------------------------------------------
    fb.fill_rect(0, TFT_H - 12, TFT_W, 12, BLACK)
    fb.text("P%+6.1f  R%+6.1f" % (pitch_deg, roll_deg), 8, TFT_H - 10, WHITE)


# =============================================================================
# Main loop
# =============================================================================

frames = 0
fps_t0 = time.ticks_ms()

while True:
    # dt = real time since last update. Measuring it (instead of assuming a
    # fixed rate) matters because drawing time varies frame to frame.
    now = time.ticks_us()
    dt = time.ticks_diff(now, last_us) / 1_000_000
    last_us = now

    ax, ay, az, gx, gy, gz = read_fused_sensors()

    # ---- Complementary filter ----------------------------------------------
    # Gyro: precise short-term, but integrating it accumulates drift forever.
    # Accel: noisy and fooled by acceleration, but never drifts long-term.
    # So: integrate the gyro for the prediction, then nudge it a small
    # fraction k of the way toward the accelerometer's answer each step.
    # k = dt/(tau+dt) makes it a first-order filter with time constant tau,
    # independent of the loop rate.
    roll += gx * dt
    pitch += gy * dt

    # Only trust the accelerometer when it reads ~1 g. If the magnitude is
    # far off, the board is accelerating (or shaking) and the "down" vector
    # is lying - ride on the gyro alone for that step.
    a_mag = math.sqrt(ax * ax + ay * ay + az * az)
    if 0.85 < a_mag < 1.15:
        acc_pitch, acc_roll = accel_angles(ax, ay, az)
        k = dt / (FILTER_TAU + dt)
        # wrap180 on the error so blending across the +-180 seam of roll
        # goes the short way round instead of spinning through 0.
        roll = wrap180(roll + k * wrap180(acc_roll - roll))
        pitch = pitch + k * (acc_pitch - pitch)

    # ---- Map sensor frame -> display frame ---------------------------------
    p, r = (roll, pitch) if SWAP_AXES else (pitch, roll)
    draw_horizon(PITCH_SIGN * p, ROLL_SIGN * r)
    tft.show()

    # Print frame rate to the REPL once a second - handy for gauging speed.
    frames += 1
    if time.ticks_diff(time.ticks_ms(), fps_t0) >= 1000:
        print("fps %d  pitch %.1f  roll %.1f" % (frames, pitch, roll))
        frames = 0
        fps_t0 = time.ticks_ms()
