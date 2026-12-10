# imu.py - reads accelerometer + gyro from an MPU6050 or MPU9250.
#
# Nice fact that keeps this small: the MPU9250 is essentially an MPU6500
# (successor to the MPU6050) with an AK8963 magnetometer glued on. The
# accel/gyro register map we need is identical between the two chips, so one
# class drives both. We ignore the MPU9250's magnetometer here - it's only
# needed for heading, not for an artificial horizon (pitch/roll come from
# gravity + gyro alone).

import struct
import time

# --- Register addresses ------------------------------------------------------
_PWR_MGMT_1 = 0x6B    # power management: chip boots in SLEEP, we must wake it
_CONFIG = 0x1A        # digital low pass filter (DLPF) setting
_GYRO_CONFIG = 0x1B   # gyro full-scale range
_ACCEL_CONFIG = 0x1C  # accel full-scale range
_ACCEL_XOUT_H = 0x3B  # start of the 14-byte block: accel xyz, temp, gyro xyz
_WHO_AM_I = 0x75      # identity: 0x68 = MPU6050, 0x71 = MPU9250, 0x73 = MPU9255

# Scale factors for the default ranges we configure below:
#   accel +-2g      -> 16384 counts per g
#   gyro  +-250 dps -> 131 counts per degree/second
ACCEL_LSB_PER_G = 16384.0
GYRO_LSB_PER_DPS = 131.0


class MPU:
    def __init__(self, i2c, name):
        self.i2c = i2c
        self.name = name

        # The chip lives at 0x68 if its AD0 pin is low, 0x69 if high.
        # Scan instead of assuming, so either wiring works.
        found = i2c.scan()
        if 0x68 in found:
            self.addr = 0x68
        elif 0x69 in found:
            self.addr = 0x69
        else:
            raise OSError("%s: no device at 0x68/0x69 (scan saw %s)" % (name, found))

        who = self._read(_WHO_AM_I, 1)[0]
        print("%s: addr 0x%02X, WHO_AM_I = 0x%02X" % (name, self.addr, who))

        self._write(_PWR_MGMT_1, 0x80)   # bit 7 = full device reset
        time.sleep_ms(100)
        self._write(_PWR_MGMT_1, 0x01)   # wake up, clock from gyro PLL (more stable than internal RC)
        time.sleep_ms(50)
        self._write(_CONFIG, 0x03)       # DLPF ~44 Hz: kills motor/hand vibration noise
        self._write(_GYRO_CONFIG, 0x00)  # +-250 deg/s
        self._write(_ACCEL_CONFIG, 0x00) # +-2 g

        # Gyro bias (offset) in deg/s. Every MEMS gyro reads a small non-zero
        # rate even when perfectly still; if we don't subtract it, the
        # integrated angle slowly drifts away. Filled in by calibrate().
        self.gbias = [0.0, 0.0, 0.0]

    def _write(self, reg, val):
        self.i2c.writeto_mem(self.addr, reg, bytes([val]))

    def _read(self, reg, n):
        return self.i2c.readfrom_mem(self.addr, reg, n)

    def read_raw(self):
        """Return (ax, ay, az) in g and (gx, gy, gz) in deg/s, bias NOT removed.

        One 14-byte burst read starting at ACCEL_XOUT_H gives us everything in
        one I2C transaction, and guarantees all six values are from the same
        sample. Layout: AX AY AZ TEMP GX GY GZ, each a big-endian signed int16
        (that's what '>7h' means to struct.unpack).
        """
        ax, ay, az, _temp, gx, gy, gz = struct.unpack(">7h", self._read(_ACCEL_XOUT_H, 14))
        return ((ax / ACCEL_LSB_PER_G, ay / ACCEL_LSB_PER_G, az / ACCEL_LSB_PER_G),
                (gx / GYRO_LSB_PER_DPS, gy / GYRO_LSB_PER_DPS, gz / GYRO_LSB_PER_DPS))

    def read(self):
        """Accel in g, gyro in deg/s with the calibrated bias subtracted."""
        a, g = self.read_raw()
        b = self.gbias
        return a, (g[0] - b[0], g[1] - b[1], g[2] - b[2])

    def calibrate(self, samples=200):
        """Average the gyro while the board sits still -> that average is the bias.
        Keep the board motionless for the ~1 s this takes."""
        sx = sy = sz = 0.0
        for _ in range(samples):
            _, g = self.read_raw()
            sx += g[0]
            sy += g[1]
            sz += g[2]
            time.sleep_ms(5)
        self.gbias = [sx / samples, sy / samples, sz / samples]
        print("%s: gyro bias (dps) = %.2f %.2f %.2f" % (self.name, self.gbias[0], self.gbias[1], self.gbias[2]))
