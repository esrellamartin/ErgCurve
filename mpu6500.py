# Copyright (c) 2018-2023 Mika Tuupola
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of  this software and associated documentation files (the "Software"), to
# deal in  the Software without restriction, including without limitation the
# rights to use, copy, modify, merge, publish, distribute, sublicense, and/or
# sell copied of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.

# https://github.com/tuupola/micropython-mpu9250

"""
MicroPython I2C driver for MPU6500 6-axis motion tracking device
"""

__version__ = "0.4.1"

import ustruct
import utime
from micropython import const

_GYRO_CONFIG = const(0x1B)
_ACCEL_CONFIG = const(0x1C)
_ACCEL_XOUT_H = const(0x3B)
_TEMP_OUT_H = const(0x41)
_GYRO_XOUT_H = const(0x43)
_WHO_AM_I = const(0x75)
_PWR_MGMT_1 = const(0x6B)

ACCEL_FS_SEL_2G = const(0b00000000)
ACCEL_FS_SEL_4G = const(0b00001000)
ACCEL_FS_SEL_8G = const(0b00010000)
ACCEL_FS_SEL_16G = const(0b00011000)

_ACCEL_SO_2G = 16384.0
_ACCEL_SO_4G = 8192.0
_ACCEL_SO_8G = 4096.0
_ACCEL_SO_16G = 2048.0

GYRO_FS_SEL_250DPS = const(0b00000000)
GYRO_FS_SEL_500DPS = const(0b00001000)
GYRO_FS_SEL_1000DPS = const(0b00010000)
GYRO_FS_SEL_2000DPS = const(0b00011000)

_GYRO_SO_250DPS = 131.0
_GYRO_SO_500DPS = 62.5
_GYRO_SO_1000DPS = 32.8
_GYRO_SO_2000DPS = 16.4

_TEMP_SO = 333.87
_TEMP_OFFSET = 21.0

SF_G = 1.0
SF_M_S2 = 9.80665
SF_DEG_S = 1.0
SF_RAD_S = 0.017453292519943


class MPU6500:
    """Interface to the MPU6500 6-axis motion tracking device."""

    def __init__(
        self,
        i2c,
        address=0x68,
        accel_fs=ACCEL_FS_SEL_2G,
        gyro_fs=GYRO_FS_SEL_250DPS,
        accel_sf=SF_M_S2,
        gyro_sf=SF_RAD_S,
        gyro_offset=(0.0, 0.0, 0.0),
    ):
        self.i2c = i2c
        self.address = address

        # 0x70 = MPU6500, 0x71 = MPU9250/MPU6250 SIP, 0x90 = MPU6700, 0x68 = MPU6050 sim/compat
        if self.whoami not in (0x71, 0x70, 0x90, 0x68):
            raise RuntimeError("MPU6500 not found in I2C bus.")

        self._register_char(_PWR_MGMT_1, 0x80)
        utime.sleep_ms(100)
        self._register_char(_PWR_MGMT_1, 0x00)
        utime.sleep_ms(100)

        self._accel_so = self._accel_fs(accel_fs)
        self._gyro_so = self._gyro_fs(gyro_fs)
        self._accel_sf = accel_sf
        self._gyro_sf = gyro_sf
        self._gyro_offset = gyro_offset

    @property
    def acceleration(self):
        """3-tuple of X, Y, Z acceleration values (default m/s^2)."""
        scale = self._accel_sf / self._accel_so
        xyz = self._register_three_shorts(_ACCEL_XOUT_H)
        return (xyz[0] * scale, xyz[1] * scale, xyz[2] * scale)

    @property
    def gyro(self):
        """3-tuple of X, Y, Z angular velocity values (default rad/s), offset-corrected."""
        scale = self._gyro_sf / self._gyro_so
        ox, oy, oz = self._gyro_offset
        xyz = self._register_three_shorts(_GYRO_XOUT_H)
        return (
            xyz[0] * scale - ox,
            xyz[1] * scale - oy,
            xyz[2] * scale - oz,
        )

    @property
    def temperature(self):
        """Die temperature in degrees Celsius as a float."""
        raw_temp = self._register_short(_TEMP_OUT_H)
        return ((raw_temp - _TEMP_OFFSET) / _TEMP_SO) + _TEMP_OFFSET

    @property
    def whoami(self):
        """Value of WHO_AM_I register (0x75)."""
        return self._register_char(_WHO_AM_I)

    def calibrate(self, count=256, delay=0):
        if count <= 0:
            return self._gyro_offset

        ox = oy = oz = 0.0
        self._gyro_offset = (0.0, 0.0, 0.0)

        for _ in range(count):
            if delay > 0:
                utime.sleep_ms(delay)
            gx, gy, gz = self.gyro
            ox += gx
            oy += gy
            oz += gz

        self._gyro_offset = (ox / count, oy / count, oz / count)
        return self._gyro_offset

    def _register_short(self, register, value=None):
        buf = bytearray(2)
        if value is None:
            self.i2c.readfrom_mem_into(self.address, register, buf)
            return ustruct.unpack(">h", buf)[0]
        ustruct.pack_into(">h", buf, 0, value)
        return self.i2c.writeto_mem(self.address, register, buf)

    def _register_three_shorts(self, register):
        buf = bytearray(6)
        self.i2c.readfrom_mem_into(self.address, register, buf)
        return ustruct.unpack(">hhh", buf)

    def _register_char(self, register, value=None):
        buf = bytearray(1)
        if value is None:
            self.i2c.readfrom_mem_into(self.address, register, buf)
            return buf[0]
        ustruct.pack_into("<b", buf, 0, value)
        return self.i2c.writeto_mem(self.address, register, buf)

    def _accel_fs(self, value):
        self._register_char(_ACCEL_CONFIG, value)
        if value == ACCEL_FS_SEL_2G:
            return _ACCEL_SO_2G
        if value == ACCEL_FS_SEL_4G:
            return _ACCEL_SO_4G
        if value == ACCEL_FS_SEL_8G:
            return _ACCEL_SO_8G
        if value == ACCEL_FS_SEL_16G:
            return _ACCEL_SO_16G
        raise ValueError("Invalid accel full-scale setting: {}".format(value))

    def _gyro_fs(self, value):
        self._register_char(_GYRO_CONFIG, value)
        if value == GYRO_FS_SEL_250DPS:
            return _GYRO_SO_250DPS
        if value == GYRO_FS_SEL_500DPS:
            return _GYRO_SO_500DPS
        if value == GYRO_FS_SEL_1000DPS:
            return _GYRO_SO_1000DPS
        if value == GYRO_FS_SEL_2000DPS:
            return _GYRO_SO_2000DPS
        raise ValueError("Invalid gyro full-scale setting: {}".format(value))

    def __enter__(self):
        return self

    def __exit__(self, exception_type, exception_value, traceback):
        pass