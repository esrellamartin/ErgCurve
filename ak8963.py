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
# https://www.akm.com/akm/en/file/datasheet/AK8963C.pdf

"""
MicroPython I2C driver for AK8963 magnetometer
"""

__version__ = "0.4.1"

import ustruct
import utime
from micropython import const

_WIA = const(0x00)
_HXL = const(0x03)
_ST2 = const(0x09)
_CNTL1 = const(0x0A)
_ASAX = const(0x10)
_ASAY = const(0x11)
_ASAZ = const(0x12)

_MODE_POWER_DOWN = const(0b00000000)
MODE_SINGLE_MEASURE = const(0b00000001)
MODE_CONTINOUS_MEASURE_1 = const(0b00000010)  # 8 Hz
MODE_CONTINOUS_MEASURE_2 = const(0b00000110)  # 100 Hz
MODE_EXTERNAL_TRIGGER_MEASURE = const(0b00000100)
_MODE_SELF_TEST = const(0b00001000)
_MODE_FUSE_ROM_ACCESS = const(0b00001111)

OUTPUT_14_BIT = const(0b00000000)
OUTPUT_16_BIT = const(0b00010000)

_SO_14BIT = 0.6   # uT per LSB in 14-bit mode
_SO_16BIT = 0.15  # uT per LSB in 16-bit mode


class AK8963:
    """Interface to the AK8963 3-axis magnetometer."""

    def __init__(
        self,
        i2c,
        address=0x0C,
        mode=MODE_CONTINOUS_MEASURE_1,
        output=OUTPUT_16_BIT,
        offset=(0, 0, 0),
        scale=(1, 1, 1),
    ):
        self.i2c = i2c
        self.address = address
        self._offset = offset
        self._scale = scale

        if 0x48 != self.whoami:
            raise RuntimeError("AK8963 not found in I2C bus.")

        # Read factory fuse-ROM sensitivity adjustment values
        self._register_char(_CNTL1, _MODE_FUSE_ROM_ACCESS)
        asax = self._register_char(_ASAX)
        asay = self._register_char(_ASAY)
        asaz = self._register_char(_ASAZ)
        self._register_char(_CNTL1, _MODE_POWER_DOWN)
        utime.sleep_us(200)

        self._adjustement = (
            (0.5 * (asax - 128)) / 128 + 1,
            (0.5 * (asay - 128)) / 128 + 1,
            (0.5 * (asaz - 128)) / 128 + 1,
        )

        # Enter target measurement mode
        self._register_char(_CNTL1, (mode | output))
        self._so = _SO_16BIT if output == OUTPUT_16_BIT else _SO_14BIT

    @property
    def magnetic(self):
        """X, Y, Z magnetic field in micro-Tesla (uT) as a 3-tuple."""
        xyz = list(self._register_three_shorts(_HXL))
        # Reading ST2 finishes data read and clears status flags
        self._register_char(_ST2)

        xyz[0] *= self._adjustement[0] * self._so
        xyz[1] *= self._adjustement[1] * self._so
        xyz[2] *= self._adjustement[2] * self._so

        xyz[0] = (xyz[0] - self._offset[0]) * self._scale[0]
        xyz[1] = (xyz[1] - self._offset[1]) * self._scale[1]
        xyz[2] = (xyz[2] - self._offset[2]) * self._scale[2]

        return tuple(xyz)

    @property
    def adjustement(self):
        return self._adjustement

    @property
    def whoami(self):
        """Device ID register value (0x48 for AK8963)."""
        return self._register_char(_WIA)

    def calibrate(self, count=256, delay=200):
        self._offset = (0.0, 0.0, 0.0)
        self._scale = (1.0, 1.0, 1.0)

        reading = self.magnetic
        minx = maxx = reading[0]
        miny = maxy = reading[1]
        minz = maxz = reading[2]

        remaining = count
        while remaining > 0:
            utime.sleep_ms(delay)
            reading = self.magnetic
            minx = min(minx, reading[0])
            maxx = max(maxx, reading[0])
            miny = min(miny, reading[1])
            maxy = max(maxy, reading[1])
            minz = min(minz, reading[2])
            maxz = max(maxz, reading[2])
            remaining -= 1

        self._offset = (
            (maxx + minx) / 2.0,
            (maxy + miny) / 2.0,
            (maxz + minz) / 2.0,
        )

        dx = (maxx - minx) / 2.0
        dy = (maxy - miny) / 2.0
        dz = (maxz - minz) / 2.0

        active_deltas = [d for d in (dx, dy, dz) if abs(d) > 1e-6]
        if not active_deltas:
            self._scale = (1.0, 1.0, 1.0)
            return self._offset, self._scale

        avg_delta = sum(active_deltas) / len(active_deltas)
        self._scale = (
            (avg_delta / dx) if abs(dx) > 1e-6 else 1.0,
            (avg_delta / dy) if abs(dy) > 1e-6 else 1.0,
            (avg_delta / dz) if abs(dz) > 1e-6 else 1.0,
        )
        return self._offset, self._scale

    def _register_short(self, register, value=None):
        buf = bytearray(2)
        if value is None:
            self.i2c.readfrom_mem_into(self.address, register, buf)
            return ustruct.unpack("<h", buf)[0]
        ustruct.pack_into("<h", buf, 0, value)
        return self.i2c.writeto_mem(self.address, register, buf)

    def _register_three_shorts(self, register):
        buf = bytearray(6)
        self.i2c.readfrom_mem_into(self.address, register, buf)
        return ustruct.unpack("<hhh", buf)

    def _register_char(self, register, value=None):
        buf = bytearray(1)
        if value is None:
            self.i2c.readfrom_mem_into(self.address, register, buf)
            return buf[0]
        ustruct.pack_into("<b", buf, 0, value)
        return self.i2c.writeto_mem(self.address, register, buf)

    def __enter__(self):
        return self

    def __exit__(self, exception_type, exception_value, traceback):
        pass