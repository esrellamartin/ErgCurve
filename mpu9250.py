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
MicroPython I2C driver for MPU9250 9-axis motion tracking device
"""

from micropython import const
from mpu6500 import MPU6500
from ak8963 import AK8963

__version__ = "0.4.1"

_INT_PIN_CFG = const(0x37)
_I2C_BYPASS_MASK = const(0b00000010)
_I2C_BYPASS_EN = const(0b00000010)


class MPU9250:
    """Interface to the MPU9250 9-axis motion tracking device."""

    def __init__(self, i2c, mpu6500=None, ak8963=None):
        self.mpu6500 = MPU6500(i2c) if mpu6500 is None else mpu6500

        # Enable I2C bypass so AK8963 is reachable directly on the I2C bus
        cfg = self.mpu6500._register_char(_INT_PIN_CFG)
        cfg = (cfg & ~_I2C_BYPASS_MASK) | _I2C_BYPASS_EN
        self.mpu6500._register_char(_INT_PIN_CFG, cfg)

        # Pass ak8963=False to explicitly skip magnetometer initialization
        if ak8963 is False:
            self.ak8963 = None
        elif ak8963 is None:
            self.ak8963 = AK8963(i2c)
        else:
            self.ak8963 = ak8963

    @property
    def acceleration(self):
        """3-tuple of X, Y, Z acceleration values (default m/s^2)."""
        return self.mpu6500.acceleration

    @property
    def gyro(self):
        """3-tuple of X, Y, Z angular velocity values (default rad/s)."""
        return self.mpu6500.gyro

    @property
    def temperature(self):
        """Die temperature in degrees Celsius as a float."""
        return self.mpu6500.temperature

    @property
    def magnetic(self):
        """3-tuple of X, Y, Z magnetic field values in micro-Tesla (uT)."""
        if self.ak8963 is None:
            raise RuntimeError("AK8963 magnetometer not configured.")
        return self.ak8963.magnetic

    @property
    def whoami(self):
        return self.mpu6500.whoami

    def __enter__(self):
        return self

    def __exit__(self, exception_type, exception_value, traceback):
        pass