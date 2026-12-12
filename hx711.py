import machine
import utime


class HX711:
    """Driver for the HX711 load cell amplifier using MicroPython."""

    def __init__(
        self, dout_pin: int, pd_sck_pin: int, gain: int = 128, timeout_ms: int = 1000
    ) -> None:
        self._dout = machine.Pin(
            dout_pin, mode=machine.Pin.IN, pull=machine.Pin.PULL_UP
        )
        self._pd_sck = machine.Pin(pd_sck_pin, mode=machine.Pin.OUT)
        self._pd_sck.value(0)
        self._timeout_ms = timeout_ms

        self._gain = 1
        self._offset = 0
        self._scale = 1.0
        self._set_gain(gain)

    def _set_gain(self, gain: int) -> None:
        if gain == 128:
            self._gain = 1
        elif gain == 64:
            self._gain = 3
        elif gain == 32:
            self._gain = 2
        else:
            raise ValueError(
                "Invalid gain: {}. Use 128, 64 or 32.".format(gain)
            )

        # Clock out one conversion to apply the selected gain/channel
        self._read_raw()

    def _read_raw(self) -> int:
        start_ms = utime.ticks_ms()
        while self._dout.value() == 1:
            if utime.ticks_diff(utime.ticks_ms(), start_ms) >= self._timeout_ms:
                raise OSError("HX711 timeout waiting for DOUT low")
            utime.sleep_ms(2)

        raw_data = 0
        for _ in range(24):
            self._pd_sck.value(1)
            raw_data <<= 1
            self._pd_sck.value(0)
            if self._dout.value():
                raw_data += 1

        for _ in range(self._gain):
            self._pd_sck.value(1)
            self._pd_sck.value(0)

        # Sign-extend 24-bit two's complement value
        if raw_data & 0x800000:
            raw_data |= ~0xFFFFFF
        return raw_data

    def read_average(self, times: int = 3) -> int:
        samples = max(1, int(times))
        total = 0
        for _ in range(samples):
            total += self._read_raw()
            utime.sleep_ms(10)
        return total // samples

    def tare(self, times: int = 15) -> None:
        self._offset = self.read_average(times)
        print("Tare complete. Offset =", self._offset)

    def set_scale(self, scale: float) -> None:
        val = float(scale)
        if val == 0.0:
            raise ValueError("Scale factor cannot be zero.")
        self._scale = val

    def get_weight(self, times: int = 3) -> float:
        raw_avg = self.read_average(times)
        return (raw_avg - self._offset) / self._scale

    def instant_read(self) -> float:
        return (self._read_raw() - self._offset) / self._scale