import math
import struct
import network
import espnow
import utime
from machine import I2C, Pin
from hx711 import HX711
from mpu9250 import MPU9250

HX711_DT_PIN = 6
HX711_SCK_PIN = 5
I2C_SDA_PIN = 42
I2C_SCL_PIN = 41

WIFI_CHANNEL = 1
NODE1_ID = 1
NODE1_FORMAT = "<Bff"

HX711_SCALE = 1000.0
TARE_SETTLE_MS = 1000

# Reject 24-bit saturation / bit-slip spikes and clamp force >= 0.0
MAX_ABS_FORCE = 2500.0
MAX_FORCE_STEP = 800.0
MAX_REJECTED_STREAK = 3

PRINT_TELEMETRY = True
PRINT_INTERVAL_MS = 200

# Replace with Node 3's printed MAC address
NODE3_MAC = b"\xac\x27\x6e\xb1\x96\x14"


def _clean_float(val, default=0.0):
    if val is None or isinstance(val, bool):
        return default
    try:
        f = float(val)
        return f if math.isfinite(f) else default
    except (TypeError, ValueError):
        return default


def _clamp_non_negative(val):
    f = _clean_float(val, 0.0)
    return f if f > 0.0 else 0.0


class ForceFilter:
    """Rejects HX711 saturation/bit-slip spikes and clamps output to >= 0.0."""

    def __init__(self, max_abs=2500.0, max_step=800.0, max_reject_streak=3):
        self.max_abs = float(max_abs)
        self.max_step = float(max_step)
        self.max_reject_streak = int(max_reject_streak)
        self.last_valid = None
        self.rejected_streak = 0

    def update(self, raw_force):
        f = _clean_float(raw_force, None)
        if f is None or abs(f) > self.max_abs:
            self.rejected_streak += 1
            if self.rejected_streak >= self.max_reject_streak:
                self.last_valid = None
            out = 0.0 if self.last_valid is None else self.last_valid
            return _clamp_non_negative(out)

        if self.last_valid is not None and abs(f - self.last_valid) > self.max_step:
            self.rejected_streak += 1
            if self.rejected_streak < self.max_reject_streak:
                return _clamp_non_negative(self.last_valid)

        self.last_valid = f
        self.rejected_streak = 0
        return _clamp_non_negative(f)


def read_imu_vectors(sensor):
    """Return ((ax, ay, az), (gx, gy, gz)) as clean floats."""
    accel = (0.0, 0.0, 0.0)
    gyro = (0.0, 0.0, 0.0)
    if sensor is None:
        return accel, gyro

    try:
        a = sensor.acceleration
        if a and len(a) >= 3:
            accel = (
                _clean_float(a[0], 0.0),
                _clean_float(a[1], 0.0),
                _clean_float(a[2], 0.0),
            )
    except Exception:
        pass

    try:
        g = sensor.gyro
        if g and len(g) >= 3:
            gyro = (
                _clean_float(g[0], 0.0),
                _clean_float(g[1], 0.0),
                _clean_float(g[2], 0.0),
            )
    except Exception:
        pass

    return accel, gyro


def imu_scalar_from_vectors(accel, gyro):
    """Single scalar for the <Bff packet: gyro magnitude, falling back to accel magnitude."""
    gx, gy, gz = gyro
    g_mag = math.sqrt(gx * gx + gy * gy + gz * gz)
    if g_mag > 0.0:
        return g_mag
    ax, ay, az = accel
    return math.sqrt(ax * ax + ay * ay + az * az)


hx1 = HX711(HX711_DT_PIN, HX711_SCK_PIN, timeout_ms=2000)

# Battery-monitor / STEMMA I2C power enable
# GPIO21 is TFT_I2C_POWER on the Adafruit ESP32-S3 TFT Feather.
BATTERY_I2C_POWER_PIN = 21
battery_i2c_power = Pin(BATTERY_I2C_POWER_PIN, Pin.OUT)
battery_i2c_power.value(1)
utime.sleep_ms(10)

i2c = I2C(0, scl=Pin(I2C_SCL_PIN), sda=Pin(I2C_SDA_PIN), freq=400000)

# ---------------------------------------------------------
# Built-in battery monitor for the LJ 503035 500mAh LiPo
# The Feather has either an LC709203 (0x0B) or MAX17048 (0x36).
# ---------------------------------------------------------

LC709203_ADDR = 0x0B
MAX17048_ADDR = 0x36

battery_monitor = None
battery_addresses = i2c.scan()

if LC709203_ADDR in battery_addresses:
    battery_monitor = "LC709203"
    print("Battery monitor detected: LC709203")

    # LC709203 CRC-8 helper (SMBus PEC, polynomial 0x07)
    def lc709_crc8(data):
        crc = 0
        for byte in data:
            crc ^= byte
            for _ in range(8):
                if crc & 0x80:
                    crc = ((crc << 1) ^ 0x07) & 0xFF
                else:
                    crc = (crc << 1) & 0xFF
        return crc

    def lc709_read_word(register):
        # LC709203 returns low byte, high byte, then CRC.
        i2c.writeto(LC709203_ADDR, bytes([register]), False)
        reply = i2c.readfrom(LC709203_ADDR, 3)

        crc_data = bytes([
            LC709203_ADDR << 1,
            register,
            (LC709203_ADDR << 1) | 1,
            reply[0],
            reply[1]
        ])
        if lc709_crc8(crc_data) != reply[2]:
            raise OSError("LC709203 CRC check failed")

        return reply[0] | (reply[1] << 8)

    def lc709_write_word(register, value):
        low_byte = value & 0xFF
        high_byte = (value >> 8) & 0xFF
        crc_data = bytes([
            LC709203_ADDR << 1,
            register,
            low_byte,
            high_byte
        ])
        crc = lc709_crc8(crc_data)
        i2c.writeto(
            LC709203_ADDR,
            bytes([register, low_byte, high_byte, crc])
        )

    # Configure the fuel gauge for the 500mAh battery.
    # LC709203 APA value for 500mAh is 0x0010.
    lc709_write_word(0x15, 0x0001)  # Power mode: operate
    lc709_write_word(0x0B, 0x0010)  # Battery pack size: 500mAh
    lc709_write_word(0x12, 0x0001)  # Battery profile: 4.2V LiPo

elif MAX17048_ADDR in battery_addresses:
    battery_monitor = "MAX17048"
    print("Battery monitor detected: MAX17048")

else:
    print("No onboard battery monitor detected.")
    print("The battery can still power the board; voltage/percentage will not be reported.")

def read_battery_status():
    if battery_monitor == "MAX17048":
        # MAX17048 registers are returned most-significant byte first.
        vcell_data = i2c.readfrom_mem(MAX17048_ADDR, 0x02, 2)
        soc_data = i2c.readfrom_mem(MAX17048_ADDR, 0x04, 2)

        vcell_raw = (vcell_data[0] << 8) | vcell_data[1]
        soc_raw = (soc_data[0] << 8) | soc_data[1]

        voltage = vcell_raw * 0.000078125
        percent = soc_raw / 256.0
        return voltage, percent

    elif battery_monitor == "LC709203":
        voltage_raw = lc709_read_word(0x09)
        percent_raw = lc709_read_word(0x0D)

        voltage = voltage_raw / 1000.0
        percent = percent_raw / 10.0
        return voltage, percent

    return None, None

sensor = None
try:
    sensor = MPU9250(i2c, ak8963=False)
except OSError as err:
    print("IMU init skipped/failed (continuing without IMU):", err)

sta = network.WLAN(network.STA_IF)
sta.active(True)
sta.disconnect()
sta.config(channel=WIFI_CHANNEL)

e = espnow.ESPNow()
e.active(True)
e.add_peer(NODE3_MAC)

print("Place load cell flat & still for tare...")
utime.sleep_ms(TARE_SETTLE_MS)
hx1.tare()
hx1.set_scale(HX711_SCALE)
force_filter = ForceFilter(
    max_abs=MAX_ABS_FORCE,
    max_step=MAX_FORCE_STEP,
    max_reject_streak=MAX_REJECTED_STREAK,
)
print("Node 1 ready (format <Bff, ch={})".format(WIFI_CHANNEL))

last_print_ms = utime.ticks_ms()
last_battery_print_ms = utime.ticks_ms()

while True:
    now_ms = utime.ticks_ms()
    raw_force = hx1.instant_read()
    force = _clamp_non_negative(force_filter.update(raw_force))
    accel, gyro = read_imu_vectors(sensor)
    imu_val = _clean_float(imu_scalar_from_vectors(accel, gyro), 0.0)

    if PRINT_TELEMETRY and utime.ticks_diff(now_ms, last_print_ms) >= PRINT_INTERVAL_MS:
        last_print_ms = now_ms
        ax, ay, az = accel
        gx, gy, gz = gyro
        print(
            "force: {:.2f} | accel: ({:.2f}, {:.2f}, {:.2f}) | gyro: ({:.2f}, {:.2f}, {:.2f})".format(
                force, ax, ay, az, gx, gy, gz
            )
        )

    # Report battery voltage and charge percentage every 2 seconds.
    # This does not alter the existing Node 1 ESP-NOW packet.
    if battery_monitor is not None and utime.ticks_diff(now_ms, last_battery_print_ms) >= 2000:
        last_battery_print_ms = now_ms
        try:
            battery_voltage, battery_percent = read_battery_status()
            print("Battery voltage: {:.2f} V".format(battery_voltage))
            print("Battery percentage: {:.1f} %".format(battery_percent))
        except OSError as err:
            print("Battery monitor read error:", err)

    pkt = struct.pack(NODE1_FORMAT, NODE1_ID, force, imu_val)
    try:
        e.send(NODE3_MAC, pkt, False)
    except OSError as err:
        print("Node 1 send error:", err)
    utime.sleep_ms(50)