import math
import select
import struct
import sys
import time
import framebuf
import ESP_NOW
from machine import Pin, PWM, SPI
from hx711 import HX711
from mpu9250 import MPU9250
from hcsr04 import HCSR04
from ssd1306 import SSD1306_I2C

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

hx1 = HX711(HX711_DT_PIN, HX711_SCK_PIN, timeout_ms=2000)

i2c = I2C(0, scl=Pin(I2C_SCL_PIN), sda=Pin(I2C_SDA_PIN), freq=400000)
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

    pkt = struct.pack(NODE1_FORMAT, NODE1_ID, force, imu_val)
    try:
        e.send(NODE3_MAC, pkt, False)
    except OSError as err:
        print("Node 1 send error:", err)
    utime.sleep_ms(50)