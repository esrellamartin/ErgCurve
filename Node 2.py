import math
import struct
import espnow
from machine import I2C, Pin
import network
import utime
from hcsr04 import HCSR04
from ssd1306 import SSD1306_I2C

WIFI_CHANNEL = 1
NODE2_ID = 2
NODE2_FORMAT = "<Bf"
SAMPLE_INTERVAL_MS = 50

# Node 3 MAC address: ac276eb19614
NODE3_MAC = b"\xac\x27\x6e\xb1\x96\x14"

I2C_SDA_PIN = 42
I2C_SCL_PIN = 41

i2c = I2C(0, sda=Pin(I2C_SDA_PIN), scl=Pin(I2C_SCL_PIN), freq=100000)
print("I2C scan:", [hex(addr) for addr in i2c.scan()])

oled = SSD1306_I2C(128, 64, i2c)

sensor_1 = HCSR04(trigger_pin=6, echo_pin=5, echo_timeout_us=30000)
sensor_2 = HCSR04(trigger_pin=10, echo_pin=9, echo_timeout_us=30000)

sta = network.WLAN(network.STA_IF)
sta.active(True)
try:
    sta.disconnect()
except OSError:
    pass
try:
    sta.config(channel=WIFI_CHANNEL)
except (OSError, ValueError):
    pass

e = espnow.ESPNow()
e.active(True)
e.add_peer(NODE3_MAC)

print("Node 2 ready (format <Bf, ch={}, target={})".format(
    WIFI_CHANNEL,
    ":".join("{:02x}".format(b) for b in NODE3_MAC),
))


def read_seat_cm():
    readings = []
    for s in (sensor_1,):
        try:
            d = float(s.distance_cm())
            if math.isfinite(d) and 0.0 < d <= 100.0:
                readings.append(d)
        except (OSError, ValueError):
            pass
    if not readings:
        raise ValueError("No valid ultrasonic reading")
    return readings[0]

last_sample = utime.ticks_ms()

while True:
    now = utime.ticks_ms()
    if utime.ticks_diff(now, last_sample) < SAMPLE_INTERVAL_MS:
        utime.sleep_ms(5)
        continue
    last_sample = now

    try:
        avg_cm = read_seat_cm()

        oled.fill(0)
        oled.text("Seat Dist", 0, 12)
        oled.text("{:.1f} cm".format(avg_cm), 0, 32)
        oled.show()
        print("Distance:", avg_cm, " cm")

        pkt = struct.pack(NODE2_FORMAT, NODE2_ID, avg_cm)
        try:
            ok = e.send(NODE3_MAC, pkt, False)
            if ok is False:
                print("Node 2 send returned False")
        except OSError as err:
            print("Node 2 send error:", err)
    except ValueError as err:
        print("Seat sensor warning:", err)
        oled.fill(0)
        oled.text("Out of range", 0, 24)
        oled.show()
        