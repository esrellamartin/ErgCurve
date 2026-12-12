from time import sleep
from machine import Pin, PWM

servo = PWM(Pin(18), freq=50)  # 50 Hz servo signal on GPIO 18


def set_servo(angle, min_us=1000, max_us=2000):
    angle = max(0.0, min(180.0, float(angle)))
    pulse_us = min_us + (angle / 180.0) * (max_us - min_us)
    period_us = 1_000_000 / 50  # 20,000 us at 50 Hz
    duty_16 = int((pulse_us / period_us) * 65535)
    servo.duty_u16(duty_16)


# Move to 90°
set_servo(90)
sleep(1)

# Sweep from 0° to 180°
for angle in range(0, 181, 1):
    set_servo(angle)
    sleep(0.01)

servo.deinit()