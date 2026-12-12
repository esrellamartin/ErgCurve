import math
import select
import struct
import sys
import time

from machine import Pin, PWM, SPI
from servo import Servo
import st7789


# ==============================================================================
# Pin Configuration
# ==============================================================================
TFT_CS = 7
TFT_DC = 39
TFT_RST = 40
TFT_BACKLIGHT = 45
TFT_POWER = 21
TFT_SCK = 36
TFT_MOSI = 35
TFT_MISO = 37

SERVO_PIN = 5
BUZZER_PIN = 6
RED_PIN = 13
GREEN_PIN = 12
BLUE_PIN = 11


# ==============================================================================
# Hardware Options
# ==============================================================================
FLIP_SCREEN = False
SWAP_RED_BLUE = False
LED_COMMON_ANODE = False
GAUGE_REVERSED = False

BUZZER_ACTIVE = True
BUZZER_ACTIVE_LOW = False


# ==============================================================================
# Stroke Detection & Scoring Parameters
# ==============================================================================
START_FORCE = 30.0
END_FORCE = 20.0
MIN_SAMPLES = 5
MAX_DRIVE_MS = 3000

GREEN_SCORE = 80
YELLOW_SCORE = 60
SCORE_TOLERANCE = 0.25

DROP_FRACTION = 0.30
DROP_BY_PHASE = 0.70
SHORT_DRIVE = 0.75

SEAT_EARLY_CM = 5.0
SEAT_WINDOW_MS = 2000
SEAT_SENSOR_AT_FRONT = False

IDEAL_A = 1.5
IDEAL_B = 1.8
_IDEAL_PEAK_X = IDEAL_A / (IDEAL_A + IDEAL_B)
_IDEAL_NORM = (_IDEAL_PEAK_X ** IDEAL_A) * ((1 - _IDEAL_PEAK_X) ** IDEAL_B)


# ==============================================================================
# Buzzer Patterns
# ==============================================================================
if BUZZER_ACTIVE:
    BEEP_SEAT = [(True, 120), (False, 80), (True, 120)]
    BEEP_DROP = [(True, 450)]
    BEEP_GAP = [(False, 200)]
    TEST_TONES = [True, False, True, False, True, False]
else:
    BEEP_SEAT = [(1800, 120), (0, 80), (1800, 120)]
    BEEP_DROP = [(600, 450)]
    BEEP_GAP = [(0, 200)]
    TEST_TONES = [880, 0, 1175, 0, 1568, 0]


# ==============================================================================
# Simulator Parameters
# ==============================================================================
SIM_SAMPLE_MS = 50
SIM_STROKE_MS = 2400
SIM_DRIVE_MS = 800
SIM_PEAK = 600.0
SIM_SEAT_CATCH = 20.0
SIM_SEAT_FINISH = 80.0


# ==============================================================================
# Wireless (ESP-NOW)
# ==============================================================================
ENABLE_WIRELESS = True
WIFI_CHANNEL = 1
LINK_TIMEOUT_MS = 3000

NODE1_FORMAT = '<Bff'
NODE2_FORMAT = '<Bf'
NODE1_SIZE = struct.calcsize(NODE1_FORMAT)
NODE2_SIZE = struct.calcsize(NODE2_FORMAT)


# ==============================================================================
# Display Colors & Plot Geometry (RGB565 for ST7789 with byte swap)
# ==============================================================================
def rgb(r, g, b):
    return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3)


BLACK = rgb(0, 0, 0)
WHITE = rgb(255, 255, 255)
CYAN = rgb(0, 255, 255)
YELLOW = rgb(255, 255, 0)
GREEN = rgb(0, 220, 0)
RED = rgb(255, 60, 60)
LIGHT_GREY = rgb(190, 190, 190)
GRID = rgb(45, 45, 45)

GX = 34
GY = 116
GW = 202
GH = 92


# ==============================================================================
# Math & Sensor Helpers
# ==============================================================================
def ideal_shape(x):
    """Ideal force at drive fraction x (0..1), normalized to peak = 1.0."""
    if x <= 0.0 or x >= 1.0:
        return 0.0
    return (x ** IDEAL_A) * ((1 - x) ** IDEAL_B) / _IDEAL_NORM


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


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
    """Single scalar for the <Bff packet: gyro magnitude, falling back to accel."""
    gx, gy, gz = gyro
    g_mag = math.sqrt(gx * gx + gy * gy + gz * gz)
    if g_mag > 0.0:
        return g_mag

    ax, ay, az = accel
    return math.sqrt(ax * ax + ay * ay + az * az)


# ==============================================================================
# Display Driver
# ==============================================================================
class FeatherST7789(st7789.ST7789):
    def __init__(
        self,
        spi,
        width,
        height,
        reset,
        cs,
        dc,
        backlight,
        bright=1.0,
        rotation=1,
        color_order=st7789.BGR,
        reverse_bytes_in_word=True,
    ):
        self.spi = spi
        self.rst = reset
        self.cs = cs
        self.dc = dc
        super().__init__(
            width=width,
            height=height,
            backlight=backlight,
            bright=bright,
            rotation=rotation,
            color_order=color_order,
            reverse_bytes_in_word=reverse_bytes_in_word,
        )

    def hard_reset(self):
        self.rst(1)
        time.sleep_ms(50)
        self.rst(0)
        time.sleep_ms(50)
        self.rst(1)
        time.sleep_ms(150)

    def _write(self, command, data=None):
        self.cs(0)
        if command is not None:
            self.dc(0)
            self.spi.write(command)
        if data:
            self.dc(1)
            self.spi.write(data)
        self.cs(1)


class Display:
    WIDTH = 240
    HEIGHT = 135

    def __init__(self):
        Pin(TFT_POWER, Pin.OUT, value=1)

        self.spi = SPI(
            1,
            baudrate=40_000_000,
            polarity=0,
            phase=0,
            sck=Pin(TFT_SCK),
            mosi=Pin(TFT_MOSI),
            miso=Pin(TFT_MISO),
        )

        rotation = 3 if FLIP_SCREEN else 1
        color_order = st7789.RGB if SWAP_RED_BLUE else st7789.BGR

        # Physical panel dimensions (135x240) select _DISPLAY_135x240;
        # rotation 1 or 3 rotates into 240x135 landscape.
        self._tft = FeatherST7789(
            spi=self.spi,
            width=135,
            height=240,
            reset=Pin(TFT_RST, Pin.OUT, value=1),
            cs=Pin(TFT_CS, Pin.OUT, value=1),
            dc=Pin(TFT_DC, Pin.OUT, value=0),
            backlight=Pin(TFT_BACKLIGHT, Pin.OUT, value=0),
            bright=1.0,
            rotation=rotation,
            color_order=color_order,
            reverse_bytes_in_word=True,
        )
        self.fb = self._tft
        self.fb.fill(BLACK)
        self.show()

    def show(self):
        self._tft.show()


# ==============================================================================
# Node 3 Application
# ==============================================================================
class Node3:
    def __init__(self):
        now = time.ticks_ms()

        # Display
        self.disp = Display()
        self.fb = self.disp.fb

        # RGB LED
        self.red = Pin(RED_PIN, Pin.OUT)
        self.green = Pin(GREEN_PIN, Pin.OUT)
        self.blue = Pin(BLUE_PIN, Pin.OUT)
        self.set_rgb(0, 0, 0)

        # Buzzer
        if BUZZER_ACTIVE:
            self.buzzer_pin = Pin(BUZZER_PIN, Pin.OUT)
            self.buzzer_pwm = None
        else:
            self.buzzer_pin = None
            self.buzzer_pwm = PWM(Pin(BUZZER_PIN), freq=1000, duty_u16=0)
        self.set_buzzer(0)

        # Mode & simulator state
        self.mode_selected = False
        self.simulate_mode = False
        self.simulate_rowing = not ENABLE_WIRELESS
        self.sim_high_dev = False
        self.sim_start = now
        self.last_sim = now

        # Stroke tracking state
        self.in_drive = False
        self.samples = []
        self.prev_sample = None
        self.seat_early_flag = False
        self.seat_history = []
        self.seat_travel_at_start = None
        self.recent_durations = []
        self.stroke_count = 0
        self.last_stroke = None

        # Non-blocking buzzer & display refresh flags
        self.beep_queue = None
        self.beep_until = now
        self.dirty = False

        # Hardware test state
        self.test_angle = 0
        self.test_dir = 1
        self.last_servo_step = now
        self.test_rgb_index = -1
        self.last_rgb_step = now
        self.last_buzz_slot = -1

        # Serial console state
        self.line = ''
        self.poller = select.poll()
        self.poller.register(sys.stdin, select.POLLIN)

        # Wireless & debug state
        self.esp = None
        self.last_packet = {1: None, 2: None}
        self.link_ok = {1: False, 2: False}
        self.debug = False
        self.last_debug = now
        self.last_force = 0.0

        # Servo gauge
        self.servo = Servo(pin_id=SERVO_PIN)
        self.servo_angle = 0
        self.set_gauge(0)

        if ENABLE_WIRELESS:
            self.setup_wireless()

        self.draw_mode_prompt()
        self.prompt_for_mode()

    # --------------------------------------------------------------------------
    # Hardware Outputs (LED, Buzzer, Servo)
    # --------------------------------------------------------------------------
    def set_rgb(self, r, g, b):
        on, off = (0, 1) if LED_COMMON_ANODE else (1, 0)
        self.red.value(on if r else off)
        self.green.value(on if g else off)
        self.blue.value(on if b else off)

    def set_buzzer(self, state_or_freq):
        if BUZZER_ACTIVE:
            is_on = bool(state_or_freq)
            pin_val = (0 if is_on else 1) if BUZZER_ACTIVE_LOW else (1 if is_on else 0)
            self.buzzer_pin.value(pin_val)
        else:
            freq = int(state_or_freq)
            if freq == 0:
                self.buzzer_pwm.duty_u16(0)
            else:
                self.buzzer_pwm.freq(freq)
                self.buzzer_pwm.duty_u16(32768)

    def write_servo(self, angle):
        angle = int(clamp(angle, 0, 180))
        self.servo_angle = angle
        try:
            self.servo.write(angle)
            if getattr(self, "debug", False):
                now = time.ticks_ms()
                if time.ticks_diff(now, self.last_debug) >= 200:
                    self.last_debug = now
                    print(
                        "servo write -> {} deg ({:.0f} us)".format(
                            angle, self.servo.read_us()
                        )
                    )
        except Exception as err:
            print("SERVO WRITE ERROR at {} deg: {}".format(angle, err))

    def set_gauge(self, score):
        angle = clamp(score, 0, 100) * 1.8
        self.write_servo(180 - angle if GAUGE_REVERSED else angle)

    def score_color(self, score):
        if score >= GREEN_SCORE:
            return (0, 1, 0), GREEN
        if score >= YELLOW_SCORE:
            return (1, 1, 0), YELLOW
        return (1, 0, 0), RED

    def show_score(self, score):
        led, _ = self.score_color(score)
        self.set_rgb(*led)
        self.set_gauge(score)

    def play(self, pattern):
        self.beep_queue = list(pattern)
        self.beep_until = time.ticks_ms()

    def service_buzzer(self, now):
        if self.beep_queue is None or time.ticks_diff(now, self.beep_until) < 0:
            return
        if not self.beep_queue:
            self.set_buzzer(0)
            self.beep_queue = None
            return
        val, ms = self.beep_queue.pop(0)
        self.set_buzzer(val)
        self.beep_until = time.ticks_add(now, ms)

    def outputs_off(self):
        self.set_buzzer(0)
        self.set_rgb(0, 0, 0)
        try:
            self.servo.off()
        except Exception:
            pass

    # --------------------------------------------------------------------------
    # Stroke Detection & Analysis
    # --------------------------------------------------------------------------
    def add_seat(self, t_ms, distance_cm):
        if not (5.0 <= distance_cm <= 150.0):
            return
        self.seat_history.append((t_ms, distance_cm))
        while (
            self.seat_history
            and time.ticks_diff(t_ms, self.seat_history[0][0]) > SEAT_WINDOW_MS
        ):
            self.seat_history.pop(0)

    def seat_travel_cm(self, at_time=None):
        sign = 1 if SEAT_SENSOR_AT_FRONT else -1
        hist = self.seat_history
        if at_time is not None:
            hist = [(t, d) for t, d in hist if time.ticks_diff(t, at_time) <= 0]
        if not hist:
            return None
        forward = [sign * d for _, d in hist]
        return forward[-1] - min(forward)

    def add_sample(self, t_ms, force):
        if not self.in_drive:
            if force >= START_FORCE:
                self.in_drive = True
                low_t = self.prev_sample[0] if self.prev_sample else t_ms
                travel = self.seat_travel_cm(low_t)
                self.seat_early_flag = travel is not None and travel > SEAT_EARLY_CM
                self.seat_travel_at_start = travel

                prev = self.prev_sample
                self.samples = [prev, (t_ms, force)] if prev else [(t_ms, force)]

            self.prev_sample = (t_ms, force)
            return

        self.samples.append((t_ms, force))
        too_long = time.ticks_diff(t_ms, self.samples[0][0]) > MAX_DRIVE_MS
        if force < END_FORCE or too_long:
            self.in_drive = False
            self.finish_stroke()
            self.prev_sample = None if too_long else (t_ms, force)

    def finish_stroke(self):
        pts = self.samples
        self.samples = []
        seat_early = self.seat_early_flag
        self.seat_early_flag = False

        if len(pts) < MIN_SAMPLES:
            return

        t0 = pts[0][0]
        dur = time.ticks_diff(pts[-1][0], t0)
        if dur <= 0:
            return

        xs = [time.ticks_diff(t, t0) / dur for t, _ in pts]
        fs = [f for _, f in pts]
        peak = max(fs)
        i_peak = fs.index(peak)

        # Score stroke shape against ideal curve
        err = sum(abs(f / peak - ideal_shape(x)) for x, f in zip(xs, fs)) / len(xs)
        score = clamp(100.0 * math.exp(-err / SCORE_TOLERANCE), 0.0, 100.0)

        # Check for early force drop
        drop = False
        for x, f in zip(xs[i_peak:], fs[i_peak:]):
            if x < DROP_BY_PHASE and f < DROP_FRACTION * peak:
                drop = True
                break

        if len(self.recent_durations) >= 3:
            avg_dur = sum(self.recent_durations) / len(self.recent_durations)
            if dur < SHORT_DRIVE * avg_dur:
                drop = True

        if not drop and dur <= MAX_DRIVE_MS:
            self.recent_durations.append(dur)
            if len(self.recent_durations) > 5:
                self.recent_durations.pop(0)

        self.stroke_count += 1
        self.last_stroke = {
            'xs': xs,
            'fs': fs,
            'peak': peak,
            'score': score,
            'seat': seat_early,
            'drop': drop,
        }

        travel = self.seat_travel_at_start
        travel_str = "?" if travel is None else "{:.1f}".format(travel)
        print(
            "Stroke {}: score {:.0f}, peak {:.0f}, seat moved {} cm before force{}{}".format(
                self.stroke_count,
                score,
                peak,
                travel_str,
                ", SEAT BEFORE HANDLE" if seat_early else "",
                ", FORCE DROPPED EARLY" if drop else "",
            )
        )

        if not self.simulate_mode:
            self.show_score(score)
            pattern = []
            if seat_early:
                pattern += BEEP_SEAT
            if drop:
                if pattern:
                    pattern += BEEP_GAP
                pattern += BEEP_DROP
            if pattern:
                self.play(pattern)

        self.dirty = True

    # --------------------------------------------------------------------------
    # Simulator & Hardware Self-Test
    # --------------------------------------------------------------------------
    def step_simulator(self, now):
        t = time.ticks_diff(now, self.sim_start)
        stroke_idx = t // SIM_STROKE_MS
        in_stroke = t % SIM_STROKE_MS
        kind = (stroke_idx % 3) if self.sim_high_dev else 0
        noise = (0.10 if self.sim_high_dev else 0.015) * SIM_PEAK * math.sin(t * 0.037)

        def smooth(u):
            u = clamp(u, 0.0, 1.0)
            return u * u * (3 - 2 * u)

        if in_stroke < SIM_DRIVE_MS:
            seat_u = smooth(in_stroke / 500)
        elif in_stroke < 1200:
            seat_u = 1.0
        else:
            seat_u = 1.0 - smooth((in_stroke - 1200) / 1100)

        seat = SIM_SEAT_CATCH + (SIM_SEAT_FINISH - SIM_SEAT_CATCH) * seat_u
        self.add_seat(now, seat)

        drive_t = in_stroke - (200 if kind == 2 else 0)
        if 0 <= drive_t < SIM_DRIVE_MS:
            x = drive_t / SIM_DRIVE_MS
            if kind == 1 and x > 0.45:
                f = SIM_PEAK * ideal_shape(0.45) * max(0.12, math.exp(-(x - 0.45) * 8))
            else:
                f = SIM_PEAK * ideal_shape(x)
            f = max(0.0, f + noise) if f > 0 else 0.0
        else:
            f = 0.0

        self.add_sample(now, f)

    def service_hardware_test(self, now):
        if time.ticks_diff(now, self.last_servo_step) >= 45:
            self.last_servo_step = now
            self.test_angle += self.test_dir * 4
            if self.test_angle >= 180:
                self.test_angle, self.test_dir = 180, -1
            elif self.test_angle <= 0:
                self.test_angle, self.test_dir = 0, 1
            self.write_servo(self.test_angle)

        if self.test_rgb_index < 0 or time.ticks_diff(now, self.last_rgb_step) >= 900:
            self.last_rgb_step = now
            self.test_rgb_index = (self.test_rgb_index + 1) % 8
            colors = [
                (1, 0, 0),
                (0, 1, 0),
                (0, 0, 1),
                (1, 1, 0),
                (0, 1, 1),
                (1, 0, 1),
                (1, 1, 1),
                (0, 0, 0),
            ]
            names = [
                "RED",
                "GREEN",
                "BLUE",
                "YELLOW",
                "CYAN",
                "MAGENTA",
                "WHITE",
                "OFF",
            ]
            self.set_rgb(*colors[self.test_rgb_index])
            print("TEST LED:", names[self.test_rgb_index])
            self.dirty = True

        slot = (now // 600) % 6
        if slot != self.last_buzz_slot:
            self.last_buzz_slot = slot
            val = TEST_TONES[slot]
            self.set_buzzer(val)
            if val:
                print("TEST buzzer: {}".format(val))

    # --------------------------------------------------------------------------
    # Display Rendering
    # --------------------------------------------------------------------------
    def draw_mode_prompt(self):
        fb = self.fb
        fb.fill(BLACK)
        fb.text("ESP32-S3 NODE 3", 60, 20, CYAN)
        fb.text("SELECT MODE:", 72, 50, WHITE)
        fb.text("SIMULATE or RUN", 60, 70, YELLOW)
        fb.text("Type it in the Thonny shell", 12, 105, LIGHT_GREY)
        self.disp.show()

    def stroke_status(self, stroke):
        faults = []
        if stroke['seat']:
            faults.append("SEAT EARLY")
        if stroke['drop']:
            faults.append("FORCE DROP")

        low_score = stroke['score'] < YELLOW_SCORE
        if faults and low_score:
            return "+".join(faults) + " + LOW", RED
        if faults:
            return " + ".join(faults), RED
        if low_score:
            return "LOW SCORE", RED
        if stroke['score'] < GREEN_SCORE:
            return "FAIR STROKE", YELLOW
        return "GOOD STROKE", GREEN

    def redraw(self):
        fb = self.fb
        fb.fill(BLACK)
        s = self.last_stroke

        # Header
        if self.simulate_mode:
            fb.text("HARDWARE TEST", 0, 0, CYAN)
            fb.text("servo {:3d} deg".format(self.servo_angle), 0, 10, WHITE)
        elif s is None:
            fb.text("RUN", 0, 0, WHITE)
            fb.text("waiting for a stroke...", 0, 10, LIGHT_GREY)

        if not self.simulate_mode and ENABLE_WIRELESS:
            fb.text("N1", 112, 0, GREEN if self.link_ok[1] else RED)
            fb.text("N2", 136, 0, GREEN if self.link_ok[2] else RED)

        if s is not None and not self.simulate_mode:
            _, color = self.score_color(s['score'])
            fb.text("SCORE {:3.0f}".format(s['score']), 0, 0, color)

            count_str = "#{}".format(self.stroke_count)
            fb.text(count_str, 240 - 8 * len(count_str), 0, LIGHT_GREY)

            msg, mcolor = self.stroke_status(s)
            fb.text(msg, 0, 10, mcolor)

        # Plot scaling & coordinate mappers
        if s is not None:
            y_max = max(400, int(math.ceil(s["peak"] * 1.15 / 400.0)) * 400)
        else:
            y_max = 800

        def px(x):
            return clamp(GX + int(x * GW), GX, GX + GW)

        def py(f):
            return clamp(GY - int(f * GH / y_max), GY - GH, GY)

        # Grid & axis labels
        for pct in (0, 25, 50, 75, 100):
            xp = px(pct / 100)
            fb.vline(xp, GY - GH, GH + 1, WHITE if pct == 0 else GRID)
            label = str(pct)
            fb.text(
                label,
                clamp(xp - 4 * len(label), 0, 240 - 8 * len(label)),
                GY + 5,
                WHITE,
            )

        for k in range(5):
            val = y_max * k // 4
            yp = py(val)
            fb.hline(GX, yp, GW + 1, WHITE if k == 0 else GRID)
            label = str(val)
            fb.text(label, GX - 2 - 8 * len(label), yp - 3, WHITE)

        # Ideal curve (green) and measured stroke (cyan)
        if s is not None:
            steps = 50
            for k in range(steps):
                x0, x1 = k / steps, (k + 1) / steps
                fb.line(
                    px(x0),
                    py(ideal_shape(x0) * s['peak']),
                    px(x1),
                    py(ideal_shape(x1) * s['peak']),
                    GREEN,
                )

            pts = list(zip(s['xs'], s['fs']))
            for (xa, fa), (xb, fbv) in zip(pts, pts[1:]):
                fb.line(px(xa), py(fa), px(xb), py(fbv), CYAN)
            for x, f in pts:
                fb.fill_rect(px(x) - 1, py(f) - 1, 3, 3, CYAN)

        self.disp.show()

    # --------------------------------------------------------------------------
    # Mode Control & Serial CLI
    # --------------------------------------------------------------------------
    def set_mode(self, hardware_test):
        first_start = not self.mode_selected
        self.mode_selected = True
        self.simulate_mode = hardware_test
        self.set_buzzer(0)
        self.beep_queue = None
        self.last_buzz_slot = -1

        if hardware_test:
            self.test_angle, self.test_dir = 0, 1
            self.last_servo_step = time.ticks_ms()
            self.test_rgb_index = -1
            print("*** SIMULATE: hardware test - servo sweep, LED colors, buzzer test ***")
        else:
            self.set_rgb(0, 0, 0)
            if self.last_stroke is not None:
                self.show_score(self.last_stroke['score'])
            else:
                self.set_gauge(0)
            print("*** RUN: feedback after every stroke ***")
            if self.simulate_rowing:
                print("(fake strokes are on - ROW_SIM=0 turns them off)")
            else:
                print("(using Node 1 + Node 2 data - ROW_SIM=1 plays fake strokes)")

        if first_start:
            self.sim_start = time.ticks_ms()
            self.print_help()
        self.dirty = True

    def prompt_for_mode(self):
        print()
        print("========================================")
        print("Do you want to SIMULATE or RUN?")
        print("  SIMULATE -> hardware test (servo, LED, buzzer)")
        print("  RUN      -> feedback after every stroke")
        print("Type SIMULATE or RUN in the shell and press Enter:")
        print("========================================")

    def print_help(self):
        print()
        print("Commands:")
        print("  SIMULATE / RUN   - hardware test / normal mode")
        print("  ROW_SIM=1 / 0    - fake strokes on / off")
        print("  SIM_DEV=0 / 1    - fake strokes good / mixed with mistakes")
        print("  SCORE=85         - test gauge + LED with a score")
        print("  FAULT=SEAT       - test seat-early pattern")
        print("  FAULT=DROP       - test force-drop pattern")
        print("  DEBUG=1 / 0      - print live force + seat travel on / off")
        print()

    def poll_serial(self):
        while self.poller.poll(0):
            c = sys.stdin.read(1)
            if c in ('\n', '\r'):
                cmd = self.line.strip()
                self.line = ''
                if cmd:
                    self.handle_command(cmd)
            elif len(self.line) < 112:
                self.line += c
            else:
                self.line = ''

    def handle_command(self, cmd):
        up = cmd.upper().replace(' ', '')

        if up in ('SIMULATE', 'MODE=SIMULATE'):
            self.set_mode(True)
        elif up in ('RUN', 'MODE=RUN'):
            self.set_mode(False)
        elif up == 'HELP':
            self.print_help()
            if not self.mode_selected:
                self.prompt_for_mode()
        elif not self.mode_selected:
            print("Please choose SIMULATE or RUN first (received: {})".format(cmd))
        elif up in ('ROW_SIM=0', 'ROW_SIM=1'):
            self.simulate_rowing = up.endswith('1')
            self.in_drive = False
            self.samples = []
            self.seat_early_flag = False
            self.last_sim = time.ticks_ms()
            print("Fake strokes:", "ON" if self.simulate_rowing else "OFF")
        elif up in ('SIM_DEV=0', 'SIM_DEV=1'):
            self.sim_high_dev = up.endswith('1')
            print("Fake strokes:", "mixed with mistakes" if self.sim_high_dev else "good")
        elif up.startswith('SCORE='):
            try:
                score = clamp(float(up[6:]), 0, 100)
                self.show_score(score)
                print("Gauge + LED set to score", score)
            except ValueError:
                print("Example: SCORE=85")
        elif up in ('DEBUG=0', 'DEBUG=1'):
            self.debug = up.endswith('1')
            print("Live force/seat printout:", "ON" if self.debug else "OFF")
        elif up == 'FAULT=SEAT':
            self.play(BEEP_SEAT)
            print("Seat-early pattern")
        elif up == 'FAULT=DROP':
            self.play(BEEP_DROP)
            print("Force-drop pattern")
        else:
            print("Unknown command:", cmd)

    # --------------------------------------------------------------------------
    # Wireless (ESP-NOW)
    # --------------------------------------------------------------------------
    def setup_wireless(self):
        try:
            import espnow
            import network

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

            self.esp = espnow.ESPNow()
            self.esp.active(True)

            mac = ':'.join('{:02x}'.format(b) for b in sta.config('mac'))
            print("Node 3 MAC address:", mac)
            print("  -> paste it into NODE3_MAC in node1_handle.py and node2_seat.py")
        except Exception as err:
            self.esp = None
            print("ESP-NOW failed to start:", err)

    def poll_wireless(self, now):
        if self.esp is None:
            return

        while True:
            try:
                host, msg = self.esp.irecv(0)
            except OSError:
                break
            if host is None or not msg:
                break

            if len(msg) == NODE1_SIZE and msg[0] == 1:
                _, force, imu = struct.unpack(NODE1_FORMAT, msg)
                if not (math.isfinite(force) and math.isfinite(imu)):
                    continue
                node = 1
                self.last_force = force
            elif len(msg) == NODE2_SIZE and msg[0] == 2:
                _, seat_cm = struct.unpack(NODE2_FORMAT, msg)
                if not math.isfinite(seat_cm):
                    continue
                node = 2
            else:
                continue

            self.last_packet[node] = now
            if not self.link_ok[node]:
                self.link_ok[node] = True
                print("Node {} connected".format(node))
                self.dirty = True

            if self.debug and time.ticks_diff(now, self.last_debug) >= 200:
                self.last_debug = now
                travel = self.seat_travel_cm()
                travel_str = "?" if travel is None else "{:.1f} cm".format(travel)
                print("force {:.0f}  seat travel {}".format(self.last_force, travel_str))

            if self.simulate_mode or self.simulate_rowing:
                continue

            if node == 1:
                self.add_sample(now, force)
            else:
                self.add_seat(now, seat_cm)

        # Check for link timeouts
        for node in (1, 2):
            t = self.last_packet[node]
            if (
                self.link_ok[node]
                and t is not None
                and time.ticks_diff(now, t) >= LINK_TIMEOUT_MS
            ):
                self.link_ok[node] = False
                print(
                    "WARNING: nothing from Node {} for {} s".format(
                        node, LINK_TIMEOUT_MS // 1000
                    )
                )
                self.dirty = True

    # --------------------------------------------------------------------------
    # Main Loop
    # --------------------------------------------------------------------------
    def loop_once(self):
        self.poll_serial()
        if not self.mode_selected:
            return

        now = time.ticks_ms()
        self.poll_wireless(now)

        if self.simulate_mode:
            self.service_hardware_test(now)
        else:
            self.service_buzzer(now)

        if self.simulate_rowing and time.ticks_diff(now, self.last_sim) >= SIM_SAMPLE_MS:
            self.last_sim = now
            self.step_simulator(now)

        if self.dirty:
            self.dirty = False
            self.redraw()