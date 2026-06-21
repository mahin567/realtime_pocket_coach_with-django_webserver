import time
import cv2
import numpy as np
import requests
import os
import smbus2
from datetime import datetime
from ultralytics import YOLO
from picamera2 import Picamera2
from dotenv import load_dotenv
import lgpio
import threading

load_dotenv()

# ============================================================
#  CONFIG  — DEMO TIMERS
#  Real use : BREAK_INTERVAL=1800, BREAK_DURATION=300
#  Demo     : BREAK_INTERVAL=30,   BREAK_DURATION=5
# ============================================================
DJANGO_API_URL  = os.getenv("DJANGO_API_URL",  "http://localhost:8000/api/posture/")
NOTIFY_API_URL  = os.getenv("NOTIFY_API_URL",  "http://localhost:8000/api/notify/")
BREAK_INTERVAL  = int(os.getenv("BREAK_INTERVAL", "30"))
BREAK_DURATION  = int(os.getenv("BREAK_DURATION", "5"))

SCREEN_TOO_CLOSE_CM = 40
SCREEN_SAFE_CM      = 50
SCREEN_BLOCK_HOLD   = 5

TILT_WARN_DEG       =  8
TILT_ALERT_DEG      = 15
MPU_CALIBRATION_SAMPLES = 20

# ============================================================
#  GPIO PINS
# ============================================================
TRIG           = 17
ECHO           = 18
LUMBAR_SERVO   = 23
SCREEN_SERVO   = 24
KEYBOARD_SERVO = 22
LED_GREEN      = 20
LED_YELLOW     = 21
LED_RED        = 12

# ============================================================
#  SERVO ANGLES
# ============================================================
SERVO_FREQ           = 50
LUMBAR_GOOD_ANGLE    = 15
LUMBAR_WARN_ANGLE    = 30
LUMBAR_ALERT_ANGLE   = 70
SCREEN_OPEN_ANGLE    =  0
SCREEN_BLOCK_ANGLE   = 90
KEYBOARD_OPEN_ANGLE  =  0
KEYBOARD_CLOSE_ANGLE = 180

def angle_to_duty(angle):
    angle = max(0, min(180, angle))
    return 2.5 + (angle / 180.0) * 10.0

LUMBAR_GOOD_DUTY    = angle_to_duty(LUMBAR_GOOD_ANGLE)
LUMBAR_WARN_DUTY    = angle_to_duty(LUMBAR_WARN_ANGLE)
LUMBAR_ALERT_DUTY   = angle_to_duty(LUMBAR_ALERT_ANGLE)
SCREEN_OPEN_DUTY    = angle_to_duty(SCREEN_OPEN_ANGLE)
SCREEN_BLOCK_DUTY   = angle_to_duty(SCREEN_BLOCK_ANGLE)
KEYBOARD_OPEN_DUTY  = angle_to_duty(KEYBOARD_OPEN_ANGLE)
KEYBOARD_CLOSE_DUTY = angle_to_duty(KEYBOARD_CLOSE_ANGLE)

# ============================================================
#  MPU6050 — ROBUST INIT WITH RETRY + VERIFY
#
#  Problem: OSError catch was too broad — bus could open but
#  the wake byte write fails silently, leaving mpu_available=False
#  even when the sensor is on the bus at 0x68/0x69.
#
#  Fix:
#    1. Try both addresses with retries (3 attempts each)
#    2. After wake command, do a test read of WHO_AM_I (0x75)
#       — MPU6050 always returns 0x68 from this register
#    3. Only set mpu_available=True after verified read
#    4. 50ms delay between retries to let sensor settle
# ============================================================
MPU_ADDR     = 0x68
PWR_MGMT_1   = 0x6B
ACCEL_XOUT_H = 0x3B
WHO_AM_I     = 0x75   # MPU6050 always returns 0x68 from this register

mpu_available = False
tilt_baseline = 0.0
roll_baseline = 0.0
bus           = None

def _try_init_mpu(addr, retries=3):
    """
    Attempt to open I2C bus, wake MPU6050, and verify with WHO_AM_I.
    Returns (bus, True) on success, (None, False) on failure.
    """
    for attempt in range(1, retries + 1):
        try:
            b = smbus2.SMBus(1)
            time.sleep(0.05)                          # let bus settle

            b.write_byte_data(addr, PWR_MGMT_1, 0)   # wake from sleep
            time.sleep(0.05)                          # wait for sensor to wake

            who = b.read_byte_data(addr, WHO_AM_I)   # verify — should return 0x68
            if who == 0x68:
                print(f"✅ MPU6050 found at 0x{addr:02X} "
                      f"(WHO_AM_I=0x{who:02X}, attempt {attempt})")
                return b, True
            else:
                print(f"⚠️  0x{addr:02X} responded but WHO_AM_I=0x{who:02X} "
                      f"(expected 0x68) — attempt {attempt}")
                b.close()
        except OSError as e:
            print(f"⚠️  0x{addr:02X} attempt {attempt} failed: {e}")
            time.sleep(0.05)
        except Exception as e:
            print(f"⚠️  0x{addr:02X} unexpected error attempt {attempt}: {e}")
            time.sleep(0.05)
    return None, False

# Try 0x68 first (AD0 pin LOW — default)
bus, mpu_available = _try_init_mpu(0x68)
if mpu_available:
    MPU_ADDR = 0x68
else:
    # Try 0x69 (AD0 pin HIGH)
    bus, mpu_available = _try_init_mpu(0x69)
    if mpu_available:
        MPU_ADDR = 0x69
    else:
        print("❌ MPU6050 not initialised after all retries.")
        print("   Check: i2cdetect -y 1  — sensor must show at 0x68 or 0x69")
        print("   Posture scoring will use camera + ultrasonic only.")

# ============================================================
#  GPIO SETUP
# ============================================================
h = lgpio.gpiochip_open(0)

for pin in [TRIG, LUMBAR_SERVO, SCREEN_SERVO, KEYBOARD_SERVO,
            LED_GREEN, LED_YELLOW, LED_RED]:
    lgpio.gpio_claim_output(h, pin)

lgpio.gpio_claim_input(h, ECHO)

lgpio.gpio_write(h, LED_GREEN,  0)
lgpio.gpio_write(h, LED_YELLOW, 0)
lgpio.gpio_write(h, LED_RED,    0)

def set_servo(pin, duty, hold_time=0.4):
    lgpio.tx_pwm(h, pin, SERVO_FREQ, duty)
    time.sleep(hold_time)
    lgpio.tx_pwm(h, pin, SERVO_FREQ, 0)

set_servo(LUMBAR_SERVO,   LUMBAR_GOOD_DUTY)
set_servo(SCREEN_SERVO,   SCREEN_OPEN_DUTY)
set_servo(KEYBOARD_SERVO, KEYBOARD_OPEN_DUTY)
print("✅ All servos parked at startup positions")

# ============================================================
#  MPU6050 — RAW ACCELEROMETER READ
# ============================================================
def _read_word_2c(reg):
    high = bus.read_byte_data(MPU_ADDR, reg)
    low  = bus.read_byte_data(MPU_ADDR, reg + 1)
    val  = (high << 8) + low
    return val - 65536 if val >= 0x8000 else val

def _raw_tilt_and_roll():
    ax = _read_word_2c(ACCEL_XOUT_H)     / 16384.0
    ay = _read_word_2c(ACCEL_XOUT_H + 2) / 16384.0
    az = _read_word_2c(ACCEL_XOUT_H + 4) / 16384.0
    pitch = np.degrees(np.arctan2(ay, np.sqrt(ax**2 + az**2)))
    roll  = np.degrees(np.arctan2(ax, np.sqrt(ay**2 + az**2)))
    return round(pitch, 2), round(roll, 2)

# ============================================================
#  MPU6050 — STARTUP CALIBRATION
# ============================================================
def calibrate_mpu():
    global tilt_baseline, roll_baseline
    if not mpu_available:
        print("⚠️  MPU6050 not available — calibration skipped")
        return

    print(f"🔄 Calibrating MPU6050 ({MPU_CALIBRATION_SAMPLES} samples) ...")
    print("   Ensure chair is empty and at rest.")
    pitches, rolls = [], []

    for i in range(MPU_CALIBRATION_SAMPLES):
        try:
            p, r = _raw_tilt_and_roll()
            pitches.append(p)
            rolls.append(r)
            time.sleep(0.05)
        except Exception as e:
            print(f"   Sample {i+1} failed: {e}")

    if pitches:
        tilt_baseline = round(float(np.mean(pitches)), 2)
        roll_baseline = round(float(np.mean(rolls)),   2)
        print(f"✅ Calibration done — "
              f"Tilt baseline: {tilt_baseline:+.2f}°  "
              f"Roll baseline: {roll_baseline:+.2f}°")
    else:
        tilt_baseline = 0.0
        roll_baseline = 0.0
        print("⚠️  Calibration failed — defaulting to 0.0°")

calibrate_mpu()

# ============================================================
#  MPU6050 — CALIBRATED TILT READ
# ============================================================
def get_chair_tilt():
    if not mpu_available:
        return 0.0, 0.0
    try:
        raw_pitch, raw_roll = _raw_tilt_and_roll()
        tilt = round(raw_pitch - tilt_baseline, 1)
        roll = round(raw_roll  - roll_baseline,  1)
        return tilt, roll
    except Exception as e:
        print(f"MPU6050 read error: {e}")
        return 0.0, 0.0

# ============================================================
#  ULTRASONIC — DISTANCE MEASUREMENT
# ============================================================
def get_distance():
    try:
        lgpio.gpio_write(h, TRIG, 1)
        time.sleep(0.00001)
        lgpio.gpio_write(h, TRIG, 0)

        pulse_start = pulse_end = time.time()
        timeout = time.time() + 0.1

        while lgpio.gpio_read(h, ECHO) == 0 and time.time() < timeout:
            pulse_start = time.time()
        while lgpio.gpio_read(h, ECHO) == 1 and time.time() < timeout:
            pulse_end = time.time()

        return round((pulse_end - pulse_start) * 17150, 1)
    except:
        return 999

# ============================================================
#  POSTURE CALCULATION
# ============================================================
def get_angle_deviation(keypoints):
    if keypoints is None or len(keypoints) < 13:
        return 12.0
    try:
        ls, rs = keypoints[5],  keypoints[6]
        lh, rh = keypoints[11], keypoints[12]
        shoulder_mid = (ls + rs) / 2
        hip_mid      = (lh + rh) / 2
        dx = shoulder_mid[0] - hip_mid[0]
        dy = shoulder_mid[1] - hip_mid[1]
        return round(abs(np.degrees(np.arctan2(dx, dy))), 1)
    except:
        return 12.0

def combined_score(angle_dev, chair_tilt_deg, chair_roll_deg):
    angle_penalty = min(40, int(angle_dev * 2))
    tilt_penalty  = min(15, int(abs(chair_tilt_deg)))
    roll_penalty  = min(10, int(abs(chair_roll_deg)))
    return max(30, 100 - angle_penalty - tilt_penalty - roll_penalty)

# ============================================================
#  CAMERA + YOLO POSE MODEL
# ============================================================
picam2 = Picamera2()
picam2.configure(picam2.create_preview_configuration(main={"size": (640, 480)}))
picam2.start()

model = YOLO("yolov8n-pose.pt")
print("✅ Camera started")
print("✅ YOLO pose model loaded")

# ============================================================
#  SYSTEM STATE
# ============================================================
lumbar_state        = "GOOD"
screen_blocked      = False
keyboard_covered    = False
_led_state          = None
_screen_block_timer = None

# ============================================================
#  FEATURE 1 — LUMBAR SUPPORT PANEL  (Servo #1, GPIO 23)
# ============================================================
def feature1_lumbar(state):
    global lumbar_state
    if state == lumbar_state:
        return

    if state == "GOOD":
        set_servo(LUMBAR_SERVO, LUMBAR_GOOD_DUTY)
        print(f"🔧 Lumbar -> {LUMBAR_GOOD_ANGLE}° (retracted — GOOD)")
    elif state == "WARN":
        set_servo(LUMBAR_SERVO, LUMBAR_WARN_DUTY)
        print(f"🔧 Lumbar -> {LUMBAR_WARN_ANGLE}° (slight push — WARN)")
    else:
        set_servo(LUMBAR_SERVO, LUMBAR_ALERT_DUTY)
        print(f"🔧 Lumbar -> {LUMBAR_ALERT_ANGLE}° (full push — ALERT)")

    lumbar_state = state

# ============================================================
#  FEATURE 2 — RGB LED INDICATOR  (GPIO 20 / 21 / 12)
#
#  GREEN  -> GOOD  (spine straight, good tilt)
#  YELLOW -> WARN  (slight forward lean)
#  RED    -> ALERT (poor posture)
#  BLINK  -> Break active (all three blink 0.5s period)
# ============================================================
def _set_leds(green, yellow, red):
    lgpio.gpio_write(h, LED_GREEN,  green)
    lgpio.gpio_write(h, LED_YELLOW, yellow)
    lgpio.gpio_write(h, LED_RED,    red)

def feature2_leds(state, on_break=False):
    global _led_state

    if on_break:
        tick = int(time.time() * 2) % 2
        _set_leds(tick, tick, tick)
        _led_state = "BLINK"
        return

    if state == _led_state:
        return

    if state == "GOOD":
        _set_leds(1, 0, 0)
        print("🟢 LED -> GREEN  (GOOD posture)")
    elif state == "WARN":
        _set_leds(0, 1, 0)
        print("🟡 LED -> YELLOW (slight lean — adjust posture)")
    else:
        _set_leds(0, 0, 1)
        print("🔴 LED -> RED    (poor posture — correct now!)")

    _led_state = state

# ============================================================
#  FEATURE 3 — SCREEN DISTANCE BLOCKER  (Servo #2, GPIO 24)
# ============================================================
def feature3_screen_blocker(dist_cm, roll_deg):
    global screen_blocked, _screen_block_timer

    too_close    = dist_cm < SCREEN_TOO_CLOSE_CM
    bad_roll     = abs(roll_deg) > TILT_ALERT_DEG
    should_block = too_close or bad_roll

    if should_block and not screen_blocked:
        set_servo(SCREEN_SERVO, SCREEN_BLOCK_DUTY)
        screen_blocked      = True
        _screen_block_timer = time.time()
        reason = (f"distance {dist_cm}cm — too close"
                  if too_close else f"sideways lean {roll_deg:+.1f}°")
        print(f"🚫 Screen flap -> RAISED (90°) — {reason}")
        print("   Popup: 'You are too close to the screen. Please move back.'")

    elif screen_blocked and _screen_block_timer is not None:
        elapsed  = time.time() - _screen_block_timer
        safe_now = dist_cm > SCREEN_SAFE_CM and abs(roll_deg) <= TILT_ALERT_DEG

        if elapsed >= SCREEN_BLOCK_HOLD or safe_now:
            set_servo(SCREEN_SERVO, SCREEN_OPEN_DUTY)
            screen_blocked      = False
            _screen_block_timer = None
            print("✅ Screen flap -> LOWERED (0°) — retracted")

# ============================================================
#  FEATURE 4 — KEYBOARD BLOCKER + BREAK TIMER  (Servo #3, GPIO 22)
# ============================================================
class BreakTimer:
    def __init__(self):
        self.sit_start      = None
        self.on_break       = False
        self.break_end_time = None
        self._lock          = threading.Lock()

    def person_detected(self, detected: bool):
        with self._lock:
            now = time.time()

            if self.on_break:
                if now >= self.break_end_time:
                    self._end_break()
                return

            if detected:
                if self.sit_start is None:
                    self.sit_start = now
                elif now - self.sit_start >= BREAK_INTERVAL:
                    self._trigger_break()
            else:
                self.sit_start = None

    def _trigger_break(self):
        print(f"\n🛑 SITTING LIMIT ({BREAK_INTERVAL}s) — Break enforced")

        global keyboard_covered
        set_servo(KEYBOARD_SERVO, KEYBOARD_CLOSE_DUTY)
        keyboard_covered = True
        print("⌨️  Keyboard blocker -> CLOSED (180°)")
        print("   Popup: 'Break Time! Please stand up and stretch.'")

        global screen_blocked, _screen_block_timer
        if not screen_blocked:
            set_servo(SCREEN_SERVO, SCREEN_BLOCK_DUTY)
            screen_blocked      = True
            _screen_block_timer = None
            print("🚫 Screen flap -> RAISED (break override)")

        self.on_break       = True
        self.break_end_time = time.time() + BREAK_DURATION
        self.sit_start      = None

        threading.Thread(target=self._send_notification, daemon=True).start()

    def _end_break(self):
        print(f"✅ Break complete ({BREAK_DURATION}s) — resuming normal operation")

        global keyboard_covered
        set_servo(KEYBOARD_SERVO, KEYBOARD_OPEN_DUTY)
        keyboard_covered = False
        print("⌨️  Keyboard blocker -> OPEN (0°) — break popup dismissed")

        global screen_blocked, _screen_block_timer
        set_servo(SCREEN_SERVO, SCREEN_OPEN_DUTY)
        screen_blocked      = False
        _screen_block_timer = None
        print("✅ Screen flap -> LOWERED (returning to distance control)")

        self.on_break       = False
        self.break_end_time = None

    def _send_notification(self):
        try:
            payload = {
                "type":             "forced_break",
                "message":          "You have been sitting too long. Stand up and stretch!",
                "duration_seconds": BREAK_DURATION,
                "timestamp":        datetime.now().isoformat()
            }
            r = requests.post(NOTIFY_API_URL, json=payload, timeout=5)
            print(f"Break notification -> Django: HTTP {r.status_code}")
        except Exception as e:
            print(f"Break notification failed: {e}")

    @property
    def sit_seconds(self):
        with self._lock:
            if self.sit_start is None:
                return 0.0
            return round(time.time() - self.sit_start, 1)

    @property
    def sit_minutes(self):
        return round(self.sit_seconds / 60, 1)

    @property
    def break_remaining(self):
        with self._lock:
            if not self.on_break:
                return 0
            return max(0, round(self.break_end_time - time.time()))


break_timer = BreakTimer()

# ============================================================
#  MAIN MONITORING LOOP  (~10 Hz)
# ============================================================
try:
    while True:
        loop_start = time.time()

        # 1. Capture frame
        frame = picam2.capture_array()
        frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)

        # 2. YOLO pose detection
        results   = model(frame, imgsz=320, conf=0.4, verbose=False)
        keypoints = None
        if (results and
                results[0].keypoints is not None and
                len(results[0].keypoints.xy) > 0):
            keypoints = results[0].keypoints.xy[0].cpu().numpy()

        person_here = keypoints is not None

        # 3. Read all sensors
        dist                   = get_distance()
        angle_dev              = get_angle_deviation(keypoints)
        chair_tilt, chair_roll = get_chair_tilt()

        # 4. Composite posture score
        score = combined_score(angle_dev, chair_tilt, chair_roll)

        # 5. Posture state
        if (angle_dev       > 20 or
                abs(chair_tilt) > TILT_ALERT_DEG or
                abs(chair_roll) > TILT_ALERT_DEG or
                score           < 60):
            state = "ALERT"
        elif (angle_dev       > 10 or
                  abs(chair_tilt) > TILT_WARN_DEG or
                  abs(chair_roll) > TILT_WARN_DEG or
                  score           < 75):
            state = "WARN"
        else:
            state = "GOOD"

        # 6. Actuate all features
        feature1_lumbar(state)
        feature2_leds(state, on_break=break_timer.on_break)

        if not break_timer.on_break:
            feature3_screen_blocker(dist, chair_roll)

        break_timer.person_detected(person_here)

        # 7. Console log
        detected_str = "✅ Person" if person_here else "❌ No person"
        led_str      = ("BLINK-BREAK" if break_timer.on_break
                        else {"GOOD": "GREEN", "WARN": "YELLOW", "ALERT": "RED"}[state])
        lumbar_angle = {"GOOD":  LUMBAR_GOOD_ANGLE,
                        "WARN":  LUMBAR_WARN_ANGLE,
                        "ALERT": LUMBAR_ALERT_ANGLE}[lumbar_state]
        screen_str   = "RAISED"  if screen_blocked   else "CLEAR"
        keyboard_str = "BLOCKED" if keyboard_covered else "OPEN"
        mpu_str      = (f"Tilt:{chair_tilt:+.1f}° Roll:{chair_roll:+.1f}°"
                        if mpu_available else "MPU:unavailable")
        timer_str    = (f"BREAK — {break_timer.break_remaining}s remaining"
                        if break_timer.on_break
                        else f"Sitting: {break_timer.sit_seconds}s / {BREAK_INTERVAL}s")

        print(
            f"[{datetime.now().strftime('%H:%M:%S')}] "
            f"{detected_str} | Score:{score} State:{state} | "
            f"Spine:{angle_dev}° {mpu_str} | "
            f"Dist:{dist}cm Screen:{screen_str} | "
            f"LED:{led_str} Lumbar:{lumbar_angle}° | "
            f"Keyboard:{keyboard_str} | {timer_str}"
        )

        # 8. Send to Django
        try:
            payload = {
                "distance_cm":        float(dist),
                "spinal_angle_dev":   float(angle_dev),
                "chair_tilt_deg":     float(chair_tilt),
                "chair_roll_deg":     float(chair_roll),
                "tilt_baseline_deg":  float(tilt_baseline),
                "roll_baseline_deg":  float(roll_baseline),
                "score":              score,
                "state":              state,
                "led_color":          led_str,
                "lumbar_angle_deg":   lumbar_angle,
                "screen_flap_raised": screen_blocked,
                "keyboard_blocked":   keyboard_covered,
                "on_break":           break_timer.on_break,
                "sit_seconds":        break_timer.sit_seconds,
                "break_remaining_s":  break_timer.break_remaining,
                "mpu_available":      mpu_available,
                "action_taken": (
                    "Break enforced — keyboard blocked, screen raised"
                    if break_timer.on_break else
                    "Screen blocked — too close or sideways lean"
                    if screen_blocked else
                    "Posture ALERT — lumbar fully extended, red LED"
                    if state == "ALERT" else
                    "Posture WARN — lumbar nudge active, yellow LED"
                    if state == "WARN" else
                    "Good posture — all mechanisms at rest, green LED"
                ),
                "notes": "Auto logged — Pocket Coach prototype"
            }
            response = requests.post(DJANGO_API_URL, json=payload, timeout=3)
            print(f"Django: HTTP {response.status_code}")
        except Exception as e:
            print(f"Django error: {e}")

        # 9. Camera overlay
        if break_timer.on_break:
            oc = (255, 255, 255)
        elif state == "ALERT":
            oc = (0, 0, 255)
        elif state == "WARN":
            oc = (0, 200, 255)
        else:
            oc = (0, 200, 0)

        mpu_line = (
            f"Tilt:{chair_tilt:+.1f}deg Roll:{chair_roll:+.1f}deg"
            f" (base T:{tilt_baseline:+.1f} R:{roll_baseline:+.1f})"
            if mpu_available else "MPU6050: not detected"
        )

        timer_overlay = (
            f"** BREAK — {break_timer.break_remaining}s remaining **"
            if break_timer.on_break
            else f"Sitting: {break_timer.sit_seconds}s / {BREAK_INTERVAL}s limit"
        )

        overlay_lines = [
            f"State: {state}   Score: {score}",
            f"Spine: {angle_dev}deg   {mpu_line}",
            f"Distance: {dist}cm   Screen: {screen_str}",
            f"LED: {led_str}   Lumbar: {lumbar_angle}deg",
            f"Keyboard: {keyboard_str}",
            timer_overlay,
        ]

        for i, line in enumerate(overlay_lines):
            cv2.putText(frame, line, (10, 25 + i * 26),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.50, oc, 2)

        cv2.imshow("Pocket Coach", frame)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

        # 10. ~10 Hz loop
        elapsed = time.time() - loop_start
        time.sleep(max(0, 0.1 - elapsed))

except KeyboardInterrupt:
    print("\n⛔ Stopped by user — safe shutdown")

finally:
    print("🔄 Returning all mechanisms to safe positions ...")

    set_servo(LUMBAR_SERVO,   LUMBAR_GOOD_DUTY)
    set_servo(SCREEN_SERVO,   SCREEN_OPEN_DUTY)
    set_servo(KEYBOARD_SERVO, KEYBOARD_OPEN_DUTY)

    _set_leds(0, 0, 0)

    picam2.stop()
    cv2.destroyAllWindows()
    lgpio.gpiochip_close(h)

    if mpu_available and bus:
        bus.close()

    print("✅ Pocket Coach shutdown complete")