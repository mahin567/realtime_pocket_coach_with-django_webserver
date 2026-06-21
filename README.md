# Pocket Coach

A hardware-integrated ergonomic posture monitoring and active intervention system built on the Raspberry Pi 4. Pocket Coach fuses real-time pose estimation, inertial sensing, and ultrasonic proximity detection into a composite posture score, then physically intervenes — through a lumbar support servo, an RGB status LED, a screen privacy flap, and a keyboard blocker — when poor posture, unsafe screen proximity, or excessive sitting time is detected.

Unlike passive reminder apps or timers, Pocket Coach acts directly on the user's environment, and logs every reading to a Django REST backend for analytics and remote notification.

## Table of contents

- [Why Pocket Coach](#why-pocket-coach)
- [Features](#features)
- [System architecture](#system-architecture)
- [Hardware](#hardware)
- [Software stack](#software-stack)
- [Posture scoring algorithm](#posture-scoring-algorithm)
- [Hardware interventions](#hardware-interventions)
- [GPIO pin assignment](#gpio-pin-assignment)
- [Configuration](#configuration)
- [Telemetry API](#telemetry-api)
- [Getting started](#getting-started)
- [Safe shutdown](#safe-shutdown)
- [Known limitations](#known-limitations)
- [Roadmap](#roadmap)
- [License](#license)

## Why Pocket Coach

Prolonged, unsupervised desk work is a leading contributor to musculoskeletal disorders, chronic lower-back pain, and eye strain. Reminder apps, timers, and ergonomic furniture are passive — they depend on the user noticing and acting on a prompt. Pocket Coach instead closes the loop with physical actuation: it pushes back, lights up, blocks the screen, or locks the keyboard until the user corrects their posture or takes a break.

## Features

- Real-time posture scoring at ~10 Hz from a composite camera + IMU algorithm
- Four independent, coordinated hardware interventions
- Automatic break enforcement after a configurable period of continuous sitting (30 minutes in production)
- Robust MPU6050 initialisation with multi-address retry and `WHO_AM_I` verification, with graceful fallback if the IMU is unavailable
- Full Django REST integration for telemetry logging, analytics, and push notifications
- Environment-configurable thresholds, intervals, and endpoints via `.env`

## System architecture

Pocket Coach is organised into five layers:

| Layer | Responsibility |
|---|---|
| Sensing | Pi Camera v2, MPU6050 IMU, HC-SR04 ultrasonic sensor |
| Processing | YOLOv8-nano pose model, IMU calibration, composite scoring algorithm |
| Decision | State machine (GOOD / WARN / ALERT), break timer |
| Actuation | Lumbar servo, RGB LED, screen flap servo, keyboard blocker servo |
| Communication | Django REST API — telemetry POST and push notifications |

## Hardware

| Component | Purpose | Interface |
|---|---|---|
| Raspberry Pi 4 (4 GB) | Main compute unit | — |
| Pi Camera Module v2 | Person and pose detection | CSI / Picamera2 |
| MPU6050 IMU | Chair tilt and roll measurement | I²C (0x68 / 0x69) |
| HC-SR04 ultrasonic | Screen-to-user distance | GPIO Trig / Echo |
| SG90 servo × 3 | Lumbar panel, screen flap, keyboard blocker | PWM |
| RGB LED (3-channel) | Posture status indicator | GPIO |

## Software stack

- Python 3
- Ultralytics YOLOv8-nano — real-time pose estimation
- OpenCV — frame capture and overlay rendering
- Picamera2 — camera interface
- smbus2 — I²C communication with the MPU6050
- lgpio — GPIO and PWM servo control
- NumPy — angle and vector math
- Requests + python-dotenv — REST communication and environment configuration
- Django — backend REST API, persistence, and notifications

## Posture scoring algorithm

A composite score from 0–100 is derived from three signals, with a hard floor of 30:

| Signal | Max penalty | Source |
|---|---|---|
| Spinal angle deviation | −40 pts | YOLOv8 shoulder–hip angle |
| Chair tilt (pitch) | −15 pts | MPU6050 calibrated pitch |
| Chair roll (lateral) | −10 pts | MPU6050 calibrated roll |

The score, angle, and tilt/roll map to one of three states:

- **GOOD** — score ≥ 75, angle ≤ 10°, tilt/roll ≤ 8° → green LED, lumbar retracted
- **WARN** — score 60–74, angle 10–20°, tilt/roll 8–15° → yellow LED, slight lumbar push
- **ALERT** — score < 60, angle > 20°, tilt/roll > 15° → red LED, full lumbar extension

### MPU6050 initialisation

The system addresses a known intermittent fault where the I²C bus opens but the wake-byte write fails silently. It retries addresses `0x68` then `0x69`, three attempts each with a 50 ms delay, and only marks the sensor available after a verified `WHO_AM_I` read returns `0x68`. If both addresses fail, the system falls back to camera- and ultrasonic-only operation. On successful init, a 20-sample calibration run establishes tilt/roll baselines.

### Main loop (~10 Hz)

1. Capture frame (Picamera2, convert to BGR)
2. Run YOLOv8-nano pose inference (17 keypoints)
3. Compute spinal angle deviation
4. Poll HC-SR04 for screen distance
5. Read calibrated IMU tilt/roll
6. Compute composite score and state
7. Actuate hardware per current state
8. Update break timer
9. POST telemetry to Django REST API
10. Render overlay and sleep to maintain cadence

## Hardware interventions

| Feature | Trigger | Behaviour |
|---|---|---|
| Lumbar panel (Servo 1) | Posture state | 15° (GOOD) / 30° (WARN) / 70° (ALERT) |
| RGB LED | Posture state | Green / Yellow / Red, all channels blink on break |
| Screen flap (Servo 2) | < 40 cm distance or roll > 15° | Raises to 90°, releases at > 50 cm and roll ≤ 15°, 5 s minimum hold |
| Keyboard blocker (Servo 3) | Break timer expiry | Closes to 180°, raises screen flap, blinks LED, restores after break duration |

## GPIO pin assignment

| Pin | Direction | Component | Function |
|---|---|---|---|
| GPIO 17 | Output | HC-SR04 | Trig |
| GPIO 18 | Input | HC-SR04 | Echo |
| GPIO 23 | Output / PWM | Servo 1 | Lumbar support panel |
| GPIO 24 | Output / PWM | Servo 2 | Screen distance flap |
| GPIO 22 | Output / PWM | Servo 3 | Keyboard blocker |
| GPIO 20 | Output | LED green | GOOD indicator |
| GPIO 21 | Output | LED yellow | WARN indicator |
| GPIO 12 | Output | LED red | ALERT indicator |
| SDA / SCL | Bidirectional | MPU6050 | I²C bus 1 |
| CSI | Input | Pi camera | Camera data bus |

## Configuration

All runtime constants are read from a `.env` file via `python-dotenv`:

| Variable | Default | Description |
|---|---|---|
| `DJANGO_API_URL` | `localhost:8000/api/posture/` | Telemetry POST endpoint |
| `NOTIFY_API_URL` | `localhost:8000/api/notify/` | Break notification endpoint |
| `BREAK_INTERVAL` | 30 s (demo) / 1800 s (prod) | Sitting time before a break is forced |
| `BREAK_DURATION` | 5 s (demo) / 300 s (prod) | Duration of an enforced break |

Pin numbers, servo angles, and detection thresholds are defined as named constants at the top of the main source file.

## Telemetry API

Roughly every 100 ms, the following JSON payload is POSTed to `DJANGO_API_URL`:

```json
{
  "distance_cm": 0.0,
  "spinal_angle_dev": 0.0,
  "chair_tilt_deg": 0.0,
  "chair_roll_deg": 0.0,
  "tilt_baseline_deg": 0.0,
  "score": 0,
  "state": "GOOD",
  "led_color": "green",
  "lumbar_angle_deg": 15,
  "screen_flap_raised": false,
  "keyboard_blocked": false,
  "on_break": false,
  "sit_seconds": 0.0,
  "action_taken": "string"
}
```

When a break is triggered, a separate notification is POSTed to `NOTIFY_API_URL`:

```json
{
  "type": "forced_break",
  "message": "Time to stand and stretch",
  "duration_seconds": 300,
  "timestamp": "ISO 8601"
}
```

## Getting started

> Requires a Raspberry Pi 4 with the sensors/actuators wired per the [GPIO pin assignment](#gpio-pin-assignment), camera enabled via `raspi-config`, and I²C enabled.

```bash
git clone <repository-url>
cd pocket-coach
python3 -m venv venv
source venv/bin/activate
pip install -r requirements.txt
cp .env.example .env   # then edit endpoint URLs and intervals
python3 main.py
```

For demo purposes, set `BREAK_INTERVAL=30` and `BREAK_DURATION=5` in `.env` to see the full break-enforcement cycle within about a minute.

## Safe shutdown

On `Ctrl+C` or normal exit, a `try/except/finally` block guarantees cleanup:

1. Return all servos to safe home positions (lumbar retracted, screen/keyboard mechanisms open)
2. Turn off all LEDs
3. Stop the Picamera2 stream
4. Destroy OpenCV windows
5. Close the lgpio chip handle
6. Close the smbus2 I²C handle (if the MPU6050 was available)

## Known limitations

- Single-user tracking only — no multi-person support
- MPU6050 placement is chair-specific and requires recalibration after relocation
- YOLOv8-nano pose accuracy degrades in low-light conditions

## Roadmap

- Mobile app dashboard for real-time score visualisation
- Per-user baseline profiles with persistent calibration storage
- Voice alerts via text-to-speech for break notifications
- HTTPS / token authentication for the Django REST endpoints

## License

Add your chosen license here (e.g. MIT).
## drive link
https://drive.google.com/drive/folders/1OtSf8AIiFfKlf1i7uoSrA2JAtQTYUCNk?usp=sharing

