<div align="center">

# 🦿 Remote-Controlled 18-DOF Hexapod Robot
### Teensy 4.1 Walking-Robot Firmware — Gamepad Control, IMU Body Leveling & Battery Telemetry for Rough-Terrain Navigation

[![C++](https://img.shields.io/badge/Language-C%2B%2B-00599C?style=flat&logo=cplusplus&logoColor=white)](https://isocpp.org/)
[![Teensyduino](https://img.shields.io/badge/Arduino-Teensyduino-00878F?style=flat&logo=arduino&logoColor=white)](https://www.pjrc.com/teensy/teensyduino.html)
[![Teensy 4.1](https://img.shields.io/badge/MCU-Teensy_4.1-2E7D32?style=flat)](https://www.pjrc.com/store/teensy41.html)
[![SSD1306](https://img.shields.io/badge/Display-Adafruit_SSD1306-000000?style=flat&logo=adafruit&logoColor=white)](https://github.com/adafruit/Adafruit_SSD1306)
[![MPU6050](https://img.shields.io/badge/IMU-MPU6050-6A1B9A?style=flat)](hexapod-18dof.ino)
[![License](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

<br/>

<p align="center">
  <b>Firmware for a six-legged, 18-servo walking robot driven by a USB gamepad, with IMU body leveling and live battery telemetry.</b><br/>
  A Teensy 4.1 on a custom PCB reads a HID gamepad through its USB host port, walks TRIPOD and WAVE gaits on 18 MG995 servos, levels the body with an MPU6050 and reports voltage, current, power and charge on a 128×64 SSD1306 OLED.
</p>

</div>

---

## 📌 Executive Summary

This repository holds the firmware of the project **Design and Fabrication of a Remote-Controlled 18-DOF Hexapod Robot for Rough Terrain Navigation**. The robot has six legs with three joints each — coxa, femur and tibia — driven by 18 MG995 180° servos, and is built around a **Teensy 4.1** on a custom PCB (servo headers, power, battery sensing). A USB gamepad plugged into the Teensy's USB host port controls it.

The firmware is a single Arduino sketch, `hexapod-18dof.ino`. The current version walks in **servo-angle space** around a measured STAND pose instead of solving inverse kinematics: each leg's coxa sweeps the stride while femur and tibia lift the foot, phased by a TRIPOD or WAVE gait table. Every joint command then passes through inversion, trim, hard limits, a deadband and a 90 °/s slew limiter before it becomes a 50 Hz PWM pulse. An MPU6050 complementary filter feeds roll/pitch PI controllers that push the body back toward level through femur offsets, and a battery monitor drives the OLED with state of charge, consumption and a low-voltage alarm. The robot boots **DISARMED** in the SIT pose and disarms itself when the gamepad is lost.

---

## ✨ Key Features

- **18 DOF** — 6 legs × (coxa, femur, tibia) on MG995 servos; 500–2500 µs pulses over 0–180°, generated as 50 Hz, 16-bit hardware PWM (`analogWrite`).
- **Two gaits** — TRIPOD (two alternating tripods, three feet always on the ground) and WAVE (one leg in the air at a time), toggled with **X**.
- **Live tuning from the pad** — step length, step height, gait frequency and body height change at runtime without reflashing; **BACK** restores the defaults.
- **Jitter and current limiting** — 0.3° deadband and a 90 °/s slew limit on every joint; the tibia is hard-limited to 160°.
- **IMU body leveling** — MPU6050 sampled every 5 ms, complementary filter (α = 0.98) and per-axis PI correction applied through the femurs; it switches itself off past 45° of tilt or after repeated I²C read failures.
- **OLED battery monitor** — voltage, current, watts, percent, mAh consumed and a blinking low-battery alarm; the current sensor is auto-zeroed at boot.
- **Safety defaults** — boots DISARMED and sitting; losing the gamepad disarms immediately; `CAL_MODE` holds every servo at 90° for horn alignment.
- **Serial console** — status line, raw gamepad dump, I²C scan, leveling toggle and IMU recalibration at 115200 baud.

---

## 📐 System Architecture

```
                      ┌────────────────────────────────┐
 USB HID gamepad ────►│ USB host       (USBHost_t36)   │
 Serial console ◄────►│ USB serial     115200 baud     │
 Battery ÷ 11.352 ───►│ pin 38 / A14   12-bit ADC      │       PWM · 50 Hz · 16-bit
 Current 18.18 A/V ──►│ pin 39 / A15   12-bit ADC      ├──────────────────────────► 18 × MG995 servos
                      │                                │       500 – 2500 µs        6 legs × {coxa, femur, tibia}
                      │   Teensy 4.1 on custom PCB     │
                      └───────────────┬────────────────┘
                                      │ I²C (Wire) · SDA 18 · SCL 19 · 400 kHz
                         ┌────────────┴─────────────┐
                         ▼                          ▼
                SSD1306 OLED 128×64           MPU6050 IMU
                    0x3C / 0x3D                   0x68
```

The main loop services the USB host and the serial console on every pass and runs the rest on a fixed 50 Hz frame:

```
loop()
├─ myusb.Task()                USB host stack
├─ serial commands             d · s · i · l · c
├─ imuUpdate()                 every 5 ms: complementary filter → PI → slew-limited correction
└─ every 20 ms (50 Hz frame)
   ├─ gamepad                  arm / pose / gait / tuning; vx (walk) and rot (turn)
   ├─ gait clock               gaitT += cycleHz · clamp(max(|vx|, |rot|), 0.4, 1.0) · dt
   ├─ computeLegAngles() × 6   STAND pose + stride / lift offsets + leveling → joint limits
   ├─ writeServo() × 18        inversion · trim · clamp · 0.3° deadband · 90 °/s slew → PWM
   ├─ updateBattery()          every 100 ms
   └─ drawOLED()               every 500 ms
```

---

## 🔌 Hardware & Wiring

| Part | Notes |
|---|---|
| Teensy 4.1 | Main controller; runs the USB host stack |
| Custom PCB | Servo headers, power, battery sensing |
| 18 × MG995 servos | 180° servos, 3 per leg (coxa / femur / tibia) |
| USB gamepad | Any HID gamepad recognised by `USBHost_t36`, plugged into the Teensy **USB host** port |
| SSD1306 OLED | 128×64, I²C, address `0x3C` or `0x3D` |
| MPU6050 IMU | I²C address `0x68`, on the same bus as the OLED |
| Battery pack | 3S Li-ion/LiPo, nominal 11.1 V; capacity constant `BATTERY_MAH = 3300` |
| Voltage divider | Ratio **11.352 : 1** into pin 38 |
| Current sensor | **18.18 A/V** output into pin 39 |

**Leg geometry.** Link lengths of the legs, as used by the original inverse-kinematics version of the firmware (first commit); the current servo-angle gait does not need them.

| Link | Length |
|---|---|
| Coxa | 38.0 mm |
| Femur | 86.25 mm |
| Tibia | 160.5 mm |

The hip mounts are listed in `LEG_X` / `LEG_Y` — corner legs at (±100.94, ±57.11), middle legs at (0, ±105.72) — and are used only to sign the leveling correction per leg.

### Servos — `SERVO_PIN[leg] = {coxa, femur, tibia}`

| Leg | Position | Coxa | Femur | Tibia |
|---|---|---|---|---|
| 1 | Right Front (RF) | 2 | 3 | 4 |
| 2 | Right Middle (RM) | 5 | 6 | 7 |
| 3 | Right Rear (RR) | 8 | 9 | 10 |
| 4 | Left Rear (LR) | 29 | 14 | 15 |
| 5 | Left Middle (LM) | 37 | 25 | 28 |
| 6 | Left Front (LF) | 24 | 33 | 36 |

All channels use the same 500–2500 µs range (`SERVO_US_MIN` / `SERVO_US_MAX`).

### Sensors and display

| Signal | Pin | Notes |
|---|---|---|
| Battery voltage sense | 38 (A14) | Divider ratio 11.352 |
| Battery current sense | 39 (A15) | 18.18 A/V, zeroed at boot |
| I²C SDA (OLED + IMU) | 18 | `Wire`, 400 kHz |
| I²C SCL (OLED + IMU) | 19 | `Wire`, 400 kHz |

> The OLED and the IMU are optional at runtime: if either is missing the firmware keeps running and reports `oled=NOT FOUND` / `imu=NOT FOUND` over Serial. Without the IMU, leveling cannot be enabled.

---

## ⌨️ Usage

### Gamepad controls

| Input | Action |
|---|---|
| **A** | STAND pose (coxa 90°, femur 105°, tibia 160°); also ARMS walking while `AUTO_ARM = true` |
| **B** | SIT pose (coxa 90°, femur 180°, tibia 160°) — the boot pose |
| **START** | ARM / DISARM walking (boots DISARMED) |
| Left stick Y | Walk forward / backward |
| Right stick X | Turn (yaw) |
| Right stick Y | Body height — continuous femur offset, 30 °/s at full deflection |
| D-pad Up / Down | Step height +5 / −5 mm (20–100 mm) |
| D-pad Left / Right | Gait frequency −0.1 / +0.1 Hz (0.2–1.0 Hz) |
| LB / RB | Step length −5 / +5 mm (20–90 mm) |
| LT / RT | Body height − / + (±5° femur offset per press, limited to ±25°) |
| **X** | Toggle gait: TRIPOD ↔ WAVE |
| **Y** | Print the status line to Serial |
| **L3** | Toggle IMU body leveling |
| **BACK** | Reset step length, step height, gait frequency, body offset and gait to defaults |

Walking happens only while **ARMED** and in **STAND**. The sticks pass through a **0.15 deadzone** with rescaling, so full stick travel still maps to full speed, and the gait clock runs at 40–100 % of the set frequency depending on stick deflection.

Axis and button indices are gamepad-specific (`AXIS_*`, `BTN_*` in the sketch). Defaults: axes LY = 1, RX = 2, RY = 5, D-pad hat = 9 (LX = 0 is defined but unused); buttons X 0, A 1, B 2, Y 3, LB 4, RB 5, LT 6, RT 7, BACK 8, START 9, L3 10. If your pad does not respond as expected, send `d` over Serial and press each control to see which index moves.

### Serial console (115200 baud)

| Key | Effect |
|---|---|
| `d` | Toggle the raw gamepad dump (button mask + axes 0–9, every 200 ms) |
| `s` | Print the status line |
| `i` | Scan the I²C bus — use this first if the OLED or IMU stays silent |
| `l` | Toggle body leveling |
| `c` | Recalibrate the IMU (leveling switches off; keep the robot flat and still) |

The status line is printed as one line in this format:

```
armed=<0|1> pose=<STAND|SIT> gait=<TRIPOD|WAVE> stepLen=<mm> stepH=<mm> speed=<Hz>Hz bodyOff=<deg>
batt=<V>V <A>A <%>% used=<mAh>mAh oled=<OK|NOT FOUND> imu=<OK|NOT FOUND> level=<ON|OFF> roll=<deg> pitch=<deg> corr=<roll>/<pitch>
```

---

## ⚙️ How It Works

### Gait engine (servo-angle space)

1. **Poses** — STAND = coxa 90°, femur 105°, tibia 160°; SIT = coxa 90°, femur 180°, tibia 160°. Walking is computed as offsets from STAND.
2. **Phase** — while a walk or turn input is present, `gaitT` advances at `cycleHz × clamp(max(|vx|, |rot|), 0.4, 1.0)`. Each leg adds its phase offset `off[i]`:
   - TRIPOD (swing = 0.5): `0, 0.5, 0, 0.5, 0, 0.5`
   - WAVE (swing = 1/6): `4/6, 5/6, 0, 3/6, 2/6, 1/6`
3. **Swing / stance** — during the first `swing` fraction of its cycle a leg moves forward (`stride = u − 0.5`) and lifts by `sin(u·π) × stepHeight × 0.8 °/mm`; for the rest of the cycle it sweeps back on the ground (`stride = 0.5 − u`).
4. **Coxa sweep** — `coxaOff = stride × (vx × stepLength × 0.75 °/mm × FWD_SIGN[i] + rot × 15° × TURN_SIGN[i])`; `TURN_SIGN` is mirrored for the left legs so the body yaws.
5. **Lift** — femur = 105° + `bodyOff` + `FEMUR_LIFT_SIGN × lift`; tibia = 160° + `TIBIA_LIFT_SIGN × lift × 0.8`.
6. **Leveling** — when enabled, femur += 1.5 × (`levelRoll` × sign(`LEG_Y`) − `levelPitch` × sign(`LEG_X`)).
7. **Limits** — coxa 45–135°, femur 0–180°, tibia 0–160°.
8. **Output stage** (`writeServo`) — optional inversion (180° − angle), trim, clamp, 0.3° deadband and a 90 °/s slew limit (1.8° per 20 ms frame), then `µs = 500 + angle × 11.11`, written as 50 Hz PWM at 16-bit resolution.

### Body leveling (MPU6050)

- At boot `imuInit()` wakes the MPU6050 at `0x68` and averages **1,500** samples for gyro bias and accelerometer offsets — keep the robot flat and still. Send `c` to repeat it.
- `imuUpdate()` runs every 5 ms; the X and Y axes are inverted in `imuRemapAxes()` to match the mounting.
- A complementary filter (α = 0.98) fuses gyro and accelerometer; the accelerometer is ignored while |a| is outside 0.85–1.15 g.
- Roll and pitch each drive a PI controller (Kp 1.0, Ki 2.0, Kd 0) clamped to ±20°. The correction is slew-limited to 120 °/s and applied through the femurs with gain 1.5.
- Leveling starts **OFF** (toggle with **L3** or `l`). It turns itself off above 45° of roll or pitch, and after 10 consecutive failed IMU reads the IMU is marked unavailable until it is recalibrated with `c`.

### Battery monitor

- The ADC runs at **12-bit** resolution with **16× hardware averaging**; every reading is the **median of 9 samples** after a dummy read, which rejects servo current spikes.
- Voltage is scaled by 11.352 and filtered with a slow IIR (`0.92 old + 0.08 new`); the displayed value updates on changes of 0.02 V or more.
- Current is `(reading − zero offset) × 18.18 A/V`, clamped at 0 and filtered faster (`0.85 / 0.15`). The zero offset is the mean of 20 readings taken at boot, before the servos are attached.
- Percent comes from a piecewise **3S Li-ion discharge curve** — 12.60 V = 100 %, 12.33 V = 90 %, 12.06 V = 75 %, 11.55 V = 50 %, 11.13 V = 25 %, 10.50 V = 10 %, 10.20 V = 0 % — with IR-sag compensation (+0.035 V per amp of load current, applied above 0.5 A).
- `mAh consumed` is integrated from the filtered current. The battery is sampled every 100 ms.
- At or below **10.35 V for 3.5 s** the alarm is raised and the top OLED row alternates with an inverted `!! LOW BATTERY !!` banner; it clears when the voltage recovers above 10.35 V.

The OLED is redrawn every 500 ms (`OLED_PERIOD_MS`), after the legs have been updated for that frame:

```
ARMED  STAND            ← DISARM / SIT; alternates with " !! LOW BATTERY !! " on alarm
xx%        xx.xxV       ← state of charge (large) · battery voltage
           x.xxA        ← current
R+x.x P+x.x LVL         ← IMU roll / pitch, LVL or --- ("IMU NOT FOUND" without an IMU)
────────────────────
xx.xW     Used:xxxmAh   ← power · charge consumed
```

---

## 📊 Specifications

All tunables live in the `CONFIG` section at the top of the sketch.

| Parameter | Value | Constant(s) |
|---|---|---|
| Servo frame | 50 Hz (20 ms) | `FRAME_DT` |
| Servo pulse | 500–2500 µs over 0–180° (≈ 11.1 µs/°) | `SERVO_US_MIN/MAX`, `SERVO_FULL_US`, `SERVO_SPAN_DEG` |
| Joint limits | coxa 0–180° (45–135° in the gait) · femur 0–180° · tibia 0–160° | `JOINT_MIN/MAX_DEG`, `COXA_MIN/MAX_DEG` |
| Deadband · slew limit | 0.3° · 90 °/s | `SERVO_DEADBAND_DEG`, `SERVO_MAX_DPS` |
| Step length | 40 mm default · 20–90 mm · ±5 mm per press | `DEF_STEP_LENGTH` |
| Step height | 35 mm default · 20–100 mm · ±5 mm per press | `DEF_STEP_HEIGHT` |
| Gait frequency | 0.6 Hz default · 0.2–1.0 Hz · ±0.1 Hz per press | `DEF_CYCLE_HZ` |
| Body offset (femur) | ±25° · ±5° per trigger press · 30 °/s on the stick | `BODY_OFF_MAX` |
| Stride / lift gains | coxa 0.75 °/mm · femur 0.8 °/mm · tibia 0.8 × femur lift | `STRIDE_DEG_PER_MM`, `LIFT_DEG_PER_MM`, `TIBIA_LIFT_RATIO` |
| Turn sweep | 15° of coxa at full stick | `TURN_DEG` |
| Direction signs | lift −1 (femur, tibia) · forward +1 (all legs) · turn +1 right / −1 left | `FEMUR_LIFT_SIGN`, `TIBIA_LIFT_SIGN`, `FWD_SIGN`, `TURN_SIGN` |
| Stick deadzone | 0.15, rescaled | `DEADZONE` |
| Auto-arm on STAND | enabled | `AUTO_ARM` |
| IMU rate · filter | 5 ms (200 Hz) · α = 0.98 | `IMU_PERIOD_US`, `IMU_ALPHA` |
| Leveling | ±20° · 120 °/s · femur gain 1.5 · cut-off 45° | `LEVEL_MAX_DEG`, `LEVEL_MAX_RATE`, `LEVEL_FEMUR_GAIN`, `TILT_CUTOFF_DEG` |
| IMU calibration | 1,500 samples | `IMU_CAL_SAMPLES` |
| Battery sensing | 11.352 : 1 divider · 18.18 A/V | `V_DIVIDER_RATIO`, `AMPS_PER_VOLT` |
| Battery thresholds | warn ≤ 10.35 V for 3.5 s · empty 10.20 V | `WARN_VOLTS`, `WARN_DELAY_MS`, `MIN_VOLTS` |
| OLED refresh | 500 ms | `OLED_PERIOD_MS` |

---

## 🗂️ Repository Structure

```
hexapod-18dof/                # clone target (see Quick Start)
├── hexapod-18dof.ino         # complete firmware — one sketch, in sections:
│                             #   CONFIG          pins, trims, joint limits, gait / IMU / battery constants
│                             #   STATE           USB host objects, gait table, poses, runtime state
│                             #   IMU / LEVELING  MPU6050 driver, calibration, complementary filter, PI loops
│                             #   HELPERS         PWM servo output, stick normalisation, gait → joint angles
│                             #   BATTERY / OLED  ADC sampling, charge curve, I²C scan, display layout
│                             #   SETUP / LOOP    boot sequence and the 50 Hz control frame
├── LICENSE                   # MIT, with attribution for the upstream leg geometry / IK
├── .gitignore                # Arduino/Teensy build outputs (build/, *.hex, *.elf, …) and editor files
└── README.md
```

---

## 🚀 Quick Start Guide

### 1. Install the toolchain

- **Arduino IDE 2.x** (or `arduino-cli`) with **Teensyduino** for Teensy 4.1.
- Libraries: **Adafruit GFX Library** and **Adafruit SSD1306** from the Library Manager. `USBHost_t36` and `Wire` ship with Teensyduino.

### 2. Clone into a sketch folder named after the `.ino`

Arduino requires the sketch folder to have the same name as the sketch (`hexapod-18dof`):

```bash
git clone https://github.com/5aranx/DESIGN-AND-FABRICATION-OF-A-REMOTE-CONTROLLED-18-DOF-HEXAPOD-ROBOT-FOR-ROUGH-TERRAIN-NAVIGATION.git hexapod-18dof
```

### 3. Align the servo horns (`CAL_MODE`)

1. In the sketch set `#define CAL_MODE 1`, upload and power the robot — every servo is held at 90° and nothing else runs.
2. Mount each horn so the leg sits in its neutral pose, then power down.
3. Set `CAL_MODE 0` and upload again.

### 4. Build and upload

Board settings: **Teensy 4.1**, USB Type **Serial** (or Serial + Keyboard/Mouse — USB host works either way), CPU speed 600 MHz (the default is fine), Serial Monitor **115200 baud**.

With `arduino-cli` instead of the IDE:

```bash
URL=https://www.pjrc.com/teensy/package_teensy_index.json
arduino-cli core update-index --additional-urls "$URL"
arduino-cli core install teensy:avr --additional-urls "$URL"
arduino-cli lib install "Adafruit GFX Library" "Adafruit SSD1306"
arduino-cli compile --fqbn teensy:avr:teensy41 hexapod-18dof
arduino-cli board list                      # find the Teensy port
arduino-cli upload --fqbn teensy:avr:teensy41 -p <port> hexapod-18dof
```

### 5. First power-up — on a stand

1. **Lift the robot onto a stand** so the legs move freely, and plug the gamepad into the Teensy **USB host** port.
2. Power on with the body flat and still: the current sensor is zeroed and the IMU calibrates, then the servos attach one leg at a time (150 ms apart) into SIT.
3. Press **A** (STAND, auto-arms while `AUTO_ARM = true`) — or **START**, then **A** — and test every control.
4. Flip a mirrored joint in `SERVO_INV[leg][j]`, wrong walking or turning directions with `FWD_SIGN` / `TURN_SIGN` / `FEMUR_LIFT_SIGN` / `TIBIA_LIFT_SIGN`, and trim small offsets with `SERVO_TRIM[leg][j]` (degrees, added after any inversion).
5. Only then put the robot on the floor and try TRIPOD, then WAVE.

---

## 🔧 Troubleshooting

| Symptom | Check |
|---|---|
| OLED blank | Send `i` to scan I²C; check SDA 18 / SCL 19, 3.3 V, GND and pull-ups — the code tries `0x3C`, then `0x3D` |
| `IMU NOT FOUND` on the OLED | The MPU6050 must answer at `0x68` on the same bus; send `i`, then `c` once it is found |
| Gamepad not detected | It must be in the Teensy **USB host** port, not the programming port; `USBHost_t36` supports most HID pads |
| Robot does not walk | Walking needs ARMED **and** STAND: press **A** (auto-arms) or **START** then **A**, then use the left stick |
| Robot disarms by itself | The gamepad was unplugged or lost — this is intentional |
| Leveling switches off | Tilt exceeded 45° (re-enable with **L3** / `l`) or IMU reads kept failing (check the bus, then `c`) |
| Legs twitch / buzz | Servo power sag or a bad ground; check the battery voltage on the OLED |
| Wrong joint direction | Flip `SERVO_INV[leg][j]` |
| Walks or turns the wrong way | Flip `FWD_SIGN[i]`, `TURN_SIGN[i]`, `FEMUR_LIFT_SIGN` or `TIBIA_LIFT_SIGN` |
| Legs collide / over-reach | Reduce `stepLength`, `stepHeight` or the body-offset range (`BODY_OFF_MAX`) |
| Battery % jumps | Re-check `V_DIVIDER_RATIO`, `AMPS_PER_VOLT` and the current-sensor zero offset |
| Servo jitter at boot | Normal until `batteryInit()` and `imuInit()` finish; the servos are attached afterwards |

---

## ⚠️ Safety

- **Always test on a stand first.** An 18-servo hexapod can move violently on the first power-up if a horn is mounted wrong.
- Keep fingers clear of the legs while armed.
- Use a fuse and a proper BMS on the battery pack.
- Respect the mechanical limits: the firmware clamps every joint (coxa 45–135° while walking, tibia ≤ 160°), but the structure may still bind.
- The firmware never arms on its own: it boots DISARMED and disarms on gamepad loss. Arming needs **START**, or **A** while `AUTO_ARM = true` — set `AUTO_ARM = false` to require **START** after every boot and every gamepad disconnect.

---

## 🙏 Acknowledgements

- Leg geometry and the original inverse-kinematics implementation are based on the hexapod by **Emre Kalem** and **Özgür Toprak Önsoy** (MIT).
- **Adafruit GFX** and **Adafruit SSD1306** libraries for the display.
- **PJRC** — Teensy 4.1, Teensyduino and the `USBHost_t36` library.

### 👥 Contributors

Saransh Singh · Shahid Khan · Smarth Panwar · Swayam Panwar · Shruti Shravya

---

## 📄 License

Released under the MIT License — see [LICENSE](LICENSE). The inverse-kinematics work and leg geometry come from the upstream hexapod project by Emre Kalem and Özgür Toprak Önsoy, also released under the MIT License.

---

<div align="center">
  <sub>Eighteen servos, one Teensy 4.1 — always test on a stand first.</sub><br/>
  <b>Made by Saransh Singh &amp; team</b>
</div>
