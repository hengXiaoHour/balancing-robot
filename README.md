# Balancing Robot

![ESP32](https://img.shields.io/badge/ESP32-C3_black)
![C++](https://img.shields.io/badge/Arduino-C%2B%2B-black)
![PID 1kHz](https://img.shields.io/badge/PID-1kHz-black)
![WebSocket](https://img.shields.io/badge/WebSocket-telemetry-black)

Self-balancing two-wheel robot on ESP32 + L298N + MPU IMU, with a serial
setup wizard, WiFi Web UI (telemetry + PID tuning), and optional ESP-NOW
joystick control. Runtime-configurable: pins, WiFi, IMU, and PID all live
in NVS via the serial CLI — `settings.h` holds seed defaults only.

> Built for real hardware: dual angle PID @ 1 kHz, Madgwick fusion, NVS-persisted
> config, embedded Web UI served from flash, OTA-ready. See `firmware/ARCHITECTURE.md`
> for the module map.

## Hardware

- Board: ESP32-C3 by default (ESP32 / ESP32-S3 selectable in `settings.h`)
- IMU: auto-detect — MPU6050 (I2C) or MPU6500 (SPI / I2C)
- Drivers: L298N dual H-bridge, N20 motors
- Filter: Madgwick (Kalman, Mahony, EKF, Complementary selectable)
- Control: dual angle PID @ 1 kHz, optional cascade angle+rate mode
- Printable chassis + N20 mounts in `assets/balancing_robot_STL/`

## Setup

1. Open `firmware/balancing_robot/balancing_robot.ino` in Arduino IDE.
   Install ESP32 core plus `WebSocketsServer` (Markus Sattler) and
   `ArduinoOTA` via the Library Manager.
2. In `src/config/settings.h` pick your board (`ACTIVE_BOARD`) and IMU
   (`ACTIVE_IMU`, 0 = auto-detect). Leave `WIFI_SSID` / `WIFI_PASSWORD`
   as placeholders — real credentials go in over serial, never in git.
3. Flash at 115200 baud, then open the Serial Monitor and run `setup`.
   The wizard walks through pins, IMU, motor, LED, link, WiFi, and
   calibration in 7 steps (`setup <step>` jumps straight to one).
4. Set WiFi without touching code: `wifi set ssid <name>`,
   `wifi set pass <password>`, then `wifi save`. Check with `wifi show`
   (passwords stay masked) and `wifi_status`.
5. In Arduino IDE set Tools → Partition Scheme to "No FS 4MB (2MB APP x2)"
   (the default 1.2MB app partition is too small for the embedded Web UI).
6. Connect to the same network — or to the robot's own `ESP32_BALANCING`
   AP — and open `http://<robot-ip>/` (AP mode: `http://192.168.4.1/`)
   for the Web UI (live attitude, battery, arm switch, stick control).
   Telemetry/tuning runs over WebSocket port 81.
7. Tune the balance: start with `DEFAULT_KP_PITCH` / `KI` / `KD` in
   `settings.h`, or live via serial (`pp` / `pi` / `pd` …) or the Web UI —
   every change auto-saves to NVS. `load` reloads saved values,
   `reset_pid` returns to compiled defaults.

Handy serial commands: `status`, `load`, `reset_pid`, `i2c_scan`,
`abort setup`, `reboot`. Type `help` on the robot for the full list.

Tuning capture: `log on` starts a rolling CSV log (`t_ms,pitch,setpoint,
pwm_left,pwm_right,kp,ki,kd`, 100 lines by default, `log rate <ms>` changes
the period), `log save` persists it to NVS, and `log load` + `log dump`
print it back after a reboot - copy the dump into a CSV to analyze the run.

Neural gain scheduling: `nn on yes` lets the distilled RL policy
(`distill_gainnet_bridge_v3.pt`, 2-16-16-3 MLP exported to
`nn_gain_weights.h` by `ppm-rl-pid/export_nn.py`) set the pitch PID gains
every 20 ms; `nn off` stops it and `nn status` shows the current gains.
The net was trained on the Gazebo bridge law, so its raw gains are bridge
units and one scale knob converts them to firmware PWM: `nn scale <f>`
where f = KP* / 0.795 (KP* = the highest stable KP found on the robot by
ramping PP to oscillation; default 1258 -> upright KP ~1000, the low end of
the tested 1000-2000 band). In NN mode the firmware also mirrors the bridge:
50 Hz pitch-rate low-pass (tau ~133 ms) shared by the net input and the D
term, integral clamp +-50 deg*s, output clamp S*0.8/0.6. Trim the balance
point (battery lean) to 0 deg before enabling - the net has no notion of it.
The NN state is persisted in NVS (namespace `nn`): `nn on yes` / `nn off` /
`nn scale <f>` are remembered across reboots, and the compile-time defaults
in `settings.h` are **on** with scale 1258 (`NN_DEFAULT_ENABLED`,
`NN_DEFAULT_SCALE`). `nn reset` clears the saved keys.

IMU speed loop (no encoders): `xdot` is estimated from the calibrated accel
X minus the gravity component of the (untrimmed) pitch, through two leaky
integrators (fast tau 3 s -> speed loop, slow tau 20 s -> autotrim),
clamped +-1.5 m/s and reset while disarmed. With `nn on` + `speed on` the
firmware applies the Gazebo bridge speed law with v_des = 0: a lean setpoint
`clamp(4.0 * (0 - xdot), +-5 deg)` added to the pitch setpoint, and a direct
wheel term `(scale/0.6) * 0.3 * (0 - xdot)` added to the pitch PID output
(both limited by the NN output clamp). The manual PID path is untouched.
`speed on/off`, `speed status`, `speed sign <+-1>` (flip if a forward push
reads negative; NVS namespace `speed`, saved), `speed reset`; defaults in
`settings.h` (`SPEED_DEFAULT_ENABLED`, `SPEED_DEFAULT_SIGN`). The CSV log
gains `xdot_mps,lean_sp_deg` columns.

On-robot auto calibration (both need NN on; autotrim also needs speed on;
both persist to NVS):
- `nn autotrim` - waits for armed + `|pitch| < 5 deg` for 2 s, then integrates
  the slow xdot estimate into `trim_pitch` (`4.0 * xdotSlow / 2 s`, +-5 deg
  from the start value). Saves when `|xdotSlow| < 0.03 m/s` for 3 s; restores
  the start trim on `|pitch| > 8 deg` or disarm; 60 s wait timeout.
- `nn autotune` - waits for armed + `|pitch| < 3 deg` for 1 s, records a 2 s
  baseline (pitch std + pitch-rate RMS, floors 0.2 deg / 2 deg/s), then
  raises the scale +10% every 1.5 s. Trips when a window exceeds 2.5x the
  baseline or `|pitch| > 12 deg` -> restores the last good scale and saves
  it; a fall/disarm restores the start scale without saving. Cap 2x start.
- `nn auto status`, `nn auto stop` (cancel, restore start value). NVS saves
  and result lines are deferred to `loop()` so the 1 kHz task never blocks.

## Web UI

Dark HUD theme, four tabs. Served by the robot itself on port 80 —
the UI (HTML/CSS/JS/fonts/uPlot) is embedded in the firmware flash via
`tools/gen_web_assets.py` → `src/web/web_assets.h`. No phone-side file or
internet connection needed once the phone is on the robot's WiFi. Re-run
`python3 firmware/balancing_robot/tools/gen_web_assets.py` after editing
anything under `UI/`, then recompile.

CONTROL — square stick, live pitch/roll/yaw, arm bar:

![CONTROL tab](docs/screenshots/ui-control.png)

STATUS — link, battery, IMU, motors:

![STATUS tab](docs/screenshots/ui-status.png)

PID TUNE — pitch/roll/yaw gains, load + reset:

![PID TUNE tab](docs/screenshots/ui-pid.png)

SETUP — vehicle, connection, stick range, calibration:

![SETUP tab](docs/screenshots/ui-setup.png)

## Layout

- `firmware/balancing_robot/` — Arduino sketch (`src/config`, `sensors`,
  `filters`, `control`, `comms`, `system`, `utils`; see
  `firmware/ARCHITECTURE.md`)
- `UI/` — Web UI (index.html + css/js), served by the robot on :80
- `assets/balancing_robot_STL/` — chassis + motor mount STLs

## Notes

- `settings.h` in git carries placeholder WiFi/MAC values on purpose.
  Keep it that way — `git add` files explicitly, never `git add -A`.
- Default AP mode: SSID `ESP32_BALANCING`, password `balancing123`.
  Change it on your board over serial (`wifi set ap_pass <yours>` +
  `wifi save`) before taking the robot to public places.
