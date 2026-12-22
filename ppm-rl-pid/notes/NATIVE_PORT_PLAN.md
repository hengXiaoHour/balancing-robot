# Native Port Plan - firmware/balancing_robot to host Linux (HIL against Gazebo)

Audit of `/home/chenla/Documents/Projects/balancing-robot/firmware/balancing_robot`
(74 files under `src/`, plus `balancing_robot.ino`) and a staged plan to compile
the firmware's control stack natively on Linux, drive it with Gazebo IMU data, and
command the Gazebo TeeterBot plant. Read-only audit: nothing under `firmware/` was
modified.

Layout note: the table below follows `firmware/ARCHITECTURE.md`'s directory
layout (`config`, `sensors`, `filters`, `control`, `comms`, `system`, `utils`).
Two deviations of the tree from ARCHITECTURE.md are recorded here:
`src/web/` exists but is not documented there, and the names `config.h` /
`board.h` / `sensor.h` used in ARCHITECTURE.md correspond to the actual files
`settings.h` / `board_pins.h` / `imu_select.h`.

---

## 1. Module dependency table (every file under src/)

Legend: "Arduino" = `<Arduino.h>` (types, `String`, `Print`, `constrain`, `PI`,
`millis/micros/delay`, `Serial`). NVS = `Preferences` class. All dependencies are
direct includes unless marked "(transitive)".

### config/

| File(s) | Arduino/ESP32 dependencies | Notes |
|---|---|---|
| `settings.h` | none of its own, but transitively Arduino + SPI: it includes `imu_select.h`, which includes all three IMU driver headers | Single source of tuning truth; the transitive driver include is the main porting annoyance |
| `board_pins.h` | none (pure macros) | Per-board pin store, selected by `ACTIVE_BOARD` |
| `axis_map.h` | none (pure macros) | Macros reference globals (`gyroX`, `pitch`, ...) and `GYRO_SENSITIVITY` |
| `imu_select.h` | Arduino, SPI (transitive via `imu_driver.h` + `MPU6500_SPI_Custom.h`) | Pulls every driver header into anything that includes `settings.h` |
| `pins_live.h` | Arduino (`String`) | extern `g_pin_*` |
| `pins_live.cpp` | Arduino, NVS (`Preferences`, namespace `board_pins`), `Serial`, `delay()` | Runtime pin overrides |

### control/

| File(s) | Arduino/ESP32 dependencies | Notes |
|---|---|---|
| `pid_controller.h` | Arduino (transitive via `settings.h`) | externs for PID state + shared attitude globals |
| `pid_controller.cpp` | Arduino (`constrain`, `abs`) | Pure math otherwise; no Serial |
| `cascade_pid_controller.h` | Arduino (transitive via `settings.h`) | Cascade gains/state externs |
| `cascade_pid_controller.cpp` | Arduino (`constrain`), `Serial.println` in `resetCascadePIDToDefaults()` | Angle + rate loops |
| `motor_control.h` | none (declarations only) | |
| `motor_control.cpp` | Arduino, LEDC PWM (`ledcAttach`, `ledcWrite`), `pinMode`/`digitalWrite`, `millis()`, `cli_tee.h` (`#undef Serial`, `#define Serial cliTee`) | The PWM sink is the only hardware part; the mixing math is pure |
| `nn_gain.h` | none | Distilled MLP gain scheduler |
| `nn_gain.cpp` | Arduino (`constrain`, `PI`), `math.h` | ReLU forward pass, no hardware |
| `nn_gain_weights.h` | none | Generated constant arrays |

### filters/

| File(s) | Arduino/ESP32 dependencies | Notes |
|---|---|---|
| `filter_selector.h` | none (macros + `inline getActiveFilterName()`) | `USE_MADGWICK_FILTER` is active |
| `kalman_filter.h`, `kalman_filter.cpp` | Arduino (`PI`, `millis`, `constrain`, `atan2`, `sqrt`, `fabs`) | Defines `P[6][6]`, `lastImpactTime` |
| `mahony_filter.h`, `mahony_filter.cpp` | Arduino (`PI`, `millis`, `constrain`) | Defines `lastImpactTime_mahony` |
| `madgwick_filter.h`, `madgwick_filter.cpp` | Arduino (`PI`, `millis`, `constrain`) | Active filter; defines `lastImpactTime_madgwick` |
| `complementary_filter.h`, `complementary_filter.cpp` | Arduino (`PI`) | 2D complementary |
| `complementary_quaternion_filter.h`, `complementary_quaternion_filter.cpp` | Arduino (`PI`, `millis`, `constrain`) | Defines `lastImpactTime_compq` |
| `ekf_filter.h`, `ekf_filter.cpp` | Arduino (`PI`, `millis`, `constrain`), `string.h` (`memset`) | 7-state EKF, biggest pure-math module |

### sensors/

| File(s) | Arduino/ESP32 dependencies | Notes |
|---|---|---|
| `imu_driver.h` | Arduino (fixed-width int types) | Abstract `IMU_Driver` interface - the natural HIL seam |
| `MPU6050_Custom.h`, `MPU6050_Custom.cpp` | Arduino, Wire (I2C), `delay()` | |
| `MPU6500_I2C_Custom.h`, `MPU6500_I2C_Custom.cpp` | Arduino, Wire (I2C), `delay()` | |
| `MPU6500_SPI_Custom.h`, `MPU6500_SPI_Custom.cpp` | Arduino, SPI (`SPISettings`, `SPI.begin/transfer`), `pinMode`/`digitalWrite`, `pins_live.h` | |
| `calibration.h`, `calibration.cpp` | Arduino (`String`), NVS (`Preferences`), Serial tee (`cliTee`), `millis()` | Defines global `Preferences prefs` and all accel/gyro biases |
| `calibration_gyro.cpp` | NVS (via global `prefs`), `Serial`, `delay()`, `snprintf` | |
| `calibration_accel.cpp` | `sqrtf`, `abs`, `Serial`, NVS | 6-pose accel calibration |
| `battery_state.h` | none | `BatteryState` enum + threshold |

### system/

| File(s) | Arduino/ESP32 dependencies | Notes |
|---|---|---|
| `imu.h`, `imu.cpp` | Arduino, Wire (I2C), `delay()`, Serial tee | Owns `IMU_Driver* mpu`, `mpuInitialized`, probing |
| `control_task.h`, `control_task.cpp` | Arduino, FreeRTOS (task API, `SemaphoreHandle_t`, `vTaskDelay`, `pdMS_TO_TICKS`), `ESP.getFreeHeap()`, `micros()`, `millis()` | 1 kHz loop pinned to Core 0; defines `dataLock` |
| `prefs.h`, `prefs.cpp` | Arduino, NVS (`Preferences`, namespace `pid_tuning`) | PID save/load/reset |
| `battery.h`, `battery.cpp` | Arduino, ADC (`analogRead`), `pinMode`, `millis()`, `led.h` | |
| `led.h`, `led.cpp` | Arduino, `neopixelWrite()` (ESP32 core RMT/WS2812), `pinMode`/`digitalWrite`/`delay`/`millis` | |
| `state.h`, `state.cpp` | Arduino in header; .cpp is pure definitions | Owner of the shared attitude/sensor globals |
| `csv_log.h`, `csv_log.cpp` | Arduino, NVS (`Preferences`, namespace `csvlog`), FreeRTOS spinlock (`portMUX_TYPE`, `portENTER_CRITICAL`) | Control task writes, CLI reads |

### comms/

| File(s) | Arduino/ESP32 dependencies | Notes |
|---|---|---|
| `cli_tee.h` | Arduino (`Print`, `String`) | Serial tee used by CLI TUs |
| `comms_mode.h`, `comms_mode.cpp` | Arduino, NVS (`comms_cfg`) | ws vs espnow, peer MAC, ap/sta |
| `wifi_creds.h`, `wifi_creds.cpp` | Arduino (`String`), NVS (`wifi_cfg`) | |
| `wifi_ota.h`, `wifi_ota.cpp` | WiFi.h, ArduinoOTA.h | STA/AP + OTA |
| `websocket_handler.h`, `websocket_handler.cpp` | Arduino, WebServer.h, WebSocketsServer.h, NVS, `ESP.restart()` | Web UI on :80, WS on :81 |
| `esp_now_handler.h`, `esp_now_handler.cpp` | WiFi.h, esp_now.h, freertos/FreeRTOS.h (`portMUX` spinlock), `powf` | Controller link |
| `serial_commands.h`, `serial_commands.cpp` | Arduino, NVS, `ESP.restart()`, `WiFi.getMode()`, `String` | 1221-line USB CLI; defines `cliTee` |
| `serial_pid_commands.h`, `serial_pid_commands.cpp` | Arduino, `millis()`, Serial tee | PID tuning sub-dispatcher |

### utils/

| File(s) | Arduino/ESP32 dependencies | Notes |
|---|---|---|
| `timing.h`, `timing.cpp` | none | Pure volatile counters |
| `i2c_scan.h`, `i2c_scan.cpp` | stdint.h in header; Arduino, Wire (I2C), `Serial.printf` | Bus scan helper |

### web/ and sketch

| File(s) | Arduino/ESP32 dependencies | Notes |
|---|---|---|
| `web_assets.h` | Arduino, `PROGMEM` | Generated UI bundle (2630 lines of embedded assets) |
| `balancing_robot.ino` | Wire.h, Preferences.h, FreeRTOS (`xTaskCreatePinnedToCore`, `xSemaphoreCreateMutex`), `ArduinoOTA.handle()`, `analogReadResolution`, `pinMode`/`digitalWrite`, `Serial`, `delay()` | Only includes + `setup()` + `loop()`; no globals |

Platform API totals worth calling out: Arduino core, NVS, Wire, SPI, FreeRTOS
(tasks, mutex, spinlocks), WiFi, WebServer/WebSocketsServer, ArduinoOTA, ESP-NOW,
LEDC PWM, WS2812 `neopixelWrite`, ADC. `esp_random` is NOT used anywhere in the
firmware (checked by grep).

---

## 2. Staged port plan

Target: a `native/` CMake project (kept outside `firmware/`, e.g.
`ppm-rl-pid/native/`) that compiles the firmware TUs unmodified against a shim
include tree, plus a `main` that wires Gazebo in.

### Stage 1 - Control core (PID + filters, pure math)

- Files: `config/settings.h`, `config/board_pins.h`, `config/axis_map.h`,
  `config/imu_select.h`, all 13 files under `filters/`, `control/pid_controller.h/.cpp`,
  `control/cascade_pid_controller.h/.cpp`, `control/nn_gain.h/.cpp`,
  `control/nn_gain_weights.h`, `system/state.h/.cpp`.
- Shims required:
  - `Arduino.h`: fixed-width types, `PI`, `constrain/min/max/abs`, `millis/micros`
    (CLOCK_MONOTONIC), `delay`, minimal `String`/`Print`, `Serial` stub.
  - `SPI.h` and `Wire.h` stubs: only needed because `settings.h` transitively
    includes the IMU driver headers via `imu_select.h`.
  - No NVS, no FreeRTOS in this stage.
- Risk: LOW. The filters and PID are arithmetic over the shared globals.
- Effort: ~2 dev-days (shim + CMake + replay tests).
- Exit criteria: unit tests that replay recorded gyro/accel traces through each
  filter and step the PID, plus a compile of every filter variant.

### Stage 2 - Sensor drivers (stub with Gazebo IMU)

- Files: `sensors/imu_driver.h`, `MPU6050_Custom.h/.cpp`,
  `MPU6500_I2C_Custom.h/.cpp`, `MPU6500_SPI_Custom.h/.cpp`, `system/imu.h/.cpp`,
  `sensors/calibration.h/.cpp`, `calibration_gyro.cpp`, `calibration_accel.cpp`,
  `config/pins_live.h/.cpp`.
- Shims required:
  - `Wire.h`/`SPI.h` stubs (or compile the real drivers out and keep only the
    interface).
  - New `GazeboImuDriver : IMU_Driver` filling `accelX/Y/Z`, `gyroX/Y/Z` from the
    Gazebo `/imu` topic (gz-transport inside the container, or a UDP bridge from a
    Python gz node to the host process).
  - `Preferences`: file-backed or in-memory map so calibration bias load/save works.
- Risk: MEDIUM. The virtual `IMU_Driver` interface makes the swap clean; the risk
  is coordinate frames and units (LSB vs g, deg/s vs rad/s) between Gazebo and the
  firmware convention.
- Effort: ~3 dev-days.
- Exit criteria: firmware filter output tracks Gazebo IMU attitude within a few
  degrees while the TeeterBot is pushed in the world.

### Stage 3 - Comms (serial CLI, WebSocket - keep vs stub)

- Files: `comms/cli_tee.h`, `comms_mode.h/.cpp`, `wifi_creds.h/.cpp`,
  `wifi_ota.h/.cpp`, `websocket_handler.h/.cpp`, `esp_now_handler.h/.cpp`,
  `serial_commands.h/.cpp`, `serial_pid_commands.h/.cpp`, `web/web_assets.h`,
  `utils/i2c_scan.h/.cpp`.
- Recommendation:
  - KEEP `serial_commands.*`, `serial_pid_commands.*` and `cli_tee.h` - the CLI
    is how you arm/disarm, set PID gains and read `status` in the native binary.
    `cliConsoleOut()` becomes a no-op (no WS), USB path unchanged.
  - STUB `wifi_ota.*` (no-op WiFi/OTA), `websocket_handler.*` (keep
    `webSocketConnected=false`, `broadcastTelemetry*` as no-ops, drop
    `web_assets.h`), `esp_now_handler.*` (keep `RC_Data` and the API, no-ops),
    `i2c_scan.cpp` (print "I2C not available natively").
  - Optional later: a real WS telemetry server is a re-port, not a shim (see effort).
- Shims required: `WiFi.h`, `ArduinoOTA.h`, `WebServer.h`, `WebSocketsServer.h`,
  `esp_now.h` stubs; `Preferences` file-backed.
- Risk: LOW-MEDIUM for the stub route (the `String`-heavy CLI is the main
  friction). HIGH if the real WebSocket stack is wanted.
- Effort: ~2-3 dev-days for the keep/stub route; +3-5 dev-days for a real WS
  telemetry server.
- Exit criteria: `help`, `arm`, `disarm`, `status`, `load`, `pp 8.0` all work over
  stdin/stdout in the native binary.

### Stage 4 - System layer (NVS, battery, LED, tasks)

- Files: `system/prefs.h/.cpp`, `battery.h/.cpp`, `led.h/.cpp`, `csv_log.h/.cpp`,
  `control_task.h/.cpp`, `utils/timing.h/.cpp`, plus `state.*` already ported.
- Shims required:
  - `Preferences`: file-backed (one file per namespace) so PID/calibration
    round-trips survive restarts.
  - FreeRTOS: `xTaskCreatePinnedToCore` -> `std::thread` with SCHED_FIFO,
    `SemaphoreHandle_t` -> `std::mutex`, `portMUX_TYPE`/`portENTER_CRITICAL` ->
    `std::mutex` or atomics, `vTaskDelay` -> `nanosleep`.
  - ADC: `analogRead` returns a constant (e.g. 4.0 V worth) unless Gazebo battery
    data is bridged.
  - `neopixelWrite` no-op, `ESP.getFreeHeap()` fake counter, `ESP.restart()` ->
    `exit(0)`, `analogReadResolution` no-op.
  - The 1 kHz loop: replace the `millis()` busy-wait with a monotonic-clock
    periodic thread, keeping the firmware's own `dt` measurement.
- Risk: MEDIUM. Races between the control thread and CLI thread (`csv_log`);
  `dt` jitter on a non-RT host kernel.
- Effort: ~2-3 dev-days.
- Exit criteria: the unmodified `control_task.cpp` runs at 1 kHz, the CLI can
  toggle `log on`/`log dump`, and PID values persist across restarts.

Total: ~9-12 dev-days for the full host build; ~5 dev-days for the HIL minimum
(stages 1 + 2 + the control-loop subset of stage 4).

---

## 3. Minimum viable HIL recommendation

Must be REAL (stubbing these makes the test meaningless):

- Attitude filters (Madgwick active) - the thing under test is the estimator +
  controller chain.
- `pid_controller.cpp` (`updateDualPID`, `updateYawPID`), `axis_map.h` mapping,
  and `motor_control.cpp`'s mixing math (`updateVehicleMotorControl`). Only the
  `ledcWrite`/`digitalWrite` sink is replaced by a Gazebo `/cmd_vel` publish.
- Shared state (`state.cpp`) and a real `dt` from the monotonic clock.
- The IMU source must carry real Gazebo attitude/rates; a constant or synthetic
  IMU fed to a real PID proves nothing about balance.
- Arming/failsafe logic if the experiment is about safety behaviour.

Can be STUBBED without lying about what is tested:

- WiFi, OTA, WebSocket, ESP-NOW (not in the control path).
- Status LED, RGB, battery ADC (constant healthy voltage).
- NVS (in-memory or file-backed), pins (board defaults), calibration biases
  (zero), CSV log (kept only if you want tuning traces).
- Web UI assets and ESP-NOW controller input.

The clean HIL seam is `IMU_Driver` (data in) and `setLeftMotorSpeed`/
`setRightMotorSpeed` (command out): everything between them is the firmware
under test. Gazebo side already exists in this repo:
`ppm-rl-pid/gazebo/balance_world.sdf`, `models/teeterbot`, `kick.py`,
`balance_controller.py` (IMU subscribe + `/cmd_vel` publish).

---

## 4. Global symbols the .ino defines (externs to satisfy)

Exact answer: NONE. `balancing_robot.ino` (174 lines) defines zero globals - it
contains only includes, `setup()` and `loop()` (the only declaration is a local
`const int mp[]` inside `setup()`). Many headers still carry stale comments
saying "definition in balancing_robot.ino"; the definitions actually live in
`src/*.cpp` now.

For the port, the extern universe the modules need is 195 unique names (368
`extern` declarations across headers). They are satisfied by these defining TUs:

| Defining TU | Symbols (grouped) |
|---|---|
| `system/state.cpp` | `pitch`, `roll`, `yaw`, `pitch_final`, `roll_final`, `pitch_bias`, `roll_bias`, `yaw_bias`, `trim_pitch`, `trim_roll`, `pitch_setpoint`, `roll_setpoint`, `yaw_setpoint`, `accelX/Y/Z`, `gyroX/Y/Z`, `mpu_accelX/Y/Z`, `mpu_gyroX/Y/Z`, `filtered_accelX/Y/Z`, `filtered_gyroX/Y/Z`, `filtered_pitch`, `filtered_roll`, `filterInitialized`, `dt` |
| `sensors/calibration.cpp` | `calibrationState`, `prefs`, `gyroBiasX/Y/Z`, `axBias`, `axScale`, `ayBias`, `ayScale`, `azBias`, `azScale`, `baro_altitude_scale`, `accel_z_bias_cal_mps2`, `calibData`, `lastPrintTime`, `calibrationSaveTime`, `collectingSamples`, `accelXSum/YSum/ZSum`, `gyroXSum/YSum/ZSum`, `sampleCount` |
| `control/pid_controller.cpp` | `pidError_Pitch/Roll`, `pidIntegral_Pitch/Roll/Yaw`, `pidOutput_Pitch/Roll/Yaw`, `KP/KI/KD_Pitch`, `KP/KI/KD_Roll`, `KP/KI/KD_Yaw`, `yaw_rate_target`, `LOW_THROTTLE_THRESHOLD`, `vel_x`, `vel_y`, `speed_x_setpoint`, `speed_y_setpoint`, `speedKp/Ki/Kd`, `speedIntegral_x/y`, `speedDeadband`, `maxAngleFromSpeed`, `accel_x_filtered`, `accel_y_filtered`, `accelAlpha`, `velDecay` |
| `control/cascade_pid_controller.cpp` | `pitch_rate_target`, `roll_rate_target`, all `cascade_*` gains and loop state (`cascade_pitch_output`, `cascade_roll_output`, `cascade_rate_setpoint_pitch/roll`, ...) |
| `control/motor_control.cpp` | `motorsArmed`, `motorsActive`, `motorScale_Left`, `motorScale_Right`, `throttle`, `throttle_increment`, `throttle_input_normalized`, `pidOutput_Left`, `pidOutput_Right`, `safeToArm`, `safeAngleCounter`, `testMotorActive` |
| `system/control_task.cpp` | `dataLock`, `loopTimeMs`, `filterExecutionTime`, `freeHeapMemory`, `minFreeHeap`, `avgFilterTime` |
| `utils/timing.cpp` | `loopTimeUs`, `loopTimeMinUs`, `loopTimeMaxUs`, `loopOverrunCount` |
| `system/imu.cpp` | `mpu`, `mpuInitialized` |
| `system/battery.cpp` | `battery_voltage`, `battery_voltage_filtered`, `battery_samples`, `battery_sample_index`, `batteryFilterPrimed`, `lastValidBatteryRawVoltage`, `batteryState` |
| `config/pins_live.cpp` | `g_pin_ENA/IN1/IN2/ENB/IN3/IN4`, `g_pin_SDA/SCL`, `g_pin_BAT`, `g_pin_LED`, `g_pin_SPI_SCK/MOSI/MISO/CS` |
| `comms/comms_mode.cpp` | `g_comms_espnow`, `g_peer_mac`, `g_comms_ap` |
| `comms/wifi_creds.cpp` | `g_wifi_ssid`, `g_wifi_pass`, `g_ap_ssid`, `g_ap_pass` |
| `comms/wifi_ota.cpp` | `useAPMode`, `wifiLastConnectionAttempt` |
| `comms/websocket_handler.cpp` | `webServer`, `webSocket`, `webSocketConnected`, `wsDebugMonitoring` |
| `comms/esp_now_handler.cpp` | `espnow_connected`, `throttle_gate_ready`, `last_throttle` |
| `comms/serial_commands.cpp` | `cliTee`, `statusMonitoring`, `debugImuMonitoring`, `debugLedMonitoring`, `accel_z_world_mps2` |
| `comms/serial_pid_commands.cpp` | `lastPIDUpdateTime` |
| filter TUs | `kalman_filter.cpp`: `P[6][6]`, `lastImpactTime`; `mahony_filter.cpp`: `lastImpactTime_mahony`; `madgwick_filter.cpp`: `lastImpactTime_madgwick`; `complementary_quaternion_filter.cpp`: `lastImpactTime_compq`; `ekf_filter.cpp`: `lastImpactTime_ekf` |

Link-time trap found by the audit: `KP_Rate_X`, `KI_Rate_X`, `KD_Rate_X`,
`KP_Rate_Y`, `KI_Rate_Y`, `KD_Rate_Y` are declared `extern` in
`pid_controller.h` and used in `updateCascadedControl()`, but are never defined
anywhere. The current Arduino build only links because `updateCascadedControl()`
is never called and `-ffunction-sections` + `--gc-sections` drops it. A native
build without gc-sections (or any test that calls that function) fails to link -
the port must either define those six symbols or exclude `updateCascadedControl`.

---

## Verification of this plan

- All 74 files under `firmware/balancing_robot/src/` appear in section 1
  (checked by script against `find src -type f`).
- Directory grouping matches `firmware/ARCHITECTURE.md`; its stale file names and
  the undocumented `src/web/` are noted at the top.
- Section 4's "none" claim was checked against the .ino: zero top-level
  declarations. The dangling-symbol list was produced by comparing every
  `extern` in headers against definitions in the .cpp files.
