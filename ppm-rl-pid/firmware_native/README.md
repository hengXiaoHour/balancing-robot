# firmware_native - native host build of the real firmware control core

Compiles the **unmodified** firmware source
`../../firmware/balancing_robot/src/control/pid_controller.cpp` with `g++` on
Linux, against minimal Arduino shims. Nothing under `firmware/` is ever
modified.

```sh
make test     # build + run test_core (PID), test_nn (NN + autotune/autotrim),
              # test_speed (IMU xdot + bridge speed law)
make clean
```

`test_speed.cpp` compiles the unmodified `src/control/speed_loop.cpp` and
checks: gravity compensation (accel X = -sin(pitch) integrates to 0 at rest
for +-10 deg), the leaky-integrator time constants (3 s fast / 20 s slow),
the sign flip, the bridge lean/direct terms (`4.0*(0-xdot)` deg clamped +-5,
`(scale/0.6)*0.3*(0-xdot)` PWM) against `ui_bridge.py`, the 1.5 m/s clamp,
the pid_controller hooks (`pitchSetpoint + lean` and `+= direct`, only when
NN + speed are on), and NVS persistence of `speed`/`on`/`sign`.

`test_nn.cpp` also covers `nn autotune` (mocked wobble-vs-scale plant:
accepts +10% steps until the 2.5x metric trip, saves the last good scale;
abort on a fall restores the start scale without saving) and `nn autotrim`
(mocked steady roll -> trim converges and is saved to `mpu6050`/`trim_pitch`,
tip abort restores the start trim). Deferred NVS writes are flushed with
`nnGainAutoService()`.

`test_nn.cpp` compiles the unmodified `src/control/nn_gain.cpp` +
`nn_gain_weights.h` (v3 bridge net) and checks: C forward pass vs the
`ui_bridge.GainPolicy` goldens after the single firmware scale (raw gains are
clamped to the bridge's NN_GAIN_LIMITS first), the 50 Hz pitch-rate low-pass
(tau 133 ms, RATE_LP 0.15), the NN-mode integral clamp +-50 deg*s and output
clamp `scale*0.8/0.6`, and that `nn off` leaves manual gains untouched.

## Layout

- `shims/` - header-only Arduino stand-ins (each symbol `inline`):
  - `Arduino.h` - `millis()`, `micros()` (deterministic virtual clock, only
    advanced by `delay()`/`delayMicroseconds()`), `delay()`, `constrain()`,
    `abs()` (float/double overloads), `PI`/`HALF_PI`/`TWO_PI`/`DEG_TO_RAD`/
    `RAD_TO_DEG`, `sq()`, `radians()`, `degrees()`, `HIGH`/`LOW`/`INPUT`/
    `OUTPUT`/`INPUT_PULLUP`, `byte`/`boolean` typedefs, GPIO/ADC no-op stubs,
    `Serial` stub (`HardwareSerial`, output to stdout, no input).
  - `SPI.h` - `SPISettings`, `SPIClass` + `SPI` object, `MSBFIRST`/`LSBFIRST`,
    `SPI_MODE0..3` (needed by the firmware sensor driver headers that
    `settings.h` pulls in via `imu_select.h`).
  - `Preferences.h` - in-memory ESP32 NVS `Preferences` stub (`begin`, `end`,
    `get/put` for Float/Int/UInt/Bool/String/Bytes, `isKey`, `remove`,
    `clear`). `getString` returns `std::string` (no Arduino `String` shim).
- `test_core.cpp` - includes the real `pid_controller.h`, supplies the shared
  globals the firmware defines elsewhere (`state.cpp`, `calibration.cpp`,
  `motor_control.cpp`), then checks:
  1. zero pitch error -> exactly zero output,
  2. a +5 deg pitch tilt for 1000 steps at `dt = 1 ms` -> output finite every
     step, positive sign, magnitude non-decreasing, integral grows it beyond
     the P term (printed every 100 steps),
  3. 10 deg tilt gives a larger output than 5 deg,
  4. -5 deg tilt gives a negative output.

## Include path

`-Ishims -I<firmware>/src/control -I<firmware>/src/config -I<firmware>/src/sensors`
so the real headers (`pid_controller.h`, `settings.h`, `axis_map.h`,
`board_pins.h`, `imu_select.h`, sensor driver headers) resolve exactly as in
the firmware tree.
