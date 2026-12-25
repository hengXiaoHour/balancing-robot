#ifndef SPEED_LOOP_H
#define SPEED_LOOP_H

// ===== IMU-only velocity estimate + tuned bridge speed loop =====
// The robot has no wheel encoders, so xdot comes from the accelerometer:
// the forward specific force minus the gravity component predicted by the
// pitch angle, then a leaky integrator. Two estimates share the same input:
//   xdot      leak tau SPEED_LEAK_TAU_S (3 s)  -> drives the speed loop
//   xdotSlow  leak tau SPEED_SLOW_TAU_S (20 s) -> drives "nn autotrim"
// The leak removes accelerometer bias drift; anything faster than tau is
// still tracked, which is what the speed loop damps (pushes, rolls).
//
// The speed loop is the tuned bridge law (ppm-rl-pid/gazebo/ui_bridge.py)
// ported to the firmware's pitch/wheel sign convention:
//   lean_sp = clamp(LEAN_KV * (v_des - xdot), +-MAX_LEAN)   [deg, pitch sp]
//   direct  = (scale / GAIN_SCALE) * KV_SPEED * (v_des - xdot)  [PWM, wheels]
// with v_des = 0 (hold the spot; the stick driving path is unchanged).
// Both terms are active only while NN mode AND the speed loop are on, so the
// manual PID path is untouched.
//
// "speed on" / "speed off" / "speed sign <+-1>" persist in NVS (namespace
// "speed", keys "on" and "sign"); compile-time defaults are in settings.h.
// sign = +1 means the calibrated accel X axis points forward; if the push
// test shows xdot with the wrong sign, flip it with "speed sign -1".

#include <Arduino.h>

// Constants mirrored from ui_bridge.py.
#define SPEED_LEAN_KV 4.0f        // LEAN_KV: deg of lean per m/s of speed error
#define SPEED_MAX_LEAN 5.0f       // MAX_LEAN: deg, lean setpoint clamp
#define SPEED_KV 0.3f             // KV_SPEED: direct speed term, m/s per m/s
#define SPEED_GRAVITY 9.80665f    // m/s^2
#define SPEED_LEAK_TAU_S 3.0f     // fast xdot leak time constant
#define SPEED_SLOW_TAU_S 20.0f    // slow xdot leak time constant (autotrim)
#define SPEED_XDOT_LIMIT 1.5f     // m/s clamp on both estimates

void speedLoopInit();                  // boot: load enabled/sign from NVS
void speedLoopSetEnabled(bool on);
bool speedLoopEnabled();
bool speedLoopSetSign(float sign);     // only +1 or -1
float speedLoopSign();
void speedLoopSave();
void speedLoopReset();                 // erase NVS keys -> settings.h defaults

// 1 kHz: pitch_deg = UNTRIMMED pitch (Madgwick, true angle vs gravity),
// ax_g = calibrated accel X in g units:
//   (filtered_accelX - axBias) * axScale / ACCEL_SENSITIVITY
// (the exact expression the Madgwick filter uses).
void speedLoopUpdate(float pitch_deg, float ax_g, float dt_s);
void speedLoopResetState();            // zero both estimates (disarm)

float speedLoopXdot();      // m/s (fast estimate)
float speedLoopSlow();      // m/s (slow estimate, autotrim)

// Terms for the NN-mode balance loop (0 when the speed loop is off):
float speedLoopLeanDeg();     // added to the pitch setpoint (deg)
float speedLoopDirectPwm();   // added to the pitch PID output (PWM)

#endif
