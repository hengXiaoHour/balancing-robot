#ifndef NN_GAIN_H
#define NN_GAIN_H

#include <stddef.h>  // size_t (nnGainAutoStatus)

// ===== On-device neural gain scheduling =====
// A tiny distilled MLP (2-16-16-3, weights in nn_gain_weights.h) maps
// [pitch, pitch rate] to (kp, ki, kd) for the pitch balance loop. It is the
// deployable output of the PPM RL pipeline (ppm-rl-pid/): PPO teacher ->
// supervised distillation -> this C forward pass.
//
// The weights are models/distill_gainnet_bridge_v3.pt (exported with
//   python export_nn.py --model models/distill_gainnet_bridge_v3.pt
// from ppm-rl-pid/). The net was trained on the Gazebo bridge control law
// (ppm-rl-pid/gazebo/ui_bridge.py) and outputs gains in the BRIDGE's units
// (kp m/s per deg, ki m/s per deg*s, kd m/s per deg/s). The C code reproduces
// the bridge's two post-processing steps:
//   1. clamp the raw outputs to NN_GAIN_LIMITS (0.2..1.0, 0..0.008, 0..0.12)
//   2. multiply by ONE scale factor nnGainScale() -> firmware PWM units
//      (the bridge's BAL_GAIN_SCALE 0.6 is folded into this scale):
//          KP_Pitch = scale * kp_raw    KI_Pitch = scale * ki_raw
//          KD_Pitch = scale * kd_raw
//
// Scale calibration - one number, no bench needed:
//   Ramp KP on the real robot until it oscillates and back off -> KP*.
//   At upright the net's raw kp is ~0.795, so scale = KP* / 0.795.
//   (KP* 1000 -> 1258, KP* 1500 -> 1887, KP* 2000 -> 2516.)
//   Default is the conservative low end (KP* ~= 1000).
//
// Persistence: "nn on yes" / "nn off" / "nn scale <v>" are saved in NVS
// (namespace "nn", keys "on" and "scale") and restored by nnGainInit() at
// boot. Until something is saved the compile-time defaults in settings.h
// apply: NN_DEFAULT_ENABLED (1 = net on after boot) and NN_DEFAULT_SCALE.
// "nn reset" clears the saved keys and returns to those defaults.
//
// The bridge low-passes the pitch rate (RATE_LP 0.15 at 50 Hz, tau ~133 ms)
// and uses that filtered rate for BOTH the net input and the kd term. The
// firmware mirrors that: call nnGainFilterRate() every control tick with the
// gyro pitch rate (same sign convention as the PID D term); the PID then uses
// nnGainRate() for the D term while the net is enabled.
//
// Bridge safety clamps mirrored in firmware NN mode:
//   - integral clamp +-50 deg*s (bridge self.integral clamp)
//   - wheel command clamp +-0.8 m/s (bridge V_LIMIT) -> nnGainOutputLimit()
//
// Safety: disabled by default, enable with "nn on yes"; "nn off" restores
// manual control (the last NN gains stay until you set them again).
//
// Reminder: the net has NO notion of the balance point. Trim the robot so the
// balance point reads 0 deg before enabling.

#define NN_BRIDGE_GAIN_SCALE 0.6f       // BAL_GAIN_SCALE in ui_bridge.py
#define NN_BRIDGE_V_LIMIT 0.8f          // V_LIMIT in ui_bridge.py, m/s
#define NN_INTEGRAL_LIMIT 50.0f         // bridge self.integral clamp, deg*s
#define NN_RATE_TAU_S (0.020f / 0.15f)  // RATE_LP 0.15 at 50 Hz -> tau 133 ms

void nnGainInit();   // boot: load saved on/scale from NVS, else settings.h defaults

void nnGainSetEnabled(bool on);
bool nnGainEnabled();

bool nnGainSetScale(float scale);  // rejects <= 0 or absurd values
float nnGainScale();

// Persist / restore the NN state in NVS (namespace "nn": "on", "scale").
void nnGainSave();
void nnGainLoad();  // called by nnGainInit()
void nnGainReset(); // erase saved keys (next boot = settings.h defaults)

// Low-pass the gyro pitch rate exactly like the bridge's RATE_LP. Call every
// control tick with the tick dt in seconds. Returns the filtered rate.
float nnGainFilterRate(float gyro_rate_dps, float dt_s);
float nnGainRate();  // last filtered rate (deg/s), 0 right after enabling

// Recompute the gains from the current state (call at 50 Hz).
void nnGainUpdate(float pitch_deg, float rate_dps);

// Last gains produced by the network, in firmware PWM units (after scale).
void nnGainGet(float *kp, float *ki, float *kd);

// Wheel-command clamp in firmware units (bridge V_LIMIT 0.8 m/s).
float nnGainOutputLimit();

// ===== On-robot auto calibration =====
// "nn autotune": upward scale sweep (ultimate-gain style). Needs a scale that
//   already stands. Waits for armed + |pitch| < 3 deg for 1 s, records a 2 s
//   baseline (pitch std, pitch-rate RMS), then raises the scale 10% every
//   1.5 s. Edge = pitch std or rate RMS > 2.5x baseline (with floors 0.2 deg /
//   2 deg/s) or |pitch| > 12 deg -> restore the last good scale, save it.
//   A fall or disarm restores the starting scale and saves nothing.
//   Cap = 2x the starting scale. Needs the speed loop on to stand still.
// "nn autotrim": learns trim_pitch. Needs NN on + the robot armed and upright
//   (|pitch| < 5 deg for 2 s). Integrates the slow xdot estimate (passed in
//   from speedLoopSlow()): trim += LEAN_KV * xdotSlow * dt / 2 s, clamped
//   +-5 deg from the start value. Saves when |xdotSlow| < 0.03 m/s for 3 s;
//   restores the start trim on |pitch| > 8 deg or disarm; 60 s wait timeout.
// Both run at 50 Hz from nnGainAutoStep(); NVS writes and result lines are
// deferred to nnGainAutoService() in loop() so the 1 kHz loop never blocks.
enum NnAutoMode { NN_AUTO_OFF = 0, NN_AUTO_TUNE = 1, NN_AUTO_TRIM = 2 };

bool nnGainAutoTuneStart();  // false when NN is off
bool nnGainAutoTrimStart();  // false when NN is off
void nnGainAutoStop();       // cancel, restore the start value
NnAutoMode nnGainAutoActive();
void nnGainAutoStep(float pitch_deg, float rate_dps, float xdot_slow, bool armed,
                    float dt_s);
void nnGainAutoService();                    // main loop: deferred NVS + prints
void nnGainAutoStatus(char *buf, size_t n);  // one-line status for the CLI

#endif
