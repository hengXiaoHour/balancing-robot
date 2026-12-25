#ifndef NN_GAIN_H
#define NN_GAIN_H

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

#endif
