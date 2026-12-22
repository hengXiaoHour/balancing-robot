#ifndef NN_GAIN_H
#define NN_GAIN_H

// ===== On-device neural gain scheduling =====
// A tiny distilled MLP (2-16-16-3, weights in nn_gain_weights.h) maps
// [pitch, pitch rate] to (kp, ki, kd). It is the deployable output of the
// PPM RL pipeline (ppm-rl-pid/): PPO teacher -> supervised distillation ->
// this C forward pass.
//
// The network outputs gains in SIMULATOR units; nn scale converts them to
// firmware units. First-order estimate: 4095 * pi/180 ~= 71.5 (a full-duty
// motor at 1 rad of error). The exact factor should come from system
// identification on the real robot.
//
// Safety: disabled by default, enable with "nn on yes"; "nn off" restores
// manual control (the last NN gains stay until you set them again).

void nnGainInit();

void nnGainSetEnabled(bool on);
bool nnGainEnabled();

bool nnGainSetScale(float scale);  // rejects <= 0 or absurd values
float nnGainScale();

// Recompute the gains from the current state (call at ~50 Hz).
void nnGainUpdate(float pitch_deg, float rate_dps);

// Last gains produced by the network (before scaling? no - after scaling).
void nnGainGet(float *kp, float *ki, float *kd);

#endif
