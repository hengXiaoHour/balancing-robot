#include "nn_gain.h"

#include <Arduino.h>
#include <math.h>

#include "pid_controller.h"
#include "nn_gain_weights.h"

namespace {

bool s_enabled = false;
float s_scale = 71.5f;  // sim-unit -> firmware-unit estimate (see nn_gain.h)
float s_kp = 0.0f, s_ki = 0.0f, s_kd = 0.0f;

inline float relu(float v) { return v > 0.0f ? v : 0.0f; }

// 2 -> 16 -> 16 -> 3 forward pass (inputs already normalized).
void forward(const float in[NN_INPUTS], float out[3]) {
  float h1[NN_HIDDEN];
  for (int i = 0; i < NN_HIDDEN; i++) {
    float sum = NN_B1[i];
    for (int j = 0; j < NN_INPUTS; j++) sum += NN_W1[i][j] * in[j];
    h1[i] = relu(sum);
  }
  float h2[NN_HIDDEN];
  for (int i = 0; i < NN_HIDDEN; i++) {
    float sum = NN_B2[i];
    for (int j = 0; j < NN_HIDDEN; j++) sum += NN_W2[i][j] * h1[j];
    h2[i] = relu(sum);
  }
  for (int i = 0; i < 3; i++) {
    float sum = NN_B3[i];
    for (int j = 0; j < NN_HIDDEN; j++) sum += NN_W3[i][j] * h2[j];
    out[i] = sum;
  }
}

}  // namespace

void nnGainInit() {}

void nnGainSetEnabled(bool on) { s_enabled = on; }

bool nnGainEnabled() { return s_enabled; }

bool nnGainSetScale(float scale) {
  if (!(scale > 0.0f) || scale > 10000.0f) return false;
  s_scale = scale;
  return true;
}

float nnGainScale() { return s_scale; }

void nnGainUpdate(float pitch_deg, float rate_dps) {
  if (!s_enabled) return;

  const float deg2rad = PI / 180.0f;
  float in[NN_INPUTS];
  in[0] = pitch_deg * deg2rad;
  in[1] = rate_dps * deg2rad;
  for (int j = 0; j < NN_INPUTS; j++) in[j] = (in[j] - NN_X_MU[j]) / NN_X_SD[j];

  float out[3];
  forward(in, out);
  for (int j = 0; j < 3; j++) out[j] = out[j] * NN_Y_SD[j] + NN_Y_MU[j];

  // Clamp to sane firmware ranges (never negative, never above PID_MAX).
  s_kp = constrain(out[0] * s_scale, 0.0f, 4095.0f);
  s_ki = constrain(out[1] * s_scale, 0.0f, 500.0f);
  s_kd = constrain(out[2] * s_scale, 0.0f, 500.0f);

  KP_Pitch = s_kp;
  KI_Pitch = s_ki;
  KD_Pitch = s_kd;
}

void nnGainGet(float *kp, float *ki, float *kd) {
  if (kp) *kp = s_kp;
  if (ki) *ki = s_ki;
  if (kd) *kd = s_kd;
}
