#include "nn_gain.h"

#include <Arduino.h>
#include <Preferences.h>
#include <math.h>

#include "pid_controller.h"
#include "nn_gain_weights.h"

namespace {

// Compile-time defaults live in config/settings.h (NN_DEFAULT_ENABLED /
// NN_DEFAULT_SCALE). nnGainInit() replaces them with the NVS-saved values
// when present ("nn on yes" / "nn off" / "nn scale <v>" call nnGainSave()).
bool s_enabled = (NN_DEFAULT_ENABLED != 0);

// Firmware PWM per bridge gain unit (bridge BAL_GAIN_SCALE 0.6 folded in).
// Anchor: scale = KP* / 0.795 where KP* is the highest stable KP on the real
// robot (raw net kp at upright ~= 0.795). Default -> KP* ~= 1000.
float s_scale = NN_DEFAULT_SCALE;

// Same clamp as ui_bridge.py NN_GAIN_LIMITS (bridge units, before scale).
const float NN_KP_LO = 0.2f, NN_KP_HI = 1.0f;
const float NN_KI_LO = 0.0f, NN_KI_HI = 0.008f;
const float NN_KD_LO = 0.0f, NN_KD_HI = 0.12f;

float s_kp = 0.0f, s_ki = 0.0f, s_kd = 0.0f;
float s_rate_f = 0.0f;

inline float relu(float v) { return v > 0.0f ? v : 0.0f; }

inline float clampf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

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

void nnGainLoad() {
  Preferences prefs;
  if (!prefs.begin("nn", true)) {  // read-only
    s_enabled = (NN_DEFAULT_ENABLED != 0);
    s_scale = NN_DEFAULT_SCALE;
    return;
  }
  s_enabled = prefs.getBool("on", NN_DEFAULT_ENABLED != 0);
  const float sc = prefs.getFloat("scale", NN_DEFAULT_SCALE);
  s_scale = (sc > 0.0f && sc <= 10000.0f) ? sc : NN_DEFAULT_SCALE;
  prefs.end();
}

void nnGainSave() {
  Preferences prefs;
  if (!prefs.begin("nn", false)) return;
  prefs.putBool("on", s_enabled);
  prefs.putFloat("scale", s_scale);
  prefs.end();
  delay(100);  // allow NVS to flush on ESP32-C3 (same as prefs.cpp)
}

void nnGainReset() {
  Preferences prefs;
  if (!prefs.begin("nn", false)) return;
  prefs.remove("on");
  prefs.remove("scale");
  prefs.end();
  s_enabled = (NN_DEFAULT_ENABLED != 0);
  s_scale = NN_DEFAULT_SCALE;
  s_rate_f = 0.0f;
}

void nnGainInit() {
  nnGainLoad();
  s_rate_f = 0.0f;
}

void nnGainSetEnabled(bool on) {
  if (on && !s_enabled) s_rate_f = 0.0f;  // restart the rate filter on enable
  s_enabled = on;
}

bool nnGainEnabled() { return s_enabled; }

bool nnGainSetScale(float scale) {
  if (!(scale > 0.0f) || scale > 10000.0f) return false;
  s_scale = scale;
  return true;
}

float nnGainScale() { return s_scale; }

float nnGainFilterRate(float gyro_rate_dps, float dt_s) {
  float a = 1.0f - expf(-dt_s / NN_RATE_TAU_S);
  if (!(a > 0.0f)) a = 0.0f;
  if (a > 1.0f) a = 1.0f;
  s_rate_f += a * (gyro_rate_dps - s_rate_f);
  return s_rate_f;
}

float nnGainRate() { return s_rate_f; }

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

  // Bridge NN_GAIN_LIMITS first, then the single scale knob (PWM per unit).
  s_kp = clampf(out[0], NN_KP_LO, NN_KP_HI) * s_scale;
  s_ki = clampf(out[1], NN_KI_LO, NN_KI_HI) * s_scale;
  s_kd = clampf(out[2], NN_KD_LO, NN_KD_HI) * s_scale;

  KP_Pitch = s_kp;
  KI_Pitch = s_ki;
  KD_Pitch = s_kd;
}

void nnGainGet(float *kp, float *ki, float *kd) {
  if (kp) *kp = s_kp;
  if (ki) *ki = s_ki;
  if (kd) *kd = s_kd;
}

float nnGainOutputLimit() { return s_scale * (NN_BRIDGE_V_LIMIT / NN_BRIDGE_GAIN_SCALE); }
