#include "speed_loop.h"

#include <Preferences.h>
#include <math.h>

#include "nn_gain.h"
#include "../config/settings.h"

namespace {

bool s_enabled = (SPEED_DEFAULT_ENABLED != 0);
float s_sign = (SPEED_DEFAULT_SIGN >= 0.0f) ? 1.0f : -1.0f;
float s_xdot = 0.0f;
float s_xdot_slow = 0.0f;

inline float clampf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

}  // namespace

void speedLoopInit() {
  Preferences prefs;
  if (prefs.begin("speed", true)) {
    s_enabled = prefs.getBool("on", SPEED_DEFAULT_ENABLED != 0);
    const float sg = prefs.getFloat("sign", SPEED_DEFAULT_SIGN);
    s_sign = (sg >= 0.0f) ? 1.0f : -1.0f;
    prefs.end();
  }
  speedLoopResetState();
}

void speedLoopSave() {
  Preferences prefs;
  if (!prefs.begin("speed", false)) return;
  prefs.putBool("on", s_enabled);
  prefs.putFloat("sign", s_sign);
  prefs.end();
  delay(100);  // same NVS flush allowance as prefs.cpp
}

void speedLoopReset() {
  Preferences prefs;
  if (!prefs.begin("speed", false)) return;
  prefs.remove("on");
  prefs.remove("sign");
  prefs.end();
  s_enabled = (SPEED_DEFAULT_ENABLED != 0);
  s_sign = (SPEED_DEFAULT_SIGN >= 0.0f) ? 1.0f : -1.0f;
  speedLoopResetState();
}

void speedLoopSetEnabled(bool on) {
  if (on == s_enabled) return;
  s_enabled = on;
  speedLoopResetState();
}

bool speedLoopEnabled() { return s_enabled; }

bool speedLoopSetSign(float sign) {
  if (!(sign == 1.0f || sign == -1.0f)) return false;
  if (sign != s_sign) {
    s_sign = sign;
    speedLoopResetState();  // estimates are in the old frame
  }
  return true;
}

float speedLoopSign() { return s_sign; }

void speedLoopResetState() {
  s_xdot = 0.0f;
  s_xdot_slow = 0.0f;
}

float speedLoopXdot() { return s_xdot; }
float speedLoopSlow() { return s_xdot_slow; }

void speedLoopUpdate(float pitch_deg, float ax_g, float dt_s) {
  if (!(dt_s > 0.0f)) return;

  // Madgwick rest condition on the calibrated accel X axis:
  //   ax_g = -sin(pitch)  ->  ax_g + sin(pitch) = 0 at rest.
  // Any remainder is linear acceleration along that axis (g units -> m/s^2).
  const float pitch_rad = pitch_deg * (PI / 180.0f);
  const float a_fwd = SPEED_GRAVITY * (ax_g + sinf(pitch_rad)) * s_sign;

  // Two leaky integrators: fast (speed loop) and slow (autotrim).
  const float kf = 1.0f - expf(-dt_s / SPEED_LEAK_TAU_S);
  s_xdot += a_fwd * dt_s;
  s_xdot -= s_xdot * kf;
  s_xdot = clampf(s_xdot, -SPEED_XDOT_LIMIT, SPEED_XDOT_LIMIT);

  const float ks = 1.0f - expf(-dt_s / SPEED_SLOW_TAU_S);
  s_xdot_slow += a_fwd * dt_s;
  s_xdot_slow -= s_xdot_slow * ks;
  s_xdot_slow = clampf(s_xdot_slow, -SPEED_XDOT_LIMIT, SPEED_XDOT_LIMIT);
}

// Bridge law, v_des = 0: xdot > 0 (rolling forward) -> setpoint leans back.
float speedLoopLeanDeg() {
  if (!s_enabled) return 0.0f;
  return clampf(SPEED_LEAN_KV * (0.0f - s_xdot), -SPEED_MAX_LEAN, SPEED_MAX_LEAN);
}

// Bridge linear units (m/s) -> firmware PWM: firmware gain = scale * raw,
// bridge gain = GAIN_SCALE * raw, so PWM = (scale / GAIN_SCALE) * linear.
float speedLoopDirectPwm() {
  if (!s_enabled) return 0.0f;
  return (nnGainScale() / NN_BRIDGE_GAIN_SCALE) * SPEED_KV * (0.0f - s_xdot);
}
