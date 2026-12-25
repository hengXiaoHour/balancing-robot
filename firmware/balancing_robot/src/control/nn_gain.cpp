#include "nn_gain.h"

#include <Arduino.h>
#include <Preferences.h>
#include <math.h>
#include <stdio.h>

#include "pid_controller.h"
#include "speed_loop.h"  // SPEED_LEAN_KV (autotrim law), SPEED_DEFAULT_* comment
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

// ===========================================================================
// On-robot auto calibration: "nn autotune" (scale) and "nn autotrim" (trim)
// ===========================================================================
extern float trim_pitch;  // src/system/state.cpp

namespace {

// --- autotune tuning
const float TUNE_UPRIGHT_DEG = 3.0f;
const float TUNE_UPRIGHT_S = 1.0f;
const float TUNE_BASELINE_S = 2.0f;
const float TUNE_WINDOW_S = 1.5f;
const float TUNE_STEP_GAIN = 1.10f;
const float TUNE_CAP_MULT = 2.0f;
const int TUNE_MAX_STEPS = 8;
const float TUNE_MAX_PITCH_DEG = 12.0f;
const float TUNE_TRIP_MULT = 2.5f;
const float TUNE_BASE_STD_FLOOR = 0.2f;   // deg
const float TUNE_BASE_RMS_FLOOR = 2.0f;   // deg/s
// --- autotrim tuning
const float TRIM_UPRIGHT_DEG = 5.0f;
const float TRIM_UPRIGHT_S = 2.0f;
const float TRIM_RANGE_DEG = 5.0f;
const float TRIM_ABORT_DEG = 8.0f;
const float TRIM_TAU_S = 2.0f;         // slow integration of the trim change
const float TRIM_STILL_MPS = 0.03f;
const float TRIM_STILL_S = 3.0f;
const float TRIM_WAIT_TIMEOUT_S = 60.0f;

NnAutoMode s_auto = NN_AUTO_OFF;

// autotune state
float s_tune_s0 = 0.0f, s_tune_last_good = 0.0f, s_tune_cand = 0.0f;
float s_tune_base_std = 0.0f, s_tune_base_rms = 0.0f;
int s_tune_phase = 0;  // 0 wait upright, 1 baseline, 2 probe
int s_tune_step = 0;
float s_tune_t = 0.0f;
float s_tune_sum = 0.0f, s_tune_sum2 = 0.0f, s_tune_sumr2 = 0.0f;
int s_tune_n = 0;

// autotrim state
float s_trim0 = 0.0f, s_trim = 0.0f;
int s_trim_phase = 0;  // 0 wait upright+armed, 1 learning
float s_trim_wait = 0.0f, s_trim_upright = 0.0f, s_trim_still = 0.0f;

// deferred work flushed by nnGainAutoService() (main loop, never the 1 kHz task)
bool s_pending_save_nn = false;
bool s_pending_save_trim = false;
float s_pending_trim_val = 0.0f;
bool s_event_pending = false;
char s_event[112];

void pushEvent(const char *msg) {
  snprintf(s_event, sizeof s_event, "%s", msg ? msg : "");
  s_event_pending = true;
}

void tuneAccumReset() {
  s_tune_sum = s_tune_sum2 = s_tune_sumr2 = 0.0f;
  s_tune_n = 0;
}

void tuneAccum(float pitch_deg, float rate_dps) {
  s_tune_sum += pitch_deg;
  s_tune_sum2 += pitch_deg * pitch_deg;
  s_tune_sumr2 += rate_dps * rate_dps;
  s_tune_n++;
}

void tuneMetrics(float *std_out, float *rms_out) {
  if (s_tune_n < 2) {
    *std_out = 0.0f;
    *rms_out = 0.0f;
    return;
  }
  const float n = (float)s_tune_n;
  const float mean = s_tune_sum / n;
  float var = s_tune_sum2 / n - mean * mean;
  if (var < 0.0f) var = 0.0f;
  *std_out = sqrtf(var);
  *rms_out = sqrtf(s_tune_sumr2 / n);
}

// Restore the start value of whichever auto mode is running and go idle.
void autoStopRestore() {
  if (s_auto == NN_AUTO_TUNE) {
    nnGainSetScale(s_tune_s0);
  } else if (s_auto == NN_AUTO_TRIM) {
    trim_pitch = s_trim0;
  }
  s_auto = NN_AUTO_OFF;
}

void saveTrimPitch(float v) {
  Preferences p;
  if (!p.begin("mpu6050", false)) return;
  p.putFloat("trim_pitch", v);
  p.end();
  delay(100);  // NVS flush allowance (main-loop context only)
}

}  // namespace

bool nnGainAutoTuneStart() {
  if (!s_enabled) return false;
  if (s_auto == NN_AUTO_TRIM) trim_pitch = s_trim0;  // cancel autotrim
  s_auto = NN_AUTO_TUNE;
  s_tune_s0 = s_scale;
  s_tune_last_good = s_scale;
  s_tune_cand = s_scale;
  s_tune_phase = 0;
  s_tune_step = 0;
  s_tune_t = 0.0f;
  s_tune_base_std = 0.0f;
  s_tune_base_rms = 0.0f;
  tuneAccumReset();
  return true;
}

bool nnGainAutoTrimStart() {
  if (!s_enabled) return false;
  if (s_auto == NN_AUTO_TUNE) nnGainSetScale(s_tune_s0);  // cancel autotune
  s_auto = NN_AUTO_TRIM;
  s_trim0 = trim_pitch;
  s_trim = trim_pitch;
  s_trim_phase = 0;
  s_trim_wait = 0.0f;
  s_trim_upright = 0.0f;
  s_trim_still = 0.0f;
  return true;
}

void nnGainAutoStop() {
  if (s_auto == NN_AUTO_OFF) return;
  autoStopRestore();
  pushEvent("[AUTO] cancelled - start value restored");
}

NnAutoMode nnGainAutoActive() { return s_auto; }

void nnGainAutoStep(float pitch_deg, float rate_dps, float xdot_slow, bool armed,
                    float dt_s) {
  if (s_auto == NN_AUTO_OFF || !(dt_s > 0.0f)) return;
  if (!s_enabled) {
    autoStopRestore();
    pushEvent("[AUTO] cancelled - NN turned off");
    return;
  }
  char msg[112];

  // ------------------------------------------------------------------ tune
  if (s_auto == NN_AUTO_TUNE) {
    if (fabsf(pitch_deg) > TUNE_MAX_PITCH_DEG) {
      const float s0 = s_tune_s0;
      autoStopRestore();
      snprintf(msg, sizeof msg,
                    "[AUTOTUNE] abort: pitch %+.1f deg > %.0f - scale restored %.0f",
                    pitch_deg, (double)TUNE_MAX_PITCH_DEG, (double)s0);
      pushEvent(msg);
      return;
    }
    if (!armed) {
      if (s_tune_phase != 0) {
        const float s0 = s_tune_s0;
        autoStopRestore();
        snprintf(msg, sizeof msg,
                      "[AUTOTUNE] abort: disarmed - scale restored %.0f", (double)s0);
        pushEvent(msg);
      } else {
        s_tune_t = 0.0f;  // issued before arm: just wait
      }
      return;
    }
    if (s_tune_phase == 0) {
      if (fabsf(pitch_deg) < TUNE_UPRIGHT_DEG) s_tune_t += dt_s;
      else s_tune_t = 0.0f;
      if (s_tune_t >= TUNE_UPRIGHT_S) {
        s_tune_phase = 1;
        s_tune_t = 0.0f;
        tuneAccumReset();
      }
      return;
    }
    if (s_tune_phase == 1) {
      tuneAccum(pitch_deg, rate_dps);
      s_tune_t += dt_s;
      if (s_tune_t >= TUNE_BASELINE_S) {
        float std = 0.0f, rms = 0.0f;
        tuneMetrics(&std, &rms);
        s_tune_base_std = std > TUNE_BASE_STD_FLOOR ? std : TUNE_BASE_STD_FLOOR;
        s_tune_base_rms = rms > TUNE_BASE_RMS_FLOOR ? rms : TUNE_BASE_RMS_FLOOR;
        s_tune_step = 1;  // first probe = +10 %
        s_tune_cand = s_tune_s0 * TUNE_STEP_GAIN;
        nnGainSetScale(s_tune_cand);
        tuneAccumReset();
        s_tune_t = 0.0f;
        s_tune_phase = 2;
        snprintf(msg, sizeof msg,
                      "[AUTOTUNE] baseline std %.2f deg, rate rms %.1f deg/s "
                      "(trip %.2f / %.1f) -> trying scale %.0f",
                      std, rms, (double)(TUNE_TRIP_MULT * s_tune_base_std),
                      (double)(TUNE_TRIP_MULT * s_tune_base_rms), (double)s_tune_cand);
        pushEvent(msg);
      }
      return;
    }
    // phase 2: probe window at the candidate scale
    tuneAccum(pitch_deg, rate_dps);
    s_tune_t += dt_s;
    if (s_tune_t >= TUNE_WINDOW_S) {
      float std = 0.0f, rms = 0.0f;
      tuneMetrics(&std, &rms);
      const bool trip = (std > TUNE_TRIP_MULT * s_tune_base_std) ||
                        (rms > TUNE_TRIP_MULT * s_tune_base_rms);
      if (trip) {
        nnGainSetScale(s_tune_last_good);
        s_auto = NN_AUTO_OFF;
        s_pending_save_nn = true;
        snprintf(msg, sizeof msg,
                      "[AUTOTUNE] edge at scale %.0f (std %.2f, rms %.1f) -> kept %.0f (saved)",
                      (double)s_tune_cand, std, rms, (double)s_tune_last_good);
        pushEvent(msg);
        return;
      }
      // candidate accepted; next step
      s_tune_last_good = s_tune_cand;
      s_tune_step++;
      float next = s_tune_s0 * powf(TUNE_STEP_GAIN, (float)s_tune_step);
      if (s_tune_step > TUNE_MAX_STEPS || next > s_tune_s0 * TUNE_CAP_MULT ||
          next > 10000.0f) {
        nnGainSetScale(s_tune_last_good);
        s_auto = NN_AUTO_OFF;
        s_pending_save_nn = true;
        snprintf(msg, sizeof msg,
                      "[AUTOTUNE] cap reached - kept %.0f (std %.2f, rms %.1f, saved)",
                      (double)s_tune_last_good, std, rms);
        pushEvent(msg);
        return;
      }
      s_tune_cand = next;
      nnGainSetScale(s_tune_cand);
      tuneAccumReset();
      s_tune_t = 0.0f;
    }
    return;
  }

  // ------------------------------------------------------------------ trim
  if (s_auto == NN_AUTO_TRIM) {
    if (s_trim_phase == 0) {
      s_trim_wait += dt_s;
      if (s_trim_wait > TRIM_WAIT_TIMEOUT_S) {
        autoStopRestore();
        pushEvent("[AUTOTRIM] abort: timeout waiting for armed + upright");
        return;
      }
      if (!armed || fabsf(pitch_deg) > TRIM_UPRIGHT_DEG) {
        s_trim_upright = 0.0f;
        return;
      }
      s_trim_upright += dt_s;
      if (s_trim_upright >= TRIM_UPRIGHT_S) {
        s_trim_phase = 1;
        s_trim_still = 0.0f;
      }
      return;
    }
    // learning
    if (!armed) {
      autoStopRestore();
      snprintf(msg, sizeof msg,
                    "[AUTOTRIM] abort: disarmed - trim restored %.2f", (double)s_trim0);
      pushEvent(msg);
      return;
    }
    if (fabsf(pitch_deg) > TRIM_ABORT_DEG) {
      autoStopRestore();
      snprintf(msg, sizeof msg,
                    "[AUTOTRIM] abort: pitch %+.1f deg > %.0f - trim restored %.2f",
                    pitch_deg, (double)TRIM_ABORT_DEG, (double)s_trim0);
      pushEvent(msg);
      return;
    }
    // At steady state the speed loop holds pitch = -LEAN_KV*xdot, so a
    // steady roll means the trim is off by LEAN_KV*xdotSlow: drive it to 0.
    s_trim += (SPEED_LEAN_KV * xdot_slow / TRIM_TAU_S) * dt_s;
    if (s_trim > s_trim0 + TRIM_RANGE_DEG) s_trim = s_trim0 + TRIM_RANGE_DEG;
    if (s_trim < s_trim0 - TRIM_RANGE_DEG) s_trim = s_trim0 - TRIM_RANGE_DEG;
    if (s_trim > 45.0f) s_trim = 45.0f;
    if (s_trim < -45.0f) s_trim = -45.0f;
    trim_pitch = s_trim;

    if (fabsf(xdot_slow) < TRIM_STILL_MPS) s_trim_still += dt_s;
    else s_trim_still = 0.0f;
    if (s_trim_still >= TRIM_STILL_S) {
      s_auto = NN_AUTO_OFF;
      s_pending_save_trim = true;
      s_pending_trim_val = trim_pitch;
      snprintf(msg, sizeof msg,
                    "[AUTOTRIM] converged: trim_pitch %.2f -> %.2f (saved)",
                    (double)s_trim0, (double)trim_pitch);
      pushEvent(msg);
    }
    return;
  }
}

void nnGainAutoService() {
  if (s_pending_save_nn) {
    s_pending_save_nn = false;
    nnGainSave();
  }
  if (s_pending_save_trim) {
    s_pending_save_trim = false;
    saveTrimPitch(s_pending_trim_val);
  }
  if (s_event_pending) {
    s_event_pending = false;
    Serial.println(s_event);
  }
}

void nnGainAutoStatus(char *buf, size_t n) {
  if (!buf || n == 0) return;
  if (s_auto == NN_AUTO_OFF) {
    snprintf(buf, n, "idle");
  } else if (s_auto == NN_AUTO_TUNE) {
    const char *ph = s_tune_phase == 0 ? "wait-upright"
                      : (s_tune_phase == 1 ? "baseline" : "probe");
    snprintf(buf, n,
                  "autotune: %s | start %.0f cand %.0f last_good %.0f | base std %.2f rms %.1f",
                  ph, (double)s_tune_s0, (double)s_tune_cand, (double)s_tune_last_good,
                  (double)s_tune_base_std, (double)s_tune_base_rms);
  } else {
    snprintf(buf, n, "autotrim: %s | trim %.2f -> %.2f (start %.2f)",
                  s_trim_phase == 0 ? "wait-upright" : "learning",
                  (double)trim_pitch, (double)s_trim, (double)s_trim0);
  }
}
