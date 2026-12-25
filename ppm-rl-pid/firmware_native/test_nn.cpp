// Native-host test of the REAL firmware NN gain scheduler (nn_gain.cpp).
//
// Parity: the C forward pass of nn_gain_weights.h (distill_gainnet_bridge_v3.pt)
// must reproduce the Python bridge policy (ui_bridge.GainPolicy) at the sample
// points below (goldens generated from the torch model, already clamped to
// NN_GAIN_LIMITS), then scaled by the single firmware scale knob.
//
// Also checks the bridge-mirroring pieces: rate low-pass (RATE_LP 0.15 @ 50 Hz
// -> tau 133 ms), integral clamp 50 deg*s and output clamp in NN mode, the
// enabled/disabled switch and nnGainSetScale validation.

#include <cmath>
#include <cstdio>
#include <cstdlib>

#include <Preferences.h>

#include "nn_gain.h"
#include "pid_controller.h"
#include "speed_loop.h"

// ===== Shared globals normally defined by the firmware runtime =====
float trim_pitch = 0.0f, trim_roll = 0.0f;
float pitch = 0.0f, roll = 0.0f, yaw = 0.0f;
float pitch_final = 0.0f, roll_final = 0.0f;
float pitch_setpoint = 0.0f, roll_setpoint = 0.0f, yaw_setpoint = 0.0f;
int16_t gyroX = 0, gyroY = 0, gyroZ = 0;
float filtered_accelX = 0.0f, filtered_accelY = 0.0f;
float dt = 0.001f;
float gyroBiasX = 0.0f, gyroBiasY = 0.0f, gyroBiasZ = 0.0f;
float throttle = 25.0f;
bool motorsArmed = false;
float KP_Rate_X = 0.0f, KI_Rate_X = 0.0f, KD_Rate_X = 0.0f;
float KP_Rate_Y = 0.0f, KI_Rate_Y = 0.0f, KD_Rate_Y = 0.0f;

static int g_failures = 0;

#define CHECK(cond, ...)                                 \
  do {                                                   \
    if (!(cond)) {                                       \
      std::printf("  FAIL %s:%d: ", __FILE__, __LINE__); \
      std::printf(__VA_ARGS__);                          \
      std::printf("\n");                                 \
      ++g_failures;                                      \
    }                                                    \
  } while (0)

namespace {

struct Golden {
  float pitch;
  float rate;
  float kp_raw;  // clamped bridge units (same as ui_bridge NN_GAIN_LIMITS)
  float ki_raw;
  float kd_raw;
};

// python: ui_bridge.GainPolicy(models/distill_gainnet_bridge_v3.pt).gains(p, r)
const Golden kGoldens[] = {
    {0.0f, 0.0f, 0.795271f, 0.00800000f, 0.089031f},
    {1.0f, 0.0f, 0.798922f, 0.00800000f, 0.085164f},
    {2.0f, 30.0f, 0.798169f, 0.00800000f, 0.090717f},
    {-2.0f, -30.0f, 0.528073f, 0.00800000f, 0.014578f},
    {0.0f, 20.0f, 0.799113f, 0.00800000f, 0.090028f},
    {-5.0f, -40.0f, 0.425567f, 0.00800000f, 0.000000f},
    {5.0f, 40.0f, 0.793350f, 0.00800000f, 0.089161f},
    {8.0f, 60.0f, 0.786314f, 0.00800000f, 0.091592f},
    {-8.0f, -60.0f, 0.239451f, 0.00800000f, 0.000000f},
    {0.0f, -20.0f, 0.654806f, 0.00800000f, 0.028235f},
    {45.0f, 500.0f, 0.532199f, 0.00800000f, 0.120000f},   // kd clamps at 0.12
    {-45.0f, -500.0f, 0.200000f, 0.00800000f, 0.000000f}, // kp clamps at 0.20
};

bool close_enough(float got, float want) {
  const float tol = 1e-3f + 1e-4f * std::fabs(want);
  return std::fabs(got - want) <= tol;
}

}  // namespace

int main() {
  std::printf("== native test: real firmware nn_gain.cpp (v3 bridge net) ==\n");

  const float SCALE = 1258.0f;
  nnGainInit();
  CHECK(nnGainSetScale(SCALE), "scale %g must be accepted", SCALE);
  CHECK(std::fabs(nnGainScale() - SCALE) < 1e-3f, "scale %.3f != %.3f", nnGainScale(), SCALE);
  nnGainSetEnabled(true);

  // -------------------------------------------------------------------
  // 1. Forward-pass parity with the Python bridge policy, then scaling.
  // -------------------------------------------------------------------
  std::printf("\n[1] C forward pass vs ui_bridge.GainPolicy goldens (scale %.0f)\n", SCALE);
  int n = (int)(sizeof(kGoldens) / sizeof(kGoldens[0]));
  for (int i = 0; i < n; ++i) {
    const Golden &g = kGoldens[i];
    nnGainUpdate(g.pitch, g.rate);
    float kp, ki, kd;
    nnGainGet(&kp, &ki, &kd);
    const float e_kp = g.kp_raw * SCALE, e_ki = g.ki_raw * SCALE, e_kd = g.kd_raw * SCALE;
    std::printf("  pitch %+5.1f rate %+6.1f -> kp %8.2f ki %6.2f kd %7.2f\n", g.pitch, g.rate, kp, ki,
                kd);
    CHECK(close_enough(kp, e_kp), "point %d kp %.4f != %.4f", i, kp, e_kp);
    CHECK(close_enough(ki, e_ki), "point %d ki %.4f != %.4f", i, ki, e_ki);
    CHECK(close_enough(kd, e_kd), "point %d kd %.4f != %.4f", i, kd, e_kd);
    // Clamp bounds in firmware units (bridge NN_GAIN_LIMITS).
    CHECK(kp >= 0.2f * SCALE - 1e-3f && kp <= 1.0f * SCALE + 1e-3f, "kp %.2f outside clamp", kp);
    CHECK(ki >= 0.0f && ki <= 0.008f * SCALE + 1e-3f, "ki %.2f outside clamp", ki);
    CHECK(kd >= 0.0f && kd <= 0.12f * SCALE + 1e-3f, "kd %.2f outside clamp", kd);
  }
  // Gains are actually written into the shared PID globals.
  nnGainUpdate(0.0f, 0.0f);
  CHECK(std::fabs(KP_Pitch - 0.795271f * SCALE) < 1.0f, "KP_Pitch %.2f not from the net", KP_Pitch);
  CHECK(std::fabs(KI_Pitch - 0.008f * SCALE) < 0.1f, "KI_Pitch %.2f not from the net", KI_Pitch);
  CHECK(std::fabs(KD_Pitch - 0.089031f * SCALE) < 1.0f, "KD_Pitch %.2f not from the net",
        KD_Pitch);
  std::printf("  upright (scale %.0f): KP_Pitch %.1f KI_Pitch %.2f KD_Pitch %.1f\n", SCALE,
              KP_Pitch, KI_Pitch, KD_Pitch);

  // -------------------------------------------------------------------
  // 2. Scale validation and the "off" switch.
  // -------------------------------------------------------------------
  std::printf("\n[2] scale validation + disabled behaviour\n");
  CHECK(!nnGainSetScale(0.0f), "scale 0 must be rejected");
  CHECK(!nnGainSetScale(-5.0f), "negative scale must be rejected");
  CHECK(!nnGainSetScale(1e6f), "scale 1e6 must be rejected");
  CHECK(std::fabs(nnGainScale() - SCALE) < 1e-3f, "rejected scales must not change the scale");
  nnGainSetEnabled(false);
  const float before = KP_Pitch;
  nnGainUpdate(3.0f, 50.0f);
  CHECK(KP_Pitch == before, "disabled net must not touch the gains");
  nnGainSetEnabled(true);

  // -------------------------------------------------------------------
  // 3. Rate low-pass: RATE_LP 0.15 at 50 Hz -> tau = 0.02/0.15 s.
  // -------------------------------------------------------------------
  std::printf("\n[3] pitch-rate low-pass (tau = %.4f s)\n", NN_RATE_TAU_S);
  nnGainSetEnabled(false);
  nnGainSetEnabled(true);  // resets the filter state
  CHECK(nnGainRate() == 0.0f, "filter must reset when the net is enabled, got %g", nnGainRate());
  for (int i = 0; i < 1000; ++i) nnGainFilterRate(100.0f, 0.001f);
  std::printf("  after 1.000 s at 100 dps: %.3f dps (expect ~99.94)\n", nnGainRate());
  CHECK(std::fabs(nnGainRate() - 99.94f) < 0.1f, "1 s low-pass %.3f", nnGainRate());
  nnGainSetEnabled(false);
  nnGainSetEnabled(true);
  for (int i = 0; i < 133; ++i) nnGainFilterRate(100.0f, 0.001f);
  std::printf("  after 0.133 s at 100 dps: %.3f dps (expect ~63.2 = 1-exp(-1))\n", nnGainRate());
  CHECK(std::fabs(nnGainRate() - 63.2f) < 0.5f, "tau check %.3f", nnGainRate());
  nnGainFilterRate(0.0f, 0.001f);
  const float one_step = 100.0f * (1.0f - std::exp(-0.001f / NN_RATE_TAU_S));
  nnGainSetEnabled(false);
  nnGainSetEnabled(true);
  nnGainFilterRate(100.0f, 0.001f);
  std::printf("  first tick from 0: %.4f dps (expect %.4f)\n", nnGainRate(), one_step);
  CHECK(std::fabs(nnGainRate() - one_step) < 1e-2f, "first tick %.4f", nnGainRate());

  // -------------------------------------------------------------------
  // 4. NN mode: integral clamp +-50 deg*s and output clamp S*0.8/0.6.
  //    (pitch_final 5 deg, gyroY 0 -> rate 0, setpoint 0; +5 deg tilt)
  // -------------------------------------------------------------------
  std::printf("\n[4] NN-mode PID clamps\n");
  nnGainSetEnabled(false);
  nnGainSetScale(SCALE);
  nnGainSetEnabled(true);
  nnGainFilterRate(0.0f, 0.001f);  // drive the rate filter to 0
  nnGainFilterRate(0.0f, 0.001f);
  nnGainUpdate(0.0f, 0.0f);  // upright gains: KP ~ 1000, KD ~ 112
  pitch_final = 5.0f;
  pitch_setpoint = 0.0f;
  gyroY = 0;
  gyroBiasY = 0.0f;
  pidIntegral_Pitch = 0.0f;
  dt = 0.001f;
  const float limit = nnGainOutputLimit();
  std::printf("  output limit %.2f (expect %.2f = scale*0.8/0.6)\n", limit, SCALE * 0.8f / 0.6f);
  CHECK(std::fabs(limit - SCALE * 0.8f / 0.6f) < 1e-2f, "limit %.3f", limit);
  updateDualPID();
  std::printf("  5 deg tilt, first step: pidOutput_Pitch %.2f (clamped)\n", pidOutput_Pitch);
  CHECK(std::fabs(pidOutput_Pitch) <= limit + 1e-3f, "output %.2f exceeds NN clamp", pidOutput_Pitch);
  CHECK(std::fabs(pidOutput_Pitch) >= limit - 1e-3f, "5 deg P must saturate the clamp, got %.2f",
        pidOutput_Pitch);
  for (int i = 0; i < 12000; ++i) updateDualPID();
  std::printf("  after 12 s of 5 deg error: integral %.3f (expect -50)\n", pidIntegral_Pitch);
  CHECK(std::fabs(pidIntegral_Pitch + NN_INTEGRAL_LIMIT) < 1e-3f,
        "NN-mode integral clamp %.4f != -%.1f", pidIntegral_Pitch, NN_INTEGRAL_LIMIT);

  // Disabled: the old +-500 integral clamp is restored.
  nnGainSetEnabled(false);
  pidIntegral_Pitch = 0.0f;
  for (int i = 0; i < 120000; ++i) updateDualPID();
  std::printf("  manual mode, 120 s of 5 deg error: integral %.2f (expect -500)\n",
              pidIntegral_Pitch);
  CHECK(std::fabs(pidIntegral_Pitch + 500.0f) < 1e-2f, "manual integral clamp %.3f",
        pidIntegral_Pitch);

  // -------------------------------------------------------------------
  // 5. NVS persistence: save -> clobber RAM -> nnGainInit() reloads it;
  //    nnGainReset() returns to the settings.h defaults.
  // -------------------------------------------------------------------
  std::printf("\n[5] NVS persistence (namespace \"nn\")\n");
  nnGainSetEnabled(false);
  nnGainSetScale(2048.0f);
  nnGainSave();
  nnGainSetEnabled(true);
  nnGainSetScale(1258.0f);
  nnGainInit();  // reload from the (shim) NVS store
  std::printf("  after save/reload: %s | scale %.1f\n", nnGainEnabled() ? "on" : "off",
              nnGainScale());
  CHECK(!nnGainEnabled(), "saved 'off' was not restored");
  CHECK(std::fabs(nnGainScale() - 2048.0f) < 1e-2f, "saved scale %.2f was not restored",
        nnGainScale());
  nnGainReset();
  std::printf("  after nn reset: %s | scale %.1f (defaults: %s, %.1f)\n",
              nnGainEnabled() ? "on" : "off", nnGainScale(),
              NN_DEFAULT_ENABLED ? "on" : "off", (double)NN_DEFAULT_SCALE);
  CHECK(nnGainEnabled() == (NN_DEFAULT_ENABLED != 0), "reset enabled != NN_DEFAULT_ENABLED");
  CHECK(std::fabs(nnGainScale() - NN_DEFAULT_SCALE) < 1e-3f, "reset scale != NN_DEFAULT_SCALE");
  CHECK(NN_DEFAULT_ENABLED == 1, "NN must be on by default after boot");
  nnGainInit();  // store is now empty -> settings.h defaults
  CHECK(nnGainEnabled() && std::fabs(nnGainScale() - NN_DEFAULT_SCALE) < 1e-3f,
        "fresh boot must come up with the settings.h defaults");

  // -------------------------------------------------------------------
  // 6. "nn autotune": mocked balance metric that grows with the scale.
  //    Plant: pitch = A(s) * sin(2*pi*3*t), A(s) = 0.3 deg * max(1, (s/2500)^6).
  //    From 2000: candidates 2200, 2420, 2662, 2928 ... trip at 2928
  //    (std or rate rms > 2.5x baseline) -> kept 2662, saved.
  // -------------------------------------------------------------------
  std::printf("\n[6] nn autotune (mocked wobble vs scale)\n");
  nnGainSetEnabled(true);
  nnGainSetScale(2000.0f);
  CHECK(nnGainAutoTuneStart(), "autotune should start when NN is on");
  {
    const float dt = 0.02f;
    float t = 0.0f;
    float final_scale = 0.0f;
    int steps = 0;
    for (; steps < 5000 && nnGainAutoActive() == NN_AUTO_TUNE; ++steps) {
      const float s = nnGainScale();
      float rel = s / 2500.0f;
      float amp_ratio = 1.0f;
      if (rel > 1.0f) amp_ratio = std::pow(rel, 6.0f);
      const float amp = 0.3f * amp_ratio;
      const float pitch_m = amp * std::sin(2.0f * 3.14159265f * 3.0f * t);
      const float rate_m = amp * (2.0f * 3.14159265f * 3.0f) *
                           std::cos(2.0f * 3.14159265f * 3.0f * t);
      nnGainAutoStep(pitch_m, rate_m, 0.0f, true, dt);
      t += dt;
    }
    final_scale = nnGainScale();
    std::printf("  finished after %.1f s at scale %.0f (want 2662)\n", t, final_scale);
    CHECK(nnGainAutoActive() == NN_AUTO_OFF, "autotune did not finish");
    CHECK(std::fabs(final_scale - 2662.0f) < 1.0f, "autotune kept %.0f, want 2662", final_scale);
    nnGainAutoService();  // flush the deferred save
    nnGainSetScale(1258.0f);  // clobber RAM, then reload from the (shim) NVS
    nnGainInit();
    CHECK(std::fabs(nnGainScale() - 2662.0f) < 1.0f, "autotune result not saved (reload %.0f)",
          nnGainScale());
  }

  // 6b. abort on a fall: restore the start scale, save nothing.
  std::printf("\n[6b] nn autotune abort on |pitch| > 12 deg\n");
  nnGainSetScale(2000.0f);
  CHECK(nnGainAutoTuneStart(), "autotune restart");
  {
    const float dt = 0.02f;
    for (int i = 0; i < 80; ++i) nnGainAutoStep(0.2f, 0.0f, 0.0f, true, dt);  // 1.6 s settled
    nnGainAutoStep(13.0f, 0.0f, 0.0f, true, dt);  // fall
    CHECK(nnGainAutoActive() == NN_AUTO_OFF, "autotune must abort on a fall");
    CHECK(std::fabs(nnGainScale() - 2000.0f) < 1e-2f, "abort must restore the start scale, got %.0f",
          nnGainScale());
    nnGainAutoService();
    nnGainSetScale(1258.0f);
    nnGainInit();
    CHECK(std::fabs(nnGainScale() - 2662.0f) < 1.0f, "abort must not overwrite the saved scale");
  }

  // -------------------------------------------------------------------
  // 7. "nn autotrim": mocked plant xdot_slow = K*(trim_true - trim).
  //    Autotrim must move trim_pitch from 0 to trim_true = 5.0 deg, save it
  //    to NVS ("mpu6050"/"trim_pitch"), and stop.
  // -------------------------------------------------------------------
  std::printf("\n[7] nn autotrim (mocked steady roll = K*(trim_true - trim))\n");
  {
    Preferences p;
    p.begin("mpu6050", false);
    p.remove("trim_pitch");
    p.end();
  }
  nnGainSetScale(2516.0f);
  trim_pitch = 0.0f;
  const float trim_true = 5.0f, K = 0.2f;  // m/s of steady roll per deg of trim error
  CHECK(nnGainAutoTrimStart(), "autotrim should start when NN is on");
  {
    const float dt = 0.02f;
    float t = 0.0f;
    int steps = 0;
    for (; steps < 20000 && nnGainAutoActive() == NN_AUTO_TRIM; ++steps) {
      const float xdot_slow = K * (trim_true - trim_pitch);
      nnGainAutoStep(0.5f, 0.0f, xdot_slow, true, dt);  // upright, armed
      t += dt;
    }
    std::printf("  finished after %.1f s: trim %.2f (want %.2f) [%d steps]\n", t, trim_pitch,
                trim_true, steps);
    CHECK(nnGainAutoActive() == NN_AUTO_OFF, "autotrim did not converge");
    CHECK(std::fabs(trim_pitch - trim_true) < 0.4f, "autotrim ended at trim %.2f, want %.2f",
          trim_pitch, trim_true);
    nnGainAutoService();  // deferred NVS save
    Preferences p;
    p.begin("mpu6050", true);
    const float saved = p.getFloat("trim_pitch", -999.0f);
    p.end();
    CHECK(std::fabs(saved - trim_pitch) < 1e-3f, "trim not saved (nvs %.2f, ram %.2f)", saved,
          trim_pitch);
  }

  // 7b. abort: restore the start trim when the robot tips past 8 deg.
  std::printf("\n[7b] nn autotrim abort on |pitch| > 8 deg\n");
  trim_pitch = 1.0f;
  CHECK(nnGainAutoTrimStart(), "autotrim restart");
  for (int i = 0; i < 120; ++i) nnGainAutoStep(1.0f, 0.0f, 0.0f, true, 0.02f);  // 2.4 s upright
  nnGainAutoStep(1.0f, 0.0f, 0.3f, true, 0.02f);   // starts moving
  CHECK(trim_pitch != 1.0f, "autotrim should have started adapting");
  nnGainAutoStep(9.0f, 0.0f, 0.3f, true, 0.02f);   // tips
  CHECK(nnGainAutoActive() == NN_AUTO_OFF, "autotrim must abort when tipping");
  CHECK(std::fabs(trim_pitch - 1.0f) < 1e-4f, "abort must restore the start trim, got %.3f",
        trim_pitch);

  if (g_failures == 0) {
    std::printf("\nPASS: all checks passed\n");
    return EXIT_SUCCESS;
  }
  std::printf("\nFAIL: %d check(s) failed\n", g_failures);
  return EXIT_FAILURE;
}
