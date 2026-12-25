// Native-host test of the REAL firmware IMU speed loop (speed_loop.cpp) and
// its hooks in pid_controller.cpp (NN-mode lean setpoint + direct speed term).
//
// Covers: gravity-compensation identity, leaky-integrator time constants,
// sign flip, bridge lean/direct terms against ui_bridge constants, the PID
// integration (effective pitch setpoint and output), and NVS persistence.

#include <cmath>
#include <cstdio>
#include <cstdlib>

#include "speed_loop.h"
#include "nn_gain.h"
#include "pid_controller.h"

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

#define CHECK(cond, ...)                                   \
  do {                                                     \
    if (!(cond)) {                                         \
      std::printf("  FAIL %s:%d: ", __FILE__, __LINE__);    \
      std::printf(__VA_ARGS__);                             \
      std::printf("\n");                                    \
      ++g_failures;                                        \
    }                                                      \
  } while (0)

static const float G = 9.80665f;
static const float DEG = 3.14159265358979323846f / 180.0f;

// Run the estimator for `seconds` at 1 kHz with constant pitch and accel-X (g).
static void runEstimator(float pitch_deg, float ax_g, float seconds) {
  const float step = 0.001f;
  const int n = (int)std::lround(seconds / step);
  for (int i = 0; i < n; ++i) speedLoopUpdate(pitch_deg, ax_g, step);
}

int main() {
  std::printf("== native test: real firmware speed_loop.cpp (IMU xdot + bridge speed law) ==\n");

  // -------------------------------------------------------------------
  // 1. Rest identity: ax_g = -sin(pitch) must integrate to zero.
  // -------------------------------------------------------------------
  std::printf("\n[1] gravity compensation identity (ax = -sin(pitch) -> no xdot)\n");
  const float pitches[] = {-10.0f, -5.0f, -1.0f, 0.0f, 1.0f, 5.0f, 10.0f};
  for (float p : pitches) {
    speedLoopResetState();
    runEstimator(p, -std::sin(p * DEG), 3.0f);
    std::printf("  pitch %+5.1f deg -> xdot %+.6f slow %+.6f\n", p, speedLoopXdot(),
                speedLoopSlow());
    CHECK(std::fabs(speedLoopXdot()) < 2e-4f, "rest xdot %.5f at pitch %.1f", speedLoopXdot(), p);
    CHECK(std::fabs(speedLoopSlow()) < 3e-4f, "rest slow xdot %.5f at pitch %.1f",
          speedLoopSlow(), p);
  }

  // -------------------------------------------------------------------
  // 2. Leaky-integrator response time constants (fast 3 s, slow 20 s).
  // -------------------------------------------------------------------
  std::printf("\n[2] leaky integrator response + sign\n");
  speedLoopResetState();
  const float ax = 0.01f;  // g
  runEstimator(0.0f, ax, 3.0f);
  const float a = G * ax;
  const float want_fast = a * SPEED_LEAK_TAU_S * (1.0f - std::exp(-3.0f / SPEED_LEAK_TAU_S));
  const float want_slow = a * SPEED_SLOW_TAU_S * (1.0f - std::exp(-3.0f / SPEED_SLOW_TAU_S));
  std::printf("  after 3 s at %.3f g: xdot %.4f (want %.4f), slow %.4f (want %.4f)\n", ax,
              speedLoopXdot(), want_fast, speedLoopSlow(), want_slow);
  CHECK(std::fabs(speedLoopXdot() - want_fast) < 2e-3f, "fast xdot %.4f != %.4f",
        speedLoopXdot(), want_fast);
  CHECK(std::fabs(speedLoopSlow() - want_slow) < 2e-3f, "slow xdot %.4f != %.4f",
        speedLoopSlow(), want_slow);

  speedLoopResetState();
  runEstimator(0.0f, -ax, 3.0f);
  CHECK(speedLoopXdot() < -0.1f, "negative accel must give negative xdot, got %.3f",
        speedLoopXdot());

  // sign flip (sensor mounted 180 deg): +accel must give -xdot
  CHECK(speedLoopSetSign(-1.0f), "sign -1 must be accepted");
  speedLoopResetState();
  runEstimator(0.0f, ax, 3.0f);
  CHECK(speedLoopXdot() < -0.1f, "sign -1 flips xdot, got %.3f", speedLoopXdot());
  CHECK(!speedLoopSetSign(0.0f) && !speedLoopSetSign(2.0f), "sign must reject non +-1");
  CHECK(speedLoopSetSign(1.0f), "restore sign +1");

  // -------------------------------------------------------------------
  // 3. Bridge speed law terms (ui_bridge.py: LEAN_KV 4.0, MAX_LEAN 5,
  //    KV_SPEED 0.3, BAL_GAIN_SCALE 0.6, V_LIMIT 0.8).
  // -------------------------------------------------------------------
  std::printf("\n[3] bridge lean/direct terms\n");
  nnGainSetScale(2516.0f);
  speedLoopSetEnabled(true);
  speedLoopResetState();
  int guard = 0;
  while (speedLoopXdot() < 0.2f && guard < 20000) {
    speedLoopUpdate(0.0f, ax, 0.001f);
    guard++;
  }
  {
    const float v = speedLoopXdot();
    const float want_lean = -SPEED_LEAN_KV * v;  // v_eff = 0
    const float want_direct = (2516.0f / 0.6f) * SPEED_KV * (0.0f - v);
    std::printf("  xdot %.4f -> lean %+.3f deg (want %+.3f), direct %+.1f PWM (want %+.1f)\n", v,
                speedLoopLeanDeg(), want_lean, speedLoopDirectPwm(), want_direct);
    CHECK(std::fabs(speedLoopLeanDeg() - want_lean) < 1e-3f, "lean %.4f != %.4f",
          speedLoopLeanDeg(), want_lean);
    CHECK(std::fabs(speedLoopDirectPwm() - want_direct) < 0.5f, "direct %.2f != %.2f",
          speedLoopDirectPwm(), want_direct);
    // v_des = 0: rolling forward leans back (negative setpoint) and brakes.
    CHECK(speedLoopLeanDeg() < 0.0f && speedLoopDirectPwm() < 0.0f,
          "forward roll must lean back and add a negative wheel term");
    CHECK(std::fabs(speedLoopDirectPwm()) <= 0.5f * 2516.0f,
          "direct term must stay well below the clamp at 0.2 m/s");
  }
  // lean setpoint clamps at +-MAX_LEAN when xdot saturates at the 1.5 m/s limit
  speedLoopResetState();
  runEstimator(0.0f, 0.5f, 20.0f);
  std::printf("  saturated xdot %.3f -> lean %+.2f deg, direct %+.0f PWM\n", speedLoopXdot(),
              speedLoopLeanDeg(), speedLoopDirectPwm());
  CHECK(std::fabs(speedLoopXdot() - SPEED_XDOT_LIMIT) < 1e-3f, "xdot must clamp at %.2f, got %.3f",
        SPEED_XDOT_LIMIT, speedLoopXdot());
  CHECK(std::fabs(speedLoopLeanDeg() + SPEED_MAX_LEAN) < 1e-4f, "lean must clamp at -%.1f, got %.2f",
        SPEED_MAX_LEAN, speedLoopLeanDeg());
  // speed off -> terms are zero
  speedLoopSetEnabled(false);
  CHECK(speedLoopLeanDeg() == 0.0f && speedLoopDirectPwm() == 0.0f,
        "speed off must zero both terms");
  speedLoopSetEnabled(true);

  // -------------------------------------------------------------------
  // 4. PID integration: effective pitch setpoint = pitch_setpoint + lean,
  //    output += direct term, only when NN + speed are both on.
  // -------------------------------------------------------------------
  std::printf("\n[4] pid_controller integration (NN on + speed on)\n");
  nnGainSetEnabled(true);
  nnGainSetScale(2516.0f);
  speedLoopResetState();
  guard = 0;
  while (speedLoopXdot() < 0.2f && guard < 20000) {
    speedLoopUpdate(0.0f, ax, 0.001f);
    guard++;
  }
  const float v4 = speedLoopXdot();
  const float lean4 = speedLoopLeanDeg();
  const float direct4 = speedLoopDirectPwm();
  KP_Pitch = KI_Pitch = KD_Pitch = 0.0f;  // isolate the speed terms
  pitch_final = 0.0f;
  pitch_setpoint = 0.0f;
  gyroY = 0;
  gyroBiasY = 0.0f;
  pidIntegral_Pitch = 0.0f;
  dt = 0.001f;
  updateDualPID();
  std::printf("  xdot %.3f: pidError %.4f (lean %.4f), output %.2f (direct %.2f)\n", v4,
              pidError_Pitch, lean4, pidOutput_Pitch, direct4);
  CHECK(std::fabs(pidError_Pitch - lean4) < 1e-3f, "pidError %.4f != lean %.4f", pidError_Pitch,
        lean4);
  CHECK(std::fabs(pidOutput_Pitch - direct4) < 0.5f, "pidOutput %.2f != direct %.2f",
        pidOutput_Pitch, direct4);

  // stick setpoint adds on top of the lean
  pitch_setpoint = 1.0f;
  updateDualPID();
  CHECK(std::fabs(pidError_Pitch - (1.0f + lean4)) < 1e-3f,
        "pidError %.4f != 1 + lean %.4f", pidError_Pitch, lean4);
  pitch_setpoint = 0.0f;

  // speed off: manual-like error, no direct term
  speedLoopSetEnabled(false);
  pitch_final = 2.0f;
  updateDualPID();
  CHECK(std::fabs(pidError_Pitch + 2.0f) < 1e-4f, "speed off: pidError %.3f != -2", pidError_Pitch);
  CHECK(pidOutput_Pitch == 0.0f, "speed off: output %.3f must be 0 with zero gains",
        pidOutput_Pitch);
  pitch_final = 0.0f;
  speedLoopSetEnabled(true);

  // NN off: speed terms ignored even with speed on
  nnGainSetEnabled(false);
  speedLoopResetState();
  guard = 0;
  while (speedLoopXdot() < 0.2f && guard < 20000) {
    speedLoopUpdate(0.0f, ax, 0.001f);
    guard++;
  }
  updateDualPID();
  CHECK(std::fabs(pidError_Pitch) < 1e-4f, "NN off: pidError %.4f must ignore lean",
        pidError_Pitch);
  CHECK(pidOutput_Pitch == 0.0f, "NN off: output %.3f must ignore the direct term",
        pidOutput_Pitch);
  nnGainSetEnabled(true);

  // -------------------------------------------------------------------
  // 5. NVS persistence of enabled/sign.
  // -------------------------------------------------------------------
  std::printf("\n[5] NVS persistence (namespace \"speed\")\n");
  speedLoopReset();
  CHECK(speedLoopEnabled() == (SPEED_DEFAULT_ENABLED != 0) &&
            speedLoopSign() == SPEED_DEFAULT_SIGN,
        "reset must restore the settings.h defaults");
  speedLoopSetEnabled(false);
  CHECK(speedLoopSetSign(-1.0f), "set sign -1");
  speedLoopSave();
  speedLoopSetEnabled(true);   // clobber RAM without touching the store,
  speedLoopSetSign(1.0f);      // then reload from the shim NVS
  speedLoopInit();
  std::printf("  after save/reload: %s | sign %+.0f\n", speedLoopEnabled() ? "on" : "off",
              speedLoopSign());
  CHECK(!speedLoopEnabled(), "saved 'off' was not restored");
  CHECK(speedLoopSign() == -1.0f, "saved sign -1 was not restored");
  speedLoopReset();
  CHECK(speedLoopEnabled() == (SPEED_DEFAULT_ENABLED != 0) &&
            speedLoopSign() == SPEED_DEFAULT_SIGN,
        "speed reset must clear the saved keys");

  if (g_failures == 0) {
    std::printf("\nPASS: all checks passed\n");
    return EXIT_SUCCESS;
  }
  std::printf("\nFAIL: %d check(s) failed\n", g_failures);
  return EXIT_FAILURE;
}
