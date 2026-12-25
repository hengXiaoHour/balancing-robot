// Native-host test of the REAL firmware pitch/roll PID core.
//
// Compiles the unmodified firmware source
//   firmware/balancing_robot/src/control/pid_controller.cpp
// against the Arduino shims in shims/ (see Makefile).
//
// The firmware normally defines its shared globals in state.cpp,
// calibration.cpp and motor_control.cpp; this test provides the minimal set
// the linker needs (values/defaults mirror those files).

#include <cmath>
#include <cstdio>
#include <cstdlib>

#include "pid_controller.h"  // the REAL firmware header
#include "nn_gain.h"
#include "speed_loop.h"

// ===== Shared globals normally defined by the firmware runtime =====
// from src/system/state.cpp
float trim_pitch = 0.0f, trim_roll = 0.0f;
float pitch = 0.0f, roll = 0.0f, yaw = 0.0f;
float pitch_final = 0.0f, roll_final = 0.0f;
float pitch_setpoint = 0.0f, roll_setpoint = 0.0f, yaw_setpoint = 0.0f;
int16_t gyroX = 0, gyroY = 0, gyroZ = 0;
float filtered_accelX = 0.0f, filtered_accelY = 0.0f;
float dt = 0.001f;
// from src/sensors/calibration.cpp
float gyroBiasX = 0.0f, gyroBiasY = 0.0f, gyroBiasZ = 0.0f;
// from src/control/motor_control.cpp (defaults)
float throttle = 25.0f;
bool motorsArmed = false;
float KP_Rate_X = 0.0f, KI_Rate_X = 0.0f, KD_Rate_X = 0.0f;
float KP_Rate_Y = 0.0f, KI_Rate_Y = 0.0f, KD_Rate_Y = 0.0f;

// ===== Tiny check framework (keeps every check running, exit code on fail) =====
static int g_failures = 0;

#define CHECK(cond, ...)                                   \
  do {                                                     \
    if (!(cond)) {                                         \
      std::printf("  FAIL %s:%d: ", __FILE__, __LINE__);    \
      std::printf(__VA_ARGS__);                             \
      std::printf("\n");                                   \
      ++g_failures;                                        \
    }                                                      \
  } while (0)

static void resetControlState() {
  pitch_final = 0.0f;
  pitch_setpoint = 0.0f;
  gyroY = 0;
  gyroBiasY = 0.0f;
  pidError_Pitch = 0.0f;
  pidIntegral_Pitch = 0.0f;
  pidOutput_Pitch = 0.0f;
  dt = 0.001f;
}

int main() {
  std::printf("== native test: real firmware pid_controller.cpp ==\n");
  // This suite tests the MANUAL PID path: the compile-time defaults for NN
  // and the speed loop are ON, so switch both off explicitly.
  nnGainSetEnabled(false);
  speedLoopSetEnabled(false);
  std::printf("gains: KP_Pitch=%.3f KI_Pitch=%.3f KD_Pitch=%.3f  dt=%.4f s\n", KP_Pitch,
              KI_Pitch, KD_Pitch, dt);

  // -------------------------------------------------------------------
  // 1. Zero error -> zero output.
  // -------------------------------------------------------------------
  std::printf("\n[1] zero pitch error\n");
  resetControlState();
  updateDualPID();
  std::printf("  output=%.6f (expected exactly 0)\n", pidOutput_Pitch);
  CHECK(pidOutput_Pitch == 0.0f, "zero error must give zero output, got %g", pidOutput_Pitch);

  // -------------------------------------------------------------------
  // 2. 5 degree pitch error, 1000 steps at dt = 1 ms.
  //    Robot tilted +5 deg forward (pitch_final), setpoint 0 deg
  //    -> pidError_Pitch = -5 deg; the controller must push positive
  //    (drive under the fall) and the integral must grow the output.
  // -------------------------------------------------------------------
  std::printf("\n[2] 5 deg pitch error, 1000 steps at dt=0.001\n");
  resetControlState();
  pitch_final = 5.0f;  // +5 deg tilt; setpoint stays 0

  float prevMagnitude = -1.0f;
  bool magnitudeNonDecreasing = true;
  bool allFinite = true;

  for (int step = 1; step <= 1000; ++step) {
    updateDualPID();

    if (!std::isfinite(pidOutput_Pitch) || !std::isfinite(pidIntegral_Pitch)) {
      allFinite = false;
    }
    if (std::fabs(pidOutput_Pitch) + 1e-6f < prevMagnitude) {
      magnitudeNonDecreasing = false;
    }
    prevMagnitude = std::fabs(pidOutput_Pitch);

    if (step % 100 == 0) {
      std::printf("  step %4d  err=%+7.3f  integral=%+8.3f  output=%+9.4f\n", step,
                  pidError_Pitch, pidIntegral_Pitch, pidOutput_Pitch);
    }
  }

  CHECK(allFinite, "output/integral must stay finite for all 1000 steps");
  CHECK(magnitudeNonDecreasing, "output magnitude must not shrink while the error persists");
  CHECK(pidOutput_Pitch > 0.0f, "positive tilt must give positive pitch output, got %g",
        pidOutput_Pitch);
  // P term alone is KP*5 = 40 with the default gains; require a healthy fraction.
  CHECK(std::fabs(pidOutput_Pitch) > 0.5f * KP_Pitch * 5.0f,
        "output %g too small for a 5 deg error (KP=%.2f)", pidOutput_Pitch, KP_Pitch);
  CHECK(std::fabs(pidOutput_Pitch) > std::fabs(KP_Pitch * pidError_Pitch),
        "integral term should have grown the output beyond the P term");

  // -------------------------------------------------------------------
  // 3. Output magnitude grows with tilt (5 deg vs 10 deg, first step).
  // -------------------------------------------------------------------
  std::printf("\n[3] output magnitude vs tilt (first step)\n");
  resetControlState();
  pitch_final = 5.0f;
  updateDualPID();
  const float out5 = pidOutput_Pitch;
  resetControlState();
  pitch_final = 10.0f;
  updateDualPID();
  const float out10 = pidOutput_Pitch;
  std::printf("  tilt 5 deg -> output %+.4f\n  tilt 10 deg -> output %+.4f\n", out5, out10);
  CHECK(std::fabs(out10) > std::fabs(out5), "10 deg tilt must give a larger output than 5 deg");

  // -------------------------------------------------------------------
  // 4. Symmetry: negative tilt -> negative output.
  // -------------------------------------------------------------------
  std::printf("\n[4] negative tilt\n");
  resetControlState();
  pitch_final = -5.0f;
  updateDualPID();
  std::printf("  tilt -5 deg -> output %+.4f\n", pidOutput_Pitch);
  CHECK(pidOutput_Pitch < 0.0f, "negative tilt must give negative pitch output, got %g",
        pidOutput_Pitch);

  // -------------------------------------------------------------------
  if (g_failures == 0) {
    std::printf("\nPASS: all checks passed\n");
    return EXIT_SUCCESS;
  }
  std::printf("\nFAIL: %d check(s) failed\n", g_failures);
  return EXIT_FAILURE;
}
