// Balancing Robot — ESP32 + L298N + MPU6050
// Sketch entry point: includes, setup(), loop(). Everything else lives in src/.
// See firmware/ARCHITECTURE.md for the module layout.

#include <Wire.h>
#include <Preferences.h>
#include "src/config/settings.h"

// Filters
#include "src/filters/filter_selector.h"
#ifdef USE_KALMAN_FILTER
#include "src/filters/kalman_filter.h"
#endif
#ifdef USE_MAHONY_FILTER
#include "src/filters/mahony_filter.h"
#endif
#ifdef USE_MADGWICK_FILTER
#include "src/filters/madgwick_filter.h"
#endif
#ifdef USE_COMPLEMENTARY_FILTER
#include "src/filters/complementary_filter.h"
#endif
#ifdef USE_COMPLEMENTARY_QUATERNION_FILTER
#include "src/filters/complementary_quaternion_filter.h"
#endif
#ifdef USE_EKF_FILTER
#include "src/filters/ekf_filter.h"
#endif

// Control
#include "src/control/motor_control.h"
#include "src/control/pid_controller.h"
#if ENABLE_CASCADE_PID
#include "src/control/cascade_pid_controller.h"
#endif

// Sensors
#include "src/sensors/calibration.h"
#include "src/sensors/battery_state.h"

// Utils
#include "src/utils/timing.h"
#include "src/utils/i2c_scan.h"

// System
#include "src/system/prefs.h"
#include "src/system/csv_log.h"
#include "src/control/nn_gain.h"
#include "src/control/speed_loop.h"
#include "src/config/pins_live.h"
#include "src/comms/wifi_creds.h"
#include "src/system/battery.h"
#include "src/system/led.h"
#include "src/system/imu.h"
#include "src/system/state.h"
#include "src/system/control_task.h"

// Comms
#include "src/comms/comms_mode.h"
#include "src/comms/serial_commands.h"
#include "src/comms/wifi_ota.h"
#include "src/comms/websocket_handler.h"
#include "src/comms/esp_now_handler.h"

void setup() {
  // Drive motor pins LOW before anything else so the L298N inputs never
  // float during boot delays. GPIO-only: ledcAttach() this early hangs
  // the C3, so full PWM init still happens in initVehicleMotors() below.
  {
    const int mp[] = {g_pin_ENA, g_pin_IN1, g_pin_IN2, g_pin_ENB, g_pin_IN3, g_pin_IN4};
    for (unsigned i = 0; i < sizeof(mp) / sizeof(mp[0]); i++) {
      pinMode(mp[i], OUTPUT);
      digitalWrite(mp[i], LOW);
    }
  }
  Serial.begin(115200);
  delay(1000);

  Serial.println("[BOOT] balancing robot");

  loadPinsFromNVS();  // must precede any peripheral init
  loadWifiFromNVS();  // must precede initWiFi()
  loadCommsFromNVS();  // must precede initWiFi()/initESPNOW()
  useAPMode = g_comms_ap;  // NVS wifimode selects STA join vs AP hotspot
  Serial.printf("[PINS] %s (board profile %d)\n",
                pinsHaveNvsOverrides() ? "NVS overrides" : "defaults",
                ACTIVE_BOARD);
  Serial.printf("[WIFI] creds: %s\n", wifiHasNvsOverrides() ? "NVS overrides" : "defaults");
  Serial.printf("[COMMS] link: %s (%s)\n", g_comms_espnow ? "espnow" : "ws",
                commsHasNvsOverrides() ? "NVS overrides" : "defaults");

  ledBootTest();
  initVehicleMotors();  // full PWM init (LEDC attach) — safe here, pins already LOW

  analogReadResolution(12);
  initIMU();

  loadCalibrationBias();
  loadPIDFromPreferences();
  csvLogInit();
  nnGainInit();
  speedLoopInit();

  if (!commsUseEspNow()) {
    initWiFi();
  }

  // Filter inits lazily on Core 0 once sensors warm up — not here.
  dataLock = xSemaphoreCreateMutex();
  xTaskCreatePinnedToCore(
    controlLoopTask,
    "ControlLoop",
    4096,
    NULL,
    2,
    NULL,
    0
  );

#if ENABLE_WEBSOCKET_CONTROL
  if (!commsUseEspNow()) {
    initWebSocket();
  }
#endif

  if (commsUseEspNow()) {
    initESPNOW();
  } else {
    Serial.println("[ESPNOW] off");
  }

  Serial.println("[READY] type help");
}

void loop() {
  // Core 1: non-critical tasks. Time-critical control runs on Core 0.
  printTelemetryStatus();

  if (!commsUseEspNow()) {
    ArduinoOTA.handle();
    handleWiFiConnection();
  }

#if ENABLE_WEBSOCKET_CONTROL
  if (!commsUseEspNow()) {
    handleWebSocketLoop();
  }
#endif

#if ENABLE_SERIAL_COMMANDS_AND_STATUS
  handleSerialCommand();
#endif

  // Deferred NN auto-calibration work (NVS saves + result lines): runs here
  // on Core 1 so the 1 kHz control loop never blocks on flash writes.
  nnGainAutoService();

  updateMotorTest();

  if (commsUseEspNow()) {
    updateESPNOWService();
  }

  if (calibrationState != CALIB_IDLE) {
    updateCalibration();
  }

  pollMpuRetry();

  // Battery + link-LED monitor (10 Hz): drives the status LED from
  // ESP-NOW / WebSocket link state, blinks on confirmed low battery.
  static unsigned long lastBatteryPoll = 0;
  if (millis() - lastBatteryPoll >= 100) {
    lastBatteryPoll = millis();
    updateBatteryVoltage();
    updateBatteryMonitoring();
  }

  delay(1);
}
