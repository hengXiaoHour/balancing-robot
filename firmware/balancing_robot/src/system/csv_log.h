#ifndef CSV_LOG_H
#define CSV_LOG_H

#include <Arduino.h>

// ===== Rolling CSV telemetry log =====
// Keeps the last N control-loop samples in a RAM ring buffer. "log save"
// persists the buffer to NVS so it survives a reboot/power-off, "log dump"
// prints it back as CSV for tuning.
//
// CSV columns: t_ms,pitch_deg,setpoint_deg,pwm_left,pwm_right,kp,ki,kd,xdot_mps,lean_sp_deg

#define CSV_LOG_CAPACITY 100          // lines kept in the ring
#define CSV_LOG_LINE_LEN 88           // max chars per line (incl. NUL)
#define CSV_LOG_DEFAULT_PERIOD_MS 100 // 10 Hz default sampling

void csvLogInit();  // restores the saved period from NVS (call in setup)

void csvLogSetEnabled(bool on);
bool csvLogEnabled();
void csvLogSetPeriod(uint32_t ms);  // clamped to 10..1000, saved to NVS
uint32_t csvLogPeriod();
int csvLogCount();

// Called from the 1 kHz control loop; records at most one line per period.
void csvLogSample(uint32_t t_ms, float pitch, float setpoint,
                  float pwm_left, float pwm_right,
                  float kp, float ki, float kd,
                  float xdot, float lean_sp);

void csvLogDump();        // print the buffered CSV over Serial
bool csvLogSaveToNVS();   // persist the buffer (returns false on failure)
bool csvLogLoadFromNVS(); // restore a saved buffer
void csvLogClear();

#endif
