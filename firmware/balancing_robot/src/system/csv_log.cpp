#include "csv_log.h"

#include <Preferences.h>
#include <cstdio>
#include <cstring>

// The control loop (Core 0 task) writes samples while the serial CLI
// (loop task, Core 1) reads/dumps them -> guard the ring with a spinlock.

namespace {
constexpr int CAP = CSV_LOG_CAPACITY;
constexpr int LEN = CSV_LOG_LINE_LEN;
constexpr const char *NVS_NS = "csvlog";

char s_lines[CAP][LEN];
int s_head = 0;    // next slot to write
int s_count = 0;   // valid lines
bool s_enabled = false;
uint32_t s_period_ms = CSV_LOG_DEFAULT_PERIOD_MS;
uint32_t s_last_ms = 0;
portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

char s_blob[CAP * LEN];  // NVS staging buffer (global: too big for the stack)
}  // namespace

void csvLogInit() {
  Preferences p;
  if (p.begin(NVS_NS, true)) {
    s_period_ms = p.getUInt("period", CSV_LOG_DEFAULT_PERIOD_MS);
    p.end();
  }
}

void csvLogSetEnabled(bool on) {
  s_enabled = on;
  if (on) {
    s_last_ms = 0;  // record the first sample immediately
  }
}

bool csvLogEnabled() { return s_enabled; }

void csvLogSetPeriod(uint32_t ms) {
  if (ms < 10) ms = 10;
  if (ms > 1000) ms = 1000;
  s_period_ms = ms;
  Preferences p;
  if (p.begin(NVS_NS, false)) {
    p.putUInt("period", ms);
    p.end();
  }
}

uint32_t csvLogPeriod() { return s_period_ms; }

int csvLogCount() {
  portENTER_CRITICAL(&s_mux);
  int count = s_count;
  portEXIT_CRITICAL(&s_mux);
  return count;
}

void csvLogSample(uint32_t t_ms, float pitch, float setpoint,
                  float pwm_left, float pwm_right,
                  float kp, float ki, float kd,
                  float xdot, float lean_sp) {
  if (!s_enabled) return;
  if (t_ms - s_last_ms < s_period_ms) return;
  s_last_ms = t_ms;

  char buf[LEN];
  snprintf(buf, LEN, "%lu,%.2f,%.2f,%.0f,%.0f,%.2f,%.2f,%.2f,%.2f,%.2f",
           (unsigned long)t_ms, pitch, setpoint, pwm_left, pwm_right, kp, ki, kd,
           xdot, lean_sp);

  portENTER_CRITICAL(&s_mux);
  strncpy(s_lines[s_head], buf, LEN - 1);
  s_lines[s_head][LEN - 1] = '\0';
  s_head = (s_head + 1) % CAP;
  if (s_count < CAP) s_count++;
  portEXIT_CRITICAL(&s_mux);
}

void csvLogDump() {
  portENTER_CRITICAL(&s_mux);
  int count = s_count;
  int head = s_head;
  portEXIT_CRITICAL(&s_mux);

  Serial.printf("[LOG] %d lines, oldest first\n", count);
  Serial.println("t_ms,pitch_deg,setpoint_deg,pwm_left,pwm_right,kp,ki,kd,xdot_mps,lean_sp_deg");
  int start = (head - count + CAP) % CAP;
  for (int i = 0; i < count; i++) {
    int idx = (start + i) % CAP;
    portENTER_CRITICAL(&s_mux);
    char line[LEN];
    strncpy(line, s_lines[idx], LEN);
    line[LEN - 1] = '\0';
    portEXIT_CRITICAL(&s_mux);
    Serial.println(line);
  }
  Serial.println("[LOG] end");
}

bool csvLogSaveToNVS() {
  portENTER_CRITICAL(&s_mux);
  int count = s_count;
  int head = s_head;
  portEXIT_CRITICAL(&s_mux);
  if (count == 0) return false;

  int len = 0;
  int start = (head - count + CAP) % CAP;
  for (int i = 0; i < count; i++) {
    int idx = (start + i) % CAP;
    portENTER_CRITICAL(&s_mux);
    int n = strlen(s_lines[idx]);
    if (len + n + 1 < (int)sizeof(s_blob)) {
      memcpy(s_blob + len, s_lines[idx], n);
      len += n;
      s_blob[len++] = '\n';
    }
    portEXIT_CRITICAL(&s_mux);
  }

  Preferences p;
  if (!p.begin(NVS_NS, false)) return false;
  size_t written = p.putBytes("data", s_blob, len);
  p.end();
  return written == (size_t)len;
}

bool csvLogLoadFromNVS() {
  Preferences p;
  if (!p.begin(NVS_NS, true)) return false;
  size_t len = p.getBytesLength("data");
  if (len == 0 || len > sizeof(s_blob)) {
    p.end();
    return false;
  }
  size_t got = p.getBytes("data", s_blob, len);
  p.end();
  if (got != len) return false;

  portENTER_CRITICAL(&s_mux);
  s_head = 0;
  s_count = 0;
  portEXIT_CRITICAL(&s_mux);

  int pos = 0;
  while (pos < (int)len) {
    int end = pos;
    while (end < (int)len && s_blob[end] != '\n') end++;
    int n = end - pos;
    if (n > 0) {
      portENTER_CRITICAL(&s_mux);
      int copy = n < LEN - 1 ? n : LEN - 1;
      memcpy(s_lines[s_head], s_blob + pos, copy);
      s_lines[s_head][copy] = '\0';
      s_head = (s_head + 1) % CAP;
      if (s_count < CAP) s_count++;
      portEXIT_CRITICAL(&s_mux);
    }
    pos = end + 1;
  }
  return true;
}

void csvLogClear() {
  portENTER_CRITICAL(&s_mux);
  s_head = 0;
  s_count = 0;
  portEXIT_CRITICAL(&s_mux);
}
