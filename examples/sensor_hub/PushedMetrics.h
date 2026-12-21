#pragma once

#include <Arduino.h>
#include <CayenneLPP.h>
#include <helpers/IdentityStore.h>
#include <helpers/sensors/EnvironmentSensorManager.h>
#include "TimeSeriesData.h"

#ifndef MAX_PUSHED_DEVICES
  #define MAX_PUSHED_DEVICES  16
#endif
#ifndef MAX_PUSHED_READINGS
  #define MAX_PUSHED_READINGS  32
#endif
#ifndef PUSHED_METRICS_FIRST_CHANNEL   // after channel 1 (this node) and the channels on-board sensors can be given
  #define PUSHED_METRICS_FIRST_CHANNEL  (TELEM_CHANNEL_SELF + 1 + EnvironmentSensorManager::MAX_ACTIVE_SENSORS)
#endif
#ifndef PUSHED_METRIC_STALE_SECS
  #define PUSHED_METRIC_STALE_SECS  (15*60)  // stop reporting a value that hasn't been pushed for this long
#endif
#ifndef PUSHED_METRIC_HISTORY_SLOTS
  #define PUSHED_METRIC_HISTORY_SLOTS  (12*24)  // 24 hours worth of history ...
#endif
#ifndef PUSHED_METRIC_HISTORY_SECS
  #define PUSHED_METRIC_HISTORY_SECS  (5*60)    // ... every 5 minutes
#endif

#define PUSHED_DEVICE_NAME_SIZE  24
#define PUSHED_METRIC_BAD_TYPE   0xFF

// Values pushed to this node by other devices. Each device gets its own, persisted, telemetry
// channel, holding one reading per Cayenne LPP type (as channel 1 holds this node's own values).
class PushedMetrics {
  struct Reading {
    uint8_t device;           // index in _devices
    uint8_t lpp_type;
    float value;              // NAN until pushed
    unsigned long updated;    // millis() of last push
    TimeSeriesData* history;  // allocated on first push, then kept
  };
  FILESYSTEM* _fs;
  char _devices[MAX_PUSHED_DEVICES][PUSHED_DEVICE_NAME_SIZE];
  int _num_devices;
  Reading _readings[MAX_PUSHED_READINGS];
  int _num_readings;
  bool _dirty;   // device names changed, need saving

  bool isFresh(const Reading& r, unsigned long now_millis) const;
  uint8_t channelOf(const Reading& r) const { return PUSHED_METRICS_FIRST_CHANNEL + r.device; }

public:
  PushedMetrics();

  static uint8_t parseType(const char* name);   // Cayenne LPP type name -> type, or PUSHED_METRIC_BAD_TYPE
  static const char* typeName(uint8_t lpp_type);
  static bool isValidName(const char* name);
  static bool isInRange(uint8_t lpp_type, float value);   // can the type encode it (false for NAN, inf)

  void load(FILESYSTEM* fs);
  void saveIfDirty();
  int put(const char* device, uint8_t lpp_type, float value, unsigned long now_millis);   // returns channel, or -1 when full
  void clear();
  void addTelemetry(CayenneLPP& telemetry, unsigned long now_millis);
  void recordHistory(mesh::RTCClock* clock, unsigned long now_millis);
  int querySeriesData(mesh::RTCClock* clock, uint32_t start_secs_ago, uint32_t end_secs_ago, MinMaxAvg dest[], int max_num);
  void formatList(char* reply, int reply_size, int start, unsigned long now_millis);
};
