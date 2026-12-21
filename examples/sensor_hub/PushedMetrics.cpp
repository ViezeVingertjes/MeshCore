#include "PushedMetrics.h"
#include <helpers/TxtDataHelpers.h>
#include <helpers/sensors/LPPDataHelpers.h>

#define DEVICES_FILE  "/pushed_devices"

// NOTE: keep in step with addValue()
static const struct {
  const char* name;   // same names as CayenneLPP::getTypeName()
  uint8_t type;
  float min, max;     // what the type can encode
} lpp_types[] = {
  { "digital_in", LPP_DIGITAL_INPUT, 0, 255 }, { "digital_out", LPP_DIGITAL_OUTPUT, 0, 255 },
  { "analog_in", LPP_ANALOG_INPUT, -327.67f, 327.67f }, { "analog_out", LPP_ANALOG_OUTPUT, -327.67f, 327.67f },
  { "generic", LPP_GENERIC_SENSOR, 0, 4294967040.0f }, { "luminosity", LPP_LUMINOSITY, 0, 65535 },
  { "presence", LPP_PRESENCE, 0, 255 }, { "temperature", LPP_TEMPERATURE, -3276.7f, 3276.7f },
  { "humidity", LPP_RELATIVE_HUMIDITY, 0, 127.5f }, { "pressure", LPP_BAROMETRIC_PRESSURE, 0, 6553.5f },
  { "voltage", LPP_VOLTAGE, -327.67f, 327.67f }, { "current", LPP_CURRENT, -32.767f, 32.767f },
  { "frequency", LPP_FREQUENCY, 0, 4294967040.0f }, { "percentage", LPP_PERCENTAGE, 0, 255 },
  { "altitude", LPP_ALTITUDE, -32768, 32767 }, { "power", LPP_POWER, 0, 65535 },
  { "distance", LPP_DISTANCE, 0, 4294967.0f }, { "energy", LPP_ENERGY, 0, 4294967.0f },
  { "direction", LPP_DIRECTION, 0, 65535 }, { "switch", LPP_SWITCH, 0, 255 },
  { "concentration", LPP_CONCENTRATION, 0, 65535 },
};

static void addValue(CayenneLPP& lpp, uint8_t channel, uint8_t type, float value) {
  uint32_t u = value > 0 ? (uint32_t)(value + 0.5f) : 0;   // for the integer types
  float v = value + copysignf(0.5f / LPPData::getMultiplier(type), value);   // CayenneLPP truncates, so round to the nearest step
  switch (type) {
    case LPP_DIGITAL_INPUT: lpp.addDigitalInput(channel, u); break;
    case LPP_DIGITAL_OUTPUT: lpp.addDigitalOutput(channel, u); break;
    case LPP_ANALOG_INPUT: lpp.addAnalogInput(channel, v); break;
    case LPP_ANALOG_OUTPUT: lpp.addAnalogOutput(channel, v); break;
    case LPP_GENERIC_SENSOR: lpp.addGenericSensor(channel, v); break;
    case LPP_LUMINOSITY: lpp.addLuminosity(channel, u); break;
    case LPP_PRESENCE: lpp.addPresence(channel, u); break;
    case LPP_TEMPERATURE: lpp.addTemperature(channel, v); break;
    case LPP_RELATIVE_HUMIDITY: lpp.addRelativeHumidity(channel, v); break;
    case LPP_BAROMETRIC_PRESSURE: lpp.addBarometricPressure(channel, v); break;
    case LPP_VOLTAGE: lpp.addVoltage(channel, v); break;
    case LPP_CURRENT: lpp.addCurrent(channel, v); break;
    case LPP_FREQUENCY: lpp.addFrequency(channel, u); break;
    case LPP_PERCENTAGE: lpp.addPercentage(channel, u); break;
    case LPP_ALTITUDE: lpp.addAltitude(channel, v); break;
    case LPP_POWER: lpp.addPower(channel, v); break;
    case LPP_DISTANCE: lpp.addDistance(channel, v); break;
    case LPP_ENERGY: lpp.addEnergy(channel, v); break;
    case LPP_DIRECTION: lpp.addDirection(channel, v); break;
    case LPP_SWITCH: lpp.addSwitch(channel, u); break;
    case LPP_CONCENTRATION: lpp.addConcentration(channel, u); break;
  }
}

PushedMetrics::PushedMetrics() : _fs(NULL), _num_devices(0), _num_readings(0), _dirty(false) {
  memset(_devices, 0, sizeof(_devices));
  memset(_readings, 0, sizeof(_readings));
}

uint8_t PushedMetrics::parseType(const char* name) {
  for (size_t i = 0; i < sizeof(lpp_types) / sizeof(lpp_types[0]); i++) {
    if (strcmp(name, lpp_types[i].name) == 0) return lpp_types[i].type;
  }
  return PUSHED_METRIC_BAD_TYPE;
}

const char* PushedMetrics::typeName(uint8_t lpp_type) {
  for (size_t i = 0; i < sizeof(lpp_types) / sizeof(lpp_types[0]); i++) {
    if (lpp_types[i].type == lpp_type) return lpp_types[i].name;
  }
  return "?";
}

bool PushedMetrics::isInRange(uint8_t lpp_type, float value) {
  for (size_t i = 0; i < sizeof(lpp_types) / sizeof(lpp_types[0]); i++) {
    if (lpp_types[i].type == lpp_type) return value >= lpp_types[i].min && value <= lpp_types[i].max;   // false for NAN
  }
  return false;
}

bool PushedMetrics::isValidName(const char* name) {
  size_t len = strlen(name);
  if (len == 0 || len >= PUSHED_DEVICE_NAME_SIZE) return false;
  for (size_t i = 0; i < len; i++) {
    if (name[i] <= ' ' || name[i] > '~' || name[i] == '=') return false;   // printable ASCII, no spaces (for the CLI listing)
  }
  return true;
}

bool PushedMetrics::isFresh(const Reading& r, unsigned long now_millis) const {
  return !isnan(r.value) && now_millis - r.updated < PUSHED_METRIC_STALE_SECS * 1000UL;
}

void PushedMetrics::load(FILESYSTEM* fs) {
  _fs = fs;
  _num_devices = 0;
  if (!_fs->exists(DEVICES_FILE)) return;

  File file = _fs->open(DEVICES_FILE);
  if (file) {
    while (_num_devices < MAX_PUSHED_DEVICES && file.read((uint8_t *) _devices[_num_devices], PUSHED_DEVICE_NAME_SIZE) == PUSHED_DEVICE_NAME_SIZE) {
      _devices[_num_devices][PUSHED_DEVICE_NAME_SIZE - 1] = 0;
      _num_devices++;
    }
    file.close();
  }
}

void PushedMetrics::saveIfDirty() {
  if (!_dirty || _fs == NULL) return;
  _dirty = false;

  File file = _fs->open(DEVICES_FILE, "w", true);
  if (file) {
    file.write((const uint8_t *) _devices, _num_devices * PUSHED_DEVICE_NAME_SIZE);
    file.close();
  }
}

int PushedMetrics::put(const char* device, uint8_t lpp_type, float value, unsigned long now_millis) {
  int d = 0;
  while (d < _num_devices && strcmp(_devices[d], device) != 0) d++;
  int i = 0;
  while (i < _num_readings && !(_readings[i].device == d && _readings[i].lpp_type == lpp_type)) i++;

  if (i == _num_readings && _num_readings >= MAX_PUSHED_READINGS) return -1;
  if (d == _num_devices) {   // new device, give it the next channel
    if (_num_devices >= MAX_PUSHED_DEVICES) return -1;
    StrHelper::strncpy(_devices[d], device, PUSHED_DEVICE_NAME_SIZE);
    _num_devices++;
    _dirty = true;
  }
  if (i == _num_readings) {   // new reading for this device (re-uses a history buffer left by clear())
    _readings[i].device = d;
    _readings[i].lpp_type = lpp_type;
    _num_readings++;
  }
  _readings[i].value = value;
  _readings[i].updated = now_millis;
  return PUSHED_METRICS_FIRST_CHANNEL + d;
}

void PushedMetrics::clear() {
  for (int i = 0; i < _num_readings; i++) {
    if (_readings[i].history) _readings[i].history->reset();   // kept, for re-use
    _readings[i].value = NAN;
  }
  _num_readings = 0;
  _num_devices = 0;
  _dirty = true;
}

void PushedMetrics::addTelemetry(CayenneLPP& telemetry, unsigned long now_millis) {
  for (int i = 0; i < _num_readings; i++) {
    if (isFresh(_readings[i], now_millis)) {   // values that don't fit in the packet are left out
      addValue(telemetry, channelOf(_readings[i]), _readings[i].lpp_type, _readings[i].value);
    }
  }
}

void PushedMetrics::recordHistory(mesh::RTCClock* clock, unsigned long now_millis) {
  for (int i = 0; i < _num_readings; i++) {
    Reading& r = _readings[i];
    bool fresh = isFresh(r, now_millis);
    if (!fresh) r.value = NAN;   // so it can't look fresh again when millis() wraps
    if (r.history == NULL && fresh) {
      r.history = new TimeSeriesData(PUSHED_METRIC_HISTORY_SLOTS, PUSHED_METRIC_HISTORY_SECS);
    }
    if (r.history) r.history->recordData(clock, fresh ? r.value : NAN);
  }
}

int PushedMetrics::querySeriesData(mesh::RTCClock* clock, uint32_t start_secs_ago, uint32_t end_secs_ago, MinMaxAvg dest[], int max_num) {
  int n = 0;
  for (int i = 0; i < _num_readings && n < max_num; i++) {
    if (_readings[i].history == NULL) continue;
    _readings[i].history->calcMinMaxAvg(clock, start_secs_ago, end_secs_ago, &dest[n], channelOf(_readings[i]), _readings[i].lpp_type);
    if (!isnan(dest[n]._avg)) n++;   // skip when no data in this time range
  }
  return n;
}

// up to 3 decimals, without trailing zeros (as clients show them)
static void formatValue(char* dest, size_t size, float value) {
  int len = snprintf(dest, size, "%.3f", value);
  while (len > 0 && dest[len - 1] == '0') dest[--len] = 0;
  if (len > 0 && dest[len - 1] == '.') dest[--len] = 0;
}

// one line per device: "{channel} {device} {type}={value} ...", stale values as '-'
void PushedMetrics::formatList(char* reply, int reply_size, int start, unsigned long now_millis) {
  int len = 0;
  reply[0] = 0;
  start = max(start, 0);
  for (int d = start; d < _num_devices; d++) {
    int line_start = len;
    int n = snprintf(&reply[len], reply_size - len, "%s%d %s", len ? "\n" : "", PUSHED_METRICS_FIRST_CHANNEL + d, _devices[d]);
    for (int i = 0; i < _num_readings && len + n < reply_size; i++) {
      const Reading& r = _readings[i];
      if (r.device != d) continue;
      len += n;
      char value[16] = "-";
      if (isFresh(r, now_millis)) formatValue(value, sizeof(value), r.value);
      n = snprintf(&reply[len], reply_size - len, " %s=%s", typeName(r.lpp_type), value);
    }
    if (len + n >= reply_size) {   // device didn't fit, it (and the rest) can be listed with 'metrics {start}'
      reply[line_start] = 0;
      len = line_start;
      break;
    }
    len += n;
  }
  if (len == 0 && _num_devices > 0 && start < _num_devices) snprintf(reply, reply_size, "%d %s (too long to list)", PUSHED_METRICS_FIRST_CHANNEL + start, _devices[start]);
  else if (len == 0) strcpy(reply, "(none)");
}
