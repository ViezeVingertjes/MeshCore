#include <Arduino.h>   // needed for PlatformIO
#include <WiFi.h>
#include <esp_sntp.h>
#include "SensorMesh.h"
#include "PushServer.h"

#ifdef ENABLE_ESP_MDNS
  #include <ESPmDNS.h>
#endif

#ifndef ESP32
  #error "sensor_hub needs an ESP32 (WiFi)"
#endif
#ifndef WIFI_SSID
  #define WIFI_SSID ""
#endif
#ifndef WIFI_PWD
  #define WIFI_PWD ""
#endif
#ifndef WIFI_RETRY_INTERVAL
  #define WIFI_RETRY_INTERVAL 10000   // millis between reconnect attempts
#endif
#ifndef PUSH_API_TOKEN
  #define PUSH_API_TOKEN ""   // if set, pushes need header 'Authorization: Bearer {token}'
#endif
#ifndef NTP_SERVER
  #define NTP_SERVER "pool.ntp.org"
#endif

#define MAX_CLI_REPLY_LEN  150   // what fits in a CLI reply, both on serial and over the mesh

PushServer push_server;

class MyMesh : public SensorMesh {
public:
  MyMesh(mesh::MainBoard& board, mesh::Radio& radio, mesh::MillisecondClock& ms, mesh::RNG& rng, mesh::RTCClock& rtc, mesh::MeshTables& tables)
     : SensorMesh(board, radio, ms, rng, rtc, tables), 
       battery_data(12*24, 5*60)    // 24 hours worth of battery data, every 5 minutes
  {
  }

  void begin(FILESYSTEM* fs) {
    SensorMesh::begin(fs);
    pushed.load(fs);
  }

  void loop() {
    SensorMesh::loop();

    // take what other devices pushed (queued by push_server)
    PushedValue v;
    while (push_server.nextValue(v)) {
      if (pushed.put(v.device, v.lpp_type, v.value, millis()) < 0) {
        MESH_DEBUG_PRINTLN("pushed value dropped: %s (table full)", v.device);
      }
    }
    PushedAlert a;
    if (push_server.peekAlert(a)) {
      Trigger& t = a.high_pri ? pushed_alert_hi : pushed_alert_lo;
      if (!isAlertQueued(t)) {   // else wait until the previous alert of this priority has been sent
        alertIf(false, t, LOW_PRI_ALERT, "");   // re-arm
        alertIf(true, t, a.high_pri ? HIGH_PRI_ALERT : LOW_PRI_ALERT, a.text);
        push_server.dropAlert();
      }
    }
    pushed.saveIfDirty();
  }

protected:
  Trigger low_batt, critical_batt;
  Trigger pushed_alert_lo, pushed_alert_hi;
  TimeSeriesData battery_data;
  PushedMetrics pushed;

  void onSensorDataRead() override {
    float batt_voltage = getVoltage(TELEM_CHANNEL_SELF);   // 0 when the board can't measure its battery

    if (batt_voltage > 0) {
      battery_data.recordData(getRTCClock(), batt_voltage);   // record battery
      alertIf(batt_voltage < 3.4f, critical_batt, HIGH_PRI_ALERT, "Battery is critical!");
      alertIf(batt_voltage < 3.6f, low_batt, LOW_PRI_ALERT, "Battery is low");
    }

    pushed.recordHistory(getRTCClock(), millis());
  }

  void onCollectTelemetry(uint8_t perm_mask, CayenneLPP& telemetry) override {
    if (perm_mask & TELEM_PERM_ENVIRONMENT) {
      pushed.addTelemetry(telemetry, millis());
    }
  }

  int querySeriesData(uint32_t start_secs_ago, uint32_t end_secs_ago, MinMaxAvg dest[], int max_num) override {
    battery_data.calcMinMaxAvg(getRTCClock(), start_secs_ago, end_secs_ago, &dest[0], TELEM_CHANNEL_SELF, LPP_VOLTAGE);
    return 1 + pushed.querySeriesData(getRTCClock(), start_secs_ago, end_secs_ago, &dest[1], max_num - 1);
  }

  bool handleCustomCommand(uint32_t sender_timestamp, char* command, char* reply) override {
    if (strcmp(command, "metrics clear") == 0) {   // forget all pushing devices (and their channels)
      pushed.clear();
      strcpy(reply, "OK");
      return true;
    }
    if (strcmp(command, "metrics") == 0 || memcmp(command, "metrics ", 8) == 0) {   // metrics {start}: list channel, device, type=value
      pushed.formatList(reply, MAX_CLI_REPLY_LEN, command[7] ? atoi(&command[8]) : 0, millis());
      return true;
    }
    return false;  // not handled
  }
};

StdRNG fast_rng;
SimpleMeshTables tables;

MyMesh the_mesh(board, radio_driver, *new ArduinoMillis(), fast_rng, rtc_clock, tables);

static bool wifi_needs_reconnect = false;
static unsigned long last_wifi_reconnect_attempt = 0;

void halt() {
  while (1) ;
}

static char command[160];

void setup() {
  Serial.begin(115200);
  delay(1000);

  board.begin();

#ifdef HAS_EXTERNAL_WATCHDOG
  external_watchdog.begin();
#endif

#ifdef DISPLAY_CLASS
  if (display.begin()) {
    display.startFrame();
    display.print("Please wait...");
    display.endFrame();
  }
#endif

  if (!radio_init()) { halt(); }

  fast_rng.begin(radio_driver.getRngSeed());

  SPIFFS.begin(true);
  FILESYSTEM* fs = &SPIFFS;
  IdentityStore store(SPIFFS, "/identity");
  if (!store.load("_main", the_mesh.self_id)) {
    MESH_DEBUG_PRINTLN("Generating new keypair");
    the_mesh.self_id = radio_new_identity();   // create new random identity
    int count = 0;
    while (count < 10 && (the_mesh.self_id.pub_key[0] == 0x00 || the_mesh.self_id.pub_key[0] == 0xFF)) {  // reserved id hashes
      the_mesh.self_id = radio_new_identity(); count++;
    }
    store.save("_main", the_mesh.self_id);
  }

  Serial.print("Sensor ID: ");
  mesh::Utils::printHex(Serial, the_mesh.self_id.pub_key, PUB_KEY_SIZE); Serial.println();

  command[0] = 0;

  sensors.begin();

  the_mesh.begin(fs);

  // join the WiFi network, so other devices can push values to this node
  board.setInhibitSleep(true);   // prevent sleep when WiFi is active
  WiFi.setAutoReconnect(true);
  WiFi.onEvent([](WiFiEvent_t event, WiFiEventInfo_t info) {
    if (event == ARDUINO_EVENT_WIFI_STA_DISCONNECTED) {
      wifi_needs_reconnect = true;
    } else if (event == ARDUINO_EVENT_WIFI_STA_GOT_IP) {
      wifi_needs_reconnect = false;
    }
  });
  WiFi.begin(WIFI_SSID, WIFI_PWD);
  configTime(0, 0, NTP_SERVER);   // the clock is set from NTP, once synced
  push_server.begin(PUSH_API_TOKEN);

#ifdef ENABLE_ESP_MDNS
  // "meshcore_" prefix + sanitized node name, capped at 63 chars (max DNS label length)
  char mdnsName[64];
  StrHelper::toHostName(mdnsName, sizeof(mdnsName), "meshcore_", the_mesh.getNodeName());
  if (MDNS.begin(mdnsName)) {
    MDNS.addService("http", "tcp", PUSH_SERVER_PORT);
  } else {
    MESH_DEBUG_PRINTLN("mDNS failed to start!");
  }
#endif

#ifdef DISPLAY_CLASS
  ui_task.begin(the_mesh.getNodePrefs(), FIRMWARE_BUILD_DATE, FIRMWARE_VERSION, "< Sensor Hub >");
#endif

  // send out initial zero hop Advertisement to the mesh
#if ENABLE_ADVERT_ON_BOOT == 1
  the_mesh.sendSelfAdvertisement(16000, false);
#endif
}

void loop() {
  int len = strlen(command);
  // `command` must stay NUL-terminated within its bounds. If it ever isn't,
  // strlen() above can return >= sizeof(command) and the loop below would then
  // index past the buffer, so clamp defensively.
  if (len >= (int)sizeof(command)) {
    command[0] = 0;
    len = 0;
  }
  while (Serial.available() && len < sizeof(command)-1) {
    char c = Serial.read();
    if (c != '\n') {
      command[len++] = c;
      command[len] = 0;
    }
    Serial.print(c);
  }
  if (len == sizeof(command)-1) {  // buffer full: treat as a completed line
    command[sizeof(command)-2] = '\r';  // place end-of-line marker inside the buffer
    command[sizeof(command)-1] = 0;     // keep the buffer NUL-terminated
  }

  if (len > 0 && command[len - 1] == '\r') {  // received complete line
    command[len - 1] = 0;  // replace newline with C string null terminator
    char reply[160];
    the_mesh.handleCommand(NULL, 0, command, reply);  // NOTE: there is no sender_timestamp via serial!
    if (reply[0]) {
      Serial.print("  -> "); Serial.println(reply);
    }

    command[0] = 0;  // reset command buffer
  }

  if (wifi_needs_reconnect && millis() - last_wifi_reconnect_attempt > WIFI_RETRY_INTERVAL) {
    WiFi.disconnect();
    WiFi.reconnect();
    last_wifi_reconnect_attempt = millis();
  }
  if (sntp_get_sync_status() == SNTP_SYNC_STATUS_COMPLETED) {   // NTP has just set the time
    rtc_clock.setCurrentTime(time(NULL));   // also sets an RTC chip, if any
  }

  board.loop();   // let the board feed its watchdog, run periodic housekeeping

  the_mesh.loop();
  sensors.loop();
#ifdef DISPLAY_CLASS
  ui_task.loop();
#endif
  rtc_clock.tick();
#ifdef HAS_EXTERNAL_WATCHDOG
  external_watchdog.loop();
#endif
}
