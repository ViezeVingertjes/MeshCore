#pragma once

#include <Arduino.h>
#include <ESPAsyncWebServer.h>
#include "PushedMetrics.h"

#ifndef PUSH_SERVER_PORT
  #define PUSH_SERVER_PORT  80
#endif

#define MAX_PUSHED_ALERT_LEN  160   // must fit in an alert text message

struct PushedValue {
  char device[PUSHED_DEVICE_NAME_SIZE];
  uint8_t lpp_type;
  float value;
};

struct PushedAlert {
  char text[MAX_PUSHED_ALERT_LEN + 1];
  bool high_pri;
};

// HTTP endpoints for other devices on the LAN to push values and alerts to this node.
// Requests are handled in the web server's own task, so they are only queued here, for the main loop to take.
class PushServer {
  AsyncWebServer _server;
  QueueHandle_t _values, _alerts;
  const char* _token;

  bool checkAuth(AsyncWebServerRequest* request);
  void handleMetrics(AsyncWebServerRequest* request, JsonVariant& json);
  void handleAlert(AsyncWebServerRequest* request, JsonVariant& json);

public:
  PushServer() : _server(PUSH_SERVER_PORT), _values(NULL), _alerts(NULL), _token("") { }
  void begin(const char* token);
  bool nextValue(PushedValue& dest) { return xQueueReceive(_values, &dest, 0) == pdTRUE; }
  bool peekAlert(PushedAlert& dest) { return xQueuePeek(_alerts, &dest, 0) == pdTRUE; }
  void dropAlert() { PushedAlert a; xQueueReceive(_alerts, &a, 0); }
};
