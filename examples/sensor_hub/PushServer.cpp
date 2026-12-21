#include "PushServer.h"
#include <AsyncJson.h>
#include <helpers/TxtDataHelpers.h>
#include <helpers/UTF8Helpers.h>

#define VALUES_QUEUE_SIZE  32
#define ALERTS_QUEUE_SIZE   2

void PushServer::begin(const char* token) {
  _token = token;
  _values = xQueueCreate(VALUES_QUEUE_SIZE, sizeof(PushedValue));
  _alerts = xQueueCreate(ALERTS_QUEUE_SIZE, sizeof(PushedAlert));

  auto metrics = new AsyncCallbackJsonWebHandler("/api/metrics", [this](AsyncWebServerRequest* request, JsonVariant& json) {
    if (checkAuth(request)) handleMetrics(request, json);
  });
  metrics->setMethod(HTTP_POST);
  metrics->setMaxContentLength(VALUES_QUEUE_SIZE * 64);   // a full queue's worth of values
  _server.addHandler(metrics);

  auto alert = new AsyncCallbackJsonWebHandler("/api/alert", [this](AsyncWebServerRequest* request, JsonVariant& json) {
    if (checkAuth(request)) handleAlert(request, json);
  });
  alert->setMethod(HTTP_POST);
  alert->setMaxContentLength(512);
  _server.addHandler(alert);

  _server.begin();
}

bool PushServer::checkAuth(AsyncWebServerRequest* request) {
  if (_token[0] == 0) return true;   // no token configured

  const AsyncWebHeader* auth = request->getHeader("Authorization");
  if (auth && auth->value().startsWith("Bearer ")) {
    const char* given = auth->value().c_str() + 7;
    size_t len = strlen(_token);
    uint8_t diff = strlen(given) != len;
    for (size_t i = 0; i < len && given[i]; i++) diff |= given[i] ^ _token[i];   // constant time compare
    if (diff == 0) return true;
  }

  request->send(401, "text/plain", "Err - unauthorized");
  return false;
}

// body: {"device":"livingroom","type":"temperature","value":21.4}, or an array of these
void PushServer::handleMetrics(AsyncWebServerRequest* request, JsonVariant& json) {
  JsonDocument single;
  JsonArray items;
  if (json.is<JsonArray>()) {
    items = json.as<JsonArray>();
  } else {
    items = single.to<JsonArray>();
    items.add(json);
  }
  if (items.size() > uxQueueSpacesAvailable(_values)) {
    request->send(503, "text/plain", "Err - busy, try again");
    return;
  }

  // check all of them first, so a request is taken whole, or not at all
  for (JsonVariant item : items) {
    if (!PushedMetrics::isValidName(item["device"] | "")) {
      request->send(400, "text/plain", "Err - bad device");
      return;
    }
    uint8_t type = PushedMetrics::parseType(item["type"] | "");
    if (type == PUSHED_METRIC_BAD_TYPE) {
      request->send(400, "text/plain", "Err - unknown type");
      return;
    }
    if (!(item["value"].is<float>() || item["value"].is<bool>()) || !PushedMetrics::isInRange(type, item["value"].as<float>())) {
      request->send(400, "text/plain", "Err - bad value");
      return;
    }
  }
  for (JsonVariant item : items) {
    PushedValue v;
    StrHelper::strncpy(v.device, item["device"], sizeof(v.device));
    v.lpp_type = PushedMetrics::parseType(item["type"]);
    v.value = item["value"].as<float>();   // true/false -> 1/0
    xQueueSend(_values, &v, 0);
  }
  request->send(202, "text/plain", "OK");   // values are taken by the main loop
}

// body: {"text":"Front door opened","priority":"high"}, priority is "low" by default
void PushServer::handleAlert(AsyncWebServerRequest* request, JsonVariant& json) {
  const char* text = json["text"] | "";
  size_t len = mesh::validUtf8PrefixLength(text, MAX_PUSHED_ALERT_LEN);   // trim to fit, without splitting a character
  if (len == 0 || !mesh::isValidUtf8TextAndPadding((const uint8_t *) text, len)) {   // what companions accept as a message
    request->send(400, "text/plain", "Err - bad text");
    return;
  }
  PushedAlert alert;
  memcpy(alert.text, text, len);
  alert.text[len] = 0;
  alert.high_pri = strcmp(json["priority"] | "low", "high") == 0;

  if (xQueueSend(_alerts, &alert, 0) == pdTRUE) {
    request->send(202, "text/plain", "OK");   // sent by the main loop, after the previous alert of this priority
  } else {
    request->send(503, "text/plain", "Err - busy, try again");
  }
}
