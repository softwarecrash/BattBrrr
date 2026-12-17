#include "MqttBridge.h"

#include <ArduinoJson.h>

#include "HeaterController.h"
#include "PidAutotune.h"
#include "StatusPayload.h"
#include "TempManager.h"

namespace {
constexpr uint32_t kReconnectIntervalMs = 3000;

void publishJsonFlat(PubSubClient& client, const String& rootTopic, JsonVariant v, const String& path = String()) {
  if (v.is<JsonObject>()) {
    JsonObject obj = v.as<JsonObject>();
    for (JsonPair kv : obj) {
      String next = path.length() ? (path + "/" + kv.key().c_str()) : String(kv.key().c_str());
      publishJsonFlat(client, rootTopic, kv.value(), next);
    }
    return;
  }
  if (v.is<JsonArray>()) {
    JsonArray arr = v.as<JsonArray>();
    for (size_t i = 0; i < arr.size(); ++i) {
      String next = path.length() ? (path + "/" + String(i)) : String(i);
      publishJsonFlat(client, rootTopic, arr[i], next);
    }
    return;
  }

  String payload;
  if (v.is<const char*>()) {
    payload = v.as<const char*>();
  } else {
    serializeJson(v, payload);
  }

  String topic = rootTopic;
  if (path.length()) {
    topic += "/";
    topic += path;
  }
  client.publish(topic.c_str(), payload.c_str());
}
}  // namespace

MqttBridge::MqttBridge()
  : _settings(nullptr),
    _controller(nullptr),
    _temps(nullptr),
    _autotune(nullptr),
    _client(_net),
    _enabled(false),
    _port(1883),
    _keepaliveS(30),
    _publishIntervalS(5),
    _bmsEnable(false),
    _bmsTimeoutS(60),
    _lastConnectAttemptMs(0),
    _lastConnectedMs(0),
    _lastDisconnectMs(0),
    _lastPublishMs(0),
    _lastRxMs(0),
    _bmsModeValid(false),
    _bmsMode(ControlMode::IDLE),
    _bmsTempValid(false),
    _bmsTempC(NAN),
    _lastBmsStateUpdateMs(0),
    _lastBmsTempUpdateMs(0),
    _lastFaultReportedMs(0),
    _lastAutotuneResultId(0) {}

void MqttBridge::begin(Settings& settings, HeaterController& controller, TempManager& temps) {
  _settings = &settings;
  _controller = &controller;
  _temps = &temps;
  applySettings(settings);
  _client.setBufferSize(1024);
  _client.setCallback([this](char* topic, uint8_t* payload, unsigned int length) {
    handleMessage(topic, payload, length);
  });
}

void MqttBridge::setAutotune(PidAutotune* autotune) {
  _autotune = autotune;
}

void MqttBridge::disconnectWithStatus() {
  if (!_client.connected()) return;
  // A clean MQTT disconnect cancels the will. Keep it armed if publishing fails.
  if (_client.publish(buildTopic("alive").c_str(), "false", true)) {
    _client.disconnect();
  } else {
    _net.stop();
  }
}

void MqttBridge::applySettings(Settings& settings) {
  // Publish on the old topic before replacing the broker or base topic.
  disconnectWithStatus();
  _enabled = settings.get.mqttEnable();
  _host = settings.get.mqttHost();
  _port = settings.get.mqttPort();
  _user = settings.get.mqttUser();
  _pass = settings.get.mqttPass();
  _clientId = settings.get.mqttClientId();
  _baseTopic = normalizeBaseTopic(settings.get.mqttBaseTopic());
  _keepaliveS = settings.get.mqttKeepaliveS();
  _publishIntervalS = settings.get.mqttPublishS();

  _mqttTempTopic = settings.get.mqttTempEnable() ? String(settings.get.mqttTempTopic()) : String();
  // Never feed our own published telemetry back into temperature control.
  const auto ownTopic = [&](const char* suffix) {
    const String root = buildTopic(suffix);
    return _mqttTempTopic == root || _mqttTempTopic.startsWith(root + "/");
  };
  if (ownTopic("heater/state") || ownTopic("heater/autotune") || ownTopic("heater/event")) {
    _mqttTempTopic = "";
  }
  _mqttTempPath = settings.get.mqttTempPath();
  _mqttTempTimeoutMs = settings.get.mqttTempAgeS() * 1000UL;
  _mqttTempC = NAN;
  _mqttTempMs = 0;
  _client.setSocketTimeout(_mqttTempTopic.length() ? 1 : MQTT_SOCKET_TIMEOUT);

  _bmsEnable = settings.get.bmsEnable();
  _bmsHeatTopic = settings.get.bmsHeatTopic();
  _bmsHeatPath = settings.get.bmsHeatPath();
  _bmsHeatOn = settings.get.bmsHeatOn();
  _bmsHeatOff = settings.get.bmsHeatOff();
  _heatAllowed = false;
  _bmsStateTopic = settings.get.bmsStateTopic();
  _bmsTempTopic = settings.get.bmsTempTopic();
  _bmsStatePath = settings.get.bmsStatePath();
  _bmsTempPath = settings.get.bmsTempPath();
  _bmsTimeoutS = settings.get.bmsTimeoutS();

  if (_enabled && _host.length()) {
    _client.setServer(_host.c_str(), _port);
    _client.setKeepAlive(_keepaliveS);
  }
}

void MqttBridge::loop(uint32_t nowMs) {
  if (!_enabled || !_host.length()) {
    disconnectWithStatus();
    return;
  }

  if (WiFi.status() != WL_CONNECTED) {
    _mqttTempC = NAN;
    return;
  }

  if (!_client.connected()) {
    // Let the controller switch off before a potentially blocking reconnect.
    if (isfinite(_mqttTempC)) {
      _mqttTempC = NAN;
      return;
    }
    if (_lastConnectedMs != 0 && _lastDisconnectMs == 0) {
      _lastDisconnectMs = nowMs;
    }
    connectIfNeeded(nowMs);
  } else {
    _lastDisconnectMs = 0;
    _net.header = -1;
    if (!_client.loop()) _mqttTempC = NAN;
  }

  publishState(nowMs);
}

void MqttBridge::connectIfNeeded(uint32_t nowMs) {
  if (_client.connected()) return;
  if (_lastConnectAttemptMs != 0 && (nowMs - _lastConnectAttemptMs) < kReconnectIntervalMs) return;
  _lastConnectAttemptMs = nowMs;

  String cid = _clientId;
  if (!cid.length()) {
    cid = "battbrrr-" + String((uint32_t)ESP.getEfuseMac(), HEX);
  }

  const String aliveTopic = buildTopic("alive");
  const bool ok = _client.connect(cid.c_str(),
                                  _user.length() ? _user.c_str() : nullptr,
                                  _user.length() ? _pass.c_str() : nullptr,
                                  aliveTopic.c_str(), 1, true, "false");

  if (ok) {
    _client.publish(aliveTopic.c_str(), "true", true);
    _lastConnectedMs = nowMs;
    _lastDisconnectMs = 0;
    subscribeTopics();
  } else {
    if (_lastDisconnectMs == 0) _lastDisconnectMs = nowMs;
  }
}

void MqttBridge::subscribeTopics() {
  if (!_client.connected()) return;
  _client.subscribe(buildTopic("heater/cmd/enable").c_str());
  _client.subscribe(buildTopic("heater/cmd/mode").c_str());
  _client.subscribe(buildTopic("heater/cmd/target_idle").c_str());
  _client.subscribe(buildTopic("heater/cmd/target_charge").c_str());
  _client.subscribe(buildTopic("heater/cmd/target_discharge").c_str());
  _client.subscribe(buildTopic("heater/cmd/target_frost").c_str());
  _client.subscribe(buildTopic("heater/cmd/max_temp").c_str());
  _client.subscribe(buildTopic("heater/cmd/max_output").c_str());
  _client.subscribe(buildTopic("heater/cmd/reset_fault").c_str());
  _client.subscribe(buildTopic("heater/cmd/output_test").c_str());
  _client.subscribe(buildTopic("heater/cmd/autotune_start").c_str());
  _client.subscribe(buildTopic("heater/cmd/autotune_abort").c_str());
  _client.subscribe(buildTopic("heater/cmd/autotune_commit").c_str());

  if (_mqttTempTopic.length()) _client.subscribe(_mqttTempTopic.c_str());
  if (_bmsEnable && _bmsHeatTopic.length()) {
    _client.subscribe(_bmsHeatTopic.c_str());
  }
  if (_bmsEnable && _bmsStateTopic.length()) {
    _client.subscribe(_bmsStateTopic.c_str());
  }
  if (_bmsEnable && _bmsTempTopic.length()) {
    _client.subscribe(_bmsTempTopic.c_str());
  }
}

void MqttBridge::publishState(uint32_t nowMs) {
  if (!_client.connected()) return;
  if (_publishIntervalS == 0) return;
  if (_lastPublishMs != 0 && (nowMs - _lastPublishMs) < (_publishIntervalS * 1000UL)) return;

  _client.publish(buildTopic("alive").c_str(), "true", true);
  StatusContext ctx = { _settings, _temps, _controller, this, nullptr, _autotune };
  String payload = buildStatusJson(ctx);
  _client.publish(buildTopic("heater/state").c_str(), payload.c_str());
  JsonDocument doc;
  if (!deserializeJson(doc, payload)) {
    publishJsonFlat(_client, buildTopic("heater/state"), doc.as<JsonVariant>());
  }
  _lastPublishMs = nowMs;

  if (_controller) {
    const uint32_t lastFaultMs = _controller->lastFaultMs();
    if (lastFaultMs != 0 && lastFaultMs != _lastFaultReportedMs) {
      _lastFaultReportedMs = lastFaultMs;
      String detail = faultCodeToString(_controller->lastFault());
      publishEvent("fault", detail);
    }
  }

  if (_autotune) {
    const String atState = _autotune->buildMqttStateJson();
    const String atProgress = _autotune->buildMqttProgressJson();
    _client.publish(buildTopic("heater/autotune/state").c_str(), atState.c_str());
    _client.publish(buildTopic("heater/autotune/progress").c_str(), atProgress.c_str());
    JsonDocument atDoc;
    if (!deserializeJson(atDoc, atState)) {
      publishJsonFlat(_client, buildTopic("heater/autotune/state"), atDoc.as<JsonVariant>());
    }
    atDoc.clear();
    if (!deserializeJson(atDoc, atProgress)) {
      publishJsonFlat(_client, buildTopic("heater/autotune/progress"), atDoc.as<JsonVariant>());
    }
    const uint32_t rid = _autotune->resultId();
    if (rid != _lastAutotuneResultId) {
      _lastAutotuneResultId = rid;
      const String atResult = _autotune->buildMqttResultJson();
      _client.publish(buildTopic("heater/autotune/result").c_str(), atResult.c_str());
      atDoc.clear();
      if (!deserializeJson(atDoc, atResult)) {
        publishJsonFlat(_client, buildTopic("heater/autotune/result"), atDoc.as<JsonVariant>());
      }
    }
  }
}

String MqttBridge::buildTopic(const char* suffix) const {
  if (!_baseTopic.length()) return String(suffix);
  return _baseTopic + "/" + suffix;
}

String MqttBridge::normalizeBaseTopic(const String& base) const {
  String out = base;
  out.trim();
  while (out.endsWith("/")) {
    out.remove(out.length() - 1);
  }
  while (out.startsWith("/")) {
    out.remove(0, 1);
  }
  return out;
}

void MqttBridge::handleMessage(char* topic, uint8_t* payload, unsigned int length) {
  _lastRxMs = millis();
  String topicStr = topic;
  String payloadStr;
  payloadStr.reserve(length + 1);
  for (unsigned int i = 0; i < length; ++i) {
    payloadStr += static_cast<char>(payload[i]);
  }
  payloadStr.trim();

  const bool tempMessage = _mqttTempTopic.length() && topicStr == _mqttTempTopic;
  if (tempMessage && livePublish()) {
    String value;
    const bool found = extractJsonPath(payloadStr, _mqttTempPath, &value);
    value.trim();
    char* end = nullptr;
    const float temp = strtof(value.c_str(), &end);
    _mqttTempC = NAN;
    if (found && value.length() && end == value.c_str() + value.length() &&
        isfinite(temp) && temp >= -55.0f && temp <= 125.0f) {
      _mqttTempC = temp;
      _mqttTempMs = millis();
    }
  }

  const bool heatMessage = _bmsEnable && topicStr == _bmsHeatTopic;
  if (heatMessage) {
    String value;
    const bool found = extractJsonPath(payloadStr, _bmsHeatPath, &value);
    value.trim();
    char* end = nullptr;
    const float reading = strtof(value.c_str(), &end);
    const uint32_t received = millis();
    const bool fresh = received - _lastHeatMs <= _bmsTimeoutS * 1000UL;
    if (!found || !value.length() || end != value.c_str() + value.length() ||
        !isfinite(reading) || !(_bmsHeatOn > _bmsHeatOff)) {
      _heatAllowed = false;
    } else {
      _heatAllowed = reading >= _bmsHeatOn || (fresh && _heatAllowed && reading > _bmsHeatOff);
      _lastHeatMs = received;
    }
  }

  if (_bmsEnable && topicStr == _bmsStateTopic) {
    String extracted;
    if (extractJsonPath(payloadStr, _bmsStatePath, &extracted)) {
      ControlMode mode = modeFromPayload(extracted);
      const bool allowedBmsMode = (mode == ControlMode::IDLE) ||
                                  (mode == ControlMode::CHARGE) ||
                                  (mode == ControlMode::DISCHARGE) ||
                                  (mode == ControlMode::FROST_PROTECT);
      if (allowedBmsMode) {
        _bmsMode = mode;
        _bmsModeValid = true;
        _lastBmsStateUpdateMs = millis();
      } else if (mode == ControlMode::FAULT) {
        _bmsModeValid = false;
      }
    }
  }

  if (_bmsEnable && topicStr == _bmsTempTopic) {
    String extracted;
    if (extractJsonPath(payloadStr, _bmsTempPath, &extracted)) {
      float temp = NAN;
      if (parseFloat(extracted, &temp)) {
        _bmsTempC = temp;
        _bmsTempValid = true;
        _lastBmsTempUpdateMs = millis();
      } else {
        _bmsTempValid = false;
      }
    }
    return;
  }

  if (tempMessage || heatMessage || (_bmsEnable && topicStr == _bmsStateTopic)) return;
  if (!_controller || !_settings) return;

  if (topicStr == buildTopic("heater/cmd/enable")) {
    bool val = false;
    if (parseBool(payloadStr, &val)) {
      _settings->set.enabled(val);
      _settings->save();
      _controller->applySettings(*_settings);
      publishEvent("enable", val ? "true" : "false");
    }
    return;
  }

  if (topicStr == buildTopic("heater/cmd/mode")) {
    ControlMode mode = modeFromPayload(payloadStr);
    if (mode != ControlMode::FAULT) {
      _settings->set.mode(static_cast<int32_t>(mode));
      _settings->save();
      _controller->applySettings(*_settings);
      publishEvent("mode", modeToString(mode));
    }
    return;
  }

  float fval = NAN;
  if (topicStr == buildTopic("heater/cmd/target_idle")) {
    if (parseFloat(payloadStr, &fval)) {
      _settings->set.targetIdleC(fval);
    }
  } else if (topicStr == buildTopic("heater/cmd/target_charge")) {
    if (parseFloat(payloadStr, &fval)) {
      _settings->set.targetChargeC(fval);
    }
  } else if (topicStr == buildTopic("heater/cmd/target_discharge")) {
    if (parseFloat(payloadStr, &fval)) {
      _settings->set.targetDischargeC(fval);
    }
  } else if (topicStr == buildTopic("heater/cmd/target_frost")) {
    if (parseFloat(payloadStr, &fval)) {
      _settings->set.targetFrostC(fval);
    }
  } else if (topicStr == buildTopic("heater/cmd/max_temp")) {
    if (parseFloat(payloadStr, &fval)) {
      _settings->set.maxTempC(fval);
    }
  } else if (topicStr == buildTopic("heater/cmd/max_output")) {
    if (parseFloat(payloadStr, &fval)) {
      _settings->set.maxOutputPct(fval);
    }
  } else if (topicStr == buildTopic("heater/cmd/reset_fault")) {
    _controller->requestFaultReset();
    publishEvent("fault_reset", "requested");
    return;
  } else if (topicStr == buildTopic("heater/cmd/output_test")) {
    JsonDocument doc;
    if (!deserializeJson(doc, payloadStr)) {
      float pct = doc["pct"] | 0.0f;
      uint32_t durationS = doc["duration_s"] | 0;
      if (durationS > 0) {
        _controller->startOutputTest(pct, durationS * 1000UL);
      }
    }
    return;
  } else if (_autotune && topicStr == buildTopic("heater/cmd/autotune_start")) {
    JsonDocument doc;
    bool autoSave = false;
    String aggr = "conservative";
    uint32_t maxDur = 0;
    if (!deserializeJson(doc, payloadStr)) {
      autoSave = doc["auto_save"] | false;
      aggr = doc["aggressiveness"] | "conservative";
      maxDur = doc["max_duration_s"] | 0;
    }
    _autotune->start(autoSave, PidAutotune::aggressivenessFromString(aggr), maxDur);
    publishEvent("autotune", "start");
    return;
  } else if (_autotune && topicStr == buildTopic("heater/cmd/autotune_abort")) {
    _autotune->abort();
    publishEvent("autotune", "abort");
    return;
  } else if (_autotune && topicStr == buildTopic("heater/cmd/autotune_commit")) {
    _autotune->commit();
    publishEvent("autotune", "commit");
    return;
  }

  if (!isnan(fval)) {
    _settings->save();
    _controller->applySettings(*_settings);
    return;
  }
}

bool MqttBridge::parseBool(const String& payload, bool* out) const {
  if (payload.equalsIgnoreCase("true") || payload == "1" || payload.equalsIgnoreCase("on")) {
    if (out) *out = true;
    return true;
  }
  if (payload.equalsIgnoreCase("false") || payload == "0" || payload.equalsIgnoreCase("off")) {
    if (out) *out = false;
    return true;
  }
  return false;
}

bool MqttBridge::parseFloat(const String& payload, float* out) const {
  char* endPtr = nullptr;
  float v = strtof(payload.c_str(), &endPtr);
  if (endPtr == payload.c_str()) return false;
  if (out) *out = v;
  return true;
}

bool MqttBridge::parseInt(const String& payload, int32_t* out) const {
  char* endPtr = nullptr;
  long v = strtol(payload.c_str(), &endPtr, 10);
  if (endPtr == payload.c_str()) return false;
  if (out) *out = static_cast<int32_t>(v);
  return true;
}

bool MqttBridge::extractJsonPath(const String& payload, const String& path, String* out) const {
  if (!path.length()) {
    if (out) *out = payload;
    return true;
  }
  JsonDocument doc;
  if (deserializeJson(doc, payload)) return false;

  JsonVariant current = doc.as<JsonVariant>();
  int start = 0;
  while (start < path.length()) {
    int dot = path.indexOf('.', start);
    String key = (dot >= 0) ? path.substring(start, dot) : path.substring(start);
    if (!current.is<JsonObject>()) return false;
    current = current[key];
    if (dot < 0) break;
    start = dot + 1;
  }

  if (current.isNull()) return false;
  if (current.is<const char*>()) {
    if (out) *out = String(current.as<const char*>());
    return true;
  }
  if (current.is<float>() || current.is<double>()) {
    if (out) *out = String(current.as<float>(), 3);
    return true;
  }
  if (current.is<int>() || current.is<long>() || current.is<uint32_t>()) {
    if (out) *out = String(current.as<long>());
    return true;
  }
  if (current.is<bool>()) {
    if (out) *out = current.as<bool>() ? "true" : "false";
    return true;
  }
  return false;
}

ControlMode MqttBridge::modeFromPayload(const String& payload) const {
  String v = payload;
  v.trim();
  if (v.length() >= 2) {
    const char first = v[0];
    const char last = v[v.length() - 1];
    if ((first == '"' && last == '"') || (first == '\'' && last == '\'')) {
      v = v.substring(1, v.length() - 1);
      v.trim();
    }
  }
  v.toLowerCase();
  if (v == "charge" || v == "charging") return ControlMode::CHARGE;
  if (v == "discharge" || v == "discharging") return ControlMode::DISCHARGE;
  if (v == "idle" || v == "standby" || v == "stationary") return ControlMode::IDLE;
  if (v == "frost" || v == "frost_protect") return ControlMode::FROST_PROTECT;
  if (v == "manual") return ControlMode::MANUAL;
  if (v == "0") return ControlMode::IDLE;
  if (v == "1") return ControlMode::CHARGE;
  if (v == "2") return ControlMode::DISCHARGE;
  if (v == "3") return ControlMode::FROST_PROTECT;
  if (v == "4") return ControlMode::MANUAL;
  return ControlMode::FAULT;
}

bool MqttBridge::isEnabled() const {
  return _enabled;
}

bool MqttBridge::isConnected() {
  return _client.connected();
}

bool MqttBridge::isTimedOut(uint32_t nowMs) {
  if (!_enabled || !_host.length()) return false;
  if (_client.connected()) return false;
  if (_lastDisconnectMs == 0) return false;
  const uint32_t timeoutMs = static_cast<uint32_t>(_settings->get.mqttTimeoutS()) * 1000UL;
  return (nowMs - _lastDisconnectMs) > timeoutMs;
}

uint32_t MqttBridge::lastRxMs() const {
  return _lastRxMs;
}

uint32_t MqttBridge::lastConnectMs() const {
  return _lastConnectedMs;
}

bool MqttBridge::controlTempFresh() {
  if (millis() - _mqttTempMs >= _mqttTempTimeoutMs) _mqttTempC = NAN;
  return isfinite(_mqttTempC);
}

bool MqttBridge::bmsHeatAllowed() {
  if (!_bmsEnable || !_bmsHeatTopic.length()) return true;
  if (millis() - _lastHeatMs > _bmsTimeoutS * 1000UL) _heatAllowed = false;
  return _heatAllowed;
}

bool MqttBridge::bmsTempValid(uint32_t nowMs) const {
  if (!_bmsEnable) return false;
  if (!_bmsTempTopic.length()) return false;
  if (!_bmsTempValid) return false;
  const uint32_t timeoutMs = static_cast<uint32_t>(_bmsTimeoutS) * 1000UL;
  return (nowMs - _lastBmsTempUpdateMs) <= timeoutMs;
}

float MqttBridge::bmsTempC() const {
  return _bmsTempC;
}

bool MqttBridge::bmsModeValid(uint32_t nowMs) const {
  if (!_bmsEnable) return false;
  if (!_bmsStateTopic.length()) return false;
  if (!_bmsModeValid) return false;
  const uint32_t timeoutMs = static_cast<uint32_t>(_bmsTimeoutS) * 1000UL;
  return (nowMs - _lastBmsStateUpdateMs) <= timeoutMs;
}

ControlMode MqttBridge::bmsMode() const {
  return _bmsMode;
}

uint32_t MqttBridge::lastBmsUpdateMs() const {
  return (_lastBmsStateUpdateMs > _lastBmsTempUpdateMs) ? _lastBmsStateUpdateMs : _lastBmsTempUpdateMs;
}

void MqttBridge::publishEvent(const String& type, const String& detail) {
  if (!_client.connected()) return;
  JsonDocument doc;
  doc["type"] = type;
  doc["detail"] = detail;
  doc["ts_ms"] = millis();
  String out;
  serializeJson(doc, out);
  _client.publish(buildTopic("heater/event").c_str(), out.c_str());
  publishJsonFlat(_client, buildTopic("heater/event"), doc.as<JsonVariant>());
}
