#pragma once

#include <Arduino.h>
#include <PubSubClient.h>
#include <WiFi.h>

#include "HeaterTypes.h"
#include "SettingsPrefs.h"

class HeaterController;
class TempManager;
class PidAutotune;

class MqttBridge {
public:
  MqttBridge();

  void begin(Settings& settings, HeaterController& controller, TempManager& temps);
  void setAutotune(PidAutotune* autotune);
  void applySettings(Settings& settings);
  void loop(uint32_t nowMs);

  bool isEnabled() const;
  bool isConnected();
  bool isTimedOut(uint32_t nowMs);

  uint32_t lastRxMs() const;
  uint32_t lastConnectMs() const;

  bool controlTempFresh();
  float controlTempC() const { return _mqttTempC; }
  uint32_t controlTempMs() const { return _mqttTempMs; }
  bool bmsHeatAllowed();
  bool bmsTempValid(uint32_t nowMs) const;
  float bmsTempC() const;
  bool bmsModeValid(uint32_t nowMs) const;
  ControlMode bmsMode() const;
  uint32_t lastBmsUpdateMs() const;

  void publishEvent(const String& type, const String& detail);

private:
  void disconnectWithStatus();
  void connectIfNeeded(uint32_t nowMs);
  void handleMessage(char* topic, uint8_t* payload, unsigned int length);
  void subscribeTopics();
  void publishState(uint32_t nowMs);
  String buildTopic(const char* suffix) const;
  String normalizeBaseTopic(const String& base) const;

  bool parseBool(const String& payload, bool* out) const;
  bool parseFloat(const String& payload, float* out) const;
  bool parseInt(const String& payload, int32_t* out) const;
  bool extractJsonPath(const String& payload, const String& path, String* out) const;
  ControlMode modeFromPayload(const String& payload) const;

  Settings* _settings;
  HeaterController* _controller;
  TempManager* _temps;
  PidAutotune* _autotune;

  // PubSubClient reads one packet per loop but doesn't pass RETAIN to the callback.
  struct PacketClient : WiFiClient {
    using WiFiClient::read;
    int header = -1;
    int read() override {
      const int byteRead = WiFiClient::read();
      if (header < 0) header = byteRead;
      return byteRead;
    }
  } _net;
  PubSubClient _client;

  bool _enabled;
  String _host;
  uint16_t _port;
  String _user;
  String _pass;
  String _clientId;
  String _baseTopic;
  uint16_t _keepaliveS;
  uint16_t _publishIntervalS;
  String _mqttTempTopic;
  String _mqttTempPath;
  uint32_t _mqttTempTimeoutMs = 0;
  uint32_t _mqttTempMs = 0;
  float _mqttTempC = NAN;
  // A retained delivery on subscribe has no trustworthy measurement time.
  bool livePublish() const { return (_net.header & 0xF1) == 0x30; }
  String _bmsHeatTopic;
  String _bmsHeatPath;
  float _bmsHeatOn = 6.0f;
  float _bmsHeatOff = 2.0f;
  bool _heatAllowed = false;
  uint32_t _lastHeatMs = 0;
  bool _bmsEnable;

  String _bmsStateTopic;
  String _bmsTempTopic;
  String _bmsStatePath;
  String _bmsTempPath;
  uint16_t _bmsTimeoutS;

  uint32_t _lastConnectAttemptMs;
  uint32_t _lastConnectedMs;
  uint32_t _lastDisconnectMs;
  uint32_t _lastPublishMs;
  uint32_t _lastRxMs;

  bool _bmsModeValid;
  ControlMode _bmsMode;
  bool _bmsTempValid;
  float _bmsTempC;
  uint32_t _lastBmsStateUpdateMs;
  uint32_t _lastBmsTempUpdateMs;
  uint32_t _lastFaultReportedMs;
  uint32_t _lastAutotuneResultId;
};
