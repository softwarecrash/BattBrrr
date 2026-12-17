#include "WiFiManager.h"
#include <WiFi.h>
#include <DNSServer.h>
#include <ESPmDNS.h>
#include "SettingsPrefs.h"
#include "WebSerial.h"

extern Settings settings;

static DNSServer dns;
static const IPAddress apIP(192,168,4,1);

static bool parseBssid(const char* str, uint8_t out[6]) {
  if (!str || !*str) return false;
  int vals[6] = {};
  if (sscanf(str, "%x:%x:%x:%x:%x:%x",
             &vals[0], &vals[1], &vals[2], &vals[3], &vals[4], &vals[5]) != 6) {
    return false;
  }
  for (int i = 0; i < 6; i++) {
    if (vals[i] < 0 || vals[i] > 255) return false;
    out[i] = static_cast<uint8_t>(vals[i]);
  }
  return true;
}

void WiFiManager::startConnectAttempt() {
  const char* ssid0 = settings.get.wifiSsid0();
  const char* pass0 = settings.get.wifiPass0();

  if (!ssid0 || !*ssid0) {
    _connectPhase = ConnectPhase::IDLE;
    return;
  }

  _lastFailNoAp = false;
  WiFi.mode(_apMode ? WIFI_AP_STA : WIFI_STA);
  WiFi.setHostname(settings.get.deviceName());
  WiFi.setSleep(false);
#ifdef LOLIN_WIFI_FIX
  WiFi.setTxPower(WIFI_POWER_8_5dBm);
#else
  WiFi.setTxPower(WIFI_POWER_19_5dBm);
#endif

  // Optional static IP
  IPAddress ip, sn, gw, dnsip;
  const bool ipOk = ip.fromString(settings.get.staticIP()) && ip != IPAddress(0,0,0,0);
  const bool snOk = sn.fromString(settings.get.staticSN()) && sn != IPAddress(0,0,0,0);
  const bool gwOk = gw.fromString(settings.get.staticGW()) && gw != IPAddress(0,0,0,0);
  const bool dnsOk = dnsip.fromString(settings.get.staticDNS()) && dnsip != IPAddress(0,0,0,0);
  const bool useStatic = ipOk && snOk && gwOk && dnsOk;
  if (useStatic) {
    WiFi.config(ip, gw, sn, dnsip);
  }

  uint8_t bssid[6] = {};
  const bool lockBssid = settings.get.wifiBssidLock();
  const char* bssidStr = settings.get.wifiBssid0();
  if (lockBssid && parseBssid(bssidStr, bssid)) {
    WiFi.begin(ssid0, pass0, 0, bssid, true);
  } else {
    WiFi.begin(ssid0, pass0);
  }
  _connectPhase = ConnectPhase::SSID0;
  _connectStart = millis();
  _freshFailure.store(false);
}

WiFiManager::AttemptResult WiFiManager::processConnectAttempt() {
  if (_connectPhase == ConnectPhase::IDLE) return AttemptResult::InProgress;
  if (WiFi.status() == WL_CONNECTED) {
    _connectPhase = ConnectPhase::IDLE;
    return AttemptResult::Connected;
  }

  const unsigned long now = millis();
  // WiFi.status() can still describe the previous attempt while scanning.
  const unsigned long elapsed = now - _connectStart;
  const wl_status_t st = WiFi.status();
  const bool failed = elapsed >= kFastFailNoApMs && _freshFailure.load() &&
                      (st == WL_NO_SSID_AVAIL || st == WL_CONNECT_FAILED);
  if (!failed && elapsed < kConnectTimeoutMs) return AttemptResult::InProgress;
  if (failed) _lastFailNoAp = true;

  if (_connectPhase == ConnectPhase::SSID0) {
    const char* ssid1 = settings.get.wifiSsid1();
    const char* pass1 = settings.get.wifiPass1();
    if (ssid1 && *ssid1) {
      WiFi.begin(ssid1, pass1);
      _connectPhase = ConnectPhase::SSID1;
      _connectStart = millis();
      _freshFailure.store(false);
      return AttemptResult::InProgress;
    }
  }

  _connectPhase = ConnectPhase::IDLE;
  return AttemptResult::Failed;
}

void WiFiManager::startAP() {
  _apMode = true;
  _connectPhase = ConnectPhase::IDLE;
  _connectStart = 0;

  WiFi.disconnect(true, true);
  WiFi.persistent(false);
  WiFi.mode(WIFI_AP_STA);
  WiFi.setSleep(false);
  WiFi.softAPConfig(apIP, apIP, IPAddress(255,255,255,0));

  String apName = String("BattBrrr-") + String((uint32_t)ESP.getEfuseMac(), HEX);
  WiFi.softAP(apName.c_str()); // open for now
#ifdef LOLIN_WIFI_FIX
  WiFi.setTxPower(WIFI_POWER_8_5dBm);
#else
  WiFi.setTxPower(WIFI_POWER_19_5dBm);
#endif

  dns.start(53, "*", apIP);

  // Kick an async scan early so the setup page can show networks quickly.
  WiFi.scanDelete();
  WiFi.scanNetworks(true /* async */, true /* show hidden */);

  // Optional pre-warm: wait briefly for the first scan results (non-blocking)
}

void WiFiManager::begin() {
  // Only this manager should schedule retries while the setup AP is active.
  WiFi.setAutoReconnect(false);
  WiFi.onEvent([this](WiFiEvent_t, WiFiEventInfo_t info) {
    const auto reason = info.wifi_sta_disconnected.reason;
    _freshFailure.store(reason == WIFI_REASON_NO_AP_FOUND || reason == WIFI_REASON_AUTH_FAIL);
  }, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
  _apMode = false;
  _tries = 0;
  _lastTry = 0;
  _connectPhase = ConnectPhase::IDLE;
  _lastFailNoAp = false;

  const char* ssid0 = settings.get.wifiSsid0();
  if (ssid0 && *ssid0) startConnectAttempt();
  else startAP();

  if (MDNS.begin(settings.get.deviceName())) {
    MDNS.addService("http", "tcp", 80);
  }

  webSerial.printf("[WiFi] Mode=%s\n", _apMode ? "AP" : "STA");
}

void WiFiManager::loop() {
  if (_apMode) {
    dns.processNextRequest();
    if (WiFi.softAPgetStationNum() > 0) {
      // A setup client can join during an attempt, including the fallback SSID.
      if (_connectPhase != ConnectPhase::IDLE) {
        WiFi.disconnect(false, false);
        _connectPhase = ConnectPhase::IDLE;
        _lastTry = millis();
        webSerial.println("[WiFi] Paused reconnect for setup client");
      }
      return;
    }
  }

  if (WiFi.status() == WL_CONNECTED) {
    if (_apMode && WiFi.localIP() != IPAddress(0,0,0,0)) {
      webSerial.println("[WiFi] Connected in AP mode, stopping AP");
      stopAP();
    }
    _connectPhase = ConnectPhase::IDLE;
    _tries = 0;
    _lastFailNoAp = false;
    return;
  }

  const char* ssid0 = settings.get.wifiSsid0();
  const bool hasSsid0 = (ssid0 && *ssid0);
  if (!hasSsid0) {
    if (!_apMode) startAP();
    return;
  }

  const unsigned long now = millis();
  if (_connectPhase != ConnectPhase::IDLE) {
    AttemptResult res = processConnectAttempt();
    if (res == AttemptResult::Connected) {
      _tries = 0;
      _lastFailNoAp = false;
      return;
    }
    if (res == AttemptResult::Failed) {
      _tries++;
      _lastTry = now;
      webSerial.printf("[WiFi] Reconnect attempt %u failed\n", _tries);
      if (!_apMode && (_lastFailNoAp || _tries >= kMaxTriesBeforeAp)) {
        webSerial.println("[WiFi] Switching to AP mode");
        startAP();
      } else {
        WiFi.disconnect(false, false);
      }
    }
    return;
  }

  if (now - _lastTry < kRetryIntervalMs) return;
  _lastTry = now;

  if (!_apMode && _tries >= kMaxTriesBeforeAp) {
    webSerial.println("[WiFi] Switching to AP mode");
    startAP();
    return;
  }

  webSerial.printf("[WiFi] Reconnect attempt %u\n", _tries + 1);
  startConnectAttempt();
}

void WiFiManager::stopAP() {
  dns.stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_STA);
  _apMode = false;
}
