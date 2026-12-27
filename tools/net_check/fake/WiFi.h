#pragma once
#include <Arduino.h>

enum { WL_CONNECTED, WL_CONNECT_FAILED, WL_NO_SSID_AVAIL, WL_CONNECTION_LOST, WL_DISCONNECTED };
enum { WIFI_OFF, WIFI_STA };
struct FakeWiFi {
    int state = WL_DISCONNECTED;
    int status() { return state; }
    void mode(int) {}
    void persistent(bool) {}
    void setHostname(const char *) {}
    void disconnect() { state = WL_DISCONNECTED; }
    void begin(const char *, const char *, int, const uint8_t *, bool) { state = WL_CONNECTED; }
    int rssiCalls = 0;
    int RSSI() { ++rssiCalls; return -50; }
    IPAddress localIP() { return {}; }
};
extern FakeWiFi WiFi;
struct FakeNetwork {
    void begin() {}
};
extern FakeNetwork Network;
