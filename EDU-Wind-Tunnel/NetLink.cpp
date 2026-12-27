#include "NetLink.h"

#include <ctype.h>
#include <stdio.h>
#include <string.h>

#if defined(CONFIG_IDF_TARGET_ESP32P4)

#include <WiFi.h>
#include <Preferences.h>
#include <ESPmDNS.h>
#include <NetworkClient.h>
#include <NetworkServer.h>
#include <errno.h>
#include <strings.h>
#include <lwip/sockets.h>
#include "web_page.h"

// True only while executeCommandForLink() is running a network command.
extern bool g_fromNetwork;

namespace {

bool isStopLine(const char *line);
bool g_drainOnlyStop = false;

constexpr uint16_t kHttpPort = 80;
constexpr uint16_t kTcpPort = 4242;
constexpr size_t kHttpRxSize = 4096;
constexpr size_t kLinkSlots = 2;
constexpr unsigned long kIoTimeoutMs = 15000;
constexpr unsigned long kUnauthenticatedTimeoutMs = 2000;
constexpr size_t kTcpBytesPerPass = 256;
constexpr char kHostname[] = "edu-wind-tunnel";

struct WifiSettings {
    bool enabled = false;
    char ssid[33] = "";
    char pass[65] = "";
    char token[64] = "";
};

constexpr uint32_t kWifiSettingsMagic = 0x45555431;
struct WifiSettingsBlob {
    uint32_t magic;
    WifiSettings settings;
};

WifiSettings g_wifi;
Preferences g_prefs;
bool g_serversStarted = false;
unsigned long g_lastWifiPoll = 0;
unsigned long g_serverRetryAfter = 0;
int g_wifiRssi = 0;

NetworkServer g_httpServer(kHttpPort, 4);
NetworkServer g_tcpServer(kTcpPort, 4);

enum class HttpState : uint8_t { Free, Reading, Sending };

struct HttpSlot {
    NetworkClient client;
    bool open = false;
    bool authenticated = false;
    HttpState state = HttpState::Free;
    char rx[kHttpRxSize + 1];
    size_t rxLen = 0;
    size_t bodyAt = 0;
    size_t bodyLen = 0;
    unsigned long startedMs = 0;
    unsigned long lastMs = 0;
    char head[256];
    size_t headLen = 0;
    size_t headPos = 0;
    const uint8_t *body = nullptr;
    size_t bodyLenTotal = 0;
    size_t bodyPos = 0;
    CommandCapture capture;
};

struct TcpSlot {
    NetworkClient client;
    bool open = false;
    bool authenticated = false;
    bool closeAfterReply = false;
    bool protocolChecked = false;
    char first[4];
    size_t firstLen = 0;
    char line[netlink::COMMAND_LINE_SIZE];
    size_t lineLen = 0;
    bool lineTooLong = false;
    char tx[CommandCapture::CAPACITY + 2];
    size_t txLen = 0;
    size_t txPos = 0;
    unsigned long startedMs = 0;
    unsigned long lastMs = 0;
    CommandCapture capture;
};

// Two independent slots per protocol. A stalled or idle host cannot evict an
// authenticated operator or consume the only connection available for STOP.
HttpSlot g_http[kLinkSlots];
TcpSlot g_tcp[kLinkSlots];

// While one unauthenticated active slot exists, new clients use these pending
// slots. They cannot take the reserved active slot until their token is valid.
struct PendingHttp {
    NetworkClient client;
    bool open = false;
    bool ready = false;
    char rx[kHttpRxSize + 1];
    size_t rxLen = 0;
    size_t bodyAt = 0;
    unsigned long startedMs = 0;
};
struct PendingTcp {
    NetworkClient client;
    bool open = false;
    bool ready = false;
    char line[netlink::COMMAND_LINE_SIZE];
    size_t lineLen = 0;
    unsigned long startedMs = 0;
};
PendingHttp g_httpPending;
PendingTcp g_tcpPending;

bool httpHasUnauthenticated() {
    for (const HttpSlot &s : g_http) if (s.open && !s.authenticated) return true;
    return false;
}

bool tcpHasUnauthenticated() {
    for (const TcpSlot &s : g_tcp) if (s.open && !s.authenticated) return true;
    return false;
}

bool wordEquals(const char *a, const char *b) {
    while (*a && *b) {
        if (tolower((unsigned char)*a) != tolower((unsigned char)*b)) return false;
        ++a;
        ++b;
    }
    return *a == *b;
}

bool firstWordIsWifi(const char *line) {
    while (*line == ' ' || *line == '\t') ++line;
    const char *start = line;
    while (*line && *line != ' ' && *line != '\t') ++line;
    return (size_t)(line - start) == 4 &&
           tolower((unsigned char)start[0]) == 'w' &&
           tolower((unsigned char)start[1]) == 'i' &&
           tolower((unsigned char)start[2]) == 'f' &&
           tolower((unsigned char)start[3]) == 'i';
}

char *skipSpaces(char *p) {
    while (*p == ' ' || *p == '\t') ++p;
    return p;
}

char *takeWord(char *&p) {
    p = skipSpaces(p);
    if (!*p) return nullptr;
    char *word = p;
    while (*p && *p != ' ' && *p != '\t') ++p;
    if (*p) *p++ = '\0';
    return word;
}

void copyText(char *dst, size_t capacity, const char *src) {
    snprintf(dst, capacity, "%s", src ? src : "");
}

bool saveWifiSettings() {
    WifiSettingsBlob blob = {};
    blob.magic = kWifiSettingsMagic;
    blob.settings = g_wifi;
    if (!g_prefs.begin("edu-wt", false)) {
        SerialOut.println("[ERROR] Wi-Fi settings could not be opened for writing");
        return false;
    }
    // One blob and one commit make the update atomic. Do not write the SSID,
    // passphrase and token as separate keys that can be only partly updated.
    size_t written = g_prefs.putBytes("settings", &blob, sizeof(blob));
    g_prefs.end();
    if (written != sizeof(blob)) {
        SerialOut.println("[ERROR] Wi-Fi settings were not stored");
        return false;
    }
    if (!g_prefs.begin("edu-wt", true)) return false;
    WifiSettingsBlob stored = {};
    size_t length = g_prefs.getBytes("settings", &stored, sizeof(stored));
    g_prefs.end();
    bool ok = length == sizeof(blob) && stored.magic == kWifiSettingsMagic &&
              stored.settings.enabled == g_wifi.enabled &&
              strcmp(stored.settings.ssid, g_wifi.ssid) == 0 &&
              strcmp(stored.settings.pass, g_wifi.pass) == 0 &&
              strcmp(stored.settings.token, g_wifi.token) == 0;
    if (!ok) SerialOut.println("[ERROR] Wi-Fi settings were not stored");
    return ok;
}

bool clearWifiSettings() {
    if (!g_prefs.begin("edu-wt", false)) return false;
    bool ok = g_prefs.clear();
    g_prefs.end();
    if (!ok) {
        SerialOut.println("[ERROR] Wi-Fi settings could not be erased");
        return false;
    }
    if (!g_prefs.begin("edu-wt", true)) return false;
    bool empty = !g_prefs.isKey("enabled") && !g_prefs.isKey("ssid") &&
                 !g_prefs.isKey("pass") && !g_prefs.isKey("token") &&
                 !g_prefs.isKey("settings");
    g_prefs.end();
    if (!empty) SerialOut.println("[ERROR] Wi-Fi settings were not fully erased");
    return empty;
}

void loadWifiSettings() {
    if (!g_prefs.begin("edu-wt", true)) return;
    WifiSettingsBlob blob = {};
    size_t length = g_prefs.getBytes("settings", &blob, sizeof(blob));
    if (length == sizeof(blob) && blob.magic == kWifiSettingsMagic) {
        g_wifi = blob.settings;
    } else {
        // Read the earlier key-based layout when upgrading an existing board.
        g_wifi.enabled = g_prefs.getBool("enabled", false);
        g_prefs.getString("ssid", g_wifi.ssid, sizeof(g_wifi.ssid));
        g_prefs.getString("pass", g_wifi.pass, sizeof(g_wifi.pass));
        g_prefs.getString("token", g_wifi.token, sizeof(g_wifi.token));
    }
    g_wifi.ssid[32] = '\0';
    g_wifi.pass[64] = '\0';
    g_wifi.token[63] = '\0';
    g_prefs.end();
}

const char *wifiState() {
    switch (WiFi.status()) {
        case WL_CONNECTED: return "CONNECTED";
        case WL_CONNECT_FAILED: return "FAILED";
        case WL_NO_SSID_AVAIL: return "NOT_FOUND";
        case WL_CONNECTION_LOST: return "LOST";
        case WL_DISCONNECTED: return g_wifi.enabled ? "JOINING" : "OFF";
        default: return g_wifi.enabled ? "JOINING" : "OFF";
    }
}

void printNetworkFields(bool includeSsid) {
    SerialOut.print("|WIFI=");
    SerialOut.print(wifiState());
    if (includeSsid) {
        SerialOut.print("|SSID=");
        SerialOut.print(g_wifi.ssid);
    }
    if (WiFi.status() == WL_CONNECTED) {
        String ip = WiFi.localIP().toString();
        SerialOut.print("|IP=");
        SerialOut.print(ip.c_str());
        SerialOut.print("|RSSI=");
        SerialOut.print(g_wifiRssi);
    }
}

void printWifiStatus() {
    SerialOut.print("[WIFI] State: ");
    SerialOut.print(wifiState());
    SerialOut.print(" | SSID: ");
    SerialOut.print(g_wifi.ssid[0] ? g_wifi.ssid : "(not set)");
    SerialOut.print(" | Passphrase: ");
    SerialOut.println(g_wifi.pass[0] ? "set" : "none/open");
    SerialOut.print("        Command token: ");
    SerialOut.println(g_wifi.token[0] ? "set" : "not set - HTTP/TCP commands are disabled");
    if (WiFi.status() == WL_CONNECTED) {
        String ip = WiFi.localIP().toString();
        SerialOut.print("        Address: ");
        SerialOut.print(ip.c_str());
        SerialOut.print(" | RSSI: ");
        SerialOut.print(g_wifiRssi);
        SerialOut.println(" dBm");
    }
    SerialOut.print("        HTTP: ");
    SerialOut.print(kHttpPort);
    SerialOut.print(" | TCP: ");
    SerialOut.print(kTcpPort);
    SerialOut.print(" | Join at power-up: ");
    SerialOut.println(g_wifi.enabled ? "yes" : "no");
}

bool validSsid(const char *s) {
    size_t n = strlen(s);
    if (n == 0 || n > 32) return false;
    for (const unsigned char *p = (const unsigned char *)s; *p; ++p) {
        if (*p < 0x20 || *p == 0x7f) return false;
    }
    return true;
}

bool validPass(const char *s) {
    size_t n = strlen(s);
    if (n == 0) return true;  // open network
    if (n == 64) {  // WPA also accepts a 64-digit hexadecimal PSK
        for (const unsigned char *p = (const unsigned char *)s; *p; ++p) {
            if (!isxdigit(*p)) return false;
        }
        return true;
    }
    if (n < 8 || n > 63) return false;
    for (const unsigned char *p = (const unsigned char *)s; *p; ++p) {
        if (*p < 0x20 || *p > 0x7e) return false;
    }
    return true;
}

bool validToken(const char *s) {
    size_t n = strlen(s);
    if (n < 8 || n > 63) return false;
    for (const unsigned char *p = (const unsigned char *)s; *p; ++p) {
        if (*p <= 0x20 || *p > 0x7e) return false;  // no spaces in TCP AUTH lines
    }
    return true;
}

bool tokenMatches(const char *provided, size_t providedLen, const char *stored) {
    size_t storedLen = strlen(stored);
    volatile unsigned char difference = (providedLen != storedLen);
    for (size_t i = 0; i < 64; ++i) {
        unsigned char a = i < providedLen ? (unsigned char)provided[i] : 0;
        unsigned char b = i < storedLen ? (unsigned char)stored[i] : 0;
        difference |= a ^ b;
    }
    return difference == 0;
}

bool validAuthLine(const char *line) {
    return g_wifi.token[0] && strncasecmp(line, "AUTH ", 5) == 0 &&
           validToken(line + 5) && tokenMatches(line + 5, strlen(line + 5), g_wifi.token);
}

// Nonblocking send. Positive: bytes sent. Zero: try again later. Negative:
// fatal socket error. NetworkClient::write() can wait for socket room; the fan
// controller must not wait for a browser or a TCP host.
int socketSend(NetworkClient &client, const uint8_t *data, size_t size) {
    int fd = client.fd();
    if (fd < 0 || size == 0) return -1;
    int sent = ::send(fd, data, size, MSG_DONTWAIT);
    if (sent < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK) return 0;
        return -1;
    }
    return sent;
}

void stopHttp(HttpSlot &s) {
    if (s.open) s.client.stop();
    s.open = false;
    s.authenticated = false;
    s.state = HttpState::Free;
    s.rxLen = 0;
    s.headPos = s.bodyPos = 0;
}

void resetHttp(HttpSlot &s) {
    s.state = HttpState::Reading;
    s.authenticated = false;
    s.rxLen = 0;
    s.bodyAt = s.bodyLen = 0;
    s.headPos = s.bodyPos = 0;
    s.startedMs = s.lastMs = millis();
}

void httpRespond(HttpSlot &s, const char *status, const char *contentType,
                 const uint8_t *body, size_t bodyLen) {
    int n = snprintf(s.head, sizeof(s.head),
                     "HTTP/1.1 %s\r\nContent-Type: %s\r\nContent-Length: %u\r\n"
                     "Connection: close\r\nCache-Control: no-store\r\nX-Frame-Options: DENY\r\nX-Content-Type-Options: nosniff\r\n\r\n",
                     status, contentType, (unsigned)bodyLen);
    if (n < 0 || n >= (int)sizeof(s.head)) n = 0;
    s.headLen = (size_t)n;
    s.headPos = 0;
    s.body = body;
    s.bodyLenTotal = bodyLen;
    s.bodyPos = 0;
    s.state = HttpState::Sending;
    // Calibration can block for more than kIoTimeoutMs. Start the response
    // deadline only after the command has returned and bytes can be sent.
    s.startedMs = s.lastMs = millis();
}

void httpRespondText(HttpSlot &s, const char *status, const char *text) {
    httpRespond(s, status, "text/plain; charset=utf-8", (const uint8_t *)text, strlen(text));
}

const char *httpHeader(const char *rx, size_t bodyAt, const char *name) {
    const char *line = strstr(rx, "\r\n");
    const char *end = rx + bodyAt;
    size_t n = strlen(name);
    while (line && line + 2 < end) {
        line += 2;
        if (line + n < end && strncasecmp(line, name, n) == 0 && line[n] == ':') {
            const char *value = line + n + 1;
            while (*value == ' ' || *value == '\t') ++value;
            return value;
        }
        line = strstr(line, "\r\n");
    }
    return nullptr;
}

bool httpTokenValid(const char *rx, size_t bodyAt) {
    const char *value = httpHeader(rx, bodyAt, "X-EDU-Wind-Tunnel");
    if (!value || !g_wifi.token[0]) return false;
    size_t n = strcspn(value, "\r");
    return tokenMatches(value, n, g_wifi.token);
}

bool httpOwnHost(const char *rx, size_t bodyAt) {
    const char *host = httpHeader(rx, bodyAt, "Host");
    if (!host) return false;
    size_t n = strcspn(host, "\r");
    if (n == 0) return false;
    if (strspn(host, "0123456789.:") == n || host[0] == '[') return true;
    size_t nameLen = strlen(kHostname);
    if (n < nameLen || strncasecmp(host, kHostname, nameLen) != 0) return false;
    const char *rest = host + nameLen;
    size_t left = n - nameLen;
    if (left >= 6 && strncasecmp(rest, ".local", 6) == 0) {
        rest += 6;
        left -= 6;
    }
    return left == 0 || (left > 0 && *rest == ':');
}

void parseHttpRequest(HttpSlot &s) {
    s.rx[s.rxLen] = '\0';
    const char *end = strstr(s.rx, "\r\n\r\n");
    if (!end) {
        if (s.rxLen == kHttpRxSize) httpRespondText(s, "431 Request Header Fields Too Large", "request too large\n");
        return;
    }
    s.bodyAt = (size_t)(end - s.rx) + 4;

    char method[8] = "";
    char uri[128] = "";
    if (sscanf(s.rx, "%7s %127s", method, uri) != 2) {
        httpRespondText(s, "400 Bad Request", "invalid request\n");
        return;
    }

    if (strcmp(method, "GET") == 0 && strcmp(uri, "/") == 0) {
        httpRespond(s, "200 OK", "text/html; charset=utf-8", (const uint8_t *)kWebPage, kWebPageLen);
        return;
    }
    if (strcmp(uri, "/api/state") == 0 || strcmp(uri, "/api/command") == 0) {
        if (!httpOwnHost(s.rx, s.bodyAt)) {
            httpRespondText(s, "403 Forbidden", "valid Host required\n");
            return;
        }
        if (!httpTokenValid(s.rx, s.bodyAt)) {
            httpRespondText(s, "403 Forbidden", "valid X-EDU-Wind-Tunnel token required\n");
            return;
        }
        s.authenticated = true;
    }
    if (strcmp(method, "GET") == 0 && strcmp(uri, "/api/state") == 0) {
        if (!g_drainOnlyStop) executeCommandForLink("status", s.capture);
        else s.capture.clear();
        httpRespond(s, "200 OK", "text/plain; charset=utf-8",
                    (const uint8_t *)s.capture.c_str(), s.capture.length());
        return;
    }
    if (strcmp(method, "POST") != 0 || strcmp(uri, "/api/command") != 0) {
        httpRespondText(s, "404 Not Found", "not found\n");
        return;
    }
    const char *length = httpHeader(s.rx, s.bodyAt, "Content-Length");
    if (!length) {
        httpRespondText(s, "411 Length Required", "Content-Length is required\n");
        return;
    }
    char *numberEnd = nullptr;
    unsigned long bodyLen = strtoul(length, &numberEnd, 10);
    bool validLength = numberEnd != length;
    for (const char *p = length; validLength && p < numberEnd; ++p) {
        if (!isdigit((unsigned char)*p)) validLength = false;
    }
    while (validLength && (*numberEnd == ' ' || *numberEnd == '\t')) ++numberEnd;
    if (validLength && *numberEnd != '\r' && *numberEnd != '\n' && *numberEnd != '\0') validLength = false;
    if (!validLength || bodyLen == 0 || bodyLen >= netlink::COMMAND_LINE_SIZE ||
        bodyLen > kHttpRxSize - s.bodyAt) {
        httpRespondText(s, "413 Content Too Large", "command is too large\n");
        return;
    }
    s.bodyLen = bodyLen;
    if (s.rxLen < s.bodyAt + s.bodyLen) return;  // wait for the body

    char command[netlink::COMMAND_LINE_SIZE];
    memcpy(command, s.rx + s.bodyAt, s.bodyLen);
    command[s.bodyLen] = '\0';
    while (s.bodyLen && (command[s.bodyLen - 1] == '\r' || command[s.bodyLen - 1] == '\n')) {
        command[--s.bodyLen] = '\0';
    }
    if (!s.bodyLen || strchr(command, '\r') || strchr(command, '\n')) {
        httpRespondText(s, "400 Bad Request", "send one command line\n");
        return;
    }
    if (!g_drainOnlyStop || isStopLine(command)) {
        executeCommandForLink(command, s.capture);
    } else {
        s.capture.clear();
    }
    httpRespond(s, "200 OK", "text/plain; charset=utf-8",
                (const uint8_t *)s.capture.c_str(), s.capture.length());
}

void sendHttp(HttpSlot &s) {
    if (s.headPos < s.headLen) {
        size_t left = s.headLen - s.headPos;
        size_t n = left > 512 ? 512 : left;
        int sent = socketSend(s.client, (const uint8_t *)s.head + s.headPos, n);
        if (sent < 0) { stopHttp(s); return; }
        if (!sent) return;
        s.headPos += (size_t)sent;
        s.lastMs = millis();
    }
    if (s.headPos == s.headLen && s.bodyPos < s.bodyLenTotal) {
        size_t left = s.bodyLenTotal - s.bodyPos;
        size_t n = left > 512 ? 512 : left;
        int sent = socketSend(s.client, s.body + s.bodyPos, n);
        if (sent < 0) { stopHttp(s); return; }
        if (!sent) return;
        s.bodyPos += (size_t)sent;
        s.lastMs = millis();
    }
    if (s.headPos == s.headLen && s.bodyPos == s.bodyLenTotal) stopHttp(s);
}

void stopPendingHttp() {
    if (g_httpPending.open) g_httpPending.client.stop();
    g_httpPending.open = false;
    g_httpPending.ready = false;
    g_httpPending.rxLen = 0;
}

void pendingHttpError(PendingHttp &p, const char *status, const char *text) {
    char response[256];
    int n = snprintf(response, sizeof(response),
                     "HTTP/1.1 %s\r\nContent-Type: text/plain; charset=utf-8\r\n"
                     "Content-Length: %u\r\nConnection: close\r\nCache-Control: no-store\r\n"
                     "X-Frame-Options: DENY\r\nX-Content-Type-Options: nosniff\r\n\r\n%s",
                     status, (unsigned)strlen(text), text);
    if (n > 0) {
        size_t length = (size_t)n < sizeof(response) ? (size_t)n : sizeof(response) - 1;
        socketSend(p.client, (const uint8_t *)response, length);
    }
    stopPendingHttp();
}

void servicePendingHttp() {
    PendingHttp &p = g_httpPending;
    if (!p.open) return;
    if (!p.ready) {
        while (p.client.available() > 0 && p.rxLen < kHttpRxSize) {
            int c = p.client.read();
            if (c < 0) break;
            p.rx[p.rxLen++] = (char)c;
        }
        p.rx[p.rxLen] = '\0';
        const char *end = strstr(p.rx, "\r\n\r\n");
        if (!end) {
            if (p.rxLen == kHttpRxSize) {
                pendingHttpError(p, "431 Request Header Fields Too Large", "request too large\n");
            } else if (!p.client.connected() || millis() - p.startedMs > kUnauthenticatedTimeoutMs) {
                stopPendingHttp();
            }
            return;
        }
        p.bodyAt = (size_t)(end - p.rx) + 4;
        char method[8] = "", uri[128] = "";
        if (sscanf(p.rx, "%7s %127s", method, uri) != 2) {
            pendingHttpError(p, "400 Bad Request", "invalid request\n");
            return;
        }
        if (strcmp(method, "GET") == 0 && strcmp(uri, "/") == 0) {
            pendingHttpError(p, "503 Service Unavailable", "try again shortly\n");
            return;
        }
        bool api = (strcmp(method, "GET") == 0 && strcmp(uri, "/api/state") == 0) ||
                   (strcmp(method, "POST") == 0 && strcmp(uri, "/api/command") == 0);
        if (!api) {
            pendingHttpError(p, "404 Not Found", "not found\n");
            return;
        }
        if (!httpOwnHost(p.rx, p.bodyAt) || !httpTokenValid(p.rx, p.bodyAt)) {
            pendingHttpError(p, "403 Forbidden", "valid Host and token required\n");
            return;
        }
        p.ready = true;
        p.startedMs = millis();
    }

    for (HttpSlot &s : g_http) {
        if (s.open) continue;
        s.client = p.client;
        s.open = true;
        s.authenticated = true;
        s.state = HttpState::Reading;
        s.rxLen = p.rxLen;
        memcpy(s.rx, p.rx, p.rxLen + 1);
        s.bodyAt = p.bodyAt;
        s.bodyLen = 0;
        s.headPos = s.bodyPos = 0;
        s.startedMs = s.lastMs = millis();
        p.open = false;  // the active slot now owns the socket
        p.ready = false;
        return;
    }
    if (millis() - p.startedMs > kIoTimeoutMs) stopPendingHttp();
}

void serviceHttp() {
    // Service existing requests before accepting new ones. No request is
    // accepted and then discarded by a new connection.
    for (HttpSlot &s : g_http) {
        if (!s.open) continue;
        while (s.client.available() > 0 && s.rxLen < kHttpRxSize) {
            int c = s.client.read();
            if (c < 0) break;
            s.rx[s.rxLen++] = (char)c;
            s.lastMs = millis();
        }
        if (s.state == HttpState::Reading) parseHttpRequest(s);
        if (s.state == HttpState::Sending) sendHttp(s);
        if (!s.open) continue;
        if (!s.client.connected() && s.state != HttpState::Sending) stopHttp(s);
        unsigned long timeout = !s.authenticated ? kUnauthenticatedTimeoutMs : kIoTimeoutMs;
        if (s.open && millis() - s.startedMs > timeout) stopHttp(s);
    }
    if (g_httpPending.open) {
        servicePendingHttp();
    } else if (httpHasUnauthenticated()) {
        NetworkClient candidate = g_httpServer.accept();
        if (candidate) {
            g_httpPending.client = candidate;
            g_httpPending.open = true;
            g_httpPending.ready = false;
            g_httpPending.rxLen = 0;
            g_httpPending.bodyAt = 0;
            g_httpPending.startedMs = millis();
        }
    } else {
        for (HttpSlot &s : g_http) {
            if (s.open) continue;
            if (httpHasUnauthenticated()) break;
            NetworkClient candidate = g_httpServer.accept();
            if (candidate) {
                s.client = candidate;
                s.open = true;
                resetHttp(s);
            }
        }
    }
}

void stopTcp(TcpSlot &s) {
    if (s.open) s.client.stop();
    s.open = false;
    s.lineLen = 0;
    s.lineTooLong = false;
    s.txLen = s.txPos = 0;
    s.authenticated = false;
    s.closeAfterReply = false;
    s.protocolChecked = false;
    s.firstLen = 0;
}

void resetTcp(TcpSlot &s) {
    s.lineLen = 0;
    s.lineTooLong = false;
    s.txLen = s.txPos = 0;
    s.authenticated = false;
    s.closeAfterReply = false;
    s.protocolChecked = false;
    s.firstLen = 0;
    s.startedMs = s.lastMs = millis();
}

void queueTcpBytes(TcpSlot &s, const uint8_t *data, size_t size) {
    if (size > sizeof(s.tx)) size = sizeof(s.tx);
    memcpy(s.tx, data, size);
    s.txLen = size;
    s.txPos = 0;
    s.startedMs = s.lastMs = millis();
}

void queueTcpCommand(TcpSlot &s, char *line) {
    executeCommandForLink(line, s.capture);
    size_t n = s.capture.length();
    if (n > CommandCapture::CAPACITY) n = CommandCapture::CAPACITY;
    memcpy(s.tx, s.capture.c_str(), n);
    s.txLen = n;
    if (s.txLen == 0) {
        s.tx[s.txLen++] = '\r';
        s.tx[s.txLen++] = '\n';
    } else if (s.tx[s.txLen - 1] != '\n' && s.txLen + 2 <= sizeof(s.tx)) {
        s.tx[s.txLen++] = '\r';
        s.tx[s.txLen++] = '\n';
    }
    s.txPos = 0;
    s.startedMs = s.lastMs = millis();
}

void authenticateTcp(TcpSlot &s, char *line) {
    if (validAuthLine(line)) {
        s.authenticated = true;
        static const char ok[] = "OK\r\n";
        queueTcpBytes(s, (const uint8_t *)ok, sizeof(ok) - 1);
    } else {
        static const char error[] = "ERR authentication failed\r\n";
        queueTcpBytes(s, (const uint8_t *)error, sizeof(error) - 1);
        s.closeAfterReply = true;
    }
}

bool isStopLine(const char *line) {
    return isStopCommandLine(line);
}

// Run only a complete stop/0 line already received from a dead peer. Other
// commands and every partial line are discarded: a truncated tune could start
// the fan with nobody connected to stop it.
void drainTcpInput(TcpSlot &s) {
    if (!s.authenticated) return;
    size_t budget = kTcpBytesPerPass;
    while (budget-- > 0 && s.client.available() > 0) {
        int c = s.client.read();
        if (c < 0) break;
        if (c == '\r' || c == '\n') {
            if (s.authenticated && !s.lineTooLong && s.lineLen > 0) {
                s.line[s.lineLen] = '\0';
                if (isStopLine(s.line)) executeCommandForLink(s.line, s.capture);
            }
            s.lineLen = 0;
            s.lineTooLong = false;
        } else if (s.lineLen < netlink::COMMAND_LINE_SIZE - 1) {
            s.line[s.lineLen++] = (char)c;
        } else {
            s.lineTooLong = true;
        }
    }
}

void readTcp(TcpSlot &s) {
    size_t budget = kTcpBytesPerPass;
    while (budget-- > 0 && s.client.available() > 0) {
        if (!s.authenticated && s.lineTooLong) {
            stopTcp(s);
            return;
        }
        int c = s.client.read();
        if (c < 0) break;
        s.lastMs = millis();

        if (!s.protocolChecked) {
            if (c == '\r' || c == '\n') {
                s.protocolChecked = true;
            } else {
                if (s.firstLen < 4) s.first[s.firstLen++] = (char)c;
                if (s.firstLen == 4) {
                    s.protocolChecked = true;
                    if (memcmp(s.first, "GET ", 4) == 0 ||
                        memcmp(s.first, "POST", 4) == 0 ||
                        memcmp(s.first, "HEAD", 4) == 0 ||
                        memcmp(s.first, "OPTI", 4) == 0) {
                        stopTcp(s);
                        return;
                    }
                }
            }
        }

        if (c == '\r' || c == '\n') {
            if (!s.authenticated) {
                if (!s.lineTooLong && s.lineLen > 0) {
                    s.line[s.lineLen] = '\0';
                    authenticateTcp(s, s.line);
                } else {
                    static const char error[] = "ERR authentication required\r\n";
                    queueTcpBytes(s, (const uint8_t *)error, sizeof(error) - 1);
                    s.closeAfterReply = true;
                }
            } else if (s.lineTooLong) {
                static const char error[] = "[ERROR] Line too long - ignored\r\n";
                queueTcpBytes(s, (const uint8_t *)error, sizeof(error) - 1);
            } else if (s.lineLen > 0) {
                s.line[s.lineLen] = '\0';
                queueTcpCommand(s, s.line);
            }
            s.lineLen = 0;
            s.lineTooLong = false;
            break;  // wait until this reply is sent before reading more
        }
        if (s.lineLen < netlink::COMMAND_LINE_SIZE - 1) {
            s.line[s.lineLen++] = (char)c;
        } else {
            s.lineTooLong = true;
        }
        if (!s.authenticated && s.lineTooLong) {
            stopTcp(s);
            return;
        }
    }
}

void sendTcp(TcpSlot &s) {
    if (s.txPos >= s.txLen) {
        s.txLen = s.txPos = 0;
        return;
    }
    size_t left = s.txLen - s.txPos;
    size_t n = left > 512 ? 512 : left;
    int sent = socketSend(s.client, (const uint8_t *)s.tx + s.txPos, n);
    if (sent < 0) {
        drainTcpInput(s);
        stopTcp(s);
        return;
    }
    if (!sent) return;
    s.txPos += (size_t)sent;
    s.lastMs = millis();
    if (s.txPos == s.txLen) {
        s.txLen = s.txPos = 0;
        if (s.closeAfterReply) stopTcp(s);
    }
}

void stopPendingTcp() {
    if (g_tcpPending.open) g_tcpPending.client.stop();
    g_tcpPending.open = false;
    g_tcpPending.ready = false;
    g_tcpPending.lineLen = 0;
}

void servicePendingTcp() {
    PendingTcp &p = g_tcpPending;
    if (!p.open) return;
    if (!p.ready) {
        while (p.client.available() > 0) {
            int c = p.client.read();
            if (c < 0) break;
            if (c == '\r' || c == '\n') {
                p.line[p.lineLen] = '\0';
                if (validAuthLine(p.line)) {
                    p.ready = true;
                    p.startedMs = millis();
                } else {
                    static const char error[] = "ERR authentication failed\r\n";
                    socketSend(p.client, (const uint8_t *)error, sizeof(error) - 1);
                    stopPendingTcp();
                }
                break;
            }
            if (p.lineLen < netlink::COMMAND_LINE_SIZE - 1) p.line[p.lineLen++] = (char)c;
            else { stopPendingTcp(); return; }
        }
        if (!p.client.connected() && !p.ready) { stopPendingTcp(); return; }
        if (!p.ready && millis() - p.startedMs > kUnauthenticatedTimeoutMs) {
            stopPendingTcp();
            return;
        }
    }

    if (p.ready) {
        for (TcpSlot &s : g_tcp) {
            if (s.open) continue;
            s.client = p.client;
            s.open = true;
            s.authenticated = true;
            s.closeAfterReply = false;
            s.protocolChecked = true;
            s.firstLen = 0;
            s.lineLen = 0;
            s.lineTooLong = false;
            s.txLen = s.txPos = 0;
            static const char ok[] = "OK\r\n";
            queueTcpBytes(s, (const uint8_t *)ok, sizeof(ok) - 1);
            p.open = false;  // the active slot now owns the socket
            p.ready = false;
            return;
        }
        if (millis() - p.startedMs > kIoTimeoutMs) stopPendingTcp();
    }
}

void serviceTcp() {
    for (TcpSlot &s : g_tcp) {
        if (!s.open) continue;
        if (s.txPos >= s.txLen) readTcp(s);
        if (!s.open) continue;
        if (s.txPos < s.txLen) sendTcp(s);
        if (!s.open) continue;

        bool connected = s.client.connected();
        if (!connected && s.txPos >= s.txLen) {
            drainTcpInput(s);  // preserve a buffered stop, discard everything else
            stopTcp(s);
        }
        unsigned long timeout = s.authenticated ? kIoTimeoutMs : kUnauthenticatedTimeoutMs;
        if (s.open && millis() - s.startedMs > timeout) {
            drainTcpInput(s);
            stopTcp(s);
        }
    }
    if (g_tcpPending.open) {
        servicePendingTcp();
    } else if (tcpHasUnauthenticated()) {
        NetworkClient candidate = g_tcpServer.accept();
        if (candidate) {
            g_tcpPending.client = candidate;
            g_tcpPending.open = true;
            g_tcpPending.ready = false;
            g_tcpPending.lineLen = 0;
            g_tcpPending.startedMs = millis();
        }
    } else {
        for (TcpSlot &s : g_tcp) {
            if (s.open) continue;
            if (tcpHasUnauthenticated()) break;
            NetworkClient candidate = g_tcpServer.accept();
            if (candidate) {
                s.client = candidate;
                s.open = true;
                resetTcp(s);
            }
        }
    }
}

void stopServers() {
    // Preserve complete stop commands that arrived just before a radio loss.
    // Phase 0 drains and closes active slots, then lets a pending client use a
    // freed slot. Phase 1 drains that newly promoted connection.
    g_drainOnlyStop = true;
    for (int phase = 0; phase < 2; ++phase) {
        for (HttpSlot &s : g_http) {
            if (!s.open || s.state != HttpState::Reading) continue;
            while (s.client.available() > 0 && s.rxLen < kHttpRxSize) {
                int c = s.client.read();
                if (c < 0) break;
                s.rx[s.rxLen++] = (char)c;
            }
            s.rx[s.rxLen] = '\0';
            parseHttpRequest(s);
        }
        for (TcpSlot &s : g_tcp) {
            if (!s.open) continue;
            for (int pass = 0; pass < 16 && s.client.available() > 0; ++pass) drainTcpInput(s);
        }
        if (phase == 0) {
            for (HttpSlot &s : g_http) stopHttp(s);
            for (TcpSlot &s : g_tcp) stopTcp(s);
            if (g_httpPending.open) servicePendingHttp();
            if (g_tcpPending.open) servicePendingTcp();
        }
    }
    g_drainOnlyStop = false;
    for (HttpSlot &s : g_http) stopHttp(s);
    for (TcpSlot &s : g_tcp) stopTcp(s);
    stopPendingHttp();
    stopPendingTcp();
    g_httpServer.end();
    g_tcpServer.end();
    MDNS.end();
    g_serversStarted = false;
}

void startServers() {
    g_httpServer.begin(kHttpPort);
    g_tcpServer.begin(kTcpPort);
    if (!g_httpServer || !g_tcpServer) {
        stopServers();
        SerialOut.println("[ERROR] HTTP or TCP server could not start");
        return;
    }
    if (MDNS.begin(kHostname)) {
        MDNS.addService("http", "tcp", kHttpPort);
        MDNS.addService(kHostname, "tcp", kTcpPort);
    }
    g_serversStarted = true;
}

void startJoin() {
    WiFi.mode(WIFI_STA);
    WiFi.setHostname(kHostname);
    WiFi.disconnect();
    if (g_wifi.pass[0]) WiFi.begin(g_wifi.ssid, g_wifi.pass, 0, nullptr, true);
    else WiFi.begin(g_wifi.ssid, nullptr, 0, nullptr, true);
}

void stopRadio() {
    stopServers();
    WiFi.disconnect();
    WiFi.mode(WIFI_OFF);
}

}  // namespace

namespace netlink {

bool available() { return true; }

void begin() {
    loadWifiSettings();
    WiFi.persistent(false);
    WiFi.setHostname(kHostname);
    if (g_wifi.enabled && g_wifi.ssid[0]) startJoin();
    else WiFi.mode(WIFI_OFF);
}

void service() {
    unsigned long now = millis();
    if (now - g_lastWifiPoll >= 250) {
        g_lastWifiPoll = now;
        bool connected = WiFi.status() == WL_CONNECTED;
        if (connected) g_wifiRssi = WiFi.RSSI();
        if (connected && !g_serversStarted && (long)(now - g_serverRetryAfter) >= 0) {
            startServers();
            g_serverRetryAfter = now + 5000;
        }
        if (!connected && g_serversStarted) stopServers();
    }
    if (WiFi.status() != WL_CONNECTED) return;
    serviceHttp();
    serviceTcp();
}

bool handleWifiCommand(char *line) {
    if (!firstWordIsWifi(line)) return false;
    char buffer[netlink::COMMAND_LINE_SIZE];
    copyText(buffer, sizeof(buffer), line);
    char *p = buffer;
    takeWord(p);  // wifi
    char *subcommand = takeWord(p);
    if (!subcommand) {
        SerialOut.println("[ERROR] Usage: wifi status | wifi ssid <name> | wifi pass [password] | wifi token <value> | wifi on | wifi off | wifi clear");
        return true;
    }
    // Consume one separator after the subcommand. Any further spaces belong
    // to the SSID or passphrase and are preserved verbatim.
    char *value = p;

    if (wordEquals(subcommand, "status")) {
        printWifiStatus();
        return true;
    }
    if (g_fromNetwork) {
        SerialOut.println("[ERROR] Wi-Fi setup changes are USB-serial only");
        return true;
    }
    if (!networkConfigAllowed()) {
        SerialOut.println("[ERROR] Stop the fan before changing Wi-Fi settings");
        return true;
    }
    if (wordEquals(subcommand, "token")) {
        if (!validToken(value)) {
            SerialOut.println("[ERROR] Command token must be 8-63 visible ASCII characters without spaces");
            return true;
        }
        char previous[64];
        copyText(previous, sizeof(previous), g_wifi.token);
        copyText(g_wifi.token, sizeof(g_wifi.token), value);
        if (!saveWifiSettings()) {
            copyText(g_wifi.token, sizeof(g_wifi.token), previous);
            return true;
        }
        SerialOut.println("[WIFI] Command token stored; HTTP and TCP now require it");
    } else if (wordEquals(subcommand, "ssid")) {
        if (!validSsid(value)) {
            SerialOut.println("[ERROR] SSID must contain 1-32 bytes without control characters");
            return true;
        }
        char previous[33];
        copyText(previous, sizeof(previous), g_wifi.ssid);
        copyText(g_wifi.ssid, sizeof(g_wifi.ssid), value);
        if (!saveWifiSettings()) {
            copyText(g_wifi.ssid, sizeof(g_wifi.ssid), previous);
            return true;
        }
        SerialOut.println("[WIFI] SSID stored; send wifi on to join");
    } else if (wordEquals(subcommand, "pass")) {
        if (!validPass(value)) {
            SerialOut.println("[ERROR] Passphrase must be empty, 8-63 printable ASCII characters, or 64 hex digits");
            return true;
        }
        char previous[65];
        copyText(previous, sizeof(previous), g_wifi.pass);
        copyText(g_wifi.pass, sizeof(g_wifi.pass), value);
        if (!saveWifiSettings()) {
            copyText(g_wifi.pass, sizeof(g_wifi.pass), previous);
            return true;
        }
        SerialOut.println("[WIFI] Passphrase stored; send wifi on to join");
    } else if (wordEquals(subcommand, "on")) {
        if (!g_wifi.ssid[0]) {
            SerialOut.println("[ERROR] Set an SSID before wifi on");
            return true;
        }
        bool previousEnabled = g_wifi.enabled;
        g_wifi.enabled = true;
        if (!saveWifiSettings()) {
            g_wifi.enabled = previousEnabled;
            return true;
        }
        startJoin();
        SerialOut.println("[WIFI] Joining network; use wifi status for the result");
    } else if (wordEquals(subcommand, "off")) {
        bool previousEnabled = g_wifi.enabled;
        g_wifi.enabled = false;
        if (!saveWifiSettings()) {
            g_wifi.enabled = previousEnabled;
            return true;
        }
        stopRadio();
        SerialOut.println("[WIFI] Radio off");
    } else if (wordEquals(subcommand, "clear")) {
        WifiSettings previous = g_wifi;
        g_wifi = WifiSettings{};
        if (!clearWifiSettings()) {
            g_wifi = previous;
            return true;
        }
        stopRadio();
        SerialOut.println("[WIFI] Network settings erased");
    } else {
        SerialOut.println("[ERROR] Unknown wifi subcommand - type help");
    }
    return true;
}

void printStatusFields() {
    printNetworkFields(false);
}

}  // namespace netlink

#else  // USB-serial-only boards

namespace {
bool firstWordIsWifi(const char *line) {
    while (*line == ' ' || *line == '\t') ++line;
    const char *start = line;
    while (*line && *line != ' ' && *line != '\t') ++line;
    return (size_t)(line - start) == 4 &&
           tolower((unsigned char)start[0]) == 'w' &&
           tolower((unsigned char)start[1]) == 'i' &&
           tolower((unsigned char)start[2]) == 'f' &&
           tolower((unsigned char)start[3]) == 'i';
}
}  // namespace

namespace netlink {

bool available() { return false; }
void begin() {}
void service() {}

bool handleWifiCommand(char *line) {
    if (!firstWordIsWifi(line)) return false;
    SerialOut.println("[ERROR] Wi-Fi is not available in this board image");
    return true;
}

void printStatusFields() {
    SerialOut.print("|WIFI=UNAVAILABLE");
}

}  // namespace netlink

#endif
