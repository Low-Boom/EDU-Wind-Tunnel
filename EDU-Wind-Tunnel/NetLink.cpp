#include "NetLink.h"

#include <ctype.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>

namespace {

// Cuts the next word out of p. Returns nullptr at the end of the line.
char *takeWord(char *&p) {
    while (*p == ' ' || *p == '\t') ++p;
    if (!*p) return nullptr;
    char *word = p;
    while (*p && *p != ' ' && *p != '\t') ++p;
    if (*p) *p++ = '\0';
    return word;
}

bool firstWordIsWifi(const char *line) {
    line += strspn(line, " \t");
    return strcspn(line, " \t") == 4 && strncasecmp(line, "wifi", 4) == 0;
}

}  // namespace

#include <WiFi.h>
#include <Preferences.h>
#include <ESPmDNS.h>
#include <NetworkClient.h>
#include <NetworkServer.h>
#include <errno.h>
#include <lwip/sockets.h>
#include "McpServer.h"
#include "UsbNet.h"
#include "web_page.h"

namespace {

constexpr uint16_t kHttpPort = 80;
constexpr uint16_t kTcpPort = 4242;
constexpr size_t kHttpRxSize = 4096;
constexpr size_t kHttpSlots = 4;
constexpr size_t kTcpSlots = 2;
constexpr unsigned long kHttpTimeoutMs = 5000;
constexpr unsigned long kTcpStallMs = 1000;
constexpr size_t kTcpBytesPerPass = 256;
constexpr char kHostname[] = "edu-wind-tunnel";
constexpr char kUsbAddress[] = "192.168.242.1";
constexpr uint32_t kSettingsMagic = 0x45555432;

struct WifiSettings {
    uint32_t magic = kSettingsMagic;
    bool enabled = false;
    char ssid[33] = "";
    char pass[65] = "";
};

WifiSettings g_wifi;
Preferences g_prefs;
bool g_usbStarted = false;
bool g_mdnsStarted = false;
unsigned long g_lastWifiPoll = 0;

NetworkServer g_httpServer(kHttpPort, 4);
NetworkServer g_tcpServer(kTcpPort, 2);

struct HttpSlot {
    NetworkClient client;
    bool open = false;
    bool sending = false;
    bool usb = false;                   // the peer is on the USB cable
    char rx[kHttpRxSize + 1];
    size_t rxLen = 0;
    unsigned long startedMs = 0;
    char head[256];
    size_t headLen = 0;
    size_t headPos = 0;
    const char *body = nullptr;
    char *ownedBody = nullptr;          // a body that stopHttp() must free
    size_t bodyLen = 0;
    size_t bodyPos = 0;
    CommandCapture capture;
};

struct TcpSlot {
    NetworkClient client;
    bool open = false;
    bool usb = false;
    bool firstLine = true;
    char line[netlink::COMMAND_LINE_SIZE];
    size_t lineLen = 0;
    bool lineTooLong = false;
    size_t txPos = 0;                   // position in capture, which holds the reply
    unsigned long sentMs = 0;           // when the host last took data
    CommandCapture capture;
};

HttpSlot g_http[kHttpSlots];
TcpSlot g_tcp[kTcpSlots];

// ---- Stored Wi-Fi setup ----

bool saveSettings(const WifiSettings &settings) {
    // One blob: the update is stored completely or not at all.
    WifiSettings stored;
    bool ok = g_prefs.begin("edu-wt", false);
    if (ok) {
        ok = g_prefs.putBytes("settings", &settings, sizeof(settings)) == sizeof(settings) &&
             g_prefs.getBytes("settings", &stored, sizeof(stored)) == sizeof(stored) &&
             memcmp(&stored, &settings, sizeof(stored)) == 0;
        g_prefs.end();
    }
    if (ok) g_wifi = settings;
    else SerialOut.println("[ERROR] Wi-Fi settings were not stored");
    return ok;
}

void loadSettings() {
    if (!g_prefs.begin("edu-wt", true)) return;
    WifiSettings stored;
    if (g_prefs.getBytes("settings", &stored, sizeof(stored)) == sizeof(stored) &&
        stored.magic == kSettingsMagic) {
        stored.ssid[sizeof(stored.ssid) - 1] = '\0';
        stored.pass[sizeof(stored.pass) - 1] = '\0';
        g_wifi = stored;
    }
    g_prefs.end();
}

const char *wifiState() {
    switch (WiFi.status()) {
        case WL_CONNECTED: return "CONNECTED";
        case WL_CONNECT_FAILED: return "FAILED";
        case WL_NO_SSID_AVAIL: return "NOT_FOUND";
        case WL_CONNECTION_LOST: return "LOST";
        default: return g_wifi.enabled ? "JOINING" : "OFF";
    }
}

void printWifiStatus() {
    SerialOut.print("[WIFI] State: ");
    SerialOut.print(wifiState());
    SerialOut.print(" | SSID: ");
    SerialOut.print(g_wifi.ssid[0] ? g_wifi.ssid : "(not set)");
    SerialOut.print(" | Passphrase: ");
    SerialOut.println(g_wifi.pass[0] ? "set" : "none/open");
    if (WiFi.status() == WL_CONNECTED) {
        String ip = WiFi.localIP().toString();
        SerialOut.print("        Address: ");
        SerialOut.println(ip.c_str());
    }
    SerialOut.print("        USB address: ");
    SerialOut.println(g_usbStarted ? kUsbAddress : "not available");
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
    if (n == 0) return true;            // open network
    if (n < 8 || n > 64) return false;
    for (const unsigned char *p = (const unsigned char *)s; *p; ++p) {
        // 64 characters are the key itself, in hexadecimal
        if (n == 64 ? !isxdigit(*p) : (*p < 0x20 || *p > 0x7e)) return false;
    }
    return true;
}

void startJoin() {
    WiFi.mode(WIFI_STA);
    WiFi.setHostname(kHostname);
    WiFi.disconnect();
    WiFi.begin(g_wifi.ssid, g_wifi.pass[0] ? g_wifi.pass : nullptr, 0, nullptr, true);
}

void stopRadio() {
    WiFi.disconnect();
    WiFi.mode(WIFI_OFF);
}

// ---- Sockets ----

// Nonblocking send. Positive: bytes sent. Zero: try again later. Negative:
// fatal socket error. NetworkClient::write() can wait for socket room; the fan
// controller must not wait for a browser or a TCP host.
int socketSend(NetworkClient &client, const char *data, size_t size) {
    int sent = ::send(client.fd(), data, size > 1436 ? 1436 : size, MSG_DONTWAIT);
    if (sent < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) return 0;
    return sent;
}

bool peerIsUsb(NetworkClient &client) {
    return usbnet::isUsbPeer(client.localIP(), client.remoteIP());
}

// ---- HTTP: control page, API and MCP ----

void stopHttp(HttpSlot &s) {
    s.client.stop();
    free(s.ownedBody);
    s.ownedBody = nullptr;
    s.open = false;
}

void httpRespond(HttpSlot &s, const char *status, const char *contentType, const char *body, size_t bodyLen) {
    s.headLen = (size_t)snprintf(s.head, sizeof(s.head),
                                 "HTTP/1.1 %s\r\nContent-Type: %s\r\nContent-Length: %u\r\n"
                                 "Connection: close\r\nCache-Control: no-store\r\n"
                                 "X-Frame-Options: DENY\r\nX-Content-Type-Options: nosniff\r\n\r\n",
                                 status, contentType, (unsigned)bodyLen);
    s.headPos = 0;
    s.body = body;
    s.bodyLen = bodyLen;
    s.bodyPos = 0;
    s.sending = true;
    s.startedMs = millis();             // a calibration can take longer than the time limit
}

void httpRespondText(HttpSlot &s, const char *status, const char *text) {
    httpRespond(s, status, "text/plain; charset=utf-8", text, strlen(text));
}

void httpRespondCapture(HttpSlot &s) {
    httpRespondText(s, "200 OK", s.capture.c_str());
}

const char *httpHeader(const char *rx, size_t bodyAt, const char *name) {
    const char *end = rx + bodyAt;
    size_t n = strlen(name);
    for (const char *line = strstr(rx, "\r\n"); line && line + 2 < end; line = strstr(line, "\r\n")) {
        line += 2;
        if (strncasecmp(line, name, n) == 0 && line[n] == ':') {
            line += n + 1;
            return line + strspn(line, " \t");
        }
    }
    return nullptr;
}

// Only the board's own address or name: refuses DNS-rebinding pages.
bool httpOwnHost(const char *rx, size_t bodyAt) {
    const char *host = httpHeader(rx, bodyAt, "Host");
    if (!host) return false;
    size_t n = strcspn(host, "\r");
    if (n > 0 && strspn(host, "0123456789.:") == n) return true;
    size_t nameLen = strlen(kHostname);
    if (strncasecmp(host, kHostname, nameLen) != 0) return false;
    host += nameLen;
    if (strncasecmp(host, ".local", 6) == 0) host += 6;
    return *host == '\r' || *host == ':';
}

const char *runForMcp(const char *line, void *context) {
    HttpSlot &s = *(HttpSlot *)context;
    executeCommandForLink(line, s.capture, s.usb);
    return s.capture.c_str();
}

void parseHttpRequest(HttpSlot &s) {
    s.rx[s.rxLen] = '\0';
    const char *end = strstr(s.rx, "\r\n\r\n");
    if (!end) {
        if (s.rxLen == kHttpRxSize) httpRespondText(s, "431 Request Header Fields Too Large", "request too large\n");
        return;
    }
    size_t bodyAt = (size_t)(end - s.rx) + 4;
    char method[8] = "", uri[32] = "";
    if (sscanf(s.rx, "%7s %31s", method, uri) != 2) {
        httpRespondText(s, "400 Bad Request", "invalid request\n");
        return;
    }
    bool get = strcmp(method, "GET") == 0;
    bool post = strcmp(method, "POST") == 0;
    bool isMcp = strcmp(uri, "/mcp") == 0;
    if (get && strcmp(uri, "/") == 0) {
        httpRespond(s, "200 OK", "text/html; charset=utf-8", kWebPage, kWebPageLen);
        return;
    }
    if (!isMcp && !(get && strcmp(uri, "/api/state") == 0) && !(post && strcmp(uri, "/api/command") == 0)) {
        httpRespondText(s, "404 Not Found", "not found\n");
        return;
    }
    // There is no password, but the web page of another site must not control the
    // fan. A browser sends this header or a JSON body to another site only after
    // it asks the server, and this server never agrees.
    const char *type = httpHeader(s.rx, bodyAt, "Content-Type");
    bool allowed = isMcp ? get || (type && strncasecmp(type, "application/json", 16) == 0)
                         : httpHeader(s.rx, bodyAt, "X-EDU-Wind-Tunnel") != nullptr;
    if (!allowed || !httpOwnHost(s.rx, bodyAt)) {
        httpRespondText(s, "403 Forbidden",
                        isMcp ? "the board's own Host and Content-Type: application/json are required\n"
                              : "the board's own Host and the header X-EDU-Wind-Tunnel are required\n");
        return;
    }
    if (isMcp && !post) {               // no server-sent event stream, no session
        httpRespondText(s, "405 Method Not Allowed", "use POST\n");
        return;
    }
    if (get) {
        executeCommandForLink("status", s.capture, s.usb);
        httpRespondCapture(s);
        return;
    }

    const char *length = httpHeader(s.rx, bodyAt, "Content-Length");
    if (!length || !isdigit((unsigned char)*length)) {
        httpRespondText(s, "411 Length Required", "Content-Length is required\n");
        return;
    }
    size_t bodyLen = strtoul(length, nullptr, 10);
    if (bodyLen > kHttpRxSize - bodyAt) {
        httpRespondText(s, "413 Content Too Large", "request too large\n");
        return;
    }
    if (s.rxLen < bodyAt + bodyLen) return;  // wait for the body
    char *body = s.rx + bodyAt;
    body[bodyLen] = '\0';

    if (isMcp) {
        bool outOfMemory;
        s.ownedBody = mcp::handle(body, runForMcp, &s, outOfMemory);
        if (s.ownedBody) httpRespond(s, "200 OK", "application/json", s.ownedBody, strlen(s.ownedBody));
        else httpRespondText(s, outOfMemory ? "503 Service Unavailable" : "202 Accepted", "");
        return;
    }
    while (bodyLen && (body[bodyLen - 1] == '\r' || body[bodyLen - 1] == '\n')) body[--bodyLen] = '\0';
    if (!bodyLen || strlen(body) != bodyLen || strpbrk(body, "\r\n")) {
        httpRespondText(s, "400 Bad Request", "send one command line\n");
        return;
    }
    executeCommandForLink(body, s.capture, s.usb);
    httpRespondCapture(s);
}

void sendHttp(HttpSlot &s) {
    bool head = s.headPos < s.headLen;
    size_t &pos = head ? s.headPos : s.bodyPos;
    size_t left = (head ? s.headLen : s.bodyLen) - pos;
    int sent = left ? socketSend(s.client, (head ? s.head : s.body) + pos, left) : 0;
    if (sent > 0) pos += (size_t)sent;
    if (sent < 0 || (s.headPos == s.headLen && s.bodyPos == s.bodyLen)) stopHttp(s);
}

void serviceHttp() {
    for (HttpSlot &s : g_http) {
        if (!s.open) {
            s.client = g_httpServer.accept();
            if (!s.client) continue;
            s.open = true;
            s.sending = false;
            s.usb = peerIsUsb(s.client);
            s.rxLen = 0;
            s.startedMs = millis();
        }
        if (!s.sending) {
            int waiting = s.client.available();
            if (waiting > 0 && s.rxLen < kHttpRxSize) {
                size_t room = kHttpRxSize - s.rxLen;
                int n = s.client.read((uint8_t *)s.rx + s.rxLen, (size_t)waiting < room ? (size_t)waiting : room);
                if (n > 0) s.rxLen += (size_t)n;
                parseHttpRequest(s);
            } else if (!s.client.connected()) {
                stopHttp(s);
                continue;
            }
        }
        if (s.sending) sendHttp(s);
        if (s.open && millis() - s.startedMs > kHttpTimeoutMs) stopHttp(s);
    }
}

// ---- TCP: the serial command set, one line per command ----

void stopTcp(TcpSlot &s) {
    s.client.stop();
    s.open = false;
}

void runTcpLine(TcpSlot &s) {
    s.line[s.lineLen] = '\0';
    // A web page can make a browser send a request here, with commands in its
    // body. Such a connection starts with an HTTP request line: drop it.
    if (s.firstLine && (s.lineTooLong || strstr(s.line, " HTTP/"))) {
        stopTcp(s);
        return;
    }
    s.txPos = 0;
    s.sentMs = millis();
    s.capture.clear();
    if (s.lineTooLong) {
        s.capture.println("[ERROR] Line too long - ignored");
    } else if (s.lineLen > 0) {
        executeCommandForLink(s.line, s.capture, s.usb);
    }
    if (s.lineLen > 0) s.firstLine = false;
    s.lineLen = 0;
    s.lineTooLong = false;
}

void readTcp(TcpSlot &s) {
    for (size_t i = 0; i < kTcpBytesPerPass && s.client.available() > 0; ++i) {
        int c = s.client.read();
        if (c < 0) return;
        if (c == '\r' || c == '\n') {
            runTcpLine(s);
            return;                     // send this reply before reading more
        }
        if (s.lineLen < sizeof(s.line) - 1) s.line[s.lineLen++] = (char)c;
        else s.lineTooLong = true;
    }
}

void openTcp(TcpSlot &s, NetworkClient &client) {
    s.client = client;
    // Keepalive frees a slot when a host disappears without closing cleanly.
    int on = 1, idle = 10, interval = 5, count = 3, fd = s.client.fd();
    setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &on, sizeof(on));
    setsockopt(fd, IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof(idle));
    setsockopt(fd, IPPROTO_TCP, TCP_KEEPINTVL, &interval, sizeof(interval));
    setsockopt(fd, IPPROTO_TCP, TCP_KEEPCNT, &count, sizeof(count));
    s.open = true;
    s.usb = peerIsUsb(s.client);
    s.firstLine = true;
    s.lineLen = 0;
    s.lineTooLong = false;
    s.txPos = 0;
    s.sentMs = millis();
    s.capture.clear();
}

void serviceTcp() {
    // Accept even when both slots are occupied. Otherwise a third host's stop
    // can remain in the listen backlog forever. Replace the oldest connection.
    NetworkClient client = g_tcpServer.accept();
    if (client) {
        TcpSlot *slot = nullptr;
        for (TcpSlot &s : g_tcp) {
            if (!s.open) {
                slot = &s;
                break;
            }
        }
        if (!slot) {
            slot = &g_tcp[0];
            for (TcpSlot &s : g_tcp) {
                if (s.sentMs < slot->sentMs) slot = &s;
            }
            stopTcp(*slot);
        }
        openTcp(*slot, client);
    }

    for (TcpSlot &s : g_tcp) {
        if (!s.open) continue;
        // The next command waits for the reply before it. But a stop must run
        // also when the host does not read: after 1 s the reply is given up.
        if (s.txPos == s.capture.length() || millis() - s.sentMs > kTcpStallMs) readTcp(s);
        if (!s.open) continue;
        size_t left = s.capture.length() - s.txPos;
        int sent = left ? socketSend(s.client, s.capture.c_str() + s.txPos, left) : 0;
        if (sent > 0) {
            s.txPos += (size_t)sent;
            s.sentMs = millis();
        } else if (sent < 0) {
            s.txPos = s.capture.length();  // the peer is gone; do not delay each line
        }
        // The core can buffer unread input after connected() returns false.
        // Drain that input before closing; only a peer with no input is done.
        if (!s.client.connected() && s.client.available() <= 0) stopTcp(s);
    }
}

}  // namespace

namespace netlink {

void begin() {
    Network.begin();
    g_usbStarted = usbnet::begin();
    if (!g_usbStarted) SerialOut.println("[WARN] The USB network link did not start");
    loadSettings();
    WiFi.persistent(false);
    if (g_wifi.enabled && g_wifi.ssid[0]) startJoin();
    g_httpServer.begin();
    g_tcpServer.begin();
    if (!g_httpServer || !g_tcpServer) SerialOut.println("[ERROR] HTTP or TCP server could not start");
}

void service() {
    usbnet::service();
    unsigned long now = millis();
    if (now - g_lastWifiPoll >= 1000) {
        g_lastWifiPoll = now;
        // Do not call WiFi.RSSI() here: on ESP-Hosted it can wait for the C6.
        if (WiFi.status() == WL_CONNECTED) {
            if (!g_mdnsStarted && MDNS.begin(kHostname)) {
                g_mdnsStarted = true;
                MDNS.addService("http", "tcp", kHttpPort);
            }
        }
    }
    serviceHttp();
    serviceTcp();
}

bool handleWifiCommand(char *line, bool mayChange) {
    if (!firstWordIsWifi(line)) return false;
    char buffer[COMMAND_LINE_SIZE];
    snprintf(buffer, sizeof(buffer), "%s", line);
    char *value = buffer;
    takeWord(value);                    // wifi
    const char *subcommand = takeWord(value);
    // One separator is consumed. Further spaces belong to the SSID or passphrase.
    if (!subcommand) {
        SerialOut.println("[ERROR] Usage: wifi status | wifi ssid <name> | wifi pass [password] | wifi on | wifi off | wifi clear");
        return true;
    }
    if (strcasecmp(subcommand, "status") == 0) {
        printWifiStatus();
        return true;
    }
    if (!mayChange) {
        SerialOut.println("[ERROR] Wi-Fi setup changes need the USB cable");
        return true;
    }
    if (!networkConfigAllowed()) {
        SerialOut.println("[ERROR] Stop the fan before changing Wi-Fi settings");
        return true;
    }
    WifiSettings changed = g_wifi;
    if (strcasecmp(subcommand, "ssid") == 0) {
        if (!validSsid(value)) {
            SerialOut.println("[ERROR] SSID must contain 1-32 bytes without control characters");
            return true;
        }
        strcpy(changed.ssid, value);
        if (saveSettings(changed)) SerialOut.println("[WIFI] SSID stored; send wifi on to join");
    } else if (strcasecmp(subcommand, "pass") == 0) {
        if (!validPass(value)) {
            SerialOut.println("[ERROR] Passphrase must be empty, 8-63 printable ASCII characters, or 64 hex digits");
            return true;
        }
        strcpy(changed.pass, value);
        if (saveSettings(changed)) SerialOut.println("[WIFI] Passphrase stored; send wifi on to join");
    } else if (strcasecmp(subcommand, "on") == 0) {
        if (!g_wifi.ssid[0]) {
            SerialOut.println("[ERROR] Set an SSID before wifi on");
            return true;
        }
        changed.enabled = true;
        if (saveSettings(changed)) {
            startJoin();
            SerialOut.println("[WIFI] Joining network; use wifi status for the result");
        }
    } else if (strcasecmp(subcommand, "off") == 0) {
        changed.enabled = false;
        if (saveSettings(changed)) {
            stopRadio();
            SerialOut.println("[WIFI] Radio off");
        }
    } else if (strcasecmp(subcommand, "clear") == 0) {
        memset(&changed, 0, sizeof(changed));
        changed.magic = kSettingsMagic;
        if (saveSettings(changed)) {
            stopRadio();
            SerialOut.println("[WIFI] Network settings erased");
        }
    } else {
        SerialOut.println("[ERROR] Unknown wifi subcommand - type help");
    }
    return true;
}

void printStatusFields() {
    SerialOut.print("|WIFI=");
    SerialOut.print(wifiState());
    if (WiFi.status() == WL_CONNECTED) {
        String ip = WiFi.localIP().toString();
        SerialOut.print("|IP=");
        SerialOut.print(ip.c_str());
    }
}

}  // namespace netlink
