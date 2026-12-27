// Runs NetLink.cpp and McpServer.cpp on a PC with a pretend tunnel.
// Usage: net_check [usb]   "usb": hosts count as connected on the USB cable.
#include <WiFi.h>
#include <ESPmDNS.h>
#include <cassert>
#include "NetLink.h"
#include "UsbNet.h"
#include "dhcp_reply.h"

FakeSerial Serial;
FakeWiFi WiFi;
FakeNetwork Network;
FakeMdns MDNS;

static bool g_usb = false;
static double g_target = 0;

namespace usbnet {
bool begin() { return true; }
void service() {}
bool isUsbPeer(const IPAddress &, const IPAddress &) { return g_usb; }
}  // namespace usbnet

bool networkConfigAllowed() { return g_target == 0; }

void executeCommandForLink(const char *line, CommandCapture &capture, bool overUsb) {
    capture.clear();
    SerialOut.setCapture(&capture);
    char buffer[netlink::COMMAND_LINE_SIZE], text[200];
    snprintf(buffer, sizeof(buffer), "%s", line);
    char *end;
    double number = strtod(buffer, &end);
    if (netlink::handleWifiCommand(buffer, overUsb)) {
    } else if (strcmp(line, "rssi_calls") == 0) {
        snprintf(text, sizeof(text), "%d", WiFi.rssiCalls);
        SerialOut.println(text);
    } else if (strcmp(line, "status") == 0) {
        double t = millis() / 1000.0;
        snprintf(text, sizeof(text), "STATUS|t=%.0f|V=%.2f|SP=%.2f|PWM=%d|P=%.2f|Baro=101325.00|Temp=20.0|Density=1.2041|Mode=PID|Kp=25.000|Ki=10.000|Kd=15.000|Avg=5",
                 t, g_target ? g_target + ((int)t % 5) * 0.1 : 0.0, g_target, (int)g_target * 8, 0.6 * g_target * g_target);
        SerialOut.print(text);
        netlink::printStatusFields();
        SerialOut.println();
    } else if (strcmp(line, "help") == 0) {   // longer than one send
        for (int i = 0; i < 50; ++i) SerialOut.println("0123456789012345678901234567890123456789");
    } else if (strcmp(line, "stop") == 0 || (*line && !*end)) {
        g_target = *line == 's' ? 0 : number;
        snprintf(text, sizeof(text), "[SERIAL] New target: %.2f m/s", g_target);
        SerialOut.println(text);
    } else {
        SerialOut.print("[ERROR] Unknown command: ");
        SerialOut.println(line);
    }
    SerialOut.setCapture(nullptr);
}

static void checkDhcp() {
    const uint8_t board[4] = {192, 168, 242, 1}, host[4] = {192, 168, 242, 2};
    uint8_t in[300] = {1, 1, 6}, out[kDhcpReplySize];
    const uint8_t options[] = {99, 130, 83, 99, 53, 1, 1, 255};  // DISCOVER
    memcpy(in + 236, options, sizeof(options));
    assert(dhcpReply(in, sizeof(in), board, host, out) == kDhcpReplySize);
    assert(out[242] == 2 && memcmp(out + 16, host, 4) == 0);     // OFFER of the host address
    assert(dhcpReply(in, 239, board, host, out) == 0);           // cut off
}

static void checkUsbFilter() {
    const uint8_t board[4] = {192, 168, 242, 1}, other[4] = {192, 168, 1, 50};
    uint8_t frame[54] = {};
    frame[12] = 8;  // IPv4 EtherType
    memcpy(frame + 26, board, 4);  // IPv4 source after the 14-byte Ethernet header
    assert(usbnet::usbForwardAllowed(frame, sizeof(frame), board));
    memcpy(frame + 26, other, 4);
    assert(!usbnet::usbForwardAllowed(frame, sizeof(frame), board));  // forwarded Wi-Fi packet
    frame[12] = 6;  // ARP is not forwarded IP traffic
    assert(usbnet::usbForwardAllowed(frame, sizeof(frame), board));
    assert(usbnet::usbForwardAllowed(frame, 10, board));
}

int main(int argc, char **argv) {
#ifdef _WIN32
    WSADATA data;
    WSAStartup(MAKEWORD(2, 2), &data);
#endif
    checkDhcp();
    checkUsbFilter();
    g_usb = argc > 1 && strcmp(argv[1], "usb") == 0;
    netlink::begin();
    for (;;) {
        netlink::service();
#ifdef _WIN32
        Sleep(1);
#else
        usleep(1000);
#endif
    }
}
