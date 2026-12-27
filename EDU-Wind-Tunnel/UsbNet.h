#pragma once

// USB network link (ESP32-P4): on the chip's own full-speed USB port the board
// is a network adapter (USB CDC-NCM). The computer gets an address on it and
// opens the control page at http://192.168.242.1/ without Wi-Fi. The serial
// port stays on UART0 (the USB-UART connector).
#include <Arduino.h>
#include <string.h>

namespace usbnet {

// Forwarded Wi-Fi packets keep their original IP source. Only locally sourced
// IPv4 packets may leave through the USB interface; ARP and short frames pass.
inline bool usbForwardAllowed(const uint8_t *buffer, size_t len, const uint8_t boardIp[4]) {
    if (len < 34) return true;
    const uint8_t *b = (const uint8_t *)buffer;
    return b[12] != 8 || b[13] != 0 || memcmp(b + 26, boardIp, 4) == 0;
}

// Call once. False if the USB network adapter could not start.
bool begin();

// From loop(): answers DHCP requests from the computer on the cable.
void service();

// True if a connection uses the USB address pair. This is a routing hint, not
// proof of the interface: a Wi-Fi host can spoof these addresses. Do not use
// it for authentication.
bool isUsbPeer(const IPAddress &local, const IPAddress &remote);

}  // namespace usbnet
