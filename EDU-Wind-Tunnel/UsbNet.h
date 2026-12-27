#pragma once

// USB network link (ESP32-P4): on the chip's own full-speed USB port the board
// is a network adapter (USB CDC-NCM). The computer gets an address on it and
// opens the control page at http://192.168.242.1/ without Wi-Fi. The serial
// port stays on UART0 (the USB-UART connector).
#include <Arduino.h>

namespace usbnet {

// Call once. False if the USB network adapter could not start.
bool begin();

// From loop(): answers DHCP requests from the computer on the cable.
void service();

// True if a connection with these end points came over the USB cable. Both
// addresses are checked: a Wi-Fi host can send to the USB address, but the
// replies to a 192.168.242.x host go out on the cable only.
bool isUsbPeer(const IPAddress &local, const IPAddress &remote);

}  // namespace usbnet
