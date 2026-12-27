#pragma once

#include <Arduino.h>
#include "SerialOut.h"

// Communication links of the ESP32-P4 image: control page and HTTP API, MCP and
// TCP commands, over the USB network link (UsbNet.h) and Wi-Fi. The other
// supported boards keep the serial port only.
namespace netlink {

// Must match SERIAL_LINE_SIZE in EDU-Wind-Tunnel.ino. It also holds a Wi-Fi
// passphrase command without splitting a passphrase at spaces.
constexpr size_t COMMAND_LINE_SIZE = 128;

void begin();
void service();

// Returns true when line is a wifi command. The function also prints its
// reply through SerialOut, so HTTP/TCP capture receives the same text.
// mayChange: the command came over a cable, so it may change the setup.
bool handleWifiCommand(char *line, bool mayChange);

// Appends network fields to the STATUS reply, without a trailing newline.
void printStatusFields();

}  // namespace netlink

// Executes one command with all firmware output captured in `capture`.
// Implemented beside handleCommand() in the sketch.
void executeCommandForLink(const char *line, CommandCapture &capture, bool overUsb);

// Wi-Fi changes are refused while the fan or a tuner is active.
bool networkConfigAllowed();
