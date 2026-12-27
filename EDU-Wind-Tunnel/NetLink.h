#pragma once

#include <Arduino.h>
#include "SerialOut.h"

// Communication links for the ESP32-P4 image. The other supported boards
// keep the original USB-serial-only build.
namespace netlink {

// Must match SERIAL_LINE_SIZE in EDU-Wind-Tunnel.ino. It also holds a Wi-Fi
// passphrase command without splitting a passphrase at spaces.
constexpr size_t COMMAND_LINE_SIZE = 128;

bool available();
void begin();
void service();

// Returns true when line is a wifi command. The function also prints its
// reply through SerialOut, so HTTP/TCP capture receives the same text.
bool handleWifiCommand(char *line);

// Appends network fields to the STATUS reply, without a trailing newline.
void printStatusFields();

}  // namespace netlink

// Executes one command with all firmware output captured in `capture`.
// Implemented beside handleCommand() in the sketch.
void executeCommandForLink(const char *line, CommandCapture &capture);

// Wi-Fi changes are refused while the fan or a tuner is active.
bool networkConfigAllowed();

// Same stop predicate as handleCommand(), used when draining a dead peer.
bool isStopCommandLine(const char *line);
