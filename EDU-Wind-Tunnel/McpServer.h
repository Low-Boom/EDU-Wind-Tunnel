#pragma once

// MCP server (Model Context Protocol, streamable HTTP, JSON replies, no
// session). NetLink.cpp serves it at POST /mcp. Each tool becomes one line of
// the serial command set. No hardware calls: tools/mcp_check tests it on a PC.
#include <stddef.h>

namespace mcp {

// Runs one command line and returns the firmware's reply text.
typedef const char *(*RunCommand)(const char *line, void *context);

// Handles one JSON-RPC message (body: NUL-terminated). Returns the JSON reply,
// which the caller must free(), or nullptr if the message gets no reply
// (HTTP 202) or there is no memory (outOfMemory).
char *handle(const char *body, RunCommand run, void *context, bool &outOfMemory);

}  // namespace mcp
