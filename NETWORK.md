# Network, GUI and MCP

## Boards

The ESP32-P4 images (`esp32p4` and `esp32p4_r3`) include the board-hosted web GUI, Wi-Fi station setup, HTTP command endpoint and TCP command server. The ESP32-C6 coprocessor provides Wi-Fi through ESP-Hosted. The Uno R4 Minima and Uno R4 WiFi images retain USB-serial control only; their Wi-Fi hardware is not used by this implementation.

## Connect and authenticate

Configure Wi-Fi and a command token over USB serial while the fan is stopped:

```
wifi ssid Lab Network
wifi pass correct horse
wifi token a-long-random-token
wifi on
wifi status
```

Use `wifi pass` with no value for an open network. `wifi off` stops the radio but keeps the setup. `wifi clear` erases the stored name, passphrase and command token. Wi-Fi setup and token changes are USB-serial only and are refused while the fan is running or a tuner is active. Settings are stored in NVS flash as plain text.

Open `http://edu-wind-tunnel.local/` or `http://<board-address>/`. Enter the command token in the **Network (Wi-Fi)** card. The GUI shows velocity versus time, differential pressure, barometer pressure, temperature, air density, controller state and the command console.

The TCP command server listens on port **4242**. Authenticate first, then send existing command lines:

```
AUTH a-long-random-token
stop
status
```

A successful handshake returns `OK`. The reply to each command is the same firmware text that the command produces. Commands must end with CR or LF; a partial line is discarded when the connection closes. Each protocol has two active slots and a pre-authentication slot. While one unauthenticated active connection exists, a new client must present a valid token before it can enter the other active slot. Unauthenticated connections expire after 2 seconds; authenticated connections have a 15-second deadline, restarted after each reply. Only a complete `stop` or `0` line is drained from a dead TCP peer.

The board links do not use TLS. The token prevents unauthenticated LAN control, but it is sent in cleartext. Use a random token of at least 16 characters and a trusted laboratory network. A LAN connection flood can still delay HTTP STOP. A lost network connection does not stop the fan. Use `0`, `stop`, the GUI **STOP** button, or Esc to stop it; disconnect fan power if control is unavailable.

## HTTP endpoints

- `GET /` — embedded GUI; no command token is required to download the shell.
- `GET /api/state` — one `STATUS|key=value|...` line with current measurements and settings.
- `POST /api/command` — body is one command line. The response body is the command reply.

Both API endpoints require a valid Host header (the board IP or `edu-wind-tunnel[.local]`) and this header with the exact stored token:

```
X-EDU-Wind-Tunnel: a-long-random-token
```

Example:

```sh
curl -H 'X-EDU-Wind-Tunnel: a-long-random-token' --data-binary 'status' http://192.168.1.37/api/command
```

The Host check also rejects DNS-rebinding requests. The custom header and token prevent foreign web pages from sending commands without the secret.

## MCP

The host-side MCP server uses the official Python MCP v2 SDK and calls the board HTTP API. It exposes tools for target airspeed, stop, PID gains, relay tune, sTune, pressure calibration, pressure averaging, status, and arbitrary existing command lines.

```sh
python -m pip install -r tools/requirements-mcp.txt
export EDU_WIND_TUNNEL_TOKEN='a-long-random-token'
python tools/mcp_server.py --host 192.168.1.37
```

The server uses stdio transport. Configure an MCP client to run that command with the board address and token. `EDU_WIND_TUNNEL_HOST` and `EDU_WIND_TUNNEL_TOKEN` can supply those values instead of the options. Calibration commands use a 60-second HTTP timeout. The MCP bridge is in this repository; it does not require a second firmware image.

## Verification

```sh
pio run -e esp32p4 -e esp32p4_r3 -e uno_r4_minima -e uno_r4_wifi
python -m unittest discover -s tools -p 'test_*.py'
```

The MCP tests run when the SDK from `tools/requirements-mcp.txt` is installed. Hardware Wi-Fi, TCP, authentication and sensor behavior still requires a board attached to the tunnel.
