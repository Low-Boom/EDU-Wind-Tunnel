# Network, GUI and MCP

The ESP32-P4 images (`esp32p4`, `esp32p4_r3`) serve a control page, an HTTP API, an MCP server and a TCP command server. The ESP32-P4 runs all of them. The ESP32-C6 on the board supplies the Wi-Fi (ESP-Hosted).

**WARNING:** There is no password. Every computer that can reach the board can start the fan. Use a trusted network.

**WARNING:** The fan keeps running when the connection is lost or the page is closed. Keep a switch for the fan power within reach.

## Connect over USB

The Waveshare ESP32-P4-WIFI6-Touch-LCD-7B has two USB-C connectors:

| Connector | Use |
|---|---|
| USB TO UART | Upload, serial monitor and serial commands |
| USB 1.1 (direct to the ESP32-P4, GPIO 24/25) | Network link: control page, HTTP, MCP, TCP |

1. Connect the USB 1.1 connector to the computer.
2. Wait until the start-up calibration is complete (about 25 s).
3. Open `http://192.168.242.1/`. Type `http://` also.

The board appears as a network adapter, and the computer gets the address 192.168.242.2. Wi-Fi is not necessary. Connect one board at a time: all boards have the same USB address.

If you build with USB CDC on boot, the serial port uses this connector and the network link is off.

## Set up Wi-Fi

On the page at `http://192.168.242.1/`, type the network name and the password in the **Network (Wi-Fi)** card. Then click **Join and Store**. The board stores the setup in flash as plain text and joins at each power-up.

The same setup with serial commands:

```
wifi ssid Lab Network
wifi pass correct horse
wifi on
wifi status
```

`wifi pass` without a value is for an open network. `wifi off` keeps the setup. `wifi clear` erases it. The board accepts changes only over a cable (serial or USB network) and only while the fan is stopped.

Then open `http://edu-wind-tunnel.local/` or `http://<board address>/`.

## MCP

The board is an MCP server (streamable HTTP) at `http://<board address>/mcp`, or `http://192.168.242.1/mcp` over USB. Give this URL to the MCP client; no program on the computer is necessary. For example:

```sh
claude mcp add --transport http wind-tunnel http://192.168.242.1/mcp
```

Tools: `set_target`, `stop`, `set_gains`, `relay_tune`, `start_stune`, `calibrate`, `set_average`, `get_status`, and `send_command` for each other serial command.

## TCP

Port **4242** accepts the serial command set, one command per line (CR or LF at the end). The reply is the text that the serial port shows. Two hosts can connect at the same time. If both slots are occupied, the oldest connection is replaced so a new stop is not left queued. The live data lines go to the serial port only; use `status` for the present values.

## HTTP

- `GET /`: the control page
- `GET /api/state`: one line, `STATUS|key=value|...`
- `POST /api/command`: the body is one command line, the response is its reply
- `POST /mcp`: MCP

The two `/api` addresses need the header `X-EDU-Wind-Tunnel` with any value, and the board's address or name as `Host`. This is not a password. It prevents that the web page of another site controls the fan through your browser.

```sh
curl -H 'X-EDU-Wind-Tunnel: 1' --data-binary 'status' http://192.168.242.1/api/command
```

## Limits

- During `recal` (about 23 s) all links wait.
- Many connections from the network can delay a stop command.

## Test on a computer

`tools/net_check` runs the HTTP, TCP and MCP code with a pretend tunnel. It does not test the USB driver, the Wi-Fi radio or the sensors.

```sh
pip install ziglang "mcp>=2"
python tools/net_check/run.py
```
