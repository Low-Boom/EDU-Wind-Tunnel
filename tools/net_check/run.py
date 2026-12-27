"""Builds net_check and tests the HTTP, TCP and MCP links of the firmware on this PC.

    pip install ziglang "mcp>=2"
    python tools/net_check/run.py            all checks
    python tools/net_check/run.py serve      only run it: http://127.0.0.1:28080/
"""
import asyncio
import http.client
import json
import socket
import subprocess
import sys
import time
import urllib.request
from pathlib import Path

HERE = Path(__file__).resolve().parent
FIRMWARE = HERE.parents[1] / "EDU-Wind-Tunnel"
BUILD = HERE / "build"
CJSON = "https://raw.githubusercontent.com/DaveGamble/cJSON/v1.7.19/"
HTTP, TCP = 28080, 32242
OWN = {"X-EDU-Wind-Tunnel": "1"}


def build():
    BUILD.mkdir(exist_ok=True)
    for name in ("cJSON.c", "cJSON.h"):
        if not (BUILD / name).exists():
            urllib.request.urlretrieve(CJSON + name, BUILD / name)
    zig = [sys.executable, "-m", "ziglang"]
    subprocess.run(zig + ["cc", "-c", "-O1", "-o", BUILD / "cJSON.o", BUILD / "cJSON.c"], check=True)
    exe = BUILD / "net_check.exe"
    subprocess.run(zig + ["c++", "-std=c++17", "-O1", "-g", "-Wall", "-UNDEBUG", "-DCONFIG_IDF_TARGET_ESP32P4",
                          "-DARDUINO_ARCH_ESP32", "-I", HERE / "fake", "-I", BUILD, "-I", FIRMWARE, "-o", exe,
                          HERE / "net_check.cpp", FIRMWARE / "NetLink.cpp", FIRMWARE / "McpServer.cpp",
                          FIRMWARE / "SerialOut.cpp", BUILD / "cJSON.o"]
                   + (["-lws2_32"] if sys.platform == "win32" else []), check=True)
    return exe


def start(exe, *args):
    process = subprocess.Popen([exe, *args], stdout=subprocess.DEVNULL)
    for _ in range(50):
        if process.poll() is not None:
            break
        try:
            socket.create_connection(("127.0.0.1", HTTP), 1).close()
            return process
        except OSError:
            time.sleep(0.1)
    raise SystemExit("net_check did not start")


def request(method, path, body=None, headers=None):
    c = http.client.HTTPConnection("127.0.0.1", HTTP, timeout=5)
    c.request(method, path, body, OWN if headers is None else headers)
    r = c.getresponse()
    return r.status, r.read().decode()


def command(line):
    return request("POST", "/api/command", line)[1]


def tcp(data, wait=0.5):
    with socket.create_connection(("127.0.0.1", TCP), 5) as s:
        s.sendall(data)
        s.settimeout(wait)
        out = b""
        try:
            while chunk := s.recv(65536):
                out += chunk
        except (TimeoutError, ConnectionError):
            pass
        return out.decode()


def check_http():
    status, page = request("GET", "/", headers={})
    assert status == 200 and page.rstrip().endswith("</html>")
    assert request("GET", "/api/state")[1].startswith("STATUS|")
    assert "12.50" in command("12.5") and "SP=12.50" in command("status")
    assert "SP=0.00" in (command("stop") and command("status"))
    # Requests that a page of another site could cause
    assert request("POST", "/api/command", "9", {})[0] == 403
    assert request("POST", "/api/command", "9", {**OWN, "Host": "evil.example"})[0] == 403
    assert request("POST", "/api/command", "9", {**OWN, "Host": "edu-wind-tunnel.local.evil.example"})[0] == 403
    assert request("POST", "/api/command", "9", {**OWN, "Host": "edu-wind-tunnel.local"})[0] == 200
    command("stop")
    assert request("POST", "/api/command", "1\n2")[0] == 400
    command("9")
    try:
        status, _ = request("POST", "/api/command", "x" * 5000)
        assert status in (413, 431)
    except (ConnectionResetError, http.client.RemoteDisconnected):
        pass  # an early error can close with the request body still unread
    assert "SP=9.00" in command("status")
    command("stop")
    assert "too long" in command("x" * 200) or "Unknown" in command("x" * 200)
    assert request("GET", "/nothing")[0] == 404
    # A request in pieces
    with socket.create_connection(("127.0.0.1", HTTP), 5) as s:
        for part in (b"POST /api/command HTTP/1.1\r\nHost: 127.0.0.1\r\nX-EDU-Wind", b"-Tunnel: 1\r\nContent-Length: 6\r\n\r\nsta", b"tus"):
            s.sendall(part)
            time.sleep(0.05)
        assert b"200 OK" in s.recv(4096)


def check_tcp():
    out = tcp(b"7\r\nstatus\r\n")
    assert "New target: 7.00" in out and "SP=7.00" in out
    assert tcp(b"help\nhelp\nstatus\n").count("0123456789\r\n") == 100   # no reply is cut off
    assert "SP=7.00" in tcp(b"3") + tcp(b"status\n")                       # a partial line does not run
    tcp(b"stop\n")
    assert tcp(b"POST / HTTP/1.1\r\nHost: x\r\n\r\n9\r\n") == "" and "SP=0.00" in tcp(b"status\n")
    assert "too long" in tcp(b"\n" + b"stop\n" + b"x" * 300 + b"\n")
    # A host that does not read its replies can still stop the fan
    tcp(b"5\n")
    with socket.create_connection(("127.0.0.1", TCP), 5) as s:
        s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1024)
        s.sendall(b"help\n" * 20 + b"stop\n")
        time.sleep(3)
        assert "SP=0.00" in command("status")
    # A host that closes immediately after a pipeline must not lose its stop.
    command("5")
    with socket.create_connection(("127.0.0.1", TCP), 5) as s:
        s.sendall(b"help\nstop\n")
        s.shutdown(socket.SHUT_WR)
        time.sleep(2)
    assert "SP=0.00" in command("status")

    # Two idle clients must not leave a third client's stop in the backlog.
    command("5")
    idle = [socket.create_connection(("127.0.0.1", TCP), 5) for _ in range(2)]
    time.sleep(0.3)
    with socket.create_connection(("127.0.0.1", TCP), 5) as s:
        s.sendall(b"stop\n")
        s.shutdown(socket.SHUT_WR)
        time.sleep(1)
    for connection in idle:
        connection.close()
    assert "SP=0.00" in command("status")


def rpc(message, headers=None):
    return request("POST", "/mcp", message if isinstance(message, str) else json.dumps(message),
                   headers or {"Content-Type": "application/json"})


def check_mcp_raw():
    ping = {"jsonrpc": "2.0", "id": 1, "method": "ping"}
    assert json.loads(rpc(ping)[1])["result"] == {}
    assert rpc(ping, {"Content-Type": "text/plain"})[0] == 403
    assert rpc(ping, {"Content-Type": "application/json", "Host": "evil.example"})[0] == 403
    assert rpc({"jsonrpc": "2.0", "method": "notifications/initialized"})[0] == 202
    assert request("GET", "/mcp")[0] == 405
    assert json.loads(rpc("{")[1])["error"]["code"] == -32700
    assert json.loads(rpc("[" * 2000)[1])["error"]["code"] == -32700
    assert json.loads(rpc([ping])[1])["error"]["code"] == -32600
    assert json.loads(rpc({**ping, "method": "x"})[1])["error"]["code"] == -32601
    assert json.loads(rpc({**ping, "method": "tools/call"})[1])["error"]["code"] == -32602


async def check_mcp_client():
    from mcp.client import Client
    async with Client(f"http://127.0.0.1:{HTTP}/mcp") as client:
        names = [t.name for t in (await client.list_tools()).tools]
        assert len(names) == 9, names

        async def call(name, **arguments):
            result = await client.call_tool(name, arguments)
            return result.is_error, result.content[0].text

        assert (await call("set_target", speed=6.25)) == (False, "[SERIAL] New target: 6.25 m/s\r\n")
        assert "SP=6.25" in (await call("get_status"))[1]
        assert (await call("stop"))[0] is False and "SP=0.00" in (await call("get_status"))[1]
        # The pretend tunnel shows an unknown command, thus the line that a tool makes
        assert "tune 20.000000 8.000000 12.500000" in (await call("set_gains", kp=20, ki=8, kd=12.5))[1]
        assert "tune 40 100" in (await call("relay_tune", low=40, high=100))[1]
        assert (await call("relay_tune"))[1].endswith(": tune\r\n")
        for bad in ({"low": 40}, {"high": 40}, {"low": 1.5, "high": 9}, {"low": "a", "high": 9}):
            error, text = await call("relay_tune", **bad)
            assert error and "[ERROR]" not in text, (bad, text)
        assert (await call("set_target"))[0] and (await call("set_target", speed=1e300))[0]
        assert (await call("send_command", command="stop\n9"))[0]
        assert "USB cable" in (await call("send_command", command="wifi off"))[1]


def main():
    exe = build()
    if sys.argv[1:] == ["serve"]:
        raise SystemExit(subprocess.run([exe, "usb"]).returncode)
    process = start(exe)
    try:
        check_http()
        check_tcp()
        check_mcp_raw()
        asyncio.run(check_mcp_client())
        assert "USB cable" in command("wifi ssid Lab")          # not from Wi-Fi
    finally:
        process.kill()
        process.wait()
    process = start(exe, "usb")
    try:
        assert "stored" in command("wifi ssid Lab  Network") and "stored" in command("wifi pass correct horse")
        assert "Joining" in command("wifi on")
        time.sleep(1.2)
        assert command("rssi_calls").strip() == "0"  # no blocking C6 RPC in the loop
        text = command("wifi status")
        assert "CONNECTED" in text and "Lab  Network" in text and "correct horse" not in text
        command("5")
        assert "Stop the fan" in command("wifi off")
        command("stop")
        assert "off" in command("wifi off") and "erased" in command("wifi clear")
        assert "(not set)" in command("wifi status")
    finally:
        process.kill()
        process.wait()
    print("net_check: all checks passed")


if __name__ == "__main__":
    main()
