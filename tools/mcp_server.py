"""MCP server for the EDU Wind Tunnel.

Run with a Python environment that has tools/requirements-mcp.txt installed:
    export EDU_WIND_TUNNEL_TOKEN='a-long-random-token'
    python tools/mcp_server.py --host 192.168.1.37
The server uses stdio transport, as expected by MCP clients.
"""

from __future__ import annotations

import argparse
import math
import os
from typing import Optional

from tunnel_client import TunnelClient


def _number(value: float) -> str:
    """Format a number without exponent notation; the firmware rejects it."""
    if not math.isfinite(value):
        raise ValueError("number must be finite")
    return f"{value:.6f}".rstrip("0").rstrip(".")


def create_server(client: TunnelClient):
    # Import lazily so the HTTP client and its tests need no MCP installation.
    from mcp.server.mcpserver import MCPServer

    server = MCPServer("edu-wind-tunnel", instructions="Control the EDU wind tunnel through its board HTTP API.")

    @server.tool()
    def set_target(speed: float) -> str:
        """Set the target airspeed in metres per second."""
        return client.command(_number(speed))

    @server.tool()
    def stop() -> str:
        """Stop the fan and abort any active auto-tune."""
        return client.command("stop")

    @server.tool()
    def set_gains(kp: float, ki: float, kd: float) -> str:
        """Set PID gains using the existing tune <Kp> <Ki> <Kd> command."""
        return client.command(f"tune {_number(kp)} {_number(ki)} {_number(kd)}")

    @server.tool()
    def relay_tune(low: Optional[int] = None, high: Optional[int] = None) -> str:
        """Start relay auto-tune, optionally with explicit PWM low/high values."""
        if (low is None) != (high is None):
            raise ValueError("low and high must be supplied together")
        command = "tune" if low is None else f"tune {low} {high}"
        return client.command(command)

    @server.tool()
    def start_stune() -> str:
        """Start the sTune step-response auto-tune."""
        return client.command("stune")

    @server.tool()
    def calibrate(samples: int = 50) -> str:
        """Stop the fan and zero the differential pressure sensor."""
        return client.command(f"recal {samples}", timeout=60)

    @server.tool()
    def set_average(samples: int) -> str:
        """Set the pressure moving-average length."""
        return client.command(f"avg {samples}")

    @server.tool()
    def get_status() -> dict[str, str]:
        """Read velocity, pressures, temperature, density, mode and gains."""
        return client.status()

    @server.tool()
    def send_command(command: str) -> str:
        """Send any other existing serial command, including help or wifi status."""
        first = command.lstrip().split(None, 1)[0].lower() if command.strip() else ""
        return client.command(command, timeout=60 if first == "recal" else None)

    return server


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default=os.environ.get("EDU_WIND_TUNNEL_HOST"), help="board IP address or hostname")
    parser.add_argument("--port", type=int, default=80, help="board HTTP port")
    parser.add_argument("--timeout", type=float, default=5, help="HTTP timeout in seconds")
    parser.add_argument("--token", default=os.environ.get("EDU_WIND_TUNNEL_TOKEN"), help="board command token")
    args = parser.parse_args()
    if not args.host:
        parser.error("--host or EDU_WIND_TUNNEL_HOST is required")
    if not args.token:
        parser.error("--token or EDU_WIND_TUNNEL_TOKEN is required")
    server = create_server(TunnelClient(args.host, args.port, args.timeout, args.token))
    server.run()


if __name__ == "__main__":
    main()
