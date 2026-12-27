"""Small HTTP client for the EDU Wind Tunnel board endpoints.

The board returns command output as text.  Keeping this client independent of
the MCP SDK makes the transport testable without installing any packages.
"""

from __future__ import annotations

import http.client
import urllib.error
import urllib.request
from typing import Callable, Optional


class TunnelError(RuntimeError):
    """The board could not complete a request."""


class TunnelClient:
    def __init__(
        self,
        host: str,
        port: int = 80,
        timeout: float = 5,
        token: str = "",
        opener: Optional[Callable] = None,
    ) -> None:
        if not token:
            raise ValueError("a command token is required")
        self.host = host
        self.port = port
        self.timeout = timeout
        self.token = token
        self._opener = opener or urllib.request.build_opener(urllib.request.ProxyHandler({})).open

    def _url(self, path: str) -> str:
        host = self.host
        if ":" in host and not host.startswith("["):
            host = f"[{host}]"
        authority = host if self.port == 80 else f"{host}:{self.port}"
        return f"http://{authority}{path}"

    def _open(self, request: urllib.request.Request, timeout: Optional[float] = None):
        try:
            return self._opener(request, timeout=timeout or self.timeout)
        except urllib.error.HTTPError as exc:
            try:
                detail = exc.read().decode("utf-8", errors="replace").strip()
            except Exception:
                detail = ""
            raise TunnelError(f"Board returned HTTP {exc.code} at {self.host}: {detail}") from exc
        except (urllib.error.URLError, http.client.HTTPException, TimeoutError, OSError) as exc:
            raise TunnelError(f"Cannot reach wind tunnel at {self.host}: {exc}") from exc

    def command(self, line: str, timeout: Optional[float] = None) -> str:
        """Run one existing serial command and return its complete reply."""
        line = line.rstrip("\r\n")
        if not line:
            raise ValueError("command must not be empty")
        if "\r" in line or "\n" in line:
            raise ValueError("send one command line at a time")
        request = urllib.request.Request(
            self._url("/api/command"),
            data=line.encode("utf-8"),
            headers={
                "Content-Type": "text/plain; charset=utf-8",
                "X-EDU-Wind-Tunnel": self.token,
            },
            method="POST",
        )
        try:
            with self._open(request, timeout) as response:
                return response.read().decode("utf-8", errors="replace")
        except TunnelError:
            raise
        except (urllib.error.URLError, urllib.error.HTTPError, http.client.HTTPException, TimeoutError, OSError) as exc:
            raise TunnelError(f"Command failed at {self.host}: {exc}") from exc

    def status(self) -> dict[str, str]:
        """Return the board's STATUS key/value fields as strings."""
        request = urllib.request.Request(
            self._url("/api/state"),
            headers={"X-EDU-Wind-Tunnel": self.token},
            method="GET",
        )
        try:
            with self._open(request) as response:
                text = response.read().decode("utf-8", errors="replace").strip()
        except TunnelError:
            raise
        except (urllib.error.URLError, urllib.error.HTTPError, http.client.HTTPException, TimeoutError, OSError) as exc:
            raise TunnelError(f"Status request failed at {self.host}: {exc}") from exc
        if not text.startswith("STATUS|"):
            raise TunnelError(f"Invalid status reply from {self.host}: {text!r}")
        fields: dict[str, str] = {}
        for item in text.removeprefix("STATUS|").split("|"):
            key, separator, value = item.partition("=")
            if separator and key:
                fields[key] = value
        return fields
