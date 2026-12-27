import http.client
import sys
import unittest
import urllib.error
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))

from tunnel_client import TunnelClient, TunnelError


class FakeResponse:
    def __init__(self, body):
        self.body = body.encode()

    def __enter__(self):
        return self

    def __exit__(self, *args):
        return False

    def read(self):
        return self.body


class TruncatedResponse(FakeResponse):
    def read(self):
        raise http.client.IncompleteRead(b"partial")


class FakeOpener:
    def __init__(self, *bodies):
        self.bodies = list(bodies)
        self.calls = []

    def __call__(self, request, timeout):
        self.calls.append((request, timeout))
        body = self.bodies.pop(0)
        if isinstance(body, Exception):
            raise body
        return FakeResponse(body)


class TunnelClientTests(unittest.TestCase):
    def test_command_posts_to_board_with_required_header(self):
        opener = FakeOpener("[SERIAL] New target: 10.00 m/s\r\n")
        client = TunnelClient("192.0.2.10", token="test-token", opener=opener)

        self.assertEqual(client.command("10"), "[SERIAL] New target: 10.00 m/s\r\n")
        request, timeout = opener.calls[0]
        self.assertEqual(request.full_url, "http://192.0.2.10/api/command")
        self.assertEqual(request.data, b"10")
        self.assertEqual(request.get_method(), "POST")
        headers = {key.lower(): value for key, value in request.header_items()}
        self.assertEqual(headers["x-edu-wind-tunnel"], "test-token")
        self.assertEqual(timeout, 5)

    def test_status_returns_fields_without_losing_units(self):
        opener = FakeOpener(
            "STATUS|t=12|V=10.01|SP=10.00|P=60.28|Baro=101325.00|Temp=20.0|Density=1.204|Mode=PID\r\n"
        )
        client = TunnelClient("192.0.2.10", token="test-token", opener=opener)

        status = client.status()

        self.assertEqual(status["V"], "10.01")
        self.assertEqual(status["Baro"], "101325.00")
        self.assertEqual(status["Mode"], "PID")
        self.assertEqual(opener.calls[0][0].full_url, "http://192.0.2.10/api/state")

    def test_command_rejects_multiple_lines(self):
        client = TunnelClient("192.0.2.10", token="test-token", opener=FakeOpener())
        with self.assertRaises(ValueError):
            client.command("10\nstop")

    def test_ipv6_host_is_bracketed(self):
        client = TunnelClient("::1", token="test-token", opener=FakeOpener())
        self.assertEqual(client._url("/api/state"), "http://[::1]/api/state")

    def test_token_is_required(self):
        with self.assertRaises(ValueError):
            TunnelClient("192.0.2.10", opener=FakeOpener())

    def test_command_can_override_timeout(self):
        opener = FakeOpener("ok")
        client = TunnelClient("192.0.2.10", token="test-token", opener=opener)
        client.command("recal", timeout=60)
        self.assertEqual(opener.calls[0][1], 60)

    def test_truncated_body_is_a_tunnel_error(self):
        client = TunnelClient(
            "192.0.2.10",
            token="test-token",
            opener=lambda request, timeout: TruncatedResponse(""),
        )
        with self.assertRaises(TunnelError):
            client.command("recal")

    def test_http_error_has_board_context(self):
        error = urllib.error.HTTPError("http://192.0.2.10/api/command", 500, "fault", {}, None)
        client = TunnelClient("192.0.2.10", token="test-token", opener=FakeOpener(error))
        with self.assertRaises(TunnelError) as raised:
            client.command("stop")
        self.assertIn("HTTP 500", str(raised.exception))


if __name__ == "__main__":
    unittest.main()
