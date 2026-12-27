import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))

from mcp_server import create_server

try:
    from mcp.server.mcpserver import MCPServer  # noqa: F401
except ImportError:
    MCPServer = None


class FakeClient:
    def __init__(self):
        self.commands = []
        self.timeouts = []

    def command(self, line, timeout=None):
        self.commands.append(line)
        self.timeouts.append(timeout)
        return line

    def status(self):
        return {"V": "10.00", "Baro": "101325.00"}


@unittest.skipIf(MCPServer is None, "MCP v2 SDK is not installed")
class McpServerTests(unittest.TestCase):
    def setUp(self):
        self.client = FakeClient()
        server = create_server(self.client)
        self.tools = {tool.name: tool for tool in server._tool_manager.list_tools()}

    def call(self, name, *args):
        return self.tools[name].fn(*args)

    def test_all_original_commands_have_tools(self):
        self.assertEqual(self.call("set_target", 10), "10")
        self.assertEqual(self.call("stop"), "stop")
        self.assertEqual(self.call("set_gains", 20, 8, 12), "tune 20 8 12")
        self.assertEqual(self.call("relay_tune"), "tune")
        self.assertEqual(self.call("relay_tune", 40, 100), "tune 40 100")
        self.assertEqual(self.call("start_stune"), "stune")
        self.assertEqual(self.call("calibrate"), "recal 50")
        self.assertEqual(self.call("calibrate", 75), "recal 75")
        self.assertEqual(self.call("set_average", 10), "avg 10")
        self.assertEqual(self.call("send_command", "help"), "help")
        self.assertEqual(self.call("get_status")["V"], "10.00")
        self.assertEqual(
            self.client.commands,
            ["10", "stop", "tune 20 8 12", "tune", "tune 40 100", "stune", "recal 50", "recal 75", "avg 10", "help"],
        )

    def test_numbers_never_use_exponent_notation(self):
        self.assertEqual(self.call("set_target", 1000), "1000")
        self.assertEqual(self.call("set_target", 0.000001), "0.000001")
        with self.assertRaises(ValueError):
            self.call("set_target", math.inf)

    def test_relay_range_must_be_complete(self):
        with self.assertRaises(ValueError):
            self.call("relay_tune", 40, None)

    def test_calibration_has_a_long_timeout(self):
        self.call("calibrate")
        self.assertEqual(self.client.timeouts[-1], 60)
        self.call("send_command", "recal 75")
        self.assertEqual(self.client.timeouts[-1], 60)


if __name__ == "__main__":
    unittest.main()
