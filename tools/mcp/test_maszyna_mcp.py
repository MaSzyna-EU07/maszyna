"""Tests of maszyna_mcp.py against a fake diagnostic channel; run with
uv run --with mcp==2.3.0 --with pillow python -m unittest discover -s tools/mcp"""

import asyncio
import io
import json
import socket
import tempfile
import threading
import unittest
from pathlib import Path

from PIL import Image

import maszyna_mcp


class FakeSimulator:
    """Answers the lines as the simulator does: state, a screenshot written into its folder, ok to the rest."""

    def __init__(self, folder: Path):
        self.folder = folder
        self.lines: list[str] = []
        self.listener = socket.create_server(("127.0.0.1", 0))
        self.port = self.listener.getsockname()[1]
        threading.Thread(target=self.serve, daemon=True).start()

    def serve(self):
        connection, _ = self.listener.accept()
        with connection, connection.makefile("rwb") as stream:
            for raw in stream:
                line = raw.decode().rstrip("\n")
                self.lines.append(line)
                if line == "state":
                    reply = {"window": [160, 90], "framebuffer": [320, 180], "picking": False,
                             "folder": str(self.folder), "screenshots": str(self.folder)}
                elif line == "screenshot":
                    Image.new("RGB", (320, 180), (200, 10, 10)).save(self.folder / "shot.png")
                    reply = {"ok": True}
                elif line.startswith("command slow"):
                    continue
                elif line.startswith("command nope"):
                    reply = {"error": "unknown simulation command nope"}
                else:
                    reply = {"ok": True}
                stream.write(json.dumps(reply).encode() + b"\n")
                stream.flush()


class ChannelTest(unittest.TestCase):
    def setUp(self):
        self.folder_scope = tempfile.TemporaryDirectory()
        self.folder = Path(self.folder_scope.name)
        self.simulator = FakeSimulator(self.folder)
        self.channel = maszyna_mcp.Channel(self.simulator.port)

    def tearDown(self):
        self.channel.close()
        self.simulator.listener.close()
        self.folder_scope.cleanup()

    def test_screenshot_is_scaled_to_the_window_and_its_file_removed(self):
        picture = Image.open(io.BytesIO(self.channel.screenshot()))
        self.assertEqual(picture.size, (160, 90))
        self.assertEqual(picture.format, "JPEG")
        self.assertEqual(list(self.folder.glob("*.png")), [])

    def test_click_moves_then_presses_and_releases(self):
        self.channel.click(12, 34, "right")
        self.assertEqual(self.simulator.lines, ["mouse 12 34", "button right press", "button right release"])

    def test_an_error_of_the_simulator_is_raised(self):
        with self.assertRaisesRegex(maszyna_mcp.SimulatorError, "unknown simulation command"):
            self.channel.ask("command", "nope", 0, 0)

    def test_a_second_line_is_refused(self):
        with self.assertRaises(maszyna_mcp.SimulatorError):
            self.channel.ask("type", "a\nquit")
        self.assertEqual(self.simulator.lines, [])

    def test_a_command_tap_is_pressed_then_released_apart(self):
        server = maszyna_mcp.make_server(self.channel)
        asyncio.run(server.call_tool("command", {"name": "fuelpumpenable"}))
        asyncio.run(server.call_tool("command", {"name": "oilpumpenable", "action": "press"}))
        self.assertEqual(self.simulator.lines, ["command fuelpumpenable 0.0 0.0 press", "command fuelpumpenable 0.0 0.0 release",
                                                "command oilpumpenable 0.0 0.0 press"])

    def test_a_command_not_answered_in_time_is_not_sent_again(self):
        self.channel.timeout = 0.3
        with self.assertRaisesRegex(maszyna_mcp.SimulatorError, "didn't answer"):
            self.channel.ask("command", "slow", 0, 0)
        self.assertEqual(self.simulator.lines, ["command slow 0 0"])

    def test_no_simulator_says_how_to_start_one(self):
        # a port nothing listens on: one the system gave out and took back
        with socket.create_server(("127.0.0.1", 0)) as taken:
            free_port = taken.getsockname()[1]
        closed = maszyna_mcp.Channel(free_port)
        with self.assertRaisesRegex(maszyna_mcp.SimulatorError, "EU07_DIAGNOSTICS_PORT"):
            closed.ask("state")
        closed.close()


if __name__ == "__main__":
    unittest.main()
