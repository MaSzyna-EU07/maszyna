# /// script
# requires-python = ">=3.10"
# dependencies = ["mcp==2.3.0", "pillow"]
# ///
"""MCP server of the diagnostic channel of MaSzyna: an agent (Claude Code and the like) sees the running simulator and drives
its input, beside the player.

The simulator has to be built with -DWITH_EDITOR_SELFTESTS=ON and started with EU07_DIAGNOSTICS_PORT set to a port; it then
listens on 127.0.0.1 only. This server connects to the same port (EU07_DIAGNOSTICS_PORT, 7007 when not set):

    claude mcp add maszyna -e EU07_DIAGNOSTICS_PORT=7007 -- uv run /path/to/maszyna/tools/mcp/maszyna_mcp.py

See docs/diagnostics.md.
"""

from __future__ import annotations

import io
import json
import os
import socket
import time
from pathlib import Path
from typing import Literal

from mcp.server import MCPServer
from mcp.server.mcpserver import Image
from mcp.server.mcpserver.exceptions import ToolError
from PIL import Image as PilImage

DEFAULT_PORT = 7007
# the longest a command is held, so that a mistaken hold doesn't drive on for minutes
LONGEST_HOLD = 10.0
# a press and its release a few frames apart, as from a key
SHORTEST_HOLD = 0.15
SCREENSHOT_WAIT = 10.0  # seconds the simulator gets to write a screenshot


class SimulatorError(ToolError):
    """What went wrong with the simulator; its text reaches the agent (the SDK hides the text of other exceptions)."""


class Channel:
    """The connection to the diagnostic channel of the simulator: one line out, one line of json back."""

    def __init__(self, port: int, timeout: float = 5.0):
        self.port = port
        self.timeout = timeout
        self.sock: socket.socket | None = None
        self.pending = b""

    def ask(self, *words: object) -> dict:
        line = " ".join(str(word) for word in words)
        if "\n" in line or "\r" in line:
            raise SimulatorError("a command is one line")
        # a simulator started again since the last call gets a new connection: a connection that was already open and
        # fails is tried once more (the simulator it led to is gone), a new one isn't
        for attempt in (1, 2):
            reused = self.sock is not None
            try:
                reply = self.exchange(line, words[0])
                break
            except OSError as error:
                self.close()
                if attempt == 2 or not reused:
                    raise SimulatorError(
                        f"no simulator on 127.0.0.1:{self.port}: start it with EU07_DIAGNOSTICS_PORT={self.port} "
                        f"(a build with -DWITH_EDITOR_SELFTESTS=ON)"
                    ) from error
        if "error" in reply:
            raise SimulatorError(reply["error"])
        return reply

    def exchange(self, line: str, command: object) -> dict:
        """Sends the line, on a new connection when there is none, and reads the reply; an OSError is a connection lost."""
        try:
            if self.sock is None:
                self.sock = socket.create_connection(("127.0.0.1", self.port), self.timeout)
                self.pending = b""
            self.sock.sendall(line.encode("utf-8") + b"\n")
            return json.loads(self.read_line())
        except TimeoutError as error:
            # a reply that comes later would answer the next command: start that one on a new connection
            self.close()
            raise SimulatorError(f"the simulator didn't answer {command} in {self.timeout:g} s (still loading?)") from error
        except json.JSONDecodeError as error:
            self.close()
            raise SimulatorError(f"the simulator answered {command} with something that isn't json") from error

    def read_line(self) -> str:
        while b"\n" not in self.pending:
            chunk = self.sock.recv(65536)
            if not chunk:
                raise ConnectionResetError("the simulator closed the connection")
            self.pending += chunk
        line, self.pending = self.pending.split(b"\n", 1)
        return line.decode("utf-8")

    def close(self) -> None:
        if self.sock is not None:
            self.sock.close()
        self.sock = None

    def screenshot(self) -> bytes:
        """The window as a jpeg of the size of the window, so that its pixels are the coordinates of the mouse."""
        state = self.ask("state")
        folder = Path(state["screenshots"])
        before = set(folder.glob("*.png"))
        self.ask("screenshot")
        deadline = time.monotonic() + SCREENSHOT_WAIT
        while True:
            made = set(folder.glob("*.png")) - before
            if made:
                break
            if time.monotonic() > deadline:
                raise SimulatorError(f"no screenshot appeared in {folder}")
            time.sleep(0.05)
        # shortcut: a screenshot the player takes in the same moment can be the one taken (and deleted); the simulator
        # would have to answer with the name of its file to tell them apart
        path = max(made, key=lambda each: each.stat().st_mtime)
        with PilImage.open(path) as image:
            picture = image.convert("RGB")
        path.unlink()
        width, height = state["window"]
        if width > 0 and height > 0 and picture.size != (width, height):
            picture = picture.resize((width, height), PilImage.Resampling.LANCZOS)
        output = io.BytesIO()
        picture.save(output, "JPEG", quality=85)
        return output.getvalue()

    def click(self, x: int, y: int, button: str) -> None:
        self.ask("mouse", x, y)
        # the simulator picks what is under the cursor as it draws, so it gets a few frames there before the press
        time.sleep(0.15)
        self.ask("button", button, "press")
        time.sleep(0.05)
        self.ask("button", button, "release")

    def log(self, lines: int, contains: str | None) -> str:
        folder = Path(self.ask("state")["folder"])
        # with multiplelogs in eu07.ini each run writes logs/log (<scenery>) <date>.txt instead of log.txt
        written = [folder / "log.txt", *(folder / "logs").glob("log (*).txt")]
        written = [path for path in written if path.is_file()]
        if not written:
            raise SimulatorError(f"no log.txt in {folder}")
        newest = max(written, key=lambda path: path.stat().st_mtime)
        text = newest.read_text(encoding="utf-8", errors="replace").splitlines()
        if contains:
            text = [line for line in text if contains.lower() in line.lower()]
        return "\n".join(text[-lines:])


def make_server(channel: Channel) -> MCPServer:
    # shortcut: the tools are synchronous, so while one waits (a hold, a screenshot, at most 10 s) the server handles no
    # other message, a cancellation included; make them async if a client needs that
    server = MCPServer(
        "maszyna",
        instructions=(
            "Sees and drives the running MaSzyna simulator. Take a screenshot first: the x and y of click and move are "
            "pixels of the screenshot. In the cab the mouse tools switch picking mode on (state.picking), so the mouse "
            "points and clicks cab controls and the menu bar (at the top edge of the window) without turning the view; "
            "turn the view with command viewturn <dx> <dy> (pixels of mouse movement, e.g. 200 0 turns right). "
            "Simulation commands (command) drive the vehicle without the mouse."
        ),
    )

    @server.tool()
    def state() -> dict:
        """The window and frame sizes, the cursor, whether the cab is in picking mode, the camera, the folders of the simulator."""
        return channel.ask("state")

    @server.tool()
    def screenshot() -> Image:
        """The simulator's window as the player sees it, the user interface included, scaled to the window: its pixels are
        the coordinates of click."""
        return Image(data=channel.screenshot(), format="jpeg")

    @server.tool()
    def click(x: int, y: int, button: Literal["left", "right", "middle"] = "left") -> str:
        """Moves the mouse to x, y (pixels of the screenshot) and clicks."""
        channel.click(x, y, button)
        return "clicked"

    @server.tool()
    def move(x: int, y: int) -> str:
        """Moves the mouse to x, y (pixels of the screenshot) without clicking."""
        channel.ask("mouse", x, y)
        return "moved"

    @server.tool()
    def scroll(amount: float) -> str:
        """Turns the mouse wheel: up when positive."""
        channel.ask("wheel", amount)
        return "scrolled"

    @server.tool()
    def key(name: str, action: Literal["tap", "press", "release"] = "tap") -> str:
        """A key by its name in eu07_input-keyboard.ini (a-z, 0-9, f1-f12, num_0-num_9, num_+, page_up, left, =, -, \\ ...),
        or ctrl, shift, alt, esc, enter, backspace, del, space, tab. A modifier pressed stays down for the keys after it
        until it is released."""
        channel.ask(action, name)
        return f"{action} {name}"

    @server.tool()
    def type_text(text: str) -> str:
        """Types text into the focused field of the interface."""
        channel.ask("type", text)
        return "typed"

    @server.tool()
    def command(name: str, param1: float = 0.0, param2: float = 0.0, hold: float = 0.0,
                action: Literal["tap", "press", "release"] = "tap") -> str:
        """A command of the simulation by its name, as a key bound to it sends it (eu07_input-keyboard.ini names them),
        e.g. mastercontrollerincrease, independentbrakeincrease, reverserincrease. A tap is released a few frames after
        the press, as a key is, since a push button acts on both; hold: seconds to keep it pressed, for commands that act
        while held (the brakes). The free camera moves with keys held down (key up, press), not with commands. action
        press or release keeps one down while others are sent (a pump button held through the start of an engine) and
        lets it go."""
        if action != "tap":
            channel.ask("command", name, param1, param2, action)
            return f"{action} {name}"
        hold = min(max(hold, SHORTEST_HOLD), LONGEST_HOLD)
        channel.ask("command", name, param1, param2, "press")
        try:
            time.sleep(hold)
        finally:
            # released whatever happens, or the simulator keeps acting on it
            channel.ask("command", name, param1, param2, "release")
        return f"sent {name}" if hold == SHORTEST_HOLD else f"held {name} for {hold} s"

    @server.tool()
    def camera(x: float, y: float, z: float) -> str:
        """Moves the free camera to x, y, z of the scenery (y up), keeping where it looks; in the driver mode only. state gives
        where it is now."""
        channel.ask("camera", x, y, z)
        return "moved the camera"

    @server.tool()
    def log(lines: int = 60, contains: str | None = None) -> str:
        """The last lines of the simulator's log (log.txt, or its own file in logs/ with multiplelogs), only those containing
        the text when it is given."""
        return channel.log(lines, contains)

    return server


def main() -> None:
    port = int(os.environ.get("EU07_DIAGNOSTICS_PORT", DEFAULT_PORT))
    make_server(Channel(port)).run()


if __name__ == "__main__":
    main()
