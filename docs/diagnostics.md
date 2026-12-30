# Diagnostic channel and its MCP server

A running simulator can be looked at and driven by a tool on the same machine: take a screenshot, move the mouse and click,
press keys, send simulation commands by name, read the log. `tools/mcp/maszyna_mcp.py` offers this to agents (Claude Code and
other MCP clients) as an MCP server. The player's own keyboard and mouse keep working alongside it.

## Turning it on

The channel opens only in a build made with `-DWITH_EDITOR_SELFTESTS=ON`, the option of the editor and launcher self-tests. Its
code is in every build, but a build without that option never opens it, and release builds are made without it.

When that build starts with `EU07_DIAGNOSTICS_PORT` set to a port, it listens on that port on `127.0.0.1` only. The log says
`diagnostics: listening on 127.0.0.1:<port>`:

```sh
EU07_DIAGNOSTICS_PORT=7007 ./MaSzyna.app/Contents/MacOS/eu07 -s calkowo_osobowy.scn
```

Anything that can reach `127.0.0.1` can then send it commands: any program of the user. A web page in a browser on that machine
can reach it too; a connection whose first line is an HTTP request line is closed before any of its lines runs, but set the
variable only while you need it all the same.

## The MCP server

It needs [uv](https://docs.astral.sh/uv/), which fetches its dependencies (`mcp`, `pillow`) by itself. For Claude Code:

```sh
claude mcp add maszyna -e EU07_DIAGNOSTICS_PORT=7007 -- uv run /path/to/maszyna/tools/mcp/maszyna_mcp.py
```

| Tool | What it does |
|---|---|
| `screenshot` | the window as a JPEG scaled to the size of the window, so its pixels are the coordinates of `click` and `move` (on a Retina display the frame has twice as many pixels as the window) |
| `click`, `move`, `scroll` | the mouse; `click` moves first and gives the simulator a few frames to pick what is under the cursor |
| `key`, `type_text` | keys by their names in `eu07_input-keyboard.ini` (`a`–`z`, `0`–`9`, `f1`–`f12`, `num_0`–`num_9`, `num_+`, `page_up`, `left`, `=`, `-`, `\` and the rest), and `ctrl`, `shift`, `alt`, `esc`, `enter`, `backspace`, `del`, `space`, `tab`; text into the focused field |
| `command` | a simulation command by its name in `eu07_input-keyboard.ini` (`mastercontrollerincrease` and the like), pressed and released, or held for `hold` seconds, 10 at most, for those that act while held (the brakes), or kept down with `press` until `release`; the free camera moves with keys held down (`key up press`), not with commands |
| `camera` | moves the free camera to a point of the world (x, y, z), as `state` gives the camera, keeping where it looks: the scenery's coordinates on the plane (y up), the body's with `world.planet` (near 6378137, 0, 0 at the zero of a scenery); in the driver mode only |
| `state` | the sizes of the window and the frame, the cursor, whether the cab is in picking mode, the camera, the folders of the game and its screenshots |
| `log` | the last lines of the log (`log.txt`, or the run's own file in `logs/` with `multiplelogs`), optionally only those containing a text |

What a tool holds down (a key, a mouse button, a command sent with `press`) is let go when that tool's connection closes, so a
tool that crashes or is stopped mid-hold doesn't leave the train braking or driving on. Other connections keep what they hold.

For 5 seconds after each mouse command of the channel the player's own mouse is ignored, so that it can't move the cursor
between a move and a click. In the cab, the mouse commands of the channel switch picking mode on first (`state` → `picking`), as Shift+Alt does for
the player: outside it the cursor turns the view by its distance from the corner of the window. The view turns with
`command viewturn <dx> <dy>`.

`screenshot` saves through the simulator's own screenshot path (`screenshotsdir` in `eu07.ini`, which has to be set), reads the
file and deletes it. With the Vulkan renderer it shows the window with the user interface, copied after the interface is
drawn; where it can't be (frame generation, a surface that doesn't allow reading it back, a format other than 8 bits a
channel), the scenery alone stands in. The swapchain is made readable only while `EU07_DIAGNOSTICS_PORT` is set. The OpenGL
4.6 renderer takes its usual screenshot, which wasn't checked for the interface. The player's own screenshots stay those of
the scenery alone.

## The protocol

One command per line, one line of JSON back: `{"ok":true}`, `{"error":"..."}` or, for `state`, the state itself. The commands are
those of the self-test scripts (`application/scriptedinput.cpp`: `mouse x y`, `button left|right|middle press|release`,
`wheel n`, `press|release|tap key`, `type text`, `leave`, `softcursor 0|1`), plus `state`, `timings`, `screenshot`, `camera x y z` and
`command <name> [param1 [param2 [tap|press|release]]]` (the parameters are numbers). The server is in `application/diagnosticserver.cpp` and the commands in
`application/diagnosticchannel.cpp`.

`timings` gives the times of the parts of a frame (`times`) and the counts of the renderer (`stats`), the text of the debug panel. A
`state` is answered once a frame, so the time between two answers is the time of a frame.

The tests: `tests/unit/test_diagnostic_server.cpp`, and
`uv run --with mcp==2.3.0 --with pillow python -m unittest discover -s tools/mcp`.
