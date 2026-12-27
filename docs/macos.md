# macOS (Apple silicon)

The game runs on Macs with Apple silicon (M1 and newer). macOS has no OpenGL 4.6, so it draws with the Vulkan 1.4 renderer
(`rendering/vulkan14/`) through MoltenVK, which turns it into Metal. The OpenGL renderer isn't built there (`WITH_OPENGL_MODERN`
is off on `APPLE`), and `gfxrenderer default` (or any other value) draws with Vulkan.

## Building

The libraries come from Homebrew:

```sh
brew install cmake ninja libpng libsndfile openal-soft molten-vk vulkan-loader python@3.14 luajit libserialport rapidjson
```

Configure with the OpenAL Soft of Homebrew in front of the system's OpenAL, which lacks the SOFT extensions the game uses
(without it the build fails on `LPALDEFERUPDATESSOFT`), and with the Python 3.14 of Homebrew named in full (CMake would
otherwise take the newest Python it finds):

```sh
PYTHON="$(brew --prefix python@3.14)/Frameworks/Python.framework/Versions/3.14"
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo \
  -DCMAKE_PREFIX_PATH="$(brew --prefix openal-soft);$(brew --prefix)" \
  -DWITH_ZMQ=OFF -DWITH_OPENXR=OFF -DWITH_CRASHPAD=OFF -DUSE_LTO=OFF \
  -DPython3_EXECUTABLE="$PYTHON/bin/python3.14" \
  -DPython3_INCLUDE_DIR="$PYTHON/include/python3.14" \
  -DPython3_LIBRARY="$PYTHON/lib/libpython3.14.dylib"
python3 tools/agent/build.py --build-dir build
```

The submodules have to be filled (`git submodule update --init --recursive`). The `macos` job of
`.github/workflows/build_bin.yml` builds the same way.

## The package

```sh
cmake --build build --target macos_package
```

makes `build/package-macos` (`CMake_modules/package_macos.cmake`):

- `MaSzyna.app`: the game, with the Vulkan loader, MoltenVK and every library they load in `Contents/Frameworks`, signed
  ad hoc. The loader finds MoltenVK through `Contents/Resources/vulkan/icd.d/MoltenVK_icd.json`. Nothing is loaded from
  Homebrew.
- next to it, what goes into the game folder with it, as in the Linux build: `macpython64` (the Python standard library with
  Pillow; making it needs the network, for Pillow), `shaders`, `lang`, `data` and `python/local`.

The libraries are those of the build machine, so the package runs on its macOS and newer.

## Installing

`MaSzyna.app` goes into the game folder, beside `scenery/`, `textures/` and the rest, and works there: started from the
Finder (which gives it `/` as its working folder), the game moves to the folder the `.app` is in, and so it does when macOS
runs a translocated copy of a downloaded `.app` (`EU07.cpp`, `enterFolderOfBundle()`).

From the GOG offline installer (`setup_maszyna_*.exe` with its `.bin` parts; the full installer is the newest build, the
patches aren't needed):

```sh
brew install innoextract
python3 tools/macos/install_gog.py --installer ~/Downloads/setup_maszyna_<version>.exe --target ~/Games/MaSzyna
```

It unpacks the data into a new folder, leaves out what only Windows runs (the simulator and its DLLs, `python64`, the
redistributables, the Windows tools; about 700 MB) and copies `build/package-macos` in. It never touches a folder that isn't
empty.

The starter (StarterNG) is a separate repository; its `Starter.app` goes into the game folder beside `MaSzyna.app`.

The settings are read from `~/Library/Application Support/MaSzyna/eu07.ini`, and from the game folder only when that one
isn't there.

## Upscaling with MetalFX

On a Retina screen the window has many pixels, and the scene is drawn at that size. The player turns MetalFX on in the starter:
Settings → Graphics, anti-aliasing "MetalFX (Mac)", offered on macOS only, with the render scale at, say, 50% (StarterNG writes
`gfx.antialiasing metalfx` and `gfx.buffer.percent 50` into `eu07.ini`). Then the scene is drawn at a part of the window (here
half its width and half its height) and Apple's MetalFX temporal scaler anti-aliases it and upscales it to the window, from the
inputs DLSS takes on Windows and Linux (the colour, the depth, the velocities, the exposure and the jitter of the frame;
`rendering/vulkan14/vulkan14metalfx.*`). It's off by default. The scale is kept within what the GPU takes (the log says it at
start). The sizes are planned when the game starts, as with DLSS: a window resized later keeps them, so a resize can't take the
scaler out of its range. Where MetalFX can't be had at start (MoltenVK without `VK_EXT_metal_objects`, a GPU without the
temporal scaler) the game takes `taa`, with a line in the log. Where it fails later (the scaler can't be made, no Metal command
buffer) it stays off for the rest of the session and the scene is stretched to the window without anti-aliasing, with an error
in the log. On other systems `metalfx` is ignored, with a line in the log.

The scaler runs on a Metal queue of its own between two submits of the frame, which a timeline semaphore exported as a
`MTLSharedEvent` orders on the GPU. With it the async compute (`gfx.vulkan.asynccompute`) is off; MoltenVK has no compute queue
family of its own by default anyway.

## Frame generation with MetalFX

On macOS 26 or later, on Apple silicon, `gfx.framegeneration x2` with `gfx.antialiasing metalfx` makes one frame between two
drawn ones with the MetalFX frame interpolator, as DLSS Frame Generation does on Windows and Linux. It's off by default; the
starter offers it under the anti-aliasing, for MetalFX only. The interpolator takes the frame after the tonemapping (without the
interface), the one before it, and the depth and the velocities the scaler took. It runs on the Metal queue of the scaler, between
a second pair of submits of the frame, ordered by the same timeline semaphore. Then the interface is drawn over the generated
frame and over the drawn one, and both are presented, the generated one first, spaced over the time of the frame by the render
thread (`gfx.vulkan.renderthread`). The spacing counts from the submit, so where the GPU is the limit both images are ready at
the same moment and go out together: with vsync on a 165 Hz display the generated frame was shown for one refresh and the drawn
one for three or four; on a 120 Hz display, with frames of 33 ms, for one refresh and three.

The same holds with headroom on the GPU. The generated frame is shown for one refresh, and the drawn one for the rest of the
frame, so the two are even only while the drawn frames keep to half the refresh rate. Measured with
`VK_GOOGLE_display_timing` on `l61+l144_lotos`, 120 Hz with vsync, over 400 frames. The GPU time is that of the frame's passes,
the scaler and the interpolation, as the stats line gives them:

| Settings | GPU time | Drawn frame | Generated shown | Drawn shown | Pairs even |
|---|---|---|---|---|---|
| 1280×720 window, 50 %, no clouds, lamp shadows, AO or volumetric fog | 8.5 ms | 16.7 ms | 8.3 ms | 8.4 ms | 99 % |
| 1600×900 window, 50 %, no lamp shadows | 7.9 ms | 17.7 ms | 8.3 ms | 9.3 ms | 88 % |
| 1600×900 window, 100 %, no lamp shadows | 9.9 ms | 20.1 ms | 8.3 ms | 11.8 ms | 59 % |
| Retina, 50 %, no lamp shadows | 12.2 ms | 25.1 ms | 8.4 ms | 16.7 ms | 1 % |
| Retina, 67 %, no lamp shadows | 13.8 ms | 25.1 ms | 8.4 ms | 16.7 ms | 0 % |
| Retina, 67 % | 27.3 ms | 33.3 ms | 8.3 ms | 25.0 ms | 0 % |
| Retina, 100 %, AO 8×16 | 37.2 ms | 40.7 ms | 8.4 ms | 32.3 ms | 0 % |

A pair is even when both frames are shown for the same number of refreshes. The drawn frames fall under 60 a second while the
GPU time is still well under 16.7 ms: at Retina 50 % the frame takes 11.1 ms without the generation and 25 ms with it.

That can't be evened out as MoltenVK is now. A `CAMetalLayer` has at most 3 drawables, and a frame needs 2. For the drawn frame
to stay on the screen for half a frame, its drawable is held for that time, so the next frame gets its second drawable only once
that drawn frame is on the screen and the generated one before it is let go. MoltenVK takes the drawable when it encodes the
submit that draws into it, so that submit waits for it (12 to 17 ms at 120 Hz), and the single queue keeps the next frame behind
it. Measured on `l61+l144_lotos` at 120 Hz:

- the scene and the interpolation submitted before the window images are acquired, and the drawn frame presented half a frame
  after the GPU is done with both: 33 → 41 ms a frame (40.8 → 50 ms with a heavier one), and the generated frame shown for three
  refreshes or more, the drawn one for one;
- waiting for the GPU without that split: about 160 ms a frame;
- the drawn frame presented at a time of its own (`VK_GOOGLE_display_timing`): off the grid of the refreshes.

Drawing into the window images on a second queue (MoltenVK has four queue families of one queue each) might get around it; that
isn't tried. The motion blur is shortened by half. The price is latency: the drawn frame is shown up to about half a
frame later than without the generation, plus the time of the interpolation (about 4 ms at 3200×1800 on an M3 Max), and macOS
has no Reflex to take some of it back. `x3` and `x4` are taken as `x2`, since MetalFX makes one
frame between two.

Where it can't be had (macOS before 26, a GPU the interpolator doesn't support, MoltenVK without `VK_EXT_metal_objects`, or
without `metalfx`) the frames aren't generated, with a line in the log saying why. Should the interpolator fail later, the frame
generation stays off for the rest of the session, with an error in the log. The stats line (F8) gives the GPU time of the scaler
and of the interpolation, and how many generated frames were presented.

MoltenVK gives the swapchain 2 to 3 images. The generated frame takes an image beyond those the game is sure to get, so it waits
at most 50 ms for it; when the image doesn't come, the frame is shown without a generated one. After 8 such waits in a row the
image is asked for only once in 120 frames.

## The keyboard of a MacBook

The keys of the game put much on the numeric keypad and on Insert, Delete, Home, End, Page Up, Page Down and Pause, which the
keyboard of a MacBook doesn't have. `data/eu07_input-keyboard-macbook.ini` binds every command to a key it has. The player
chooses it in the starter: Settings → Controls → "MacBook layout" (StarterNG, on macOS only, which ships a copy of this file
as `startercfg/eu07_input-keyboard-macbook.ini`; keep the two the same). The starter saves it as the profile's
`eu07_input-keyboard.ini` with the other bindings, so it takes the place of bindings of one's own; "Restore defaults" brings
the standard ones back. Without the preset nothing changes. What it moves (`tests/unit/test_keyboard_macbook.cpp` checks that no
two commands share a key, and that it takes none of those the game handles itself, such as Ctrl+digit for the cameras of the
free fly mode; Shift+digit is left to the events of the scenery):

| Command | Keypad and others | MacBook |
|---|---|---|
| Master controller +/− (Shift: fast) | Num + / Num − | `=` / `-` |
| Second controller +/− (Shift: fast) | Num / / Num * | Ctrl+`=` / Ctrl+`-` (fast: Ctrl+Shift) |
| Train brake: emergency, full service, increase, service, release, first service, decrease | Num 0, 2, 3, 5, 6, 8, 9 | `0`, `2`, `3`, `5`, `6`, `8`, `9` |
| Independent brake increase / decrease, bail off | Num 1 / Num 7, Num 4 | `1` / `7`, `4` |
| Independent brake fast increase / decrease | Shift+Num 1 / Shift+Num 7 | Ctrl+Shift+K / Ctrl+K |
| Train brake charging | Num . | K |
| Wheel spin brake | Num Enter | V |
| Spring brake, its shut-off valve | Shift+Num Enter, Ctrl+Shift+`\` | Ctrl+Shift+S, Ctrl+Shift+G |
| Distance counter | Ctrl+Num Enter | Ctrl+Shift+M |
| Brake handle off; brake on/off in the vehicle | Ctrl+Num 5; Ctrl+Num 4 | Ctrl+O; Ctrl+B |
| Brake pipe pressure +/−, its default | Ctrl+Num 3 / Ctrl+Num 9, Ctrl+Num 6 | Ctrl+Shift+Q / Ctrl+Q, Ctrl+D |
| Manual brake +/− | Ctrl+Num 1 / Ctrl+Num 7 | Ctrl+Shift+X / Ctrl+X |
| Brake mode +/− | Ctrl+Num 2 / Ctrl+Num 8 | Ctrl+Shift+C / Ctrl+C |
| Electrodynamic brake +/−, fast | Ctrl+Num 3 / 9, Ctrl+Shift+Num 3 / 9 | Ctrl+Shift+T / Ctrl+T, Ctrl+Shift+E / Ctrl+Shift+Z |
| Brake load compensation +/− | Ctrl+Shift+B / Ctrl+B | Ctrl+Shift+H / Ctrl+H |
| Universal toggles 0–9 | `0`–`9` | Ctrl+Shift+`0`–`9` |
| Radio channel +/−, radio volume +/− | `=` / `-`, Ctrl+`=` / Ctrl+`-` | Ctrl+Shift+`]` / `[`, Ctrl+Shift+`'` / `;` |
| Radio stop | Ctrl+Shift+Pause | Ctrl+Shift+Space |
| Camera up / down | Page Up / Page Down | `\` / Return |
| Couple; put the adapter on | Insert; Ctrl+Insert | Shift+A; Ctrl+A |
| Uncouple; at the occupied end; take the adapter off | Delete; Shift+Delete; Ctrl+Delete | Ctrl+⌫; Shift+⌫; Ctrl+Shift+⌫ |
| Next room forward / backward | Home / End | Shift+U / Shift+J |
| Big time jump (debug) | Ctrl+F1 | Ctrl+Shift+F1 |

Everything else stays where it was. The F-keys (the panels, the views, F4 out of the cab) take Fn. The keymapper of the
launcher saves its changes into the file the bindings were read from, so into the profile once the preset is there. It
writes every binding anew, without the comments and the lines it doesn't know.

macOS keeps some keys for itself in its default settings, and the game doesn't get them: Ctrl+←/→ (the mirrors in the cab)
switch the desktops, Ctrl+↑/↓ (the fast free camera) show Mission Control and the windows of the app, Ctrl+F1–F8 (Ctrl+F6
and Ctrl+F7 in the debug mode) move the keyboard focus. They can be turned off in System Settings → Keyboard → Keyboard
Shortcuts (Mission Control, Keyboard).

On a trackpad the right button is the click with two fingers (Control+click is a left click with Ctrl held). Scrolling with
two fingers moves the master controller as the wheel of a mouse does, one position per notch's worth of scrolling, so a swipe
moves it a few positions rather than dozens. On macOS a mouse wheel is counted the same way, and scrolling only sideways
doesn't move the controller. On Windows and Linux every scroll event still moves it a position. Cmd+Q closes the game as
closing its window does.

## Retina displays and fullscreen

The window is sized in points and its framebuffer in pixels: a 1600x900 window on a Retina display has a 3200x1800 framebuffer
(`main window size:` in the log). The GLFW documentation says `GLFW_SCALE_FRAMEBUFFER` (`GLFW_COCOA_RETINA_FRAMEBUFFER`) lets the
framebuffer be smaller than the window on macOS. With the hint off GLFW 3.4 leaves the Metal layer at the scale 1, so the
swapchain has the size in points, but `glfwGetFramebufferSize` still reports the pixels of the screen
(`_glfwGetFramebufferSizeCocoa` takes the size from the backing scale of the view). `gfx.retina no` turns the hint off, and
the game takes the size of the framebuffer from `GetFramebufferSize()` (`application/framebuffersize.h`), which gives the size
in points then, and gives ImGui the scale 1. The game then draws a quarter of the pixels and the system scales the image up to
the screen. On the LG display at 3008x1269 points, in the editor on `l61+l144_lotos.scn` with MetalFX at
`gfx.buffer.percent 0.5`: the window 3008x1269 and the scene 1504x635, 23.1 ms a frame, against 6016x2538 and 3008x1269,
32.9 ms, with `gfx.retina yes` (one run each).
`GLFW_SCALE_TO_MONITOR` only applies where points and pixels are 1:1, by the GLFW documentation. Besides it, what lowers
the cost is `gfx.buffer.percent`: the scene is drawn at that part of the window and stretched to it.

Measured once (one run per cell) on a MacBook Pro M3 Max (30 GPU cores) on an LG 6016x2538 display, window 1600x900
(framebuffer 3200x1800, `fullscreen no`), scenery `calkowo_osobowy.scn` with `scenario.time.override 12:00`, `vsync no`,
camera not moved, the range of the last 5 s samples of the run. The machine was shared with builds of other sessions (load
average below 8 when a run started), so take the numbers as a guide. The state of `sleepers3d` in the `eu07.ini` used was not
recorded:

| `gfx.buffer.percent` | `multisampling 2` (x4) | `multisampling 0` |
|---|---|---|
| 1.0 (3200x1800) | 23-26 | 55-60 |
| 0.75 | 51-68 | 86-92 |
| 0.5 | 97-124 | 185-222 |

The full resolution with MSAA x4 was the slowest setting measured.

The UI (ImGui) lays out in points and draws in pixels. Its fonts are rasterized at the pixel size, a whole number from 1 to 2
(`ui_fonts::RasterScale`), and shown at the point size; the mouse is in points as the layout is. On the Retina display the
atlas of the Polish interface went from 512x888 to 1024x1503 (`ui: font atlas` in the log), about four times the area; with the
Chinese glyphs it went from 2048x3759 to 4096x6909, under the 16384 a texture may have.
In Chinese, a `ui.fontsize` above 13 would be rasterized above
`ui_fonts::full_cjk_max_size` and lose the rare glyphs, so there the fonts stay at scale 1: stretched, as before, but complete. If the fonts of the game are missing, the built-in font is a 13 px bitmap
and stays stretched. The scale is taken when the window is made: dragging it to a display of another scale keeps the old one
until the next start. The sharpness of the text on the screen was not looked at.

### Fullscreen

`fullscreen yes` (or `fullscreenwindowed yes`) makes a window on the monitor picked and hands it to the system's full screen
(`toggleFullScreen:`): a Space of its own, which Game Mode and direct-to-display need, and which keeps the content below the
camera housing of a MacBook (Apple, `NSScreen.safeAreaInsets`). The display mode isn't changed. The window takes the whole
screen, and `width` / `height`, in points as macOS gives the size of the screen, are the size the game draws at: the Metal
layer of the window gets the scale `width` / the width of the screen in points (times the backing scale with `gfx.retina yes`),
and the system scales the image up to the screen, as Apple describes for games ("Managing your game window for Metal in
macOS": the drawable at an arbitrary size). A width of the screen or more leaves the scale at that of the screen. Only the
width sets the scale: the height drawn follows the shape of the screen, so 1920x1080 picked on a 21:9 screen of 3008x1269
points is drawn at 1920x810. With `fullscreenwindowed yes` the window takes the size of the screen in place of `width` /
`height`, so it is drawn at the full size of the screen (times the backing scale with `gfx.retina yes`), whatever they say. The size of
the framebuffer comes from `macos::GetFramebufferSize()`, computed as MoltenVK computes the extent of the surface (the bounds of
the layer times its scale, rounded half to even), and the scale is put on each layer GLFW makes for a surface. The windowed
paths were run (one swapchain at the size expected); the full-screen one was not run by the agent, only by a player.

## Known limits

- A package downloaded from the internet isn't notarized, so Gatekeeper stops it until its quarantine is taken off:
  `xattr -dr com.apple.quarantine MaSzyna.app`. Signing with a Developer ID and notarizing needs an Apple Developer account.
- What the Vulkan renderer doesn't have yet isn't there on macOS either, and there is no OpenGL to fall back to: the map panel,
  Python screens and panels in their own windows (the log lists them at start). VR has no backend on macOS:
  no OpenXR runtime of a headset runs there.
- MoltenVK has no ray queries, so the ray traced reflections are off.
- The first start of a new `MaSzyna.app` takes about 13 s longer: Metal compiles its shaders for the new application once.
- F1–F12: on a keyboard in Mac mode they are the media keys; the game gets them with Fn, or with "Use F1, F2, etc. keys as
  standard function keys" in System Settings → Keyboard.
