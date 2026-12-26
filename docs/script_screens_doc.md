# Script screens

Screens drawn by scripts, alongside the Python screens (`pyscreen:`, `pydestinationsign:`): Lua scripts, run by
LuaJIT, and WebAssembly modules, run by the WAMR interpreter (`ref/wamr`). A script gets the same input a Python
screen gets (the table in `python_var_doc.md`), returns an RGBA image and, in the cab, may send commands.

A Lua script is text, kept with the vehicles and the `scripts/` folder like the Python screens, and changed with any
editor. A WebAssembly module is compiled from another language (Rust, C, Zig and the like).

Both run sandboxed: a script reaches only the functions of `eu07` below, and reads files only from its own folder and
below. A Lua script gets no `io`, `os`, `ffi`, `debug` or `require`, and no precompiled code is loaded.

Unlike a Python screen, which refreshes after a time (`python.updatetime`, `updatetime:`), a script screen refreshes
every so many rendered frames, set in `eu07.ini`. A call into a script may run at most 200 million instructions
(Lua runs without the JIT compiler so that the limit holds). A script that fails, or runs over, is switched off, and
the reason goes to the log.

## eu07.ini

| key                      | default | meaning                                                                        |
|--------------------------|---------|--------------------------------------------------------------------------------|
| `luascreens.enabled`     | 1       | 0: no Lua screens; the vehicles show what they did before                      |
| `wasm.enabled`           | 1       | 0: no WebAssembly screens; the vehicles show what they did before              |
| `screens.cabframes`      | 4       | a screen in the cab is refreshed every so many frames (1-1000)                 |
| `screens.externalframes` | 30      | a screen outside the cab (destination sign) is refreshed every so many frames  |
| `screens.gpupost`        | 1       | 0: `led_post` and `resize` of the Lua screens always run on the cpu, as they did before |

`wasm.cabframes` and `wasm.externalframes`, the first names of the last two, are read as well.

A screen may ask for a longer interval of its own (`frames:` below); the longer of the two counts. Screens sharing
an interval are spread over its frames, so they don't all refresh on the same one. A screen in the cab is refreshed
only while the player sits in that cab, a screen outside only while its vehicle is drawn.

## .mmd

In the cab section, next to `pyscreen:`:

```
luascreen: { ekran.lua target: screen01 frames: 6 parameters: id=1&mode=full }
wasmscreen: { ekran.wasm target: screen02 }
```

| key           | meaning                                                                                           |
|---------------|---------------------------------------------------------------------------------------------------|
| (first token) | the script, relative to the vehicle folder when it has no path of its own                         |
| `target:`     | the submodel the screen is drawn on (its texture is replaced); `none` for a screen that only sends commands |
| `frames:`     | the screen's own refresh interval, used when longer than `screens.cabframes`                      |
| `parameters:` | extra `key=value` pairs, `&`-separated, added to the input                                        |

A touch on the screen's submodel comes in the input as the list of points `touches`, as for the Python screens.

In `internaldata:`, next to `pydestinationsign:`:

```
luadestinationsign: { scripts/led_111a20.lua parameters: kod_e=IC&kod_p=TLK&kod_o=R instance: name }
destinationsignbackground: make:scripts/led_111a20.lua?dummy=1
```

`luadestinationsign:` and `wasmdestinationsign:` take the keys of `pydestinationsign:` (`instance:`, `parameters:`,
`background:`) and `frames:`. The input is what a Python sign gets: the timetable (`$timetable`), `_id1` (the
train), `_id2` (the instance) and the parameters, read anew on every refresh, so the sign can follow the journey. The
vehicles of one train showing the same request share one screen and one texture. A static destination texture, when
there is one, still comes first.

A blank sign (`background:`, or the older `destinationsignbackground:`) named `make:<script>.lua?<parameters>` or
`make:<script>.wasm?<parameters>` is drawn once by that script, with the parameters as its input.

A vehicle may have `pydestinationsign:`, `luadestinationsign:` and `wasmdestinationsign:` side by side. The Lua sign is
used while the Lua screens are on, else the WebAssembly one while those are on, else the Python one; a release without
the script screens reads only the Python one. An unknown key in any of the blocks is skipped together with its value.

## The image

`width * height` pixels of 4 bytes, R G B A, in sRGB, row by row from the top, as an image is drawn (PIL's
`tobytes()` of what a Python screen's `_render` returns). The game turns it bottom row first for the texture, as the
Python screens' `abstractscreenrenderer` does with `FLIP_TOP_BOTTOM`. Up to 4096 pixels on either side.

## Lua scripts

A script returns a table with `render(state)`, and optionally `init()`, called once after loading. Each screen has its
own Lua state, so what a script keeps in its variables stays between the refreshes of its screen.

```lua
local screen = {}

function screen.render(state)
	local image = eu07.image(256, 128, { 32, 32, 32 })
	image:fill_rect(0, 0, math.floor(state.velocity * 256 / 160), 128, { 0, 192, 0 })
	return image -- or nil: nothing changed, the previous image stays
end

return screen
```

`state` is a table of the input: numbers, booleans and strings (UTF-8), and `touches`, a list of `{ x, y }`. A
colour is a table `{ r, g, b }`, each 0-255. Coordinates are in pixels, `(0, 0)` the top left corner.

| function                                   | meaning                                                                       |
|--------------------------------------------|-------------------------------------------------------------------------------|
| `eu07.image(width, height [, color])`      | a new image, black or in the colour, up to 4096 on either side                 |
| `eu07.font(path)`                          | a font of the Python LED screens: `path .. ".png"` and `path .. ".txt"`, as `led_util.load_font()` reads them |
| `eu07.sprite(path)`                        | a sprite: `path .. ".png"`, as `led_util.load_spr()` reads it                  |
| `eu07.include(path)`                       | runs another script and returns what it returns (`local util = eu07.include("led_util.lua")`) |
| `eu07.read_file(path)`                     | the contents of a file, or `nil`                                               |
| `eu07.time()`                              | seconds of a steady clock shared by all screens, for animations (scrolling) that keep their pace whatever the refresh interval |
| `eu07.command(name, param1, param2)`       | sends a command (the names of `simulation::commandMap`) to the vehicle of the cab; ignored outside the cab |
| `eu07.log(...)`, `print(...)`              | writes a line to the log                                                       |

Paths are relative to the script's folder and lead no higher. A character a font lacks is drawn with the font's first
glyph (`led_util` picks a random one).

| method                                                     | meaning                                                         |
|------------------------------------------------------------|-----------------------------------------------------------------|
| `image:width()`, `image:height()`                          | the size                                                        |
| `image:fill(color)`                                        | fills the image                                                 |
| `image:set(x, y, color)`, `image:get(x, y)`                | a pixel; `get` returns `r, g, b`                                |
| `image:fill_rect(x, y, width, height, color)`              | a rectangle, clipped                                            |
| `image:draw_text(font, x, y, text, color [, spacing])`     | text from `x` rightwards, `spacing` columns between the characters (1); returns the `x` after it (`led_util.draw_str`) |
| `image:draw_text_right(...)`, `image:draw_text_centered(...)` | the same, ending at `x` or centred on it (`draw_strl`, `draw_strc`) |
| `image:draw_sprite(sprite, x, y, color)`                   | the lit pixels of the sprite (`draw_spr`)                       |
| `image:draw_image(image, x, y)`                            | another image, clipped                                          |
| `image:led_post([bloom])`                                  | `led_util.render_post()`: a new image, each pixel a 2x2 diode with a darker grid, glowing (`bloom`, on by default), in a 1 pixel black frame. see below for when it runs |
| `image:resize(width, height)`                              | a new image, scaled as Pillow's `resize(..., Image.LANCZOS)`, with the same pixels. see below for when it runs |
| `image:copy()`                                             | a new image, the same                                           |
| `font:height()`, `font:text_width(text [, spacing])`       | the height, the width of a text (`get_str_len`)                 |
| `sprite:width()`, `sprite:height()`                        | the size                                                        |

The drawing, `led_post` and `resize` run natively in the game, so a script only says what goes where.

`led_post` and `resize` only note what is to be done; the image's size is known right away. They run when the image is
used:

- on the image `render` returns, on the gpu, into the screen's texture. Only the screens that ask for them pay for
  them, and the texture gets the small image as drawn rather than the large one. The gpu gives the pixels of the cpu,
  give or take one step of brightness here and there, from rounding in single precision.
- on the cpu, as soon as the script reads the image (`get`), draws on it, or draws it on another image.
- on the cpu, in the screens' worker, when the renderer can't do it on the gpu (the NVRHI renderer, OpenGL ES, a
  shader that failed to load) or `screens.gpupost` is 0. A shader that fails is logged once, and the cpu takes over.

### Limits of a Lua script

Besides the 200 million instructions of a call, a Lua screen is held to what runs in C, where the count doesn't reach:

- memory: a screen holds at most 128 MB: its Lua heap and the pixels of its images, fonts and sprites (4 bytes a pixel
  of an image, 1 of a font or a sprite). An object that would take the screen over is refused (`memory limit
  exceeded`), and a screen found holding more stops with that error. Garbage doesn't count: the check collects it
  first, every thousand instructions and before the calls below. Between the checks the screen's heap goes through a
  counter of the game's, in front of LuaJIT's own allocator, which refuses a block that would take the screen over
  twice the limit as it is asked for (`not enough memory`, an error the script may catch). So what one instruction
  makes is held as well: a loop doubling a string (`for i = 1, 11 do s = s .. s end` on a 1 MB `s`) stops at the
  concatenation that would go over 256 MB, not at LuaJIT's own heap limit of about 2 GB;
- `string.rep` makes no string over 1 MB; `string.format`, `table.concat` and `string.gsub` (with a string or a table to
  replace with) refuse a result that may be over the memory of a screen, counted from the lengths of what they are
  given;
- the pattern functions (`string.find`, `match`, `gmatch`, `gsub`) backtrack, and some patterns take hours on a long
  subject (`("a"):rep(1e6):find(".-b")`). A call is refused (`the pattern may take too long`) when the steps it may
  take at worst are over 100 million, about a tenth of a second at worst: the length of the subject (plus one), times the
  length of the pattern, times the subject again for each repetition (`*`, `+`, `-`, `%b`, a back reference `%1`) but
  one followed by what always matches (nothing, as in a repetition that ends the pattern, or `(.-)%s*$`), times 2 for
  each `?`, and taken once rather than from every position for a pattern anchored with `^` (not in `gmatch`). A
  repetition of a character or a `%` class right before the final `$` (`%s*$`) counts the longest run of it in the
  subject rather than the whole subject. A plain search (`find` with `plain`, or a pattern of no special characters) is
  the subject times the pattern. So a pattern ending in its only repetition (`"[^\n]+"`, `"%d+"`) works on any subject,
  one more repetition (`"(%w+)=(%w+)"`) on some 3 000 to 5 000 bytes, and each further one divides that a lot. The
  usual trim, `s:match("^%s*(.-)%s*$")`, costs the line times its longest run of spaces: a line of words, even a
  megabyte long, is fine, but a long run of spaces inside it is refused, since the trim really takes the square of that.
  A trim that stays linear on any string:

  ```lua
  local function trim(s)
      local first = s:find("%S")
      if not first then return "" end
      return s:sub(first, #s - s:reverse():find("%S") + 1)
  end
  ```
- `xpcall` is made of `pcall`: the handler gets the error once it has left the function, and a coroutine may yield
  inside either. There is no `newproxy`, so no finalizer (`__gc`) of the script's own: LuaJIT runs those without the
  instruction count;
- the game reads `render` and `init` of the script's table in protected mode, so a metatable of the script's
  (`__index`) may provide them; one that fails or runs over switches the screen off.

## WebAssembly modules

A module exports:

| export                        | meaning                                                                                  |
|-------------------------------|------------------------------------------------------------------------------------------|
| `memory`                      | the linear memory                                                                        |
| `screen_init() -> i32`        | optional; called once after loading. anything but 0 disables the screen                  |
| `screen_render() -> i32`      | called on every refresh. returns the address of the image, or 0 to keep the previous one |
| `screen_width() -> i32`       | the width of the image, asked after every `screen_render` that returned an image         |
| `screen_height() -> i32`      | the height of the image                                                                  |

Imports, module `eu07` (keys and texts are a pointer and a length in bytes, in the module's memory):

| import                                                          | meaning                                                         |
|-----------------------------------------------------------------|-----------------------------------------------------------------|
| `value_type(key, key_len) -> i32`                               | 0 no such value, 1 float, 2 int, 3 bool, 4 string, 5 list of points |
| `get_float(key, key_len) -> f64`                                | the value as a number (int and bool too); 0 when there is none  |
| `get_int(key, key_len) -> i32`                                  | the value as an integer (a float is truncated)                   |
| `get_bool(key, key_len) -> i32`                                 | 1 or 0                                                           |
| `get_string(key, key_len, buffer, capacity) -> i32`             | copies the text, in UTF-8; returns its whole length, -1 when there is none |
| `get_vec2_count(key, key_len) -> i32`                           | the number of points in a list (`touches`)                       |
| `get_vec2(key, key_len, index, out) -> i32`                     | writes the point as two f32 at `out`; returns 1, or 0 when there is none |
| `command(name, name_len, param1, param2)`                       | sends a command (the names of `simulation::commandMap`) to the vehicle of the cab; ignored outside the cab |
| `log(text, text_len)`                                           | writes a line to the log                                         |
| `time() -> f64`                                                 | seconds of a steady clock shared by all screens                  |
| `led_post(source, width, height, target, bloom) -> i32`         | `led_util.render_post()`, run natively: `target` takes `(2 width + 2) x (2 height + 2)`; `bloom` not 0 for the glow. returns 1, or 0 for sizes over 4096 |
| `resize_lanczos(source, width, height, target, target_width, target_height) -> i32` | Pillow's `resize(..., Image.LANCZOS)`, run natively, giving the same pixels. returns 1, or 0 for sizes over 4096 |
| `file_read(path, path_len, buffer, capacity) -> i32`            | reads a file from the module's folder or below; returns the file's whole size, -1 when there is none or the path leads outside |

`led_post` and `resize_lanczos` take RGBA images in the module's memory and write alpha 255; the source and the
target may overlap. They are what makes LED boards fast enough: in the interpreter the same filters take some 30
times longer.

The module gets 64 KiB of stack and no heap from the host: it manages its own memory, of at most 128 MB, as a Lua script. A module
which starts with more isn't loaded; `memory.grow` over it returns -1. `led_post`, `resize_lanczos` and `file_read` don't count as
instructions, but have a limit of their own in one call: about 1000 led boards of 200 x 150 with the glow, or 20 000 small files. The call
which goes over it ends, and the screen is switched off.

### Building a module

With clang (any version with the `wasm32` target), no C library:

```c
// ekran.c
#include <stdint.h>

#define IMPORT(name) __attribute__((import_module("eu07"), import_name(name)))
IMPORT("get_float") double get_float(const char *key, int key_len);
IMPORT("command") void command(const char *name, int name_len, int param1, int param2);

#define WIDTH 256
#define HEIGHT 128
static uint32_t pixels[WIDTH * HEIGHT];

__attribute__((export_name("screen_width"))) int screen_width(void) { return WIDTH; }
__attribute__((export_name("screen_height"))) int screen_height(void) { return HEIGHT; }

__attribute__((export_name("screen_render"))) int screen_render(void) {
	double const velocity = get_float("velocity", 8);
	int const filled = (int)(velocity * WIDTH / 160.0);
	for (int y = 0; y < HEIGHT; ++y)
		for (int x = 0; x < WIDTH; ++x)
			pixels[y * WIDTH + x] = x < filled ? 0xFF00C000u : 0xFF202020u; // A B G R, little-endian
	return (int)(uintptr_t)pixels;
}
```

```
clang --target=wasm32 -O2 -nostdlib -Wl,--no-entry -o ekran.wasm ekran.c
```

Any language that compiles to WebAssembly works the same way (Rust `wasm32-unknown-unknown`, Zig, AssemblyScript),
as long as the module imports nothing but the `eu07` functions above.

## Scenery scripts

A scenery runs a Lua script with `lua <file>` in its `.scn`, while the scenery loads. The script registers events
and works with memcells, tracks and vehicles through the table `eu07.events` (`event_create`, `event_dispatch`,
`memcell_update`, `writelog` and the rest, see `scripting/lua.cpp`). It shares the sandbox of the Lua screens:

- the file is a path relative to the scenery folder (`scenery/`), and stays inside it: no `..`, no drive, no leading
  `/`. `/` and `\` both separate folders, on Linux too. It is text, of at most 16 MB; precompiled code is not loaded;
- the script gets the base library, `table`, `string`, `math` and `bit`, and of `os` only the clock: `os.time`,
  `os.clock`, `os.difftime` and `os.date` (with the C89 conversions only, `%Y`, `%d`, `%H` and so on). It gets no
  `io`, the rest of `os`, `ffi`, `debug`, `jit`, `package`, `require`, `dofile`, `load`, `loadfile` or `loadstring`;
- a script that fails stops there, the error goes to the log with the file name and line, and the scenery goes on
  loading. An event handler that fails is logged with the name of the event, and the simulation goes on;
- the events, tracks, isolated circuits, memcells and vehicles the functions give (`event_find`, `track_find`,
  `memcell_find`, the event and the vehicle an event handler gets...) are handles of their kind: equal for the same
  object, usable as keys of a table, and taken only where that kind goes. Another kind, or any other value, is an
  error (`bad argument #1 to 'memcell_update' (eu07.memcell expected, got userdata)`); `nil`, which the find
  functions give for a missing object, is taken as no object, as before. An event run without a vehicle gives its
  handler `nil` for the vehicle.

`eu07.events.dynobj_settimetable(vehicle, text[, speed[, shift]])` gives the driver of a vehicle a timetable read from
`text`, in the format of the timetable files, as the command `Timetable` sent with `dynobj_putvalues` gives one from a
file next to the scenery; `speed` and `shift` are the two values of that command, the shift of the times in minutes, at most
a day either way. Unlike with the command, an AI driver keeps the direction they drive in, or takes the one of the cab they sit
in when they have none yet, so a standing train isn't turned round. It returns `true`, or `nil` and the reason: no vehicle, a
vehicle without a driver, a speed or a shift out of range, or a text which can't be read or has no station; the driver then
keeps the timetable they had. A snapshot keeps the text and the shift of such a timetable, so it comes back without a file.

`eu07.events.dynobj_getnextisolated(vehicle, end)` gives the name of the first isolated circuit past the end `0` (front) or `1`
(rear) of a vehicle which the track under the axle at that end isn't in, going along the tracks as the switches are set, e.g. to
tell which way a vehicle standing within one circuit faces. It gives `nil` at the end of the tracks, on a loop, or past 1000
pieces of track without another circuit.

`eu07.events.dynobj_getcabs(vehicle)` tells the driver's cabs of a vehicle, as its `.mmd` defines them
(`cab1definition:`, `cab2definition:`): whether it has one at its front end and at its rear end, and the end of the cab its
driver sits in, `0` front or `1` rear, or `nil` for a vehicle without a driver and for a driver in the middle cab. These are the
cabs modelled for the player, not the directions the vehicle can be driven in: a single-desk locomotive may define its one cab
only, and the AI still drives it both ways.

A script reads the consist of a vehicle with `eu07.events.dynobj_getcoupler(vehicle, end)`: for the end `0` (front) or `1`
(rear) it gives the vehicle coupled to that end, the end of that vehicle facing it, and what the coupling joins, as the bits
of the couplings of the scenery (`1` coupler, `2` brake pipe, `4` control, `8` high voltage, `16` gangway, `32` main
reservoir pipe, `64` heating, `128` permanent, `256` 24 V, `512` 110 V, `1024` 3x400 V), or `nil` when nothing is coupled
to it: vehicles which only touch aren't coupled, nor are those whose coupling broke. Going from coupler to coupler gives the
vehicles of the consist in their order.
`dynobj_getlength(vehicle)` gives the length of the vehicle in metres, over the buffers with the adapters of its
couplers, and `dynobj_getenginetype(vehicle)` the kind of its drive by the word of the `.fiz` (`ElectricSeriesMotor`,
`DieselEngine`... and `None` for a vehicle without one; `DieselElectric` also for the older word `DumbDE`). The kind of drive
alone doesn't tell whether the vehicle needs the overhead line: one fed from a battery or a cable has an electric motor too.
`dynobj_getvelocity(vehicle)` gives the speed of the vehicle in km/h, never below zero whichever way it goes, e.g. to tell a
train standing at a station from one still braking there.

`eu07.events.isolated_getlength(name)` gives the length of the isolated circuit of that name in metres: the sum of the lengths of
the pieces of track in it, e.g. to tell whether a train fits on a station track. It gives `nil` when no track is in that circuit.

`eu07.events.model_settexture_n(name, index, texture)` puts a texture on the model of that name in the scenery, in place of its
replaceable skin of that index (`1` to `4`), as an event of type `texture` does, but with a texture the script works out when it runs,
e.g. for a departure board. The texture is given as in the scenery, a `make:` one too. A missing model goes to the error log.

Instead of `io`, a scenery script reads and writes files through `eu07`, as the Lua screens read theirs:

| function                         | meaning                                                                                  |
|----------------------------------|------------------------------------------------------------------------------------------|
| `eu07.read_file(path)`           | the contents of a file of the scenery folder (`scenery/`), or `nil`: a regular file of at most 16 MB, the path as for `lua <file>` |
| `eu07.write_file(path, text)`    | writes `text` (any bytes) to a file of the scenery's data folder, replacing what was there, and makes the folders of `path`; returns `true`, or `nil` and the reason |
| `eu07.read_data_file(path)`      | the contents of a file of the scenery's data folder, or `nil`: what `write_file` wrote there |

The data folder is the scenery's own, in the player's folder of the game: `%APPDATA%\MaSzyna\scenery_data\<scenery>\`
on Windows, `~/.config/MaSzyna/scenery_data/<scenery>/` on Linux (`~/Library/Application Support/MaSzyna/...` on a
Mac), `<scenery>` being the `.scn` file without `.scn` (`td.scn`: `scenery_data/td/`). The game writes nowhere else
for a script, and never into its own folder; the log says where the folder is when the scenery loads its first
script. What is written there stays for the next run of the scenery, and the player may delete it.

A path to write to is relative, with `/` or `\` between the folders, at most 8 folders deep and 200 bytes long, and
each name in it portable: no `..`, no `.`, no empty name, no drive, no `:` `<` `>` `"` `|` `?` `*` or control
characters, no `.` or space at the end, and none of the names Windows keeps for its devices (`con`, `nul`, `com1`,
`lpt1`... with or without an extension). A file is at most 1 MB (1048576 bytes), and the data folder of a scenery holds at most 256
files and 16 MB together; a write over these limits is refused, and leaves the file as it was.

```lua
local saved = eu07.read_data_file("state.txt")
local runs = tonumber(saved or "0") + 1
local ok, reason = eu07.write_file("state.txt", tostring(runs))
if not ok then eu07.events.writelog("state not saved: " .. reason) end
```

A script written for the earlier full libraries stops at the first call to one of them (`attempt to index global
'io' (a nil value)` in the log). For a scenery you trust, `eu07.ini` can give the scripts all of LuaJIT's libraries
again:

| key                 | default | meaning                                                                                  |
|---------------------|---------|------------------------------------------------------------------------------------------|
| `lua.fulllibraries` | no      | yes: the scenery scripts get all of LuaJIT's libraries (`io`, `os`, `ffi`, `require`...), and with them the files and programs of the computer. The Lua screens stay sandboxed |

Only `eu07.ini` turns it on: a `config` block of a scenery doesn't (the log says the key was ignored). Nor does it set
the other keys that would take a scenery out of its sandbox or reach the computer: `execonexit`, `extcam.cmd`,
`extcam.rec`, `screenshotsdir`, `snapshotsdir`, `network.server`, `network.client`, `zmq.address`, `motiontelemetry`, `uart`,
`feedbackmode`, `feedbackport`, `remotetimetable.port`, nor does it switch on `python.enabled`, `luascreens.enabled` or `wasm.enabled` when
`eu07.ini` has them off. A scenery may still switch those three off, or `lua.fulllibraries` off, as it always could.
