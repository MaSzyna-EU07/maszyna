# MaSzyna: notes for coding agents

These are the instructions for every coding agent that works in this repository: Claude Code, OpenAI Codex, Gemini CLI and any
other tool that reads `AGENTS.md`. `CLAUDE.md` and `GEMINI.md` only point to this file, so a rule is added or changed here, never
there.

## How to work: think first, keep it simple, change only what the task needs

These rules are against the mistakes coding agents tend to make. The ideas come from Andrej Karpathy's observations, as collected
in `https://github.com/multica-ai/andrej-karpathy-skills`; the wording here is the project's own. Where one of these rules and a
project rule in the sections below say different things, the project rule wins. The rules favour care over speed; a trivial task
doesn't need the whole procedure.

### Before writing code

- Write down what you assume. When something is unclear, ask before you build on a guess.
- When the request can be read in more than one way, list the readings rather than picking one quietly.
- When there is a simpler way than the one asked for, say so, and argue against the request where it is wrong.
- When nobody can answer (a CI or cloud run without a person), don't stop: state the assumption in the PR and go on with the most
  conservative reading.

### Before a larger change: ask who knows the area, write the plan down

- A larger change to an area (a subsystem, a directory, a file format) is agreed first with the person who has contributed to
  it most: one that alters how the area works or is built, not a local fix. Find them with
  `git shortlog -sn --no-merges --since="2 years ago" HEAD -- <paths>`; count one person's several names together and leave out
  bulk clean-ups (formatting, Sonar). When the history is thin, drop `--since`.
- Tell the user who that is and what to ask them, and wait for the outcome before writing the code. Don't write to that person
  yourself unless the user says so. When the user is that person, their word is enough.
- A big change (a new subsystem, a rewrite of an existing one, a new or changed file format, work that takes several pull
  requests) also starts with a plan in `docs/<topic>.md`, before any code: the goal, how it works now, the proposed design, what
  changes for the game data and compatibility, the steps with how each is checked, and the open questions. The consultation is
  about this plan. Keep it up to date as the work goes on, so that in the end it describes what was built.
- In doubt about the size, treat the change as the larger kind. The pull request says who was consulted and links the plan.
- In a run without a person (the exception to "don't stop" above), a larger or big change stops at the plan: open it as a draft
  pull request that names whom to consult, without the code.

### Keep it small

Write the least code that solves the task:

- Nothing beyond what was asked: no extra features, no abstraction for something used once, no error handling for cases that
  can't happen.
- No settings or options nobody asked for, except the `eu07.ini` switch that the compatibility rules ("Game data and backward
  compatibility") ask for whenever a change alters what existing sceneries or vehicles do.
- If the result looks longer than the problem deserves, rewrite it shorter. Would an experienced reviewer call it overbuilt? Then
  it is.

### Change only what the task needs

- Leave neighbouring code, comments and formatting alone, and don't refactor what works.
- Fit the code around it in naming and layout. New code still follows the Sonar rules below (explicit lambda captures,
  `std::ranges`, `std::format`, no nested `?:` and the rest), even where the old code around it doesn't.
- Remove what your own change left unused (includes, variables, functions). Dead code that was there before stays; mention it
  instead.
- Every changed line should be explainable by the request.

### Work towards a check

Turn the task into something that can be checked, and keep going until the check passes:

- a bug fix starts with a test that shows the bug, then makes it pass;
- new validation comes with tests for the bad input;
- a refactor passes the same tests before and after.

For a task of several steps, write a short plan first, each step with how you will check it, for example
`1. <step> -> check: <how>`. A clear check lets you work without asking at every turn; a vague one ("make it work") doesn't. The
rules are doing their job when diffs carry fewer unrelated changes, fewer rewrites are needed, and questions come before the code
rather than after the mistake.

## The code builds and works with GCC, not only MSVC

The "Linux x64 / GCC" job of `.github/workflows/build_bin.yml` builds with GCC 13 on ubuntu-24.04, and it has to pass. A change
that compiles with MSVC only fails there, as a failed "Build binaries" check (a push without code builds nothing and takes the
result of the build before it). So every change has to compile with GCC, and behave the
same with it, as well as with MSVC.

Where no GCC is at hand, read the new code for what MSVC lets through and GCC doesn't:

- `constexpr` initialised from a floating or class-type constant declared only `const`: make the source `constexpr` too.
- Standard headers MSVC pulls in through others: include them yourself. For example, `<ranges>` for `std::views`, `<format>`,
  `<numbers>`, `<span>`, `<cstring>`, `<cfloat>` and `<bit>`.
- `typename` and `this->` where a template needs them.
- A temporary bound to a non-const reference.
- Explicit specialisations inside a class.
- A name a class uses and then declares again in its own body (GCC: "changes meaning").
- A nested type with default member initialisers used as a default argument inside the class that encloses it.
- A declaration changed in a header (`const`, parameters) without its definition, or a new member function defined but not declared.
- `std::ifstream` / `std::ofstream` opened with a `std::wstring`.
- MSVC-only functions: `_stricmp`, `sprintf_s`, `fopen_s`, `localtime_s` and the like.
- Designated initialisers out of declaration order.
- `emplace_back(a, b, c)` with parenthesised aggregate initialisation is fine on GCC 13, but not for `std::array`. There is no brace
  elision in parentheses, so build a named local instead.

The same behaviour needs portable code. Don't rely on the order arguments are evaluated in, on the signedness of `char`, on the size of
`wchar_t`, or on `long` being 32 bits.

## SonarCloud: the PR passes the quality gate

SonarCloud (`sonar.yml`, `sonar-project.properties`) analyses each PR. A PR has to pass Sonar's quality gate. The gate rates the new
code: reliability, security and maintainability have to be A, duplication is at most 3% and the security hotspots are reviewed.
Any bug or vulnerability on the new code lowers its rating below A, so each one gets fixed (or gets a NOSONAR when it is a false
positive). Code smells count only together, through the maintainability rating, so a single one rarely fails the gate, but many in a
large PR can. A hotspot is reviewed by marking it in SonarCloud as safe or fixed, which is the user's step there, not a reason to
rewrite the code. A remark that doesn't fail the gate doesn't have to be fixed. Leave large restructurings that only answer such a
remark (splitting a class or a file, rewriting a working algorithm) out of the PR. Sonar doesn't compile anything: it analyses the
compilation database that `build.yml` writes at configure time, so a PR that fails to build with GCC still gets an analysis, and the
break shows up as the failed "Build binaries" check instead.

Fixing a remark must not change what the code does:

- Keep the order of side effects, the conditions and the floating-point results as they were.
- Text in `STR(...)`, `STR_C(...)` and `_(...)` is looked up in the translations (`lang/*.po`), so it stays byte for byte the same.
  The same goes for what is written to the log.
- `// NOSONAR: <reason>` is only for a real false positive, or where a fix would change behaviour. Use it rarely, always with the
  reason.

To keep the gate passing, write new code so that it doesn't raise the rules that keep coming up:

- **S134** (nesting deeper than 3 `if` / `for` / `while` / `switch` / `try`) and **S3776** (cognitive complexity over 25):
  - use early `continue` / `return`;
  - move loop bodies and branches into named helpers, preferably free functions in the anonymous namespace;
  - group the state of a long algorithm in a small struct with methods.

  Every `else if`, every `&&` / `||` sequence and every nested lambda adds to the complexity.
- **S1188**: a lambda over 20 lines becomes a named function.
- **S107**: a function with more than 7 parameters takes a struct.
- **S3608**: lambdas capture explicitly (`[this, &points]`, not `[&]` or `[=]`). The only exception is `[&]` on a lambda passed
  straight to a standard algorithm; `[=]` is flagged even there, and so is `[&]` passed to one of our own functions.
- **S6197** / **S5566**: use the `std::ranges::` algorithm that takes the container rather than a begin/end pair or a hand-written
  loop.
- **S6165**: use `std::erase_if` rather than erase-remove.
- **S6004**: a variable used only by the condition is declared in the `if (init; condition)`.
- **S3358**: no nested `?:`; use an `if` or a small function.
- **S1121**: no assignment inside an expression, chained ones included (`a = b = c`).
- **S1117**: no declaration shadowing a local, a member or an enumerator.
- **S6003**: `v.emplace_back(a, b, c)` rather than `v.push_back({a, b, c})`. For a `std::array` element, push a named local instead
  (see the GCC notes above).
- **S6012**: let class template argument deduction work: `std::vector values{1.0, 2.0}`.
- **S5945**: `std::array` / `std::vector` / `std::string`, not C arrays.
- **S1659**: one declaration per statement.
- **S6009**: `std::string_view` rather than `std::string const &` for a string parameter that is only read.
- **S6185** / **S6494**: `std::format` rather than concatenation or `snprintf`.
- **S924**: at most one `break` per loop.
- **S886**: a `for` whose counter changes in its body becomes a `while`.
- **S5997**: `std::scoped_lock` rather than `std::lock_guard`.
- **S6168**: `std::jthread` rather than `std::thread`. A `std::jthread` joins in its destructor where a `std::thread` would
  terminate, so in existing code switch only where the thread is always joined or detached before it is destroyed.
- **S6177**: `using enum` where a function names many enumerators.
- **S5350** / **S995**: `const` on references and pointers that aren't written through.
- **S5817**: `const` on member functions that change nothing.
- **S2193**: no `float` loop counters.
- **S5421**: no non-const globals.
- **S6179**: `std::lerp` rather than a hand-written interpolation, in new code. In existing code only where it gives the very same
  result.
- **S6164**: `std::numbers::pi` rather than a literal, in new code. In existing code only where it gives the very same result.

The project is C++20 (`CMAKE_CXX_STANDARD 20`), so no C++23 library addition is available on any compiler. That rules out
`std::ranges::to`, `views::zip`, `views::enumerate`, `ranges::contains`, `std::print` and `std::expected`.

## Naming and the vehicle code

New code, and code that gets restructured, is named in English with these cases:

- **PascalCase** for types (classes, structs, enums, aliases), for public member functions and for free functions declared in
  headers.
- **camelCase** for everything else: private and internal functions (those of an anonymous namespace too), all variables, members
  (public ones too) and parameters, and the values of enums (`VehicleCommand::mainController`).
- No prefixes of the type or the kind (`f`, `i`, `b`, `mv`, `p` and the like) and no Polish names (`zaluzje`, `temperatura1`).

Code that isn't otherwise touched keeps its names; renaming a member goes together with the restructuring of its part. What files,
scripts and the log read stays byte for byte the same whatever the C++ names are: the keywords of the `.fiz` and the scenery, the
keys of the dictionaries of the Python screens, the texts of the log and of `STR(...)`.

The vehicle code is in `physics/` (the physics of the vehicles: `vehicle.h` with the class `physics::Vehicle`, and `physics/components/*.cpp` by subsystem, `brakes.*`,
couplers, collisions, derailment) and `vehicle/` (the vehicle in the scenery, the cab, the AI). Keep it that way:

- `physics/vehicletypes.h` holds the vocabulary the rest of the simulator passes around (vehicle ends, sides, couplings, lights,
  sounds, the types of drive and brake). A header that only names these includes it, not `physics/vehicle.h`; a header that only
  points at a `physics::Vehicle` or a `TDynamicObject` declares it (`utilities/Classes.h`) and includes neither.
- A state of several mutually exclusive values is an `enum class`, a set of independent conditions is named fields, not the bits of
  an `int`. Numbers of the formats (`.scn`, events, the network) are read into these where they come in and written where they go out.
- The commands between the vehicles are `VehicleCommand` (`physics/vehiclecommand.h`); their text names only matter where a command
  comes as text.
- What depends on the kind of drive (`EngineType`) goes into its class in `physics/components/drive.*`, not into a new `switch`.
- The parts of `physics::Vehicle` are components, as `physics/components/maincircuit.h`, `lowvoltage.h`, `pantographs.h` and
  `airsupply.h` show: what the `.fiz` defines is in their public `config`, written only by the parser and the setup of the vehicle;
  their state is private, read through queries and changed through operations named after what happens (`Close()`,
  `ResetGround()`, `Switch()`). The logic that concerns only a part is its own (`Update()` of the converter, of the compressor, of
  the air of the pantographs), and the vehicle hands it what it needs as plain values (`ConverterSupply`, `CompressorInputs`) rather
  than a `physics::Vehicle &`. The vehicle decides when a part acts and follows up what a step of it reports. A test that sets a
  state directly uses the `...ForTest()` operation of the part, never a back door in the game's code. A new part follows the same
  pattern, and a part being worked on moves to it.
- Outside `physics/` the state of a `physics::Vehicle` is changed only through its operations (`SetMainCtrlPos()`,
  `SetLitLights()`, `UnloadStep()`, `ShakeVertically()`, ...), never by writing its fields; the only exception is its definition,
  which the scenery and the `.mmd` adjust as the vehicle loads. A field the rest of the simulator only reads is private with a
  query named as the field was (`Vmax()`, `Ft()`), a field nothing outside uses is private outright, and a new field starts
  private. The same holds for `TController`: the cab and the events read it through its queries; only the debug and timetable
  panels are its friends.
- What concerns a consist rather than a vehicle works on the vehicles of the consist given to it in their order
  (`physics::ConsistBrakeBlending`), not on `TDynamicObject`, so that it can be tested without the scenery.
- The renderer and the rest of the simulator outside `physics/` and `vehicle/` read a vehicle through `TDynamicObject` (its
  dimensions, speed, active cab, lights), not through `physics/vehicle.h`.

## Renderers: OpenGL 4.6 and Vulkan

On `staging` the game draws with an OpenGL 4.6 core renderer (`rendering/opengl46/`, the default) or a Vulkan 1.4 one
(`rendering/vulkan14/`). The code they share is in `rendering/common/`, and `rendering/nullrenderer.*` draws nothing
(`gfxrenderer null`, used by test runs). Both came with `feat/gl46-migration` (#468 and #525, 2026-11-27). The legacy OpenGL 2.1,
OpenGL 3.3, OpenGL ES / ANGLE and NVRHI (`betterRenderer/`) paths are gone. `docs/opengl46-renderer.md` describes the OpenGL 4.6
renderer.

- Of the `rendering/opengl*` files only `openglcamera.*` and `openglmatrixstack.*` are left beside the new renderers. The shared
  `rendering/renderer.*`, `geometrybank.*`, `particles.*` and the like are used by both.
- The shaders both renderers compile are in `shaders/common/`, those of one of them in `shaders/ogl46/` and `shaders/vk14/`. A file
  is looked for in `common/` first, so a name is never in `common/` and in the directory of a renderer, and a file never moves back
  from `common/`. `shaders/README.md` says how a common shader declares its bindings and how the SPIR-V is built.
- Both renderers offer the same features, as far as their APIs and the hardware allow. A feature the player sees (an effect, a new
  kind of thing drawn, an `eu07.ini` setting of the picture) goes into both, with its shaders in `shaders/common/` (the parts
  which differ in both directories), in the same PR. What doesn't depend on the API goes into `rendering/common/`, so that both
  use one copy of it. Where one renderer can't have it (DLSS frame generation, MetalFX, ray queries), or its part is left for a
  later PR, the comment of the setting in `utilities/Globals.h` and the PR say which renderer has it and why, and the gap goes on
  the list of #1005. An optimisation of one API that doesn't change the picture (`gfx.vulkan.*`, persistently mapped buffers)
  needn't be mirrored.
- `master` keeps the old renderers until `staging` goes into it. A renderer change goes to `staging`, like any other change.

## Building, testing and running

`tools/agent/` holds scripts that do the usual steps and print only what matters, so their output stays short. Use
them rather than the bare commands; Claude Code has a skill for each in `.claude/skills/`. Run them with Python 3.9 or
later (`python3` on Linux, `py -3` on Windows where `python` isn't found):

- `build.py`: the build and the unit tests; prints the errors, the warnings (each once) and the `Unit tests:` line, the
  whole output in `<build dir>/agent-build.log`.
- `gamelog.py <log or game folder>`: the errors and warnings of a game log grouped and counted, the last lines; `--grep`
  for the matching lines only.
- `selftest.py --script <file> --scenery <file>`: an editor self-test run by the rules below, its outcome only.
- `gpuperf.py <log> [<log> ...]`: the gpu time of the passes of a frame from the `perf` lines of self-test logs, one column
  per log; the views are run with `selftest.py --script tools/agent/gpuviews.txt`, in a visible window.
- `setup_worktree.py --target <worktree>`: the submodules and DLLs a new worktree needs before it builds.

The paths of each machine are not written in them: they come from options, or from the variables `EU07_BUILD_DIR`,
`EU07_BUILD_CONFIG`, `EU07_BUILD_JOBS`, `EU07_CMAKE`, `EU07_GAME_DIR`, `EU07_EXE` and `EU07_SELFTEST_EXE`. For Claude Code,
put them in the `env` of your own `.claude/settings.local.json`, which isn't committed. `EU07_BUILD_DIR` is relative to
the checkout (such as `build`), so each worktree builds its own sources.

- The unit tests (`tests/unit`) run at the end of the build, which prints `Unit tests: N/N passed` and fails on any failed case.
  `-DWITH_TESTS=OFF` builds the game without them. With `-DEU07_TESTS_IN_BUILD=OFF` only the target `eu07_check` builds and runs
  them; run it before a push.
- A new feature or fix goes on its own branch from `staging`, not on whatever branch is checked out, and its pull request targets
  `staging`. `staging` goes into `master` through one pull request before a release. When something is merged into `master`
  directly, it is merged back into `staging` too, so that a branch from `staging` has it. Say which branch the work lands on
  before the first edit. A fresh worktree has empty submodules, so it doesn't build until they are filled.
- The editor runs a script when `EU07_EDITOR_SELFTEST=<file>` is set: one command per line, `#` for comments. The commands are in
  `application/editormodeselftest*.cpp` (`camera`, `wait`, `select`, `lay`, `screenshot`, `save`, `quit` and many more).
  - Run it on a copy of the scenery, never on the original, and delete the copy afterwards.
  - Give every run a timeout and keep an eye on its memory. A loop gone wrong can fill the RAM of the whole machine.
  - `screenshot` only queues the grab and waits 3 frames; the image is written later on another thread. A click right after it
    has been seen to lose the selection, so leave a `wait` of about 15 frames after a `screenshot` before clicking.
- At run time the editor's texts load from `lang/editor_<language>.po` in the game folder (`utilities/translation.cpp`), not from
  the build. New strings of a branch show in English until that file has them. Without the `fonts` folder Polish letters show as `?`.
- When a build runs on a copy of the game data made of links to the real folders, turn off whatever writes into the data
  (`convertmodels 0` in `eu07.ini`), or the run changes the real game folder through the links.
- A test of code that moves, migrates or deletes files in the user's profile (`%APPDATA%`, `%LOCALAPPDATA%`, caches) gets its own
  test folder. Never point it at the real profile.
- A GPU hang (Windows TDR) can freeze the whole machine, not just the game. Don't test a hang hypothesis by running it. Guard the
  code against what causes it (degenerate geometry, NaN in the camera or in transforms) and read the `LiveKernelEvent` / watchdog
  dumps instead.
- PowerShell variable names are case-insensitive: `$Track` and `$track` are the same variable.

## Game data and backward compatibility

The code and the game data live apart. The assets (sceneries, vehicles with their `.fiz` and `.mmd`, models, textures, sounds,
timetables, most of `lang` and the shipped `eu07.ini`) are in a separate SVN repository, `https://svn.eu07.pl/pctga`. It needs an
account; there is no anonymous checkout. Of `lang/`, only `editor_pl.po` and `phone_pl.po` are in this repository. Players install and
launch the game through Steam, GOG and the like, and run new builds on the data they already have.

The official starter is StarterNG (`https://github.com/MaSzyna-EU07/StarterNG`), a separate repository; the older
`MaSzyna-EU07/Starter` is not the one in use. `launcher/` in this repository is the simulator's built-in scenario and vehicle
picker (`launcher_mode`), not StarterNG.

- Every existing file must still be read the way it was. Don't rename or drop a keyword, change the meaning or the unit of a value,
  or make an optional entry required. This holds for every format the game reads: for example `.scn` and its includes, `.fiz`,
  `.mmd`, `.e3d` / `.t3d`, `.mat`, the `.txt` timetables and track profiles, `eu07.ini` and the Python screens.
- A bug fix may change what an existing file leads to, such as how a vehicle from its `.fiz` behaves, as long as the PR says so.
- Something new in a format is optional, and without it the code does exactly what it did before. A file that loaded correctly
  before doesn't get new warnings or errors in the log. A real fault that is newly detected may be logged.
- A code change must not need a change in the SVN to work. Where it uses new or changed assets, it falls back to the old behaviour
  without them, and the PR says what is to be added to the SVN and in what order the two go in.
- A change that uses new or changed assets (and falls back without them, see above) says so plainly in its commit message: which
  files, and what is to change in them. It is never left implied. Before such a commit, either make the asset change right away in
  the user's SVN working copy, or get the user's agreement to leave it for later. Ask the user where their SVN working copy is; the
  installed game folder is not one. Pushing to git and committing to the SVN both need the user's consent.
- A scenery saved by the editor without using a new feature holds nothing the current release can't read. The entries of a new
  feature (such as a new kind of node) appear only where that feature was used, and the PR says that the release doesn't read
  them.
- Saving patches the scenery files by byte spans: unchanged definitions stay byte for byte, and an edited node is written anew by
  its `export_as_text`. A change to saving must not widen what gets rewritten, nor make `export_as_text` drop more of an edited
  node (comments, unknown tokens) than it did before.
- A new feature that changes what the simulator does or shows with existing sceneries and vehicles can be turned off in
  `eu07.ini`, and turned off, the simulator behaves as it did before the feature. Editor tools and new optional entries of a
  format are covered by the points above. The settings come in layers (`utilities/globalsession.h` says how): a new one goes to the
  highest layer it can, and a file includes the lowest one which has what it reads. The key is parsed in `utilities/Globals.cpp` (`global_settings::ConfigParse*`;
  a key of one value is a row of a table there: `graphicsSettings`, `gfxSettings`, `limitedNumbers`...) and
  written by `global_settings::export_as_text`, which puts the settings in the log at start. `eu07.ini` is read from the user's
  profile (`user_config_path`), and from the game folder only when the profile has none; test the switch in the file that is
  actually read.
- A feature doesn't make existing sceneries and vehicles look suddenly different after an update. A change to how things look is
  something the player turns on, or comes in gradually.
- When a format really has to change, read both the old and the new form, and say in the PR what changes for the data and for
  the people who make it.
