# Why a rebuild takes so long, and the plan to shorten it

The state of `staging` at `b6bdb95ee`, 2026-12-24. The question was how to avoid rebuilding the whole game after a change, and
whether splitting it into DLLs would do that.

**In short:**

- The link is not the problem: it takes 10 to 12 seconds. DLLs would shorten only that, so they are not in the plan.
- The time goes into files recompiled after a change of a widely included header, and into the tests. The tests are about a third
  of a full build and well over half of a rebuild after a change of one `.cpp`.
- With the Visual Studio generator the two largest targets, `eu07` and `eu07_core`, are built without `/MP`. Unless `CL` sets it,
  their 763 files are compiled one at a time.

The figures marked *measured* come from the timestamps in build folders that were already there and from the CI. No build was made
for this document. *Estimate* marks what still has to be measured.

## What is built

| Target | Files compiled |
|---|---|
| `eu07`, the game | 546 |
| `eu07_core`, a static library | 217 |
| `eu07_unit_tests` | 519 |
| `eu07_engine_tests` | 27 |
| `eu07_world_tests` | 22 |
| `eu07_package_tool`, `eu07-package` | 22 |

- 124 of the files of the tests are sources of the game compiled once more (105 of them in the unit tests).
- Each of the five large targets has its own precompiled header of about 667 MB. A build folder takes 9.1 GB.
- Local builds and the CI use `RelWithDebInfo`. Link-time optimization is set for `Release` only, so nobody pays for it in daily
  work.

## Where the time goes

Measured on Windows with 16 threads, the Visual Studio generator and `-m:1`. The number of compilers running at once wasn't
recorded, so compare the rows with each other rather than with another machine.

| Phase | Full build | Merge which changes `Globals.h` | Change of one `.cpp` |
|---|---|---|---|
| Whole build | 21.5 min | 16 min | 77 s, without compiling `eu07_core` |
| Compiling the game | 10 min | 9.7 min, 370 files | 10 s |
| Linking the game | 10 s | 11 s | 12 s |
| Compiling and linking the tests | 6 min 51 s | about 3 min 10 s | 15 s, the link only |
| Running the tests | 60 s | 46 s | 34 s |

In the CI, the build step of Windows took between 18 and 52 minutes in six recent runs of `staging`, depending on how much its
compiler cache held.

### What a change sets off

| Change | What is built again |
|---|---|
| One `.cpp` of the game | That file, the link of the game, then every test is run |
| One `.cpp` of `eu07_core` | The same, and all the test programs are linked again |
| `utilities/Globals.h` | 501 of the 1353 compilations |
| `utilities/parser.h`, `utilities/utilities.h` | 639 and 584 |
| `scene/scene.h`, `simulation/simulationstateserializer.h` | 284 and 246 |
| `stdafx.h` | Nearly everything |
| A fresh worktree | Everything; worktrees share nothing |

What matters is the reach of a header times how often it changes. `Globals.h` changed in 58 of the 380 changes that went into
`staging` since 10 December, `scene.h` in 22, `simulationstateserializer.h` in 19, `parser.h` in 18, `utilities.h` in 8 and
`stdafx.h` in 4. `Globals.h` is the worst by far.

### The tests

- They are run after every link of the game, also when only the renderer changed.
- `--target eu07` doesn't avoid them: the test programs are dependencies of the game, and they are run by its `POST_BUILD` steps.
  `-DWITH_TESTS=OFF` does, and since step 2 `-DEU07_TESTS_IN_BUILD=OFF`.
- They already run in parallel, in 48 ranges. One range (`range_29`, the tests 2159 to 2233) takes 49 to 75 seconds, the next one
  about half of that on an idle machine. The whole run waits for that one range.

## The plan

### Today, without any change

For everyday work, in a build folder of its own or in the usual one:

```powershell
cmake -S . -B build -DEU07_TESTS_IN_BUILD=OFF -DEU07_BUILD_PACKAGE_TOOL=OFF
$env:CL = '-MP4'
cmake --build build --config RelWithDebInfo --target eu07 -- -m:1
```

By the table above that leaves out nearly 9 of the 21.5 minutes of a full build, and about 50 of the 77 seconds of a small one. The
number after `-MP` is how many compilers run at once.

Before a push, build the target `eu07_check`, so the tests are run (step 2). The CI runs them in any case.

### Step 1: `/MP` for the game (a small PR)

`add_compile_options(/MP)` stands in `CMakeLists.txt` at line 1749, after `eu07_core` (1286) and `eu07` (1302) are made. The option
reaches only the targets made after it. The generated projects show it: `MultiProcessorCompilation` is in those of the tests and of
the package tool, and missing in `eu07.vcxproj` and `eu07_core.vcxproj`. `tools/agent/build.py` counts on it being there, so its
`CL_MPCount` has no effect on these two.

- **Change:** the two targets get the option where the block stands, for C and C++ only, as `rc.exe` refuses `/MP`.
- **Mind the load:** `/MP` without a number takes all the cores. `CL=-MP4` and `-p:CL_MPCount=4` both keep it at four compilers,
  either one alone (measured on a small project).
- **Check:** both projects have `MultiProcessorCompilation`, and with `CL_MPCount=4` no more than four compilers run.

### Step 2: the tests on demand (a small PR)

An option `EU07_TESTS_IN_BUILD`, on by default, so the CI and everybody who changes nothing get what they had. Turned off:

- the test programs are left out of the default build (`EXCLUDE_FROM_ALL`) and the game doesn't depend on them;
- a target `eu07_check` builds and runs all three of them, in the same build folder.

`tests/unit/run_tests.cmake` removes the game when a test fails, so that the next build runs them again. `eu07_check` leaves the
game where it is.

- **Checked:** with the option off, a full build makes no test program, and after a touch of one `.cpp` the build took 22 s and ran
  no test. `eu07_check` ran all the tests, and with a test made to fail it failed and left the game in place. With the option on,
  the Visual Studio projects of the game and the tests are the same as before.

### Step 3: shorter tests (small PRs)

- **The slow range:** find the slow tests among 2159 to 2233 and split that range, or make them faster. Estimate: 15 to 25 seconds
  less in each run.
- **The sources compiled twice:** an object library for the 105 game sources in the unit tests, or moving them into `eu07_core`.
  It works only where the flags are the same. Estimate: about a minute of a full build.
- **Check:** the same number of tests, all of them passing.

### Step 4: a compiler cache for local builds (a trial first)

The CI has it: Ninja, ccache and the debug information in the object files (`MSVC_EMBEDDED_DEBUG_INFO=ON`). The Visual Studio
generator ignores the setting for a cache. It would help with a switch of the branch, a change taken back and a repeated build. It
doesn't help with the first build after a header has changed.

Whether worktrees can share the cache isn't known: the precompiled header and the debug information can hold absolute paths. So the
trial comes first: the same commit in two worktrees, and the hit rate in the second one. If it works, the settings go into a
`CMakePresets.json`.

### Step 5: the wide headers (gradually)

- **`simulation.h` without the serializer (done):** it included `simulationstateserializer.h`, as it held `m_serializer` by value.
  The member is behind a pointer now. A change of the serializer's header reaches 8 files of the game rather than 243, and one of
  `world/worldsource.h`, which came along with it, 22 rather than 255.
- **`editormode.h` (begun):** the class of the editor has over 5000 lines in one header, and each new function of it compiles all of
  its files again. Its tools become classes of their own, which reach the editor through the services in `application/editortool.h`,
  not through `editormode.h`. So far a change of the header reaches 50 files rather than 71, and it has 4600 lines rather
  than 5400; among the ones left out are the catenary, SRK, the roads, the tools of the terrain, the terrain model and the railway map. The header changed in 45 of the 626
  merges since 10 December, mostly along with several tools at once, so this is for the order of the code more than for the time.
- **`simulation.h` and `scene.h` with names alone (done):** they took the headers of the tracks, the traction, the events, the sounds and
  the particles for pointers and `extern` declarations. The files which use those classes include their headers themselves. A change of
  `Track.h` reaches 184 files rather than 296, `Traction.h` 60 rather than 273, `Event.h` 91 rather than 246, `scene.h` 172 rather
  than 271. The order mattered: cutting `scene.h` alone would have saved next to nothing, as `simulation.h` brought the same headers.
- **`Globals.h` in layers (done):** the settings are four structures, each derived from the one below: `GlobalSession`,
  `GlobalSimulation`, `GlobalGraphics` and `global_settings`, a header for each. `Global.x` reads as before; a file includes the lowest
  layer which has what it uses. 205 of the 296 files which took `Globals.h` take a lower one now. The state of the session, read by
  most files, hardly ever changes, while the settings that keep coming are read by a few: of the files compiled again for `Globals.h`
  since 10 December, more than half wouldn't have been.
- **`utilities.h` and `scene.h` without `parser.h` (done):** `utilities.h` took it for one template, `deserialize_map()`, which is in
  `parser.h` now. A change of the parser reaches about half of the files it did, 517 before.
- **What it comes to:** of the files the 626 merges into `staging` since 10 December compiled again, 23 % wouldn't have been; the
  merge in the middle compiles 90 files of the game rather than 151. Worked out from the includes and the history, not from builds.
- **Check:** the number of files rebuilt after touching the header, before and after.

## What is not in the plan

**DLLs:**

- They don't lower the number of files which a header has recompiled. What they could save is a part of the 10 to 12 seconds of the
  link.
- There are no parts to cut along: the source folders include each other in circles (`physics` includes `vehicle`, and `vehicle`
  includes `physics`).
- The game's state is in global variables, such as `Global` and `simulation::State`. Each would have to be declared
  `dllimport` by hand where it is used; `WINDOWS_EXPORT_ALL_SYMBOLS` spares that only for functions.
- `eu07_core` alone has about 61,000 public symbols, close to the limit of 65,535 exports of one DLL.
- The renderers look like the best candidate, as hardly anything includes them. But they use most of the game, so they would need
  exports back from the exe.
- A build with DLLs only for developers would be a second configuration to keep working with MSVC and GCC.

**Others:**

- **Incremental link:** it could save less than 10 seconds.
- **Unity build:** a full build gets faster, but a change of one file recompiles a whole group.

## Order

| Step | Size | What it shortens |
|---|---|---|
| Today: tests and package tool off, `CL=-MP4` | None | Every local build |
| 1. `/MP` for the game | A few lines | Builds without `CL` set |
| 2. Tests on demand | Small | Every local build, with the tests still at hand |
| 3. Shorter tests | Small | Every build with tests, the CI too |
| 4. Compiler cache | A trial, then small | Switching branches, fresh worktrees if they can share it |
| 5. Wide headers | Large, in parts | Rebuilds after merges |
