# Coverage of the simulation core by the unit tests

These tests characterise the physics of the vehicles (`physics/components/*.cpp`, once `Mover.cpp`; `physics/brakes.cpp`, `oerlikonest.cpp`, `friction.cpp`). They exist to show that refactors of those files, such as splitting `TractionForce` or `RunCommand`, leave the behaviour as it was. This page lists:

- what the tests reach;
- what nothing in the game ever runs;
- what only data no game vehicle has would run;
- what is left to test;
- the behaviour the tests found that may deserve a look.

## How it was measured

Coverage was measured on Windows with MSVC's SanitizerCoverage (`/fsanitize-coverage=trace-pc-guard`) on the unit test binary. The counts are basic blocks, which comes close to branch coverage: both sides of a condition are blocks of their own. The tool is local and not part of the build, by decision (2026-10). Any block-coverage tool run over `eu07_unit_tests` gives comparable numbers.

| File | Blocks run, at the start | Now |
|---|---|---|
| `Mover.cpp` (now `physics/components/*.cpp`) | 8.9% | 80.7% (3323 of 4118) |
| `brakes.cpp` | 30% | 76.3% (649 of 851) |
| `oerlikonest.cpp` | 58% | 87.4% (118 of 135) |
| `friction.cpp` | 9% | 90.9% (10 of 11) |

The aim is branch coverage with the rest explained below, not 100%.

The numbers above are from 2026-11-01. Since then the **Coverage** workflow (`.github/workflows/coverage.yml`) measures every pull request and every push to master: a GCC build of the unit tests with gcov, lines, functions and branches per source file of the core library. The totals and the per-file table are in the summary of the workflow run, and the HTML report with the lines marked is in its `unit-test-coverage` artifact. Its counts are source lines and gcov's branches, so they differ somewhat from the blocks in the table. The report isn't sent to SonarQube Cloud: the project's quality gate would then require 80% coverage of the new code of every pull request.

## Code nothing in the game runs

Nothing creates these objects or calls these functions anywhere in the game, which was checked against the whole source tree. A refactor can delete them, or leave them untested.

- **Brake valves that never get created:**
  - `TESt`, `TESt3` and `TESt3AL2`, including `Init`, `PLC` and `SetLP`. The valve names ESt3, ESt3AL2 and ESt4 all create `TNESt3`.
  - `TESt4R::GetPF`, overridden by `TLSt` and never called by it.
  - `TESt::CheckState`, `CVs`, `BVs`, `GetPF` and `EStParams`, and `TNESt3::EStParams`.
- **`TFV4a`** (`GetPF`, `Init`): the FV4a handle of the vehicle definitions creates `TFV4aM`.
- **Base implementations always overridden:** `TFricMat::GetFC` (every material, the default P10 too, has its own) and `TPrzekladnik::Update` (every relay has its own).
- **Functions without callers:**
  - In `brakes.cpp`: `PF_old`, `TBrake::GetBCF`, `TDriverHandle::OvrldButton`, `TReservoir::pa` and `TBrakeCyl::pa`.
  - In `physics/components/pneumatics.cpp`: `IncBrakeLevel`. (`GetExternalCommand`, `BrakeVP`, `PipeRatio`, `RealPipeRatio`, `DecBrakeLevel`, `IncBrakePress`, `DecBrakePress` and `MainCtrlActualPowerPos` were removed.)
- **Inverter failures** of the induction motor drives (`inverter::Failure_Drive`, `Failure_Const`, `Activate`): nothing ever sets them. The cab only shows them. The branches reading them in `TractionForce` can't be reached.

## Code only data no game vehicle has would run

Where it was worth it, a test fits the missing parameter to a real vehicle or builds a definition with it (`definition::set()`). Those cases are marked "tested" below. The rest is reachable only by a vehicle definition the game data doesn't have:

- **Tested, fitted or handmade:**
  - The valves CV1, CV1_R, CV1_L_TR, the W, K and Hik variants, SW, NESt3 and M483 (`brake cycle: the valves the game knows…`).
  - An Oerlikon valve named with -ED or AL2 without ESt3 (its relays `TPrzekED` and `TPrzekCiagly`).
  - The brake materials FR513, FR510, P10yBg and P10yBgu (`brake cycle: every material…`).
  - The handles test, D2, Westinghouse, MHZ_EN57 and St113 fitted to an EU07; the positions of the D2 (`brake handles: the positions of the Knorr D2`).
  - A `CompressorList`, a `PmaxList` and a `Headlights` section.
  - The rear cab's compressor limits (`MinCP_B`, `MaxCP_B`).
  - The controller of the electrodynamic brake apart from the local brake (`SplitEDPneumaticBrake`).
- **Not tested:**
  - The retarder's clutch (`R_IsClutch`, `R_ClutchSpeed`) and the retarder worked by the local brake (`R_WithIndividual`).
  - The automatic relays of type 2 (`RelayType=2`).
  - The variant of `CheckLocomotiveParameters` for a definition whose `RList` doesn't match its powered axles.

## Reachable, not tested yet

These are run by the game, by vehicles it has or by the cab, the AI or the scenery, but no test reaches them yet. Most of them are the far sides of conditions inside functions the tests do run.

- **Entry points from outside the core:**
  - `TBrake::ForceEmptiness` and its overrides: a scenario's vehicle set up with empty brakes (`vehicle/dynamic/lifecycle.cpp`).
  - `TBrake::GetSoundFlag`: the sounds of the brakes.
  - `LoadFIZ` and `reload_FIZ`: the file loading around `LoadFIZ_Text`, which the tests call directly.
  - `TSecuritySystem::set_cabsignal_lock`.
  - `TMHZ_EN57::GetEP`: an MHZ_EN57 handle in the EP mode of the brake.
- **Inside the functions the tests run** (blocks run of the function's total):
  - `TractionForce` (305 of 373): the inverter failures above. The rest are mostly halves of conditions:
    - the `SST` table of the series-excited diesel-electrics;
    - the speed control's brake intervention with the air under `BrakeInterventionVel`;
    - a diesel-electric's generator tripping on overcurrent;
    - the `ffBrakeList` of the 22WEc, whose electrodynamic brake no test applies.
  - `AutoRelayCheck` (87 of 119): the ET22's group switch under some sequences, the relays at reverse with `BackwardsBranchesAllowed`, and the shunting of the EZTs.
  - `update_doors` (134 of 160), `PantographsCheck` (44 of 64) and `PowerCouplersCheck` (70 of 88): door modes and pantograph valve kinds only some game vehicles have, and the 24 V circuit across couplers.
  - `RelayReset` (29 of 43) and `MainSwitchCheck` (16 of 27): relays tripping in states the drive cycles don't reach.
  - `UpdatePipePressure` (108 of 130): the pressure switch lock of an electric unit's pantographs, which the EW58's automatic valve keeps away. Also the EP mode of the EN57's handle and the `LockPipe` thresholds (`LPOn`, `LPOff`), which no vehicle sets.
  - `TCV1L_TR::GetPF` (9 of 20), `TKE::GetPF` (28 of 37) and the MHZ handles: settings (G with the CV1L_TR, the KE's anti-slip pressure `ASBP`) that no real vehicle has together.

## The rest of the core library

The core library (`eu07_core`) and the test binary hold more than the physics: the parser of the game's text files, the helpers of `utilities.cpp`, the PLC of a vehicle, the parts of the vehicles and of the simulation moved out of the big classes to be tested, and the hosts of the script screens. The sections above don't cover them. Their numbers are lines run, from the report of the Coverage workflow.

The per-file table further down is from the run before the tests of the parser, the helpers and the PLC (`test_parser.cpp`, `test_utilities.cpp`, `test_ladder_logic.cpp`) were written. With them, in the Coverage run of master `bac9954a` (2026-11-11, after #333; GCC 13.3, unoptimised, gcov):

| File | Lines run, before | Lines run, with the tests | Functions run, with the tests |
|---|---|---|---|
| `scripting/ladderlogic.cpp` | 4.1% (9 of 217) | 98.2% (213 of 217) | 11 of 11 |
| `utilities/parser.cpp` | 40.0% (170 of 425) | 97.6% (415 of 425) | 41 of 41 |
| `utilities/utilities.cpp` | 28.2% (82 of 291) | 95.5% (299 of 313) | 51 of 51 |

`utilities.cpp` grew by 22 lines on master between the two runs (`user_cache_path`, `utf8_to_win1250`). All 62 files of the game in that report together: lines 83.5% (15411 of 18464), functions 85.5% (1378 of 1612), branches 59.5% (15503 of 26046). The totals aren't comparable with the run below: the report holds 13 more files, from the merges in between.

**The run measured:** pull request #325 on 2026-11-11 (its commit `33cedc45` merged into master `10c7527a`), GCC 13.3, unoptimised, gcov lines. All 49 files of the game in the report together: lines 84.4% (10305 of 12204), functions 85.0% (927 of 1090), branches 62.3% (10325 of 16578).

| File | Lines run | Functions run |
|---|---|---|
| `physics/couplerphysics.cpp` | 93.6% (147 of 157) | 20 of 21 |
| `scripting/ladderlogic.cpp` | 4.1% (9 of 217) | 2 of 11 |
| `scripting/ladderlogic.h` | 0% (0 of 25) | 0 of 4 |
| `scripting/luaprogram.cpp` | 74.7% (334 of 447) | 50 of 66 |
| `scripting/scriptscreendrawing.cpp` | 93.8% (135 of 144) | 19 of 19 |
| `scripting/scriptscreenkernels.cpp` | 97.7% (129 of 132) | 11 of 11 |
| `scripting/scriptscreenrules.cpp` | 100% (50 of 50) | 7 of 7 |
| `scripting/scriptscreens.cpp` | 82.8% (216 of 261) | 28 of 33 |
| `scripting/wasmprogram.cpp` | 54.0% (157 of 291) | 35 of 49 |
| `simulation/simulationtestrules.cpp` | 97.4% (75 of 77) | 10 of 10 |
| `utilities/parser.cpp` | 40.0% (170 of 425) | 18 of 41 |
| `utilities/parser.h` | 97.8% (44 of 45) | 11 of 15 |
| `utilities/utilities.cpp` | 28.2% (82 of 291) | 15 of 49 |
| `utilities/utilities.h` | 100% (41 of 41) | 12 of 12 |
| `utilities/framepacer.h` | 100% (17 of 17) | 2 of 2 |
| `vehicle/blackbox.cpp` | 100% (331 of 331) | 41 of 41 |
| `vehicle/enginestart.cpp` | 96.2% (50 of 52) | 6 of 6 |
| `vehicle/handover.cpp` | 89.2% (33 of 37) | 5 of 5 |
| `vehicle/horn.cpp` | 100% (5 of 5) | 2 of 2 |
| `vehicle/linebreaker.cpp` | 100% (6 of 6) | 1 of 1 |
| `vehicle/smoke.cpp` | 100% (12 of 12) | 2 of 2 |
| `vehicle/gaugescale.h` | 97.9% (47 of 48) | 5 of 5 |
| `world/TrackUneven.h` | 100% (111 of 111) | 23 of 25 |

Notes to the table:

- The small headers with the logic of a single part are all run in full: `vehicle/doorwings.h`, `gaugeduplicates.h`, `gaugepositions.h`, `holdcoillever.h`, `lightsprogrammer.h`, `mainctrlact.h`, `mirrors.h`, `scripting/scriptscreendrawing.h`, `scriptscreenkernels.h`, `scriptscreenprogram.h`, `scriptscreens.h`, `utilities/dictionary.h` and `vehicle/blackbox.h`.
- `vehicle/brakesetting.cpp` and `vehicle/odometer.cpp` (the brake setting of the wagons, the odometer store) joined the library on master after that run. In the run of `bac9954a` their tests (`test_brake_setting.cpp`, `test_odometer.cpp`) run 94.1% (144 of 153) and 87.9% (189 of 215) of their lines, and all 14 and 26 of 28 of their functions.
- The script hosts (`scriptscreens.cpp`, `luaprogram.cpp`, `wasmprogram.cpp`) aren't in the library. The test binary compiles them itself, with the real runtimes.
- `vehicle/Camera.cpp` isn't in the library either. The test binary compiles it for the order of the camera's rotations (`test_camera.cpp`, #414), with stubs for the command queue and the clock that `TCamera::Update()` reaches for.
- The colour of the smoke of a cold diesel (#413) isn't tested: the fix is in `smoke_source::update()` (`rendering/particles.cpp`), which needs the world environment (sky, sun, precipitation, sounds) and a whole `TDynamicObject` to link.
- `scene/scenelayers.h`, `scene/scenenode.h` and `scene/scenenodegroups.h` are in the report with a few lines each: the parser reports the files it includes to the scenery, which the tests replace with stubs (`engine_stubs.cpp`).

### The parser, the helpers and the PLC

`test_parser.cpp`, `test_utilities.cpp` and `test_ladder_logic.cpp` record how `utilities/parser.cpp`, `utilities/utilities.cpp` and `scripting/ladderlogic.cpp` behave now, oddities included, so that a later change of them can be checked. The lines the measured run left out, by what it takes to run them:

| File | Not run | Through the public interface | With files of the test | Left: the system or the game state | Nothing in the game calls it |
|---|---|---|---|---|---|
| `utilities/parser.cpp` | 255 lines | 131 | 105 | 2 | 17 |
| `utilities/utilities.cpp` | 209 lines | 154 | 19 | 19 | 17 |
| `scripting/ladderlogic.cpp` | 208 lines | 169 | 37 | 0 | 2 |

The tests are written for the first two columns, and for what the game doesn't call as far as it can be called from outside. The files of a test are made in the build folder of the tests (`scratch.h`) and removed with it.

**What stays untested, and why:**

- **`parser.cpp`:**
  - The scenery layers of a scenery opened for editing are stubs in the tests. The parser's calls of them are run (`sceneryLayers`), but only the templates used can be checked. The include of a terrain file left out for the binary terrain marks its layer as binary (2 lines): the stub has no layer to mark, so that isn't run.
  - The messages of the log (`Failed to open file`, `Bad include`) are run, and not checked: the log of the tests is a stub.
  - A buffer type which is neither a file nor a text (the `default:` of the constructor) can't be given without an invalid value of the type.
- **`utilities.cpp`:**
  - `Now()`, `user_config_path()`, `user_cache_path()` and `true_random_seed()` depend on the clock, the environment and the entropy source of the system. The tests call them and check the shape of the result. The branches for a system without the variables or without an entropy source aren't run, and those of the other systems aren't compiled. The choice among the XDG variables and the home folder which Linux makes is apart from the environment (`xdg_base_directory()`) and tested on every system.
  - `FileCased()` looks through the working folder for a name given without a folder, and through the folder of the file elsewhere; on Windows it only asks whether the file is there. The search is run on Linux only.
- **`ladderlogic.cpp`:** the two `return`s marked "not reachable" after the switches over the kind of an element.

**Code nothing in the game runs** (checked against the whole source tree):

- **The PLC as a whole.** A vehicle has one (`physics::Vehicle::m_plc`) and runs it in every step (`m_plc.update()`), but nothing calls `load()`, so its program is always empty; nothing calls `find_or_insert()`, `input()` or `output()` either, so no file of the game data can be a program for it. Of `ladderlogic.cpp` the game runs the 9 lines of an update without timers and without operations. The tests run the rest with programs made up for them.
- **In `parser.cpp`:** `countTokens()` with its `count()`, and `addCommentStyle()`. No caller gives the separators as a null pointer either, which `updateCharClasses()` allows for.
- **In `utilities.cpp`:** `generate_uuid_v4()`, `FuzzyLogicAI()` and `last_modified()`. In `utilities.h`: `BorlandTime()`.

**Cheap to add next:** the Lua host (`luaprogram.cpp`, 113 lines not run) is mostly functions of the scripts' API no test script calls yet: `fill`, `fill_rect`, the aligned texts, `draw_image`, `copy`, sprites, `time`, `log`, a command from a screen outside of the cab. A script of a few lines each runs them, with the folders `test_script_screen_host.cpp` already makes. The WebAssembly host (`wasmprogram.cpp`, 134 lines) has the same functions behind imports, and needs a module encoded by hand for each group of them.

## What the tests found

The tests record the behaviour as it is. The following points may deserve a look by someone who knows how the real vehicles behave.

- **`Random(10) - Random(10)` (`physics/components/fizsections.cpp`, the noise of the control pipe pressure `brakes.controlReservoirPressure`, `CntrlPipePress` before):** the order the two calls were evaluated in isn't specified. MSVC Release, MSVC Debug and GCC gave different traces, a control pipe pressure mirrored around 5 bar, which failed 32 tests on the Linux CI. Fixed: the draws are sequenced in the order of MSVC Release, which the golden traces were recorded with.
- **`TCommand::Location` isn't initialised** in a new vehicle. The game always sets it through `PutCommand()`, but a test calling `RunCommand()` directly got different results run to run.
- **The `CompressorList` table (`air.compressor.list`) held `int`s** (`physics/components/airsupply.h`), though its factors are fractions: 0.9 was read as 0. No game vehicle has the list yet. Fixed: the table holds `double`s.
- **The tests' own driver can't charge a pipe that fell under 2.75 bar:**
  - Where this happens: an FV4a handle and an LSt valve, for example 4 minutes standing with wagons, waiting for a hot engine, and after every emergency stop by the alarm chain or the radio-stop.
  - The cause: the handle gets cut off the main reservoir (`lock_old` in `MainValveSupply`, `physics/components/pneumatics.cpp`) until the releaser is held (`b_rls`) or the unlock button pressed (`ub_UnlockPipe`). The driver of the tests (`tests/unit/drive.cpp`) only moves the handle, so the test of the emergency stops holds the releaser itself.
  - The game's AI isn't stuck there: it works the releaser while the pipe is under 3 bar, as it wants to start or charges standing (`brake_releaser::decide`, `vehicle/brakereleaser.cpp`). The scenario cases `eu07_td_leaked_pipe_start` and `sm42_td_leaked_pipe_start` have such a train charge its pipe and leave on time.
- **EW58:**
  - Its electrodynamic brake comes in only by the stages of the ep brake (TUHEX), never by the brake pipe alone.
  - It needs 110 V, from the converter of the middle car only.
- **ET42:**
  - At the high current setting the controller stops at the last series position, and the train crawls.
  - From the low setting's top speed (over 100 km/h) the dynamic brake's current trips the overload relay at once.
- **EU47:** its local brake sets the flag of the electrodynamic brake, which keeps the train brake's air out, but the motors don't brake. The local brake's air does it.
- **EP09:** the flag of the automatic electrodynamic brake stays on at a standstill while the cylinders hold less than 2.1 bar, and it flicks on while a high application is released.
- **Diesel engines with a second water circuit (SU45, ST44) started at 88 degrees:** they don't start until that circuit, over its limit (74 or 75 degrees), cools. Off, it cools slowly.
- **Brake cylinders over the vehicle's highest pressure** (found by the invariants, see the README):
  - The K valve of the SM03 and the EU04 fills the cylinders to the pressure of the auxiliary reservoir in a full service or emergency application: 4.27 bar of the SM03's MaxBP 3.5, 3.19 bar of the EU04's 2.8.
  - The ESt3d_PZZ valve of the SN61 does so in an emergency: 4.6 bar of its MaxBP 3.8.
  - The EU07's LSt overshoots a little, to 4.0 bar of its 3.8.
- **Diesel engines driven over their top speed:** a lower gear taken at speed drives the engine through the wheels over its `nmax`, the SM03's by 10%, the WMB10's by 25%. The cutoff (`nmax_cutoff`) only takes the fuel off.
- **The ELF's C car's main reservoir over its governor:** the cars share the supply pipe, the A car's governor stops at 9 bar, the C car's at 8.5, so the C car's reservoir reaches 8.64 bar.
- **Wagons thrown about as a train starts with full physics of the couplers:** the slack taken up throws them at up to 5.7 g, and back within a step.
- **Nothing limits the speed:** a light train at full power runs well past its Vmax (the 754 past 160 km/h, against a Vmax of 100).
- **Vehicles that don't do what they should, as driven by the tests:**
  - An EN57 doesn't get ready (main reservoir).
  - An EN57AKL alone doesn't charge its pipe.
  - The TEM2 barely moves, and the SM31 crawls at 0.3 km/h at full power, its motors taking 444 A.
  - The draisine can't start from rest (the pump's force is under the resistance of a standing draisine).
  - The Elf and the Impuls don't move off while the door permit the test gave stays on. Where doors need a permit, a permit counts as an open door: it keeps the flag of the electrodynamic brake on (`InductionMotorDynamicBrakeFlag`, `physics/components/traction.cpp`) and the holding brake of the consist applied (`UpdateShuntMode` and `ComputeDemand`, `physics/consistbraking.cpp`). The steps aren't what holds them: folded, with the doors closed and the permit kept, the train still stands; with the permit taken back it leaves. Their steps staying out under the permit is meant so (`StepFolding`, `physics/components/doors.cpp`; `test_door_closure.cpp` pins it).
  - The ED72 holds an ep application with its handle at running, and with the ep brake switched off too; only the ep release position lets it off. The EW58 releases at running.
  - The road vehicle (MAN) is only slowed down by a minute of full service.
- **A train run with five physics steps in a frame:** an EU07 with wagons takes no current, its controller at full power, and rolls at a few km/h. The test steps the vehicles the way `TDynamicObject` does (`FastComputeMovement` for the steps before the last one), so the game may do the same.
- **Game data:**
  - The 214M's file has `TurboPos` and `MotorParamTable` twice, and the EN57AL's `Engine` twice. The loader reads each in turn, so the later one overrides what both set.
  - A wagon set up braked keeps its hand brake on until someone releases it. The AI does that for the whole train (`AutoRewident`), so a test has to as well.
- **The parser (`parser.cpp`):**
  - Read line by line (`"\n\r"` as the separators), a traction include left out because the traction isn't loaded takes the following lines with it, up to the next `end`: the directive is cut out of its line, but the skipping reads on in the file.
  - A traction file is told by `tr/` or `tra/` anywhere in its name, so with the traction off an include from any folder ending in "tr" (`centr/…`) is left out too.
  - Read line by line, every line starting with the letters `include` is taken for the directive (`included in price` includes the file `d`), also when the parser is told not to expand includes (`expandIncludes = false`).
  - Empty quotes (`""`) give no token: the next token is read in their place, so everything after a value meant to be empty moves by one.
  - The text in quotes keeps its case when the caller asks for lower case. That may be meant.
  - An include of an empty file is logged as a file which can't be opened (`Bad include: can't open file`, seen in the log of the test, which the test itself doesn't check).
  - A text which ends inside a comment or inside quotes leaves the parser failed (`ok()` false), not just at its end; an empty text fails with its first read, through the check for a byte order mark.
  - `deserialize_map()` (`utilities.h`, the sound overrides) therefore reads an empty key from an empty file, and one from a file ending with a line break; in a file with Windows line ends its values keep the carriage return. The game's `sound_overrides.txt` is a single line without a line break.
  - The separators given as a null pointer are taken as none by the tokenizer, but passed on to `strcmp` for a token of 7 characters or more starting with `i`, which crashes (tried by hand, not kept as a test). No caller gives a null pointer.
- **The helpers (`utilities.cpp`, `utilities.h`):**
  - `Bezogonkow()`, which takes the marks off the letters for the file names, the scripts and the multiplayer texts: its table had a `±` written as the character in the source, a UTF-8 file. MSVC made one byte of it, GCC and Clang two, which moved every entry from 0xB2 on by one: with GCC the 18 polish letters came out as `ALELDNSZZ,le,dnszl`. Fixed with MaSzyna-EU07/maszyna#94: the entry is written as the byte `±`, and the test checks the one table in every build.
  - `to_minutes_str()` read past its table of raised digits for minutes with a fraction of 0.99 or more, and before it for negative minutes, which `CompareTime()` can give it for a timetable whose times go back. Tried by hand, both ended in `std::bad_alloc`. Fixed: the time is counted in whole tenths, so 3.995 is written as 4, and a negative time (or not a number) as 0. A width under 2 throws `std::length_error`.
  - `stol_def()` gives its default only for an empty text. A text which isn't a number gives 0 (the flags of an event, the log setting).
  - `split_string_and_number()` throws for a name with a hyphen which no digit follows (`a-b`), and for a number too big. The gamepad bindings and the PLC use it on names from files.
  - `extract_value()` threw `std::out_of_range` when the key is the last thing in the text with nothing after its `=`, out of every `.fiz` section loader. Fixed: that key has no value, so the default applies as for a key which isn't there. With a space after the `=`, the next `key=value` is taken for the value.
  - `seed_of()` took a word starting with digits for the number in front (`12abc` was 12), so different words could stand for the same seed, and a seed of 0 stood for none. Fixed: the whole text has to be the number, anything else is a word, and whether a seed was given is kept apart (`random_seed_given`).
  - `erase_extension()` cut at the dot of a folder when the file has none (`dir.d/file` became `dir`). Fixed: only the dots of the file name count, and one the name starts with (`dir/.hidden`) isn't an extension either.
  - `Round()` adds a half and cuts the fraction, which rounds the negative numbers up: -1.6 becomes -1. No caller gives it a negative number (the cruise control set point is taken from `Vel`, the modulus of the speed; the releaser gets 0 or 1; the ED blending ratio is clamped to 0..1), so it's kept.
- **The PLC (`ladderlogic.cpp`):**
  - Nothing loads a program into it, see above.
  - `and` and `or` combine the states bit by bit, and `out` passes a number on as it is: two elements which are both on, with the states 2 and 1, give 0.
  - A counter is done until the first cycle of the program gives it its limit.
  - `end` is read as "no operation": the lines after it are loaded and run.
  - A name with a hyphen (`door-open`) throws out of `load()`, through `split_string_and_number()`.
  - The kind of an element is told by its name: `t`, `ton` or `timer.` and `c` or `counter.` before the number, so a variable can't be named `t1` or `c2`, nor `t` or `c` alone: an input named `c` is a counter, on from the start.
  - The line of an operation is split with `getTokens(3, "\t ")`, which gives the separators in the place of the lower case flag. The result is the same, the default separators being those and the semicolon.
  - An update longer than 32.7 s doesn't fit the milliseconds a timer counts in (`short`). Tried by hand: a timer of 1 s wasn't on after an update of 40 s, nor a second later. Not kept as a test, the conversion being undefined.
