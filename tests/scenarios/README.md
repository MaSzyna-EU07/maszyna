# Scenario tests

End-to-end checks that run the real simulator on a scenery and look at how the run ended
and what a vehicle did: did it start, did it keep to the speed limit, did it brake and stop,
did it pass a signal at stop.

Scenery and vehicle data are not in this repo, so these run against a local game install
only, not in CI.

## The simulator's test mode

The runner drives the simulator's test mode (eu07/maszyna#541), which works without the
runner too and is meant for scenery authors as well:

```
eu07 --test -s <scenery.scn> [--test-timeout <seconds>] [--test-wall-timeout <seconds>] [--test-no-assets] [-seed <number|word>] [-ini <settings file>]
```

With `--test` the simulator:

- needs `-s`; `-v` is ignored and every train is driven by AI (ghostview),
- reads the settings of the game folder's `eu07.ini` and of the files given with `-ini` (in that
  order), not the player's own `eu07.ini` in `%APPDATA%\MaSzyna` (`~/.config/MaSzyna` on Linux),
  so a test runs the same for whoever runs it,
- draws nothing: the null renderer loads the 3D models (the physics needs some of their
  data) and reads the materials and what the files of their textures say of them, with no
  texture made, and the window stays hidden; it takes the materials' programs from the
  shaders of the Vulkan renderer, so the game folder needs `shaders/common` and `shaders/vk14` (the build puts it
  there); with `--test-no-assets` it loads even less and needs no shaders, see
  [Without the assets](#without-the-assets),
- has no sound, no network, no python, no pause (not even one set by the scenery), and
  no crash dialog,
- takes no input from outside: keys and mouse sent to its window, gamepad, UART (a cab
  desk), ZeroMQ and commands sent by other programs (`WM_COPYDATA`) are all ignored, and
  motion telemetry is off,
- gives nothing to the outside either: no keyboard leds, LPT or PoKeys (`feedbackmode`), no
  messages to a multiplayer server (`multiplayer`), no program run at the end (`execonexit`),
  no console window of its own (`showsystemconsole`), no Discord presence, and the game's `imgui.ini`
  stays as it is,
- keeps all of the above whatever the `config` block of the scenery says: the settings of the
  test mode are applied again after it,
- runs the simulation as fast as it can in drawn frames of 0.03 s of simulation time,
  whatever the real time, the time speed or the machine. With `physics.fixedstep` (the default)
  the simulation runs in frames of its own of 20 ms (two 10 ms physics steps), one or two of
  them in each drawn frame in turn; with `physics.fixedstep no` each drawn frame is one frame
  of the simulation of three 10 ms physics steps,
- seeds its random numbers with a fixed seed unless `-seed` or `randomseed` gives one, so,
  with the fixed step above, two runs of a scenery come out the same (the physicslogs of two
  runs are byte for byte equal; a seed without the fixed step isn't enough, see
  [A seed alone doesn't make a run repeatable](#a-seed-alone-doesnt-make-a-run-repeatable)),
- quits when the test ends, and says how it ended in the exit code and in a `test: ...`
  line on stdout and in the log. A command line it can't take, a start that fails, or an
  exception thrown by the simulator (of any type, on Linux too) ends the same way, with the
  `error` code. That line is all there is on stdout: the log goes to
  the log file only (`debuglog` doesn't print it on the console in test mode).

On Windows the simulator is a windowed program, which the `cmd` prompt and PowerShell don't wait
for. In a `.bat` file `eu07 --test ... > result.txt` waits and sets `%errorlevel%`; at the prompt
`start /wait eu07 --test ...` waits too but doesn't pass the output on. In PowerShell use
`(Start-Process eu07 '--test ...' -Wait -PassThru -RedirectStandardOutput result.txt).ExitCode`.
Scripts (Python's `subprocess`, bash) wait for it as for any other program.

A scenery reports its result to the memory cell `__test.result`, which the simulator creates
(in every run, so a test scenery loads normally too). Write value 1 to it for a pass and 0
for a failure, with an `UpdateValues` event; other values are ignored, and the text, if
given, goes to the log as the reason:

```
event test_pass UpdateValues 0 __test.result reached_the_stop 1 * endevent
event test_fail UpdateValues 0 __test.result wrong_track 0 * endevent
```

(`PutValues` isn't the event for it: it hands a command to a vehicle, it doesn't write a cell.)
A good place for the pass event is `event0` of a track the train should stop on: it runs
while a train stands there, and the length of the track is the margin of the stop.

The test ends with the first of these:

| exit code | result | when |
| --- | --- | --- |
| 0 | pass | `__test.result` was set to 1 and then the tested trains stood still for 1 s, so a train still moving towards a signal at stop has to stop first (with `test.no_movement_before_pass no` the pass ends the test at once). Also the standstill end with `test.pass_on_standstill yes` |
| 10 | fail | `__test.result` was set to 0; ends at once |
| 11 | signal passed at danger | a train went past a signal showing stop (`SetVelocity 0 0`; `SetVelocity 0 x` on automatic block, which may be passed after a stop, doesn't count); ends at once, unless `test.fail_if_stop_overran no` |
| 12 | timeout | `test.timeout` seconds of simulation time went by (default 3600), or `test.wall_timeout` seconds of real time since the start (see below) |
| 13 | standstill | the tested trains stood still for `test.standstill` seconds (default 300) and nothing reported a result. Trains waiting at a station or for a signal count as standing, so the limit has to be longer than such waits |
| 14 | error | the run could not start: no `-s`, the scenery failed to load or has no vehicles, or the simulator threw |
| 15 | derailment | a vehicle of the tested trains derailed, with `test.fail_on_derailment yes` (default `no`); ends at once. The reason tells the vehicle, the cause, the track and the speed: `autotest_x derailed (buckle) on track tdo_n222 at 46 km/h` |
| 16 | run again | `--build-caches` only: the run wrote the binary terrain file of the scenario, and the caches are built by another run (see [Building the caches of the world format](#building-the-caches-of-the-world-format)) |

A crash ends with the system's code instead (on Windows e.g. `0xC0000005`, -1073741819). The
codes of the test mode keep clear of the ones a process gets when it goes wrong on its own: 1
(killed with `TerminateProcess`, or a plain failure of most programs), 3 (`abort()` on Windows),
126-127 (a shell that can't run the program) and 128 + a signal number (killed, on Linux).

### Without the assets

`--test-no-assets` on the command line, or `test.noassets yes` in `eu07.ini` or a `-ini` file
(eu07/maszyna#507), makes a test run load only what the simulation goes by. It counts with `--test`
only: without it the option is an error and the key changes nothing, so a game started for play
loads everything as always. A scenery's `config` block can't change it, as the scenery is loading
with it already (it's kept as the settings files say, and the log says so). With it:

- no texture nor material file is read (the null renderer keeps the names of the materials and
  hands out an empty texture), and the files of the replaceable skins aren't looked for,
- no sound file is decoded: a sound whose file is there is made silent, without its data, so what
  the AI goes by stays the same (it waits for the guard's whistle only of a vehicle that has one),
- no model of the scenery is read. An instance with a name stays in the scenery, without its
  model, for the events: its model is read, for the layout of its parts only (the submodels, their
  names and transforms; the geometry, most of the file, is passed over on the disk), when an
  `animation` event animates one of its parts, so a turntable turns and the events done when an
  animation ends still come. A `lights` event changes nothing, there's nothing it'd be seen on. An
  instance without a name (`node ... none model ...`: trees, buildings, the decoration) is left
  out: the events reach the instances by their names only. The models of the vehicles (anything
  in `dynamic/`) are read whole: the height of a pantograph is measured off the geometry of its
  shoe,
- there is no terrain: the terrain includes (`*_ter.scm`, left out unread, as the game does when an
  `.sbt` file holds the geometry; they hold triangles, lines and decoration only), the `terrain`
  files (`.txtf`, `.btf`, `.sbt`), the 3D terrain models, the `triangles` and `lines` of the scenery
  and the `heightmap_terrain` are left out, and the geometry cache of the scenery (`<scenery>.sbt`)
  is neither read nor written,
- **the road vehicles are left out**, those of the scenery and those of its spawn points: their roads don't join
  the rails, and they only take time. The log says how many (`test: 32 road vehicles left out (test.roadtraffic)`).
  `test.roadtraffic yes` in `eu07.ini` or a `-ini` file, or in the `ini` of a case, keeps them. The vehicle under
  test (`test.vehicle`) is always kept,
- the script screens of the vehicles (`luascreens`, `wasm`) are off, and the interface has the font
  of imgui instead of those of the game (rasterizing their chinese glyphs took a second).

A node left out takes the random numbers its uuid would, so a case runs as it does with the assets:
the physicslogs of the cases on td.scn come out byte for byte the same with `--test-no-assets` and
without it, but for the ones a derailed train leaves the track in. What is lost: a vehicle derailed
with `physics.derailment new` that leaves the track has no ground but the level of the top of the
ballast (it moves over the terrain the scenery's triangles make otherwise). The cases which need the
terrain, the models of the scenery or the sounds are marked `needs_models`.

**A comparison without the assets says nothing of the cars.** Two builds that give the same missions with
`--no-assets` were compared on the rail vehicles only, so a change in code that runs for road vehicles too (the
speed, the brakes, the scan of the route, the collisions) needs `test.roadtraffic yes` in the `ini` of the cases,
or a run with the assets. A case that puts a car of its own on a road needs the key as well: without it a check of
what must not happen passes with nothing on the road.

The terrain includes are left out unread, so their nodes take no
random numbers: on a scenery with them a run with `--test-no-assets` draws other random numbers than
one without (as a run with the `.sbt` of the scenery does), and the instances with names in them
(the game's have names the editor gave them, `editor_...`) are gone for the events.

The limits go in a `config` block of the scenery:

```
config
test.timeout 600
test.wall_timeout 900
test.standstill 120
test.pass_on_standstill no
test.fail_if_stop_overran yes
test.no_movement_before_pass yes
test.fail_on_derailment no
test.vehicle ep07-424
endconfig
```

| key | default | meaning |
| --- | --- | --- |
| `test.timeout` | 3600 | seconds of simulation time before the test ends as `timeout`; 0 = never |
| `test.wall_timeout` | `test.timeout` + 600 | seconds of real time since the start before the test ends as `timeout`; 0 = never |
| `test.standstill` | 300 | seconds with the tested trains still and no result before the test ends as `standstill`; 0 = never |
| `test.pass_on_standstill` | no | the standstill end passes the test instead |
| `test.fail_if_stop_overran` | yes | a signal passed at danger ends the test; with `no` it's only logged |
| `test.no_movement_before_pass` | yes | a pass waits until the tested trains stand still; with `no` it ends the test at once |
| `test.fail_on_derailment` | no | a derailment of a vehicle of the tested trains ends the test with `derailment` (15). With `no` it's only logged (`test: ... derailed ..., allowed by test.fail_on_derailment`), and the verdict of the run, whatever it is, ends with ` [derailed: <the first one>]` (and how many more). Off by default: the cases that derail on purpose check what the derailed vehicles did afterwards |
| `test.vehicle` | none | a vehicle of a train under test, by its name in the scenery (once for each train under test). The tested trains are the consists of these vehicles as they are at the moment (a train the tested one couples to joins it), and only they count for the pass and the standstill: other trains, AI traffic, may run on. A name the scenery doesn't have ends the test with `error`. Not given, every vehicle of the scenery counts. A signal passed at danger counts for every train either way |

`--test-timeout` and `--test-wall-timeout` on the command line win over `test.timeout` and
`test.wall_timeout` of the scenery and the settings files.

`test.wall_timeout` is a watchdog in real time, for a run that hangs or crawls: when the
simulator still runs that many seconds after its start, loading included, it says `test: timeout`
and quits with the timeout code, whatever it is doing at the moment, with no dialog. Not given,
it is `test.timeout` + 600 s: ten minutes for the loading, and a simulation that runs at least as
fast as real time is never cut short by it. With `test.timeout 0` there is no watchdog unless
`test.wall_timeout` is given; `test.wall_timeout 0` turns it off. A test that has ended but whose
simulator doesn't close is ended by the watchdog too, with its own result.

### A derailment, for the scenery

Every derailment, whatever the model (`physics.derailment new`: overturning, the flange climbing the rail, a buckle,
a coupling pulling a vehicle off, the end of the track, a collision; `old` and `monitor`: the legacy draw in a curve,
the end of the track, the gauge, a collision, a trailed switch with a movable nose), goes to the log as
`derailment: <vehicle> derailed (<cause>) on track <track> at <speed> km/h`, once for each time a vehicle leaves the
rails, and to the black box (record 0x38, phase 2, see `docs/blackbox_doc.md`). A scenery that wants to react declares what
it needs, nothing is made for it otherwise:

```
node -1 0 __simulation.derailment memcell 0 0 0 none 0 0 none endmemcell
node -1 0 ep07-424:derailed memcell 0 0 0 none 0 0 none endmemcell
event __simulation.derailment multiple 0 none stop_the_line endevent
event ep07-424:derailed multiple 0 ep07-424:derailed send_the_crane condition memcompare * * 2 endevent
```

- the memory cell `__simulation.derailment` gets, before the events run: the text `<vehicle> <cause> <track>`
  (`none` for a track without a name), value 1 the speed [km/h] as it derailed (in a collision: after the hit), value 2 the code of the cause.
  A `memcompare` can test the vehicle by the start of the text (`ep07-424*`) and the cause by value 2;
- the memory cell `<vehicle>:derailed`, if the scenery declares it, gets the same of that one vehicle, the same way (above, `send_the_crane` runs if the EP07 overturned: code 2);
- the event `__simulation.derailment` runs for a derailment of any vehicle, `<vehicle>:derailed` for that vehicle
  (like `<track>:busy`); the vehicle is their activator (`whois`).

The cells are written at once and the events run later, in the update of the events. Two vehicles derailing in the
same frame (a collision derails both at once) run the event `__simulation.derailment` once, for the first one, and the
cell `__simulation.derailment` holds the last one: it keeps only the last derailment of a frame. An event of one
vehicle reads the cell of that vehicle, `<vehicle>:derailed`, not `__simulation.derailment`.

| code | cause | |
| --- | --- | --- |
| 1 | `flange_climb` | the flange climbed the rail (`new`) |
| 2 | `overturned` | it overturned in a curve (`new`) |
| 3 | `end_of_track` | it ran off the end of the track |
| 4 | `pulled_off` | the coupling of a vehicle off the track pulled it off (`new`) |
| 5 | `collision` | the legacy derailment in a collision |
| 6 | `buckle` | it left the rails on a buckled track (`new`) |
| 7 | `overriding` | it climbed onto the vehicle it hit (`physics.collisions new`) |
| 8 | `pushed_off` | the force pressing its ends pushed it off the track (`physics.collisions new`) |
| 9 | `overspeed` | the legacy draw: too fast in a curve (`old`, `monitor`) |
| 10 | `track_gauge` | the gauge of the track doesn't fit |
| 11 | `track_type` | a track of another kind (a road vehicle on rails, say) |
| 12 | `trailed_switch` | it trailed through a switch with a movable nose set the other way |
| 13 | `other` | something else set the derailment (a `SetDamage` command) |
| 14 | `run_through` | it ran through a switch set the other way faster than 60 km/h (`new`, see [A switch run through](#a-switch-run-through)) |
| 15 | `split_switch` | running onto a switch run through before from its points it ran forked on the loose blades (`new`) |
| 16 | `flank_collision` | hit on the rails by the side or the corner of a vehicle on another track, at a switch or short of its fouling point (`physics.collisions new`) |
| 17 | `road_collision` | a road vehicle wrecked in a road collision, with a train at a level crossing or with another road vehicle (`physics.collisions new`, `physics.collisions.road yes`) |

The memory cell isn't made by the simulator because a node made at the start would take the random numbers of the
scene and change every run of a scenery. `eu07_td_off_track_end_scenery_told` is an example.

A hit on a buffer stop (`physics.bufferstops`, see `physics/bufferstop.h`) is told the same way, once the hit is over:
the memory cells `__simulation.bufferstop` and `<track>:bufferstop` get the text `<vehicle> <outcome> <track>`, value 1
the speed [km/h] it hit at and value 2 the code of the outcome (1 `held`, 2 `damaged`, 3 `rode_up`, 4 `demolished`,
5 `overrun`), then the events of those names run, the vehicle their activator. `eu07_td_bufferstop_scenery_told` is an
example. A vehicle riding up a stop also derails, as `overriding` (7).

### A switch run through

A rail vehicle running onto a switch from its frog end by the way the switch isn't set to pushes its blades over
("rozprucie zwrotnicy", `world/switchfork.h`). It always went that way: the switch is thrown to that way at once, the
events `<switch>:forced+` / `<switch>:forced-` of the scenery run, and the train goes on along the way it came by (a
switch with a movable nose derails it, cause 12). Since the run-through PR the switch is also damaged for the rest of
the run, and the log tells it once for each run-through:

```
switch zwr02 run through by ep07-424 at 23 km/h
```

Only a vehicle moving on a loaded scenery counts: one laid onto the tracks as the scenery loads, across a switch set
the other way, throws it as before and damages nothing. With `physics.derailment new` and
`physics.derailment.runthrough yes` (the damage of a run-through has its own key, default `no`: existing sceneries trail
through switches set against the train in ordinary play, see below):

- the damaged switch is out of use, as the rules of PKP PLK have it until it's checked on site (Ir-1 § 5 ust. 14,
  Ie-10 (E-18) § 29-30):
  `switch` events (the signaller's levers among them) don't throw it any more, the first refused throw is told
  (`switch <name> was run through: out of use until checked, its throws refused`). Wheels coming from the frog end by
  the other way still push it over;
- a vehicle running onto it from its points (the train that ran through backing over it, which Ir-9 § 9 ust. 10
  forbids): the flange of its leading wheel pushes the loose blades over to the other way (`Switch "<name>", run through
  before, gave way under <vehicle> ...`), the axles after it take that way and the vehicle runs forked, as at a switch
  thrown under it: past the limits of forked running it leaves the rails (`Bad driving: <vehicle> derailed running
  forked on a switch run through before, ...`, cause 15 `split_switch`).

With `physics.derailment new` alone:

- a vehicle running through faster than 60 km/h (`switch_fork::run_through_speed`, a guess above the run-throughs at up
  to 53 km/h that didn't derail in the reports of PKBWK) leaves the rails at it (cause 14 `run_through`).

With `physics.derailment.runthrough no` (the default) the run-through is still told in the log, kept by the switch
(and by the snapshots) and given to the scenery, but the switch obeys the throws and is run over from its points as
before.

With `monitor` nothing of that happens: the log tells what `new` would do with the same
`physics.derailment.runthrough`, once for a switch (`derailment monitor: switch <name> was run through,
physics.derailment new refuses its throws`, `derailment monitor: <vehicle> ran onto switch "<name>" from its points, run
through before: ...`, both with `physics.derailment.runthrough yes` only; `derailment monitor: <vehicle> derailed running
through switch ...` over 60 km/h). `old` and `off`: the log line of the run-through only.

A scenery that wants to react declares the memory cell and the event `__simulation.runthrough`, as for a derailment:
the cell gets the text `<switch> <vehicle>`, value 1 the speed [km/h], value 2 the way the blades were pushed over to,
then the event runs, the vehicle its activator.

A signal is passed at danger when the head of a train goes past a signal which its driver
has in its speed table, showing stop. So it's the driver's view that counts: a train without
a driver isn't watched, and neither is a signal the driver never scanned (a train placed at
100 km/h 150 m before a signal at stop got past it before its AI first looked ahead; at
60 km/h it was caught). Outside the test mode the same is written to the log, nothing more.

### A derailer

A derailer ("wykolejnica", `kolejowe/wyk_tymcz_1l.inc` say) is an ordinary short track, some 4 m. The event
`switch <delay> <track> 1` closes it: the track gets the damage flag of no rails (128), a rail vehicle on it derails
(`Bad driving: <vehicle> derailed due to end of track`, cause 3 `end_of_track`, with `physics.derailment new` it then
runs straight on off the rails on the ground), and the AI sees a speed of 0 on it. `switch <delay> <track> 0` opens it
again. A vehicle derails as soon as either of its bogies (the outer axles of the simulation) gets onto a closed
derailer; until 2026-12 only the axle the vehicle is tied to counted, the trailing one in the direction of travel,
which ran a bogie spacing (8.55 m on an EU07, 19.5 m on a coach) past the derailer first. The free end of a track
(the piece the simulation makes past it, `auto_null`) still counts under the tied axle only, so that a vehicle standing
over the end of its track at the start doesn't derail.

The cases on `td_derailer.scn` (a derailer of 4 m of its own in the fields of td.scn) check it:
`eu07_td_derailer_closed` (an EU07 with no driver at 15 km/h derails with its middle half a bogie spacing before the
derailer, check `derails_at`), `_closed_old` (the same with `physics.derailment old`), `_closed_turned` (the EU07
running rear first), `eu07_td_derailer_push` and `_push_other_end` (an EU07 pushing three coaches onto it, from either
end: the first coach derails, the rest stays on the rails), `eu07_td_derailer_opened` (opened again before the train
gets there: nothing derails), `sm42_td_derailer_ai_stops` (the AI stops before a closed derailer) and
`sm42_td_derailer_ai_waits_opened` (with the shunting signal of the include by it, the AI goes on once it opens). A
derailer of 4 m without the signal, opened again, leaves the AI standing before it (also on the build of 2026-11-27;
with a derailer of 20 m it goes on): not a case yet.

## Building the caches of the world format

```
eu07 --build-caches <scenario.scn> [--keep-binary-terrain] [-ini <settings file>] [--test-wall-timeout <seconds>]
```

builds the caches of the world format of a scenario for the release packages, which carry them while the
SVN keeps only the sources (docs/world-format-eu07.md, section 10, D3 (a)). It is a run of the test mode,
with all that the test mode turns off, which loads the scenario from its files with `world.binary` on and
`world.source` off, whatever the settings say, and writes, next to the scenario in the folder of the sceneries:

- the logic cache, `<scenario>.logic.eu07`, and the files of the segments it shares with other scenarios,
  `logic/<hash>.tape.eu07`, even when they are current,
- the packages of the maps of the scenario, `source/<file>.eu07/`, read with `world.source`,
- with `world.terrain` in the settings, the cache of the shapes `<scenario>.shapes.eu07` (and with its heights
  `<scenario>.heights.eu07`), as a game load with it writes them. The packages then come from a pass of their own:
  the run starts itself again with `--world-source-only` ahead of its load, and that pass loads the scenario
  without `world.terrain`, as a `world.source` load that reads the packages does, writes only the packages and logs
  to its own files in `logs/`. When it ends with `run again` (it wrote the `.sbt`), so does the run.

It ends once the scenario is loaded, with no simulation, and its `test: ...` line lists what it wrote: the exit
code is `pass` (0) when all of it was written, `error` (14) when anything failed or nothing was written. The
assets are loaded (the terrain is a part of the caches), so it can't go with `--test-no-assets`, and
`test.noassets` is ignored.

The caches stand for the settings they were recorded with (`loadtraction`, `file.binary.terrain` and whether
the binary terrain file of the scenery, `<scenario>.unbounded.sbt`, is there), so it is run with the `eu07.ini`
the package ships. A scenery that gets an `.sbt` in a game run (with `file.binary.terrain yes`) gets it here
too, as the caches stand for a load with it. The run writes that `.sbt` itself: one it finds is removed before
the load (it may be older than the scenery, or written by an older exe), unless `--keep-binary-terrain` says
it is to be trusted, or the load writes none (`file.binary.terrain no`, `world.planet`), which leaves it there. The run that writes the `.sbt` writes nothing else and ends with `run again` (16): the
next run, with `--keep-binary-terrain`, loads the scenery with that `.sbt`, writes the caches, keeps the `.sbt`
and ends with `pass`, its `test: ...` line naming the `.sbt` kept. So the release tool runs it once, and when
that ends with 16, once more with `--keep-binary-terrain` added. The editor's compile after a save always
passes `--keep-binary-terrain`: the `.sbt` there is the player's own, written by their game.

The `.sbt` is a part of the package, so the caches are current from a player's first start. The run draws
nothing, but its null renderer reads the materials and what the files of their textures say of them, as the
drawing renderers do, so its `.sbt` is the one a player's game writes: the translucent textures (`@` in the
name) and the clamped ones (`:s`, `:t`) come out the same. A load that
writes the `.sbt` writes no logic cache, as one recorded without the `.sbt` would be out of date at once.
One scenario per run, so that a large scenery leaves nothing behind in memory for the next one.

## Simulation snapshots

A snapshot is a text file with the state of a running simulation: the clock, the weather, the memory cells,
the switches, the queued events, where every vehicle is, how it is coupled and what its machinery and brakes
are doing, what the drivers are up to. Loading one means loading its scenery the usual way and putting that
state over it before the first frame, so a run can go on from the middle of a scenario:

```
eu07 [-s <scenery.scn>] [--snapshot-at <seconds> <file>]... [--load-snapshot <file> [--load-snapshot-force]]
```

- `--snapshot-at <seconds> <file>` writes a snapshot once the simulation has run that long and goes on. The
  time is the simulation time since the scenery started, which a run loaded from a snapshot carries on with
  (a snapshot taken at 600 s and loaded starts at 600 s, so `--snapshot-at 900` is written 300 s later). The
  switch can be given several times. With `physics.fixedstep` (the default) it's written at the end of a drawn
  frame, once that frame has run all its frames of the simulation, not between them: the first such end at that
  time or later. The snapshot keeps the time the drawn frames gave which the simulation hadn't yet run in its
  frames (`frameleftover` of its header, 0 without `physics.fixedstep`), and a run loaded from it starts its frames from there, so they fall
  between its drawn frames where they fell in the run it was taken in.
- `--load-snapshot <file>` puts the snapshot over the scenery given with `-s` once it has loaded. Without
  `-seed` the random seed is taken from the snapshot, so the scenery loads the way it did then; without
  `-v` the player starts in the vehicle they were in. A file the reader finds damaged (an entry cut short, or
  fewer entries than its header counts), or one taken in a scenery which isn't the same as this one (see
  below), isn't loaded: the scenery starts as it is, the log says why, and a test run ends with the error code.
  `--load-snapshot-force` loads what can be read of it all the same.
  Without `-s` the scenario is the one of the snapshot, which keeps its text (`scenario`) and the trainsets chosen in the
  launcher (`trainset`, by the lines they stand in for): from its file if that is still the same, or else from the copy
  `$<scenario>.scn`, written with the text of the snapshot. With `-s` the file named loads as it is, with those trainsets if
  its text is that of the snapshot. `--test` needs `-s`.
- `--saved-games` opens the launcher of the game with the list of the snapshots in `snapshotsdir`, which loads or deletes
  one. It acts only when no scenery is given.
- The first two work with and without `--test`. In the game the `snapshotsave` command ([Ctrl]+[Shift]+[F9], or
  whatever `eu07_input-keyboard.ini` binds it to) writes one to `<scenery>_<date>_<time>.snapshot` in the
  folder `snapshotsdir` of `eu07.ini` names (`snapshots` in the game folder if it names none), with `_2`,
  `_3`... added when that file is there already, and says on the screen where it went.

The file is in the syntax of the scenery files: entries of the form
`<type> <name> <key> <value> ... end<type>`, with the scenery's own comments and quotes. It starts with
`snapshot <version> scenery <file> ...`, which also holds how many tracks, cells, events and vehicles the
scenery had and a hash of their names. Most tracks have no name and are named by their place in the scenery (`#12`),
and one added early in a file moves the places of all after it. So where each track the snapshot names stands is in the
entries `trackplace`, the other things named by their places are in `modelplace`, `wireplace`, `sourceplace` and
`launcherplace`, and the events it names in `usedevent`. The orders of the
roads for the drivers (`...order` with `...place`) aren't events of the scenery: they are looked for by their names where they stood, and
a driver whose order isn't there looks at the road ahead anew. Loaded over a scenery which gives other numbers, the log says which
ones differ, and what the snapshot needs is looked for: the tracks where they stood, the vehicles and the events by their
names, a vehicle of the type it was (`type`). When one isn't there, two tracks stand in the place of one, or a new vehicle stands where one of the snapshot does, the
snapshot isn't loaded and the log says why. Launchers, sources, wires and models without a name which aren't found are left
out. A snapshot without `places all` in its header (an older one, or one taken with `world.regions yes`) isn't loaded over a
scenery with other numbers at all. The number of the models isn't compared. With
`--load-snapshot-force` it is applied as far as its names lead anywhere. Each vehicle is checked against the
place in the world its entry gives (`x`, `y`, `z`): one put more than 1 m from it, or on a track which
isn't there, stays where the scenery put it, isn't coupled to the vehicles put where the snapshot has them,
and keeps the state and the driver the scenery gave it; the isolated sections count its axles where it
stands instead of where the snapshot has it, and the cells of the sections it moves between say so. A reader takes the versions up
to its own (a line of the log tells of an older one), a newer one only with `--load-snapshot-force`; it skips the entries and
keys it doesn't know, and what a snapshot doesn't have stays as the scenery made it. Every value which is
used as an index, a count, a choice of a few or the name of something is checked as it is read: a coupler
end other than 0 or 1, a count past what the entry lists, an index past the end of a table, a number which
isn't whole or doesn't fit, couplings which would close a ring of vehicles, are left out and listed in the
log (errors.txt), and the positions of the controllers are brought within the ranges of the vehicle. A
snapshot is written to `<file>.tmp` first, which takes the place of the file only once it is all written.

It is written from outside the classes, not an image of the simulator's memory. What comes back as it was:
the time, the cells, the switches, the event queue, the places, speeds and couplings of the vehicles, their
loads, the positions of their controls, the measurement of the length of the train in the player's cab, the air in their pipes and reservoirs with the latches of their
brake valves, the state of their couplers, the orders and timetable positions of their drivers with what
they see ahead, the wind, the traction power sources, the disconnectors of the catenary, the tracks buckled during the game,
the turntables and the traversers, the weather, the snow, the rails and the ice on the
water where they changed since the start (a change of the weather goes on from where it was), the random numbers still to be drawn, the lights of
the signals, how many axles each isolated section counts, a derailment (what derailed a vehicle, the
derailment the scenery was told of, and with `physics.derailment new` its motion off the track), a switch
thrown under a train (the way of the switch each axle ran onto and the ways it remembers of the switches
behind it, and a vehicle or a coupling running forked on the two ways). In the test mode that is enough for a loaded run to go on bit for bit on the sceneries of the
snapshot cases below. What isn't kept: sounds, the view of the camera, the water and the ice
on the brakes (`physics.weather`), the fog over the water, the animation clips and channels of
models (EU07M), Lua and Python state, vehicles which came into being during the run (road traffic made by scripts), the cars
of the road traffic of the spawn points (a car on the road in the snapshot isn't put back, the log counts them;
the spawn points send cars anew), the timers of the spawn points; of a derailment in the making, the
distances the criteria of derailment held over (they start from nothing), and of a vehicle off the track the
terrain under it, which is gathered anew around it.
`tests/scenarios/snapshots.py a b` tells two snapshots apart, with the largest differences of position,
speed and pressure.

## Running

```
python tests/scenarios/run.py --game-dir "C:/Steam/steamapps/common/MaSzyna"
```

Python 3.10+, no extra packages. Options:

- `EU07_GAME_DIR` can replace `--game-dir`.
- `--exe path/to/eu07.exe` picks the build to test; the default is the newest
  `cmake-build-*/bin/Release/eu07*.exe`. The build needs the `--test` and `-ini` command
  line options.
- name one or more cases to run only those, e.g. `run.py ... eu07_td_timetable`.
- `-j N` runs N cases at once. Each case prints its results when it is done. The default is
  half the logical CPUs (about the physical cores), 1 with `--watch`. The longest cases start
  first: those marked `slow`, then by `timeout` and `duration`. A case that has to run alone
  (see `--slow` below), such as the slow `wrzosy_pxe336080_couples`, still runs after all the
  others. On 6 cores / 12 threads the 86 cases that aren't `slow` take 73 s with `-j 6`, 89 s
  with `-j 4`, 88 s with `-j 8` and 7.5 minutes one at a time, loading included. A simulator
  takes about 0.2 GB in these cases.
- `--watch` runs a case the old way, in a visible window in real time (or faster with
  `--timespeed N`), closed after the case's `duration`; the exit code isn't checked then. For
  watching what a case does.
- `--slow` runs the cases marked `slow` too. Without it, and with no cases named, they are
  skipped (and listed): each is a whole mission on a big scenery and takes many minutes. A
  slow case named on the command line always runs. Each simulator loads a whole scenery and
  takes up to 2.4 GB, so without `-j` at most 2 cases marked `slow` run at once, the others
  filling the remaining places. A `-j` given on the command line lifts that limit: with little
  free memory pass a smaller one. All 92 cases with `--slow -j 6` took 31 minutes there, most
  of it the longest mission (about 25 minutes). A case on a mission of the base scenery with physicslog on
  (`vehicle` given) removes every physicslog written in the game dir meanwhile, so with `-j N`
  it runs alone, after the others.
- `--no-assets` runs the simulator with `--test-no-assets` (see
  [Without the assets](#without-the-assets)), so with no road vehicles unless the case asks for them.
  The cases marked `needs_models` are skipped, named on the command line or not: the summary has them as
  `SKIP` with the reason, and they don't fail the run.
- `--seed N` (a number or a word) runs the cases with another seed of the simulator's random
  numbers (`randomseed`) than the fixed one of the test mode, for a bug that shows up only
  sometimes: run the case with a few seeds. A seed repeats a run only in the test mode, see
  below.
- `--startup-timeout SECONDS` is the real time a simulator gets for the loading, until the first
  row of its physicslog (300 by default). A case that takes longer fails with `the simulation
  didn't start`. Raise it on a computer busy with something else. The case's own `timeout`
  counts the loading in and still ends the run.

### A seed alone doesn't make a run repeatable

The same seed gives the same run only when every frame lasts the same simulation time. Each
frame the simulator splits the time since the last one into physics steps of at most 10 ms
(`driver_mode::update()`); outside the test mode that time comes from the wall clock (times
`timespeed`), so the number and the length of the steps follow the frame rate, and with them
the speeds, the pressures and the moments the AI decides things. Two runs of one scenery with
one seed then drift apart, the more so on a busy machine.

- The test mode (`--test`, what `run.py` runs by default) sets a fixed step itself: 0.03 s of
  simulation time per drawn frame, whatever the wall clock (`Timer::set_fixed_step()` in
  `driver_mode::enter()`). With `physics.fixedstep` (the default) the simulation runs it in its
  own frames of 20 ms (two 10 ms steps), and the time a drawn frame leaves over goes to the next
  one; with `physics.fixedstep no`, in three 10 ms steps. A case run twice with the same
  `--seed`, or with none, comes out the same. This is the way to repeat a run.
- `--watch` doesn't use the test mode: it runs on the wall clock, so a watched run isn't
  repeatable, seed or not. Use it to look at a case, not to repeat one.
- Outside the test mode (`--watch`, or the simulator started by hand with `-seed`) the setting
  `deltaoverride N` makes every frame last 1/N s of simulation time, whatever the wall clock
  and `timespeed` (`Timer::set_delta_override()`). It goes in `eu07.ini`, a `-ini` file or a
  case's `ini` list. In the test mode it takes the place of the 0.03 s step. Whether a watched
  run with it repeats byte for byte hasn't been checked.

Exit code is 0 when every case passed, was skipped, or failed as its `xfail` mark says it does (`XFAIL` in
the summary); a case marked `xfail` that passes (`XPASS`) fails the run, so that the mark gets
removed. Logs of each run (`log.txt`, `errors.txt`,
`stdout.txt`, the physicslogs of the vehicle and of other trains of the case, the black box as
`autotest_<case>.blackbox`) are moved to `tests/scenarios/out/<case>/`.

## How it works

For each case the runner:

1. writes `scenery/autotest_<case>.scn` into the game dir: the base scenery with its own
   trainsets removed, the start time changed if the case says so, the case's track events
   added, and the case's `.scn` fragment added: its trainsets after `FirstInit`, everything
   else (the case's `test_config`, event launchers standing in for keys the scenery expects a
   player to press, extra events) before it,
2. starts the simulator with `--test -s autotest_<case>.scn -ini out/<case>/autotest.ini
   --test-wall-timeout <timeout>`, plus `--test-timeout <duration>` when the case gives a
   `duration`; the extra ini turns on
   `physicslog` (and with it the black box of the run, `physicslog/autotest_<case>_<date>.blackbox`)
   and writes the logs to `logs/log (autotest_<case>) <date>.txt` rather than the
   shared `log.txt` (`multiplelogs`),
3. waits until the simulator quits by itself. It gives up early when the log reports
   `Bad vehicle` / `Bad trainset`, or when no physicslog appeared in `--startup-timeout`.
   After the case's `timeout` of wall-clock time the simulator ends itself with the timeout code;
   one that doesn't is killed 30 s later. A run that breaks off with an exception, for instance on
   a file held by another program for over 30 s, is a `FAIL` of its case, and the others go on,
4. compares the result from the exit code with the case's `expect`, then runs the checks on
   the physicslog, the log and the black box.

The lead vehicle is named `autotest_<case>`, so every case has its own physicslog and log
files and cases can run in parallel. The `autotest_*` sceneries (and the simulator's `.sbt`
geometry cache of them) stay in the game's `scenery/` dir; the cache is dropped when the base
scenery is newer, and after a run cut short (`wall_timeout`, `error`, a crash, or killed by run.py),
which could have been writing it. A case with `file.binary.terrain no` in its `ini` has no cache
written, and one left by an earlier run is removed.

A case with `vehicle` runs a train of the base scenery under its own name: its physicslog is
`physicslog/<vehicle>.dat` (one of that name already in the game dir is replaced), and with the
physicslogs on, every train of the scenery writes one, over any of the same name; those written
during the run are deleted after it. Don't run such a case along with another one in the same game dir.

Apart from these the game dir loses its `log.txt` and `errors.txt`, those of the last game
session: the simulator deletes them at every start, before it knows that the run's log goes
to `logs/`.

## Writing a case

`cases/<name>.json`:

| key | meaning |
| --- | --- |
| `base_scenery` | scenery file in the game's `scenery/` dir |
| `strip_trainsets` | drop the base scenery's trainsets (default `true`); `false` keeps them, for a case on one of the scenery's own missions (below) |
| `vehicle` | the train under test is this vehicle of the base scenery (its node name), instead of the `autotest_<case>` one of the fragment: `test.vehicle`, the physicslog checked and `{{vehicle}}` are this one. With `strip_trainsets` `false` |
| `replace` | literal replacements in the text of the base scenery, a list of `[old, new]`, e.g. to put another locomotive on a mission; an `old` the scenery doesn't have is an error |
| `physicslog` | `false` turns the physicslogs (and the black box) off for the run: on a scenery with dozens of AI trains each of them would write 3-4 kB per second of simulation into the game dir. Such a case has the result of the test mode and the log checks only (default `true`) |
| `slow` | `true` marks a case that takes many minutes: skipped unless named or run with `--slow` |
| `needs_models` | marks a case that can't pass without the models, the terrain or the sounds, with the reason as its text, e.g. `"the derailed train slides down the embankment of the fragment's triangles"`: skipped with `--no-assets`, with the reason in the summary |
| `xfail` | marks a case that fails because of a known, reported bug, with the reference and the reason as its text, e.g. `"eu07/maszyna#524: the AI never couples"`. Its failure is reported as `XFAIL` and doesn't fail the run; when it passes (`XPASS`) the run fails until the mark is removed |
| `time` | replace the scenery start time, `HH:MM` |
| `track_friction` | set the friction of every track of the base scenery (default in the sceneries is 0.15), e.g. for slippery rail |
| `track_events` | lines added to tracks of the base scenery, by track name, e.g. `{ "tor1k": "event0 test_pass" }`; only tracks in the scenery file itself, not in its includes |
| `test_config` | lines of a `config` block added to the scenery, e.g. `["test.timeout 90"]`; the block always has `test.vehicle` with the case's lead vehicle, so only its train counts for the pass and the standstill |
| `ini` | extra `eu07.ini` lines for the run, after the common ones of the runner's `-ini` file, e.g. `["crashdamage yes"]` |
| `fragment` | `.scn` file in `cases/` added to the scenery: trainsets after `FirstInit` (before it they derail on unlinked track), the rest before it (launchers read after it never fire). Optional when the case keeps the scenery's trainsets |
| `vars` | values for `{{name}}` in the fragment; a list becomes one line per item |
| `timetable` | a timetable file in `cases/` for a trainset of the fragment, for a train whose timetable no scenery of the game has: copied to the game's `scenery/` dir as `autotest_<case>.txt` for the run and removed after it; the fragment names it `{{timetable}}` |
| `script` | a Lua script in `cases/` for the `lua` directive of the fragment, for what only a script does, as the orders of a dispatcher: copied to the game's `scenery/` dir as `autotest_<case>.lua` for the run and removed after it; the fragment names it `{{script}}` |
| `vehicle_variants` | vehicles of the case's own, made from those of the game, e.g. with a `.fiz` key the game's data doesn't have yet: a list of `{ "name": ..., "from": "<dir>/<type>", "replace": [[old, new], ...] }`. For the run the vehicle's `.fiz`, with the literal replacements (an `old` it doesn't have is an error), and its `.mmd` are copied beside it in the game's `dynamic/` dir as `autotest_<case>_<name>` and removed after it; the fragment names the type `{{variant_<name>}}`, e.g. `dynamic pkp/et42_v2 112e-014-a {{variant_a}} ...`. The copy of the `.mmd` has the name of the vehicle it is made from in place of `(p2)`, the type name the simulator hands it, which some pass on to the include that names the model. An optional `"fiz_from": "<dir>/<file>"` copies that file instead of the vehicle's own `.fiz`, named in full, e.g. `pkp/e6act_v2/e6acta.fiz.inc` for a vehicle whose `.fiz` only includes it (`e6actad.fiz`); the `.mmd` still comes from `from`. Keys for a section of the included file can't go after the include on a line of their own: a second `Power:` line loads the power source anew. Likewise an optional `"mmd_from": "<dir>/<file>"` copies that file instead of the vehicle's own `.mmd` (e.g. `pkp/e6act_v2/e6acta.mmd.inc`), and `"mmd_replace": [[old, new], ...]` are literal replacements in the copy of the `.mmd`, e.g. sounds the game's data doesn't have yet; a `.mmd.inc` copied so takes no parameters, so `(p1)` and the like have to be replaced by the values its vehicle's `.mmd` gives them |
| `file_variants` | files of the case's own, made from those of the game, e.g. a text model with a typo the shipped data doesn't have: a list of `{ "name": ..., "from": "<top dir>/<path>", "replace": [[old, new], ...] }`, `from` relative to the game dir (`models/kolejowe/biuro_placowe01.t3d`). For the run the file, with the literal replacements (an `old` it doesn't have is an error), is copied beside it as `autotest_<case>_<name>` with its extension, and removed after it with whatever the simulator made of it there (a converted `.e3d`); the fragment names it `{{file_<name>}}`, the path without the top dir as the scenery gives it (`kolejowe\autotest_<case>_<name>.t3d`) |
| `expect` | the result the test mode should end with: `pass`, `fail`, `signal_passed_at_danger`, `timeout`, `standstill`, `error` or `derailment`, or `wall_timeout` for the timeout of the real time watchdog (the timeout code with a verdict saying it was the real time; a case expecting `timeout` fails on it). Default `timeout` for a case with `duration`, else `pass` |
| `duration` | seconds of simulation to record: the test timeout of the run (`--test-timeout`) |
| `timeout` | wall-clock seconds before giving up, loading included: the simulator's `--test-wall-timeout` (default 600) |
| `fail_on_errors` | fail when `errors.txt` is not empty (default `false`) |
| `checks` | list of checks, below |

`{{vehicle}}` is always set, also inside `vars` values: the node name of the lead vehicle,
the one whose physicslog is checked, and the train under test (`test.vehicle`). Other vehicles
of the consist take names made from it, e.g. `{{vehicle}}_s`; another train with a driver is named
`<something>_{{vehicle}}`, so its physicslog is moved out of the game dir too. The td.scn cases share two fragments, `td_timetable.scn` (route set,
train runs to Przystanek) and `td_red_signal.scn` (no route, exit signal at stop), and differ
only in `vars.consist`. Przystanek is a technical stop in that timetable (`pt`), where the AI
doesn't wait for the departure time: it sets off as soon as it counts the train as standing at
the W4, which is below 1 km/h, so the train stands there for a few seconds at most, or doesn't
quite stop (since the AI braking of #264 the SN61 turns back at 0.4 km/h). The
timetable cases therefore check that the train comes down to 1 km/h, with no hold, 1380-1420 m
from the start (each of the seven trains stops at 1397-1401 m). `td_red_signal_moving.scn` is the red signal one with the train
starting at `vars.velocity` km/h; with `track_friction` 0.03 it locks the wheels when braking
and slides past the signal, so those cases set `test.fail_if_stop_overran no`.
`td_red_signal_pass.scn` adds the `test_pass` event, which `test_mode_pass` puts as `event0`
on `tor1k`, the track in front of the signal.
`td_shunt_red_signal.scn` is the same with no timetable, so the AI shunts (Shunt) towards the signal at
stop, starting `vars.offset` m into `tdo_n1734`: `eu07_td_shunt_red_signal` alone and
`eu07_td_shunt_push_red_signal` pushing three coaches, both from 30 km/h, have to stop before the signal,
151 m from the start (the shunting AI used to coast up to it and pass it at about 28 km/h, fixed
by #409). They stop after 145 m and 141 m. `et21_td_shunt_red_signal` is the first with an ET21, whose
independent brake valve is worked by time (`LocBrakeHandle=Knorr`, `TH1405`): the position of its handle sets how fast
the cylinder fills, and at the middle and below it lets the cylinder down. The AI moved its handle like that of a
valve that sets the pressure, a step at a time from release, so the brake came on 4.5-6 s after it was asked for, and
the ET21 passed the signal by 9.6 m. Now the AI moves it to fill, to lap just above the middle at the pressure it asks
for, and to release when it asks for none or, running alone, the cylinder has over a step too much.
`et21_td_shunt_slow_red_signal` and `sm03_td_shunt_slow_red_signal` come up to it at 10 km/h, from 51 m and
91 m, with an independent brake worked by time (`LocBrakeHandle=Knorr`), which fills seconds late. The AI braked
for the stop only from 11 m and ran past the signal by some 9 m; now it starts sooner by the distance run while the
cylinder fills, and stops after 45 m and 86 m. `eu04_td_shunt_slow_red_signal` is the same from 91 m with an EU04, whose
cylinder gets 2.8 bar at most and fills slower than the 4 s allowed for an ET21: it stood 1 m past the signal, now the
time goes with the pressure and it stops after 81 m. From 91 m the SM03 and the EU04 still run past the signal at
20 km/h, the ET21 and the EP01 at 25 km/h.
`sm03_coal_td_shunt_slow_red_signal` has five loaded coal wagons behind the SM03, a train the AI brakes with the train
brake: it has to stop once, without the longer range, which made it stop after 72 m and creep on.
`sm03_td_shunt_pull_up_red_signal` is the SM03 from 13 km/h and 101 m, which stops some 16 m before the signal and
pulls up again. Below the speed at which the clutch of a diesel-mechanical locomotive engages fully, the AI never took
the first position of the master controller off, so it passed the signal at 3 km/h against the full brake and drove on.
`ep01_td_shunt_far_red_signal` is an EP01 from 20 km/h, 500 m before the signal. Its brake acts some 5 s after the AI
puts it on, and until then the AI asked for more of it at every look, up to the full brake for a demand of 0.1 m/s2: it
stood 188 m before the signal and again 81 m before it. Now the AI waits for the brake to act while it has the room to,
and the EP01 stops first 17 m before the signal and pulls up to 11 m.

The `traxx_*` cases run a Traxx (E186, `p160dc`), whose driver's brake handle (MHZ_6P) has a time
chamber, like the MHZ_K5P, M394, Knorr, St113, FVel6 and FVE408 handles, which no other case has: the
AI getting such a locomotive ready has a rule of its own for releasing the train brake (5775493b2,
#444). `traxx_td_timetable` is the timetable run from a trainset ready to depart,
`traxx_td_timetable_cold` the same from a cold start (`td_cold_timetable.scn`, the handle in its
holding position, the brake pipe low), and `traxx_td_crew_add` the locomotive standing ready to depart
with nobody in it, the handle in its holding position and the brake pipe charged, until a driver is
put in (`td_crew.scn`, as `eu07_td_crew_add`). In all three the driver puts the handle to running
within a second of starting and leaves.

`eu07_td_departure_station_capitals` runs an EU07 from where `td_timetable.scn` puts it, with the W4 of Stacja1 about
35 m ahead, on a timetable of its own (`td_departure_station_capitals.txt`, fragment `td_departure_station.scn`):
its first row, the station of departure, gives no arrival time and is written in capitals (`STACJA1`), the relation
says `Stacja1`, as in some timetables of the game (`Os33733` of linia_107_poludnie.scn starts at `ZAGORZ`). The
train has to stop there and leave at its departure time, 10:35, which the log shows as `as TEST24: at 10:35 next
Przystanek`; taking Stacja1 for a station it passes through, the driver logs `passed STACJA1` at once and leaves as
soon as the route is set at 10:34, and the train manager gives no departure signal. `eu07_td_departure_station` is the
same with the row written as in the relation. `eu07_td_timetable_past_w4` (fragment `td_timetable_past_w4.scn`) puts
the td/rozklad train, an EU07 with three coaches, with its head 80 m past the W4 of Stacja1, on `tor1k`: the W4 stays
under the consist, behind the head, and the driver still counts Stacja1 and leaves at 10:35, since the scan of the
route begins at the last vehicle and keeps a W4 behind the head.

`td_loop_red_signal_moving.scn` puts the train on td's loop back towards Stacja1, its head 10 m past point 1 of
`tdo_n240`, running at `vars.velocity` km/h towards the entry signal `stacja1_p` at stop, about 763 m ahead (the
trainset is `reversed`, so its velocity is negative; placed with a velocity below 1 the vehicle with the driver starts
with the independent brake full on, which the AI wants there anyway; the second EU07, with nobody in it, starts
released). `eu07x2_td_control_coupled_red_signal` runs two EU07 coupled by control (flag 7) from 90 km/h,
`eu07_td_loop_red_signal_moving` one EU07. The AI used to brake the two with the independent brake of the occupied one,
which leaves the other unbraked (eu07/maszyna#733): with 4 bar in the cylinders they slowed at 0.33-0.37 m/s2 against
0.62 of one EU07 and passed the signal at 31 km/h. With the train brake they stop after 756 m, one EU07 after 758 m.
`eu07x2_td_reverse_cold_start` is the reversing case of #733 with the two EU07 (fragment `td_switch_run_through.scn`):
they stand cold on track 1 of Stacja1, leave through zwr02, stop before the memory cell at stop at z 1500, change
direction (the AI moves into the other cab) and back onto track 1. They move off with the control reservoirs of their
distributors at 3.0-3.5 bar, and a service application of the train brake doesn't brake them until the pipe drops below
that: braked with the train brake from the start they passed the cell at 34 km/h. Keeping the independent brake while a
control reservoir is short, they stop before the cell (the run is staging's up to 334 s) and, with the train brake once
the reservoirs are charged, in front of `stacja1_p` after reversing; on staging, braked with the independent brake of
the occupied EU07 all the way, they passed `stacja1_p` at stop at 23 km/h.
`eu04x2_td_control_coupled_red_signal` runs two EU04, from 60 km/h. Their Westinghouse valves have no control reservoir:
they go by the auxiliary one, which follows the pipe down as the brake applies. Taken for a reservoir not charged yet, it
made the AI stop at the first stage and go over to the independent brake of the occupied EU04 (from 0 to full at 10 km/h,
the pipe at 4.1 bar). The case checks that the independent brake stays as it is while the train brake is applied, not
only that the pair stops: it stops in front of the signal either way.

`eu07_coaches_td_timetable` is the timetable case with the EU07 and three coaches, a train that brakes with the train
brake, beside the light EU07 and the SN61 alone, which brake with the independent brake. The `*_td_downgrade_w4_signal`
cases (fragment `td_downgrade_w4_signal.scn`, timetable `td_downgrade.txt`) run on a line the fragment adds beside the
tracks of td.scn, at x = -3000: 300 m level, then 3000 m down a gradient of 20 per mille, under an overhead wire fed
by a substation of its own (`gr_pwr`; the wire on the section `pwr01` of td.scn gave the EU07 no voltage). The train
starts on the level at the W4 of Gora, stops at the W4 of Dol 1500 m down the gradient, leaves at 10:38 and stops before
`gr_sem`, a signal at stop 1100 m further down (a memory cell with `SetVelocity 0 0` and the event that reads it, no
model), about 1590 m and 2690 m from the start. The three trains are the light EU07, the SN61 alone and the EU07 with
three coaches.

`e6actad_genset_td_timetable` (fragment `td_timetable_genset.scn`) is the timetable run of a dual-mode vehicle on its
genset (eu07/maszyna#536): an E6ACTad, the Dragon 2 "last mile" with a 520 kW diesel generator set. The game data has no
genset for it yet, so the case makes its own E6ACTad (`vehicle_variants`, `{{variant_g6}}`): the `.mmd` of `e6actad`, and
as its `.fiz` the `e6acta.fiz.inc` that `e6actad.fiz` includes (`fiz_from`), with `GensetStart=Manual` added to the
`Cntrl.` line and `GensetPower=520 GensetVoltage=3000 GensetIdleRPM=700 GensetMaxRPM=1800 GensetStartTime=8
GensetSpinUpTime=3 GensetPmaxRatio=0.85` to the `Power:` line. `event0` of the start track gives the standing vehicle, once,
`PutValues` `MainSwitch 0`, `TractionMode 1` (the selector on the genset) and `GensetSwitch 1`, a second apart, as the
vehicle holds one command at a time. The AI leaves a genset selected by the scenery alone: it closes the line breaker once the genset runs
and drives the timetable on it, at most 520 kW x 0.85 = 442 kW at the wheels (`traction_power`).
`e6actad_catenary_td_timetable` is the same variant without the events: it stays on the catenary and takes several
times that, which shows the check tells the two apart.
`e6actad_genset_out_of_fuel` is the genset run with a tank of 1 l on the genset (`GensetFuelCapacity=1` added to the
`Power:` line). The genset runs dry some 25 s after the train leaves, about 200 m out, at full power: the log says
`Genset of <vehicle>: out of fuel`, the genset stops, the line breaker opens on the falling voltage and from 300 m on
the train takes no traction force (`traction` `at_most` 0). The AI doesn't know why it lost the power (stage 3 of
#536): it coasts on, and on 2026-12-03 it rolled past Przystanek at 20 km/h without braking, so the case doesn't
check where the train ends.
Its `.mmd` is the `e6acta.mmd.inc` that `e6actad.mmd` includes (`mmd_from`), with `(p1)` replaced by `e6actad` and the
sounds of a genset (`genset:`, `gensetinc:`, `gensetignition:`, `gensetshutdown:`, samples of the BR285's MTU engines)
put before `endsounds` (`mmd_replace`). The test mode plays no sound, so the case checks only that they load.
`e6actad_genset_takeover` (fragment `td_genset_takeover.scn`) is the AI taking the genset by itself: the same E6ACTad, with
three coaches, stands past the end of the overhead wire with nobody switching it. It waits for the voltage, goes over to
the genset, drives 1600 m to a signal at stop under a wire and goes back to the catenary there. Its vehicle has the keys of it,
`GensetHeating=Yes` (`Power:`) and `GensetTakeover=Yes` (`AI:`). `e6actad_genset_takeover_heating` is the same with a genset
of 100 kW, of which the heating of the coaches takes 80: the AI switches the heating off to get the train away.
In `e6actad_genset_selected` the scenery puts the traction selector on the genset (`start_event` of the fragment) and nobody
starts it: the AI does. In `e6actad_genset_powerless_section` the line before the wire is marked to be run with the
pantographs down (`no_power` of the fragment): on the genset the AI keeps the power on there.
`e6actad_shunt_drive_left_on` (fragment `td_timetable_shuntdrive.scn`) and `e6actad_traction_cut_zero` are the E6ACTad on the
timetable of td.scn with the cut-offs of the traction over a speed: with the shunting mode (`ShuntVmax`) left on, which the AI
switches off, and with a traction which comes back only after a controller at zero (`TractionCutZero`), which the AI sees to.

`td_camera_not_closed`: a camera of the scenery with no `endcamera`. It takes the rest of the file, the log tells so, and the run
ends with an error, as there's no vehicle to test. The loading used to hang there, which ends the case with `wall_timeout`.

### Heavy trains

The heavy train cases (#187, #199, #263, #265) run on lines of their own beside the tracks of td.scn, at x = -3000, as
the `*_td_downgrade_w4_signal` cases of #479 do: 100 m tracks, an overhead wire fed by a substation of its own (none for
the diesel case) and signals at stop that are a memory cell with `SetVelocity 0 0` and the event that reads it, with no
model. Each train starts on a level stretch long enough for the whole consist, with its head 10 m before the W4 of Gora,
which is where the distances in the checks start from. A freight train leaves a station of its timetable as soon as it
stands there (`IsCargoTrain` in `TController`), so the freight trains leave Gora at once, not at 10:35. The checks that
look for a train that comes to a stand use the vehicle speed (`keeps_moving`), as the wheels of a heavy train starting
on poor rails spin while it stands; `starts_again` checks a start from a signal that clears at a given time, and how far
the train rolls back meanwhile.

| case | fragment | train | what it shows |
| --- | --- | --- | --- |
| `et41_coal_td_downgrade_restriction` | `td_downgrade_restriction.scn`: 600 m level, 3500 m down 20 per mille, 20 km/h from 1500 to 1900 m down, the signal 3000 m down | ET41, 25 coal wagons 412W with 40 t each, G (about 1670 t) | since `physics.fixedstep` (#654) fails with the fixed seed: dips to 4.4 km/h in the restriction, then stops at the signal (3085 m). With 52 other seeds it stays at 10.4 km/h or more in 50 and dips to 7.3 and 0.2 km/h in two; the cause of the dips isn't known |
| `et22_764_td_downgrade_restriction` | the same | ET22, 20 heavy wagons 764 with 84 t each (about 2650 t) | `xfail`: dips to 8.5 km/h in the 20 km/h restriction (below the 10 km/h #263 counts as a defect); it doesn't stop |
| `st43_steel_td_downgrade12_long` | `td_downgrade12_long.scn`: 900 m level, 6500 m down 12 per mille, no wire, the signal 6000 m down | ST43, 45 coil wagons 425S, G | passes: holds 35-37.5 km/h of the 40 all the way down, never below 20 km/h, stops at the signal |
| `et41_coal_td_upgrade_start` | `td_upgrade_signal_start.scn`: 600 m level, 2500 m up 10 per mille, a signal 1000 m up that clears at 10:42, another 2300 m up | the ET41 with 25 coal wagons | passes: stops at the first signal with the whole train on the gradient, moves off 4.7 s after it clears, 10 km/h after 52 s, rolls back 0.04 m |
| `eu07a_coaches_td_upgrade_long` | `td_upgrade_long.scn`: 600 m level, 5500 m up 10 per mille, the signal 5300 m up | EU07A (303E), 8 coaches (about 360 t), passenger timetable at 80 km/h | passes: 80 km/h at 1430 m, never below 73.8 km/h on the climb |
| `et41_coal_td_slippery_start` | `td_level_signal.scn`: 2100 m level, the signal 1000 m ahead | ET41, 25 coal wagons with 60 t each (about 2170 t), `friction 0.3` | passes with the fix of this branch: gets going and stops at the signal (1082 m, at 416 s); before it, 395 slips in 1500 s and 75 m |
| `eu07_coaches_td_signal_no_voltage` | `td_level_signal_no_voltage.scn`: 2600 m level, the wire loses its voltage for good 600 m from the start, the signal 1600 m from it | EU07, 3 coaches | passes: brakes with the line breaker open and stops at the signal (1589 m); before, the driver left the brakes alone without the line breaker, passed the signal and ran off the end of the line at 25 km/h |
| `et22_coal_td_downgrade_no_voltage` | `td_downgrade_no_voltage.scn`: 600 m level, then 14 km down 5 per mille, the wire loses its voltage for good 1000 m down, the signal 13 km down | ET22, 25 loaded coal wagons (413S) | passes: keeps the brake on once less than 6 bar are left in the main reservoir and stands after 8180 m, at 633 s; before, the driver braked and let go until the air was gone, and the train passed the signal and ran off the end of the line at 81 km/h |
| `et22_coal_td_downgrade_no_voltage_lod` | the same | the same, with `physics.lod 5000`: far from the camera only after the voltage went | passes: as with it off, stands on the way, after 7610 m at 601 s; before, the train went kinematically without the voltage, using no air, and stood only at the signal (13086 m) |
| `et22_coal_td_downgrade_no_voltage_lod_running` | the same | the same, with `physics.lod 500`: going kinematically when the voltage goes | passes: goes by its forces again 10 s after the voltage went and stands on the way, after 7736 m at 600 s; before, it ran on under the dead wire with its power on, to the signal (13066 m) |

What the AI still does with heavy trains, without a case that fails on it:

- On a steep descent into a restriction a heavy G train holds the speed by applying and releasing the train brake in
  turn. Its brake takes 10-15 s to release, so it falls well below the limit before the brake lets go: 10.5-12 km/h
  for the ET41 with coal wagons, 8.5 km/h for the ET22 with the 764 wagons (the `xfail` above), in a 20 km/h
  restriction. #263 reported this train stopping before the restriction in 10 of 12 runs; on staging it no longer
  does, also with `friction 0.5` and with the wagons fully loaded.
- Starting uphill, a heavy train pulls against its train brake while the brake releases (#265): in
  `et41_coal_td_upgrade_start` about 13 s at about 200 kN with the head moving by the slack of the couplers alone. It
  starts at full power, without taking up the slack first.
- The AI doesn't know the adhesion of the rails: it plans braking with `Global.FrictionWeatherFactor` alone, and the
  result of its running brake test (`adjust_desired_speed_for_braking_test`) is shown in the debug panel only. It sands
  ahead of a slip only at a high motor current, and, since the fix of `et41_coal_td_slippery_start`, through the rest of
  a start that has slipped (`control_wheelslip()`); not before a hard brake, nor before the first slip of a start.

The `test_mode_*` cases show the ends of the test mode: `test_mode_pass` (exit 0, the pass
event), `test_mode_signal_passed_at_danger` (exit 11), `test_mode_timeout` (exit 12, from
`test.timeout`), `test_mode_standstill` (exit 13, from `test.standstill`) and
`test_mode_wall_timeout` (exit 12 from the real time watchdog, which ends it while it loads).
`test_mode_standstill_traffic` (fragment `td_traffic.scn`) has a train under test standing on
track 2 of Stacja1 and AI traffic, `traffic_{{vehicle}}`, leaving track 1 on the timetable: the
standstill of 100 s ends the test although the traffic runs on (counting every vehicle, it runs
into the test timeout).
`test_mode_pass_while_moving` reports the pass from `event2` of `tor1k` (the direction the train runs), as the train runs onto
it, with `test.no_movement_before_pass no`, so the test ends with the train still moving.
`test_mode_standing_1m_past_signal` and `test_mode_standing_4m_past_signal` (fragment `td_past_red_signal.scn`) set
the td/rozklad train at a stand with its head 1 m and 4 m past the exit signal at stop (the memory cell of the
signal is 51 m into `tor1k`). The driver finds the signal behind the head at its first look ahead, 13.6 s in, and a
standing train passes nothing, so both run into their timeout. When a signal found up to 5 m behind the head
still counted as one the head had ahead, standing or not, both ended as signals passed at danger at 13.6 s (a
train set 6 m or 20 m past didn't). Starting at 0 km/h the driver doesn't wake up within the case, so they start at
0.1 km/h, as `td_red_signal.scn` does.

The `en57_2000_automatic_coupler_*` cases (issue #86) share `td_automatic_coupler_hit.scn`: an
EN57-2000 unit without a driver runs at `vars.velocity` km/h into a standing one, from
`35.6 - vars.offset` m behind it, with `crashdamage yes` in `ini`. At 50 km/h the automatic
couplers mustn't catch and the log has to show the collision and the derailment; at 4 km/h they
couple and neither shows up: the black box has to have the last car of the standing unit,
`{{vehicle}}_rb`, and the first of the rolling one, `{{vehicle}}_hit_ra`, coupled (the simulator
writes nothing to the log when couplers catch). Nothing reports a result, so both end on the 60 s
test timeout.

`et21_td_no_wire_reports` (issue #421, fragment `td_no_wire.scn`) adds a 200 m track of its own,
with no overhead wire, 400 m off the line of td.scn (every track of td.scn is under the wire), with
an ET21 and its AI driver on it. The pantographs go up and find no wire, so the locomotive can't
start: the driver has to say so in the log, once, naming the locomotive and where it stands, and
not mistake it for a wire without voltage. It ends on the standstill.

`td_track_name_section`: a track whose name has its isolated section after an `@` keeps the name before it, on which the trainset of
the case is put.

`eu07_td_catenary_entries` (fragment `td_catenary_entries.scn`) is its opposite under the wires of the catenary: 1 km of
track of its own, 400 m off the line of td.scn, under a chain of 21 suspensions given by their points (`node ... suspension`
and `node ... chain` entries, not `traction` nodes), with no power source of the chain's name, so that the chain is at its
nominal voltage. An EU07 with an AI driver stands on it, shunting, and a shunting signal (ShuntVelocity 20) lets it go: the
log has to show the catenary linked, the pantographs must find the wire, and the locomotive has to take power and start.
`eu07_td_catenary_entries_planet` is the same with `world.planet yes`, where the catenary was once left out and the locomotive
waited for the voltage for good.

The `eu07_td_off_track_*` cases run with `physics.derailment new`, where a derailed vehicle leaves the track and
moves on the ground by itself (`vehicle/derailmotion.h`); they check what the black box records of it with
`leaves_track`, and the log has a line of each vehicle off the track every second (`derailment: ... off the track`).
`td_off_track.scn` keeps an EU07 with an AI driver standing on track 1 of Stacja1 to log its physics, and has the train
of the case, without a driver, run at `vars.velocity` km/h from `vars.offset` m past point 1 of `vars.track`:
`eu07_td_off_track_buckle_fast` (133 km/h, `tdo_n222` buckled 600 mm over 8 m from the start with the `buckle`
keyword of the track) and `eu07_td_off_track_overturn` (190 km/h, over the overturning speed of the R 600 m curve)
from `tdo_n157`, `eu07_td_off_track_end` off the end of a track of its own (`vars.track_nodes`).
`eu07_td_off_track_buckle` is `td_buckle_event.scn` with an EU07 and three coaches on the timetable, at the 31-33 km/h
of the AI. The `eu07_td_off_track_curve_*` cases have an EU07 overturn at 150 km/h on a track of R 300 m of their own,
on level ground, on an embankment 4 m high and in a cutting, made of triangle strips in the fragment
(`td_off_track_curve_*.scn`, written by `make_off_track_curves.py`: a curve of R 300 m from (-300, 400) about the
centre (-600, 400), the cross section swept along it every 0.03 rad; the banks of the cutting rise 4 m at 1:1.5, then
on at 1:5).

`eu07_td_off_track_end_scenery_told` is `eu07_td_off_track_end` with the memory cell and the events of a derailment
declared in `vars.track_nodes` (see *A derailment, for the scenery*): the event `<vehicle>:derailed` of the locomotive
checks the cell `<vehicle>:derailed` of the locomotive and marks a cell of the case, which the log shows with both cells. `eu07_td_buckle_derails_ends_test` is `eu07_td_buckle_derails` with
`test.fail_on_derailment yes`: the derailment of the EU07 under test ends the run with `derailment`. The runner's
summary tells the derailment of the train under test after the case, from the verdict line.

The `eu07_td_overspeed_bad_limit*` cases (fragment `td_overspeed_bad_limit.scn`) have that curve with a speed limit of
140 km/h, which it doesn't take (the EU07 overturns in it at about 108 km/h), and a straight track of 900 m on from it:
a defect of the data, as `physics.trackcheck` finds on some tracks of the bundled sceneries. With
`physics.derailment.trustlimits` (the default `yes`) the limit is trusted up to 1.1 times it and 5 km/h,
159 km/h: an EU07 without a driver at 140 km/h stays on the rails and the log names the track once
(`derailment monitor: data: ...`) in `eu07_td_overspeed_bad_limit`; at 175 km/h it overturns
(`eu07_td_overspeed_bad_limit_fast`), and so it does at 140 km/h with `physics.derailment.trustlimits no`
(`eu07_td_overspeed_bad_limit_untrusted`).

`td_derailed_at_once`: two points of road traffic (`node ... spawn`) put an SM42 each on a road, where it derails at once, before
the black box looks at it for the first time (it does once a second). The black box has to have both vehicles and their
derailments. The cars of such points come with `test.roadtraffic yes` only when the case runs without the assets.

`eu07_td_push_shp_magnet` (fragment `td_shp_magnet.scn`, eu07/maszyna#592): an EU07 pushes three coaches over an SHP magnet
on the open line, no signal in sight. The cab signal has to come on as the locomotive gets to the magnet, after 283 m; before,
it did as the first coach got there, after 206 m.

`td_terrain_file_kind`: a `terrain` directive which names a file that is none of `.txtf`, `.btf` and `.sbt`. The log has to tell that it's
left out. It needs the assets: a run without them reads no terrain file.

`eu07_td_cold_connect` (fragment `td_cold_connect.scn`) has an EU07 with a hand brake
(`4E-ZEZ_GREY`; the plain `4e` has none) standing cold on track 1 of Stacja1 (trainset velocity 0,
so it starts with the hand brake on) and two coaches standing 45 m ahead of it. Its driver sleeps
until `event0` of its track gives it, once, `Shunt -1 3`: start the engine, couple to the consist
ahead (Connect, the first order it drives under), go on shunting. It passes when the first coach,
pushed, runs onto `tor1k` (`eventall2`), with the train still moving, and the black box has the
locomotive coupled to the coaches (it couples about 70 s after the start). A driver that leaves its
hand brake on under Connect pulls against it for good and the case ends as a standstill after 300 s.

The `eu07_td_buckle_*` cases (fragment `td_buckle_event.scn`) run the timetable train of
`td_timetable.scn` and buckle the curve `tdo_n222`, about 950 m ahead of it, with a `trackbuckle`
event of `vars.amplitude` at 10:35. Both have `physics.derailment new` in `ini`: the default,
`monitor`, leaves the decision to the legacy draw and only logs what the criteria would do
(`derailment monitor: ... overturned at 46 km/h on track tdo_n222`), so the train runs on to
Przystanek whatever the buckle. With 600 mm over a main lobe of 8 m the locomotive overturns on
the buckle at 46 km/h, 1036 m from the start (`Bad driving: ... derailed on buckled track`); with
30 mm it keeps on the rails and stops at Przystanek after 1400 m.

`sm42_td_shunt_velocity_stop` (fragment `td_shunt_velocity_stop.scn`, script `td_shunt_velocity_stop.lua`) runs an SM42 on a
line of its own beside td.scn, at x = -3000, with no signal. The script tells it to go, 60 s later, at 40 km/h, to stand
(`ShuntVelocity 0 0`) and 80 s after that to go on: it has to stop within some 100 m and to stand until then. Before the fix it
drove on.

`sm42_td_couple_past_shunt_signal` (fragment `td_couple_past_shunt_signal.scn`) has an SM42 on a line of its own beside td.scn,
at x = -3000, told to couple to two coaches past a shunting signal which lets it go, with a signal at stop past them and one
behind it which lets trains go the other way. Before the fix it turned there and back every 4 s where it stood.
In `sm42_td_shunt_vehicles_past_signal` it is told to shunt, and the coaches stand a few metres past the shunting signal: it has
to stop before the signal, turn round and go the other way, and not to stand there for good.

`sm42_td_shunt_past_w4`, `sm42_td_shunt_at_w4`, `sm42_td_shunt_to_w4` and `sm42_td_shunt_next_w4` (fragment
`td_shunt_w4.scn`) have an SM42 with two coaches on a line of its own beside td.scn, at x = -3000, with a timetable from the
station whose W4 is there, minutes before the departure. Told to leave the coaches (`Shunt 0 0`) 500 m before the W4 (`past`)
or standing at it (`at`), the engine has to go by the shunting signals past the W4, up to one at stop; before the fix the W4
made it a train again, and it waited for the departure. Told nothing (`to`), the train comes to the W4 by the shunting
signal, becomes a train there and waits. In `sm42_td_shunt_next_w4` the engine, told to leave the coaches, is let go by a
signal for trains, and then by a shunting signal to the W4 of the next station: it has to stop there and wait, as the order
given at the first station ended with the run as a train.

`eu07_td_vehicle_without_length` puts an EU07 whose definition gives no length (`Dimensions:` without `L`, as when the
`.fiz` can't find the file it includes) on a track of td.scn with an `eventall0` which runs 3 s later. The vehicle is left
out with an error in the log, and launches no event. Before the fix it was put on the track, launched the event and was
deleted, and the event ran with a vehicle which was gone. The physicslog is off, as the runner ends a case with one at the
first `Bad vehicle` in the log.

`sm42_td_uncouple_past_signal` (fragment `td_uncouple_past_signal.scn`) is the uncoupling of the SM42 at Debica on
L053 poranek (step 10 of `deb_sm42_stat`) on td.scn. An SM42 with no timetable stands turned at the far end of `tor1k`,
three wagons loaded with gravel (51 m of train) behind it towards the exit signal `stacja1_j`, which stays at stop (no
route). `tdo_n1734`, the track behind `tor1k`, is closed (`trackvel 0`) from the start. `event0` of `tor1k` gives the
driver `Shunt -1 0`: it pulls the wagons back for 47 m and stops in front of the closed track, with the far end of the
last wagon 2 m past the signal's memory cell (the `distance` check keeps it 0-4 m past). The pull leaves the screw
coupler stretched, 0.019 m apart at the buffers, and a screw coupler is let go only with the buffers pressed together
(under 0.01 m). At the first stand `event0` gives `Shunt 0 0`: brake the wagons, change direction, push the buffers in,
uncouple. After the direction change the driver counts `stacja1_j` as passed at its first move, so its speed is capped
at 0. The driver used to work the brake releaser only while it wanted to speed up, so the locomotive stayed braked by
the wagons' brake application and never closed the gap: no `uncoupled` in the log, and the case ran into its timeout.
Now the locomotive is released, eases into the wagons and uncouples within a second. The wagons are loaded so that the
stop leaves the gap above 0.01 m: with a coach and an empty wagon the buffers came to rest 0.009 m apart and the
coupler let go at once.

`6dg_td_uncouple_braked` is the same with a 6Dg, whose locomotive brake is a part of its master controller
(`IntegratedLocBrake=yes`), and with the order 5 s after the stop (`vars.delay`), when the driver has already put that brake
on, as at Baltyk Glowny in `baltyk_skm1`. The AI took the controller off braking to push the buffers in, but the lever of the
locomotive brake still stood at full, and for that the controller was put back to braking at once: the 6Dg stood braked for
good, 0.023 m from its wagons, and the station with it. Ordered at the stop it uncoupled before the brake came on.

The `*_td_crew_*` cases (eu07/maszyna#510, fragment `td_crew.scn`) are about the crew command of a
`putvalues` event, `Crew:<vehicle> <cab> <flags>`: cab 1 or -1 puts an AI driver in cab A or B of
the vehicle named, 0 takes its AI driver off. The vehicle is named in the text, so the events are
set off by event launchers, at an hour or with a delay; `vars.trainsets` are the vehicles and
`vars.crew` the events of the case:

- `eu07_td_crew_add`: an EU07 standing cold with nobody in it gets a driver in cab A 20 s after
  the start. A driver put in a standing vehicle waits for orders, as the one of a standing
  trainset does, so `event0` of its track gives the order to go (`Shunt -1 0`), once: the driver
  starts the locomotive and leaves through the exit signal, whose aspect makes it a train run.
  `eu07_td_crew_add_rear` is the same with cab B: the locomotive leaves the other way, its rear
  end leading (`moves`, from the black box).
- `eu07_td_crew_remove`: the EU07 of `eu07_td_timetable` loses its driver at 10:36, on the run at
  59 km/h. It is left with the power off and the brake valve in the emergency position: it
  stands 16 s and 168 m later and doesn't move in the 164 s to the end (`stops_driverless`; the
  physicslog ends when the driver goes). `en57_td_crew_remove` (driven from the head car, the
  motors in the middle one), `vectron_td_crew_remove` (induction motors and an integrated handle)
  and `sm42_td_crew_remove` (diesel) are the same with other vehicles.
- `eu07_td_crew_swap`: the driver waiting at Stacja1 is taken off after 20 s, which leaves the
  locomotive braked, and a new one put in 20 s later, who gets the order to go, releases the
  brakes and leaves.
- `golf_td_crew_swap`: a car running along the road `d3` at 50 km/h loses its driver, which
  leaves it with its own brake applied in full: it stands 3 s and 17 m later. A road vehicle has
  no cab to tell by and takes a driver all the same: the new one, put in 40 s later, drives on
  along the road, at up to 100 km/h, having no timetable to cap the speed as the first one had
  (the trainset's `50`).
- `eu07_td_crew_refused`: the run of `eu07_td_timetable` with crew events which must be refused,
  at the start and again on the run: a second driver for the locomotive, a driver for a coach
  (no cab), a cab which is none of 1, -1, 0, a driver taken off a coach which has none, and a
  vehicle the scenery lacks. Each leaves its line in the log and the train runs its timetable to
  the stop at Przystanek as it does without them.
- `en57_td_crew_parted`: an EN57-2000 unit with an AI driver and no timetable stands on track 1,
  another one with nobody in it runs into its rear at 100 km/h (`crashdamage yes`). The hit
  breaks the coupler between the middle and the rear car (`parts`, at 2 s), which leaves the rear
  car with the driver in charge of it. The driver taken off at 10:35 had all three cars in charge,
  the parted one too, and none of them keeps it (the log line `the driver was in charge of 3
  vehicles`; the cars still coupled to the head car are two).

A vehicle with a user in it is left alone by the command, which the test mode can't show: nobody
sits in a vehicle there.

`td_junction_unknown_words`: a junction of roads with a word for the colour of its markings and one for its median there aren't.
The log has to tell of both.

`golf_td_signal_beyond_crossroads` (fragment `td_road_signal_beyond_crossroads.scn`, eu07/maszyna#588): a Golf runs to a signal
at stop 38 m past crossroads, read by an event of the road before them. It has to stop at the signal; it used to stop before
the crossroads, 50 m short. In `golf_td_signal_before_crossroads` the signal stands at the corner before them, 9 m to the side
of the road, and the car has to stop before the crossroads. In `golf_td_signal_behind_crossroads` (fragment
`td_road_signal_behind_crossroads.scn`) the car runs away from the crossroads and the signal is on the road before them, behind
the car: it has to keep its speed.

`berliet_td_bus_bay_queue` (fragment `td_bus_bay.scn`): two buses and a queue at a bay beside a road with room for one bus. The first
bus stands in the bay for 60 s and goes on, the second waits for it on the lane, and the cars of a spawn point held up behind it
stay on the road, though they stand there longer than the 15 s after which such a car is taken off. `berliet_td_bus_bay_second` is the
same seen from the second bus, which has 60 s of its own in the bay. In `berliet_td_bus_bay_short` (fragment `td_bus_bay_short.scn`) the
bay is the shortest one the buses drive into; a bus used to stand there for good.
`snapshot_td_bus_bay_ahead` and `snapshot_td_bus_bay_standing` save two buses on their way to that bay, and one in it with the other
waiting. `snapshot_td_bus_bay_time` saves the first bus in the middle of its time in the bay, which has to end after the load when it
would have, and `snapshot_td_bus_bay_gap` the bus of `golf_td_bus_bay_slowed` as it waits for a gap in the traffic slowed down for it.
`snapshot_td_junction_order` saves the car of `golf_td_junction_way` ahead of the junction.
`golf_td_bus_bay_slowed` (fragment `td_bus_bay_slowed.scn`): cars with no gap between them pass a bay while the bus waits to come
back to the lane, so they are slowed down to 20 km/h there. The car under test has to drive on at the speed of the road past the bay,
with another bay ahead of it; the cars used to keep to 20 km/h.

`golf_td_turn_to_signal` (fragment `td_road_turn_signal.scn`): a Golf turns out of a road from the side at crossroads whose main
road is 40 m long, on a way of about 23 m, and has to stop at the signal at stop past them. The AI used to measure the crossroads
by the way the last vehicle over them took, so the car stopped 11 m past the signal. `golf_td_start_on_crossroads` starts
the car on those crossroads, on its way out of the road from the side: the AI looks at the road ahead from there. The game used to
close when it did.

`golf_td_junction_way` and `golf_td_junction_way_planet` (fragment `td_road_junction_way.scn`): a Golf runs straight on over a
junction of roads made of lanes (`node ... road`, `node ... junction`), on the plane and with `world.planet yes`. On the planet the
ways through the junction were once laid far from the roads.

`eu07_td_hauls_dead_vectron` is the timetable run with a dead locomotive in the train: behind the EU07 a
Vectron with nobody in it, coupled with the hook and the brake hose alone (the EU07's coupling `3`) and
prepared for hauling, the parameter `H` after its own coupling (`0.H`: the pullee mode of
MaSzyna-EU07/maszyna#64). The checks are those of the timetable cases; the train takes 300 s to
Przystanek and on (20 km/h after 79 s, the stop after 220 s and 1405 m). Without the `H` the Vectron,
which applies the emergency brake while none of its cabs is active, empties the brake pipe of the train
in two seconds, both locomotives stand with their brake cylinders full and the train never moves.
`eu07_td_hauls_dead_vectron_cold` (fragment `td_cold_timetable.scn`) is the same train from a cold start:
trainset velocity 0, so both locomotives stand braked (brake pipe at 3.5 bar, batteries off, the spring
brake of the Vectron switched on), and `event0` of the track gives the driver `Obey_train`, once. The EU07
starts up, charges the brake pipe and leaves on time (the stop after 209 s and 1393 m); without the `H`
the pipe stays below 1 bar and the case ends as a standstill after 300 s.

`eu07_td_two_signals_behind` (fragment `td_signals_behind.scn`, eu07/maszyna#587): a shunting EU07 runs past two shunting
signals of the opposite direction on one track, the nearer at proceed, the farther at stop and first in the events of the
track, to a signal at stop. It has to change direction and back; it used to stand there for good.

`eu07_td_leaked_pipe_start` and `sm42_td_leaked_pipe_start` (fragment `td_leaked_pipe.scn`) are an EU07 and an SM42,
both with the FV4a handle and the LSt valve, with three coaches, standing cold as in `td_cold_timetable.scn`, but the
order to run as a train comes only at 10:44 (`vars.order_time`), 10 minutes in. Until then nothing feeds the brake
pipe, which is empty after 30 s, far below the 2.75 bar under which the FV4a of an LSt locomotive is cut off the main
reservoir (`lock_old` in `MainValveSupply`). The AI lifts that with the brake releaser, which it works while the pipe
is under 3 bar (`brake_releaser::decide`): both charge the pipe, leave (20 km/h after 661 s and 655 s) and stop at
Przystanek after 1392 m. `test.standstill 900` keeps the standing from ending the test, and the cases end at 820 s,
after the stop and before the next leg.

`6dg_td_turn_back_moving` (fragment `td_turn_back_moving.scn`) is a 6Dg with three loaded wagons told to change direction on
the move, twice, as in `baltyk_skm1`. Each time the AI stops with an emergency application, which empties the brake pipe and
locks it (`LPOn`). The 6Dg has no button for that, only its handle in the charging position unlocks the pipe
(`HandlePipeUnlockPos=-0.5`). The first charge leaves the control reservoirs a little over 5 bar, and after the second stop the AI
took that for a charge already done: it put the handle back at once and stood for good, the pipe at 0.1 bar. Now the handle
stays there till the pipe is unlocked.

`et22_coal_td_bank_engine` (eu07/maszyna#49): a second ET22 couples to a coal train on a gradient of 10 per mille and helps
to push it from one signal to the next, where it comes off. `snapshot_td_bank_engine` takes a simulation snapshot while it
pushes: its driver has to go on banking in the simulation loaded from it.

`eu07_coaches_td_bank_standing_wagons` (fragment `td_bank_standing_wagons.scn`, eu07/maszyna#589): an EU07 couples to three
coaches and pushes them on under `Bank` to two wagons standing on the line. It stops 44 m in front of them, after 886 m; with the
distances left of the coupling it ran into them, after 928 m.

`eu07_td_reinspect_brakes_after_coupling` (fragment `td_reinspect_brakes.scn`, eu07/maszyna#350 and #282) is about the
wagon inspector of the AI (`TController::AutoRewident()`) on a train formed by coupling. An EU07 stands cold on the line
from Stacja1 (`koniec`) and a cut stands 45 m ahead of it, braked, with nobody in it: 16 coaches with P alone (BDhpumn)
and next to the locomotive 8 empty wagons with G and P (401W), 541 m of wagons. `event0` of the locomotive's track gives
the driver `Shunt -3 3`, once: couple to the cut with the coupler and the brake hose and run it on as a train
(`Obey_train`), waiting for the way, which `event2` of `tdo_n231`, in front of the cut, gives as a `SetVelocity 40 40`
(no signal of the line is in sight). Over 500 m of wagons make it a train on G (Cw-1 §19.1), where the brake of a wagon
without G is cut out (§19.9). The inspector looks at the train as the AI couples, at 4 km/h (t=69 s), too fast for it to
cut a brake out, and leaves that for the next standstill: `reinspect_brakes()` cuts the 16 coaches out as the train stands
a moment later, its brakes applied by the empty pipe of the cut. Neither the physicslog nor the black box has the brakes
of the wagons, so the case tells by how the train brakes: `event2` of `tdo_n240` takes the driver off at 38 km/h, which
leaves the brake valve in the emergency position, and braked by the locomotive and the 8 wagons alone the train stops 29 s
and 211 m later, a mean deceleration of 0.27 m/s² (`stops_driverless` with `max_deceleration` 0.40). With every brake
working it stops at 0.57 m/s², 99 m: that is `eu07_td_reinspect_brakes_legacy_inspector`, the same run with the inspector
of the earlier releases (`ai.brakesetting.cw1 no`), which cuts no brake out, and also what a build whose
`reinspect_brakes()` does nothing gives for the first case, which then fails. The test passes 150 s after the driver goes.

The `*_section*` and `*_converter_interlock*` cases are about the line breaker closed ahead of the pantographs
(`PantRequiresMain=Yes` in `Cntrl.`, MaSzyna-EU07/maszyna#272) and the line contactors that wait for the
converter of their own vehicle (`LineContactorsInterlock=Converter`, #276), driven by the AI on the timetable
run of td.scn. The overhead wire of td.scn is changed with `replace`: one span of it, 61 m some 400 m from
the start (`0.7764 5.845 1561.2417` onwards, over the way out of Stacja1, which the train runs under power at
50-55 km/h), gets no supply and 0 V (`traction none 0`), and in `ep05_td_section_insulator` the span before
it is split around a section insulator 1 m long (`traction * 0`, as sceneries hang insulators). The EP05 has
`PantRequiresMain=Yes` in the game's data; the ET42 has no `LineContactorsInterlock` yet (SVN data of #276),
so those cases run variants of the vehicles made for the run (`vehicle_variants`).

- `ep05_td_timetable`: the EP05 on the plain timetable run, the reference: 20 km/h after 73 s, the stop
  after 205 s and 1400 m.
- `ep05_td_dead_section`: the EP05 runs into the span without voltage under power, nothing on the track
  telling its driver to coast. The traction force drops to nothing at once and the AI puts the master
  controller to 0; the line breaker stays closed (the log
  says the vehicle lost power for 4.05 s, which it says only while the line breaker is closed). Behind the
  section the AI takes power again (535 m, 36 kN by 595 m) and stops at Przystanek (1399 m).
- `ep05_td_neutral_section`: the same with the track under that span, `koniec`, marked as one to coast
  through (`overhead 0`, which `track_events` adds as it adds events): the AI puts the master controller to
  0 as the locomotive runs onto it, 25 m ahead of the dead wire, and takes power again behind it.
- `eu07_td_dead_section`: the old behaviour for reference, an EU07 (pantographs first) into the same span:
  its line breaker opens after 0.2 s (`lost power for 0.21 sec`, no longer), and behind the section the AI
  closes it again and takes power (493 m).
- `ep05_td_section_insulator`: the EP05 runs under the insulator under power at 50 km/h. The pantograph is
  without voltage for some 0.07 s, which the vehicle bridges by holding the last voltage for 0.2 s
  (`TDynamicObject::Update`): the traction force stays between 50 and 58 kN past it and nothing is logged.
  Without the hold the undervoltage relay of a `PantRequiresMain` vehicle would open the line contactors,
  which close again only with the master controller back at its first position. With the insulator 15 m long
  instead (a trial run) the vehicle does lose power there (logged, the force drops to 0), which shows the
  pantograph runs under the piece of wire.
- `et42_td_converter_interlock_cold`: an ET42 with `LineContactorsInterlock=Converter` in both sections
  stands cold (`td_cold_timetable.scn`) and is ordered to run the timetable: the AI starts the converters,
  leaves (20 km/h after 74 s) and stops at Przystanek (1393 m). It and `et42_td_converter_interlock`, the
  same from the timetable start, check that the AI gets such a train going; a plain ET42 passes them too.
- `et42_td_converter_interlock_slow_converter`: the check that the interlock takes effect. The same cold ET42
  with a converter that starts 60 s after it is switched on (`ConverterStartDelay=60`): the line contactors
  wait for it, and the train reaches 20 km/h at 80.0 s; `starts` with `after: 77` fails it earlier. With the
  same converter and no interlock it gets there at 73.8 s, as fast as without the slow converter (a copy of
  the case without the key, run once, not kept).
- `ep05_td_interlock_dead_section_cold`: #272 and #276 together, an EP05 with `LineContactorsInterlock=Converter`
  added, standing cold, with the span without voltage on its way: the pantographs can go up only through the
  closed line breaker, so the AI has to close it first, then start the converter; it leaves (20 km/h after
  77 s). Under the dead wire the converter stops with the main circuit, behind it the converter starts again
  and the AI takes power (573 m, 4 s later than the EP05 without the interlock) and stops at Przystanek
  (1393 m).

What these can't reach: the local converter switch of the ET42 (`converterlocal_sw:`), which the AI has to put
back on (`LineContactorsHeldByLocalConverterSwitch()`, the part of #276 in `determine_consist_state()` and
the `converteron` hint), is in the cab only: no command of a scenery or of the train's cables sets
`ConverterAllowLocal`, and nobody sits in a cab in the test mode, so the switch is always on in a case.

The `eu07_td_switch_*` cases (fragment `td_switch_thrown.scn`, the review of #289, point 2b) throw a switch of
Stacja1 by an event under an EU07 with three coaches. Both switches of the station have their points towards the line
and the way to track 2 straight (position 0), to track 1 curved (position 1); the ends of the two ways are 1.9 m apart,
the tracks 4.6 m. `zwr01` at the west end is run through facing by a train running into the station, `zwr02` at the
east end trailing by one leaving it. The throw is an event set off once, by the rear axle of the locomotive running
onto a track (`event1`/`event2` of it, which only the vehicle with the driver sets off) or by a launcher 5 s after the
start; a driver that stands cold gets its order (`vars.order`) from `event0` of its track, after the throw where the
train stands over the switch. The control runs into track 1, where a signal at stop of the case's own stands at z 1100
(`event0` of `tdo_n1725` passes the test, running onto `tdo_n1734` fails it); on track 2 the exit signal `stacja1_k`
is at stop.

A switch thrown under a train facing (`world/switchfork.h`): an axle keeps the way of the switch it ran onto, the
axles that come to the points after the throw take the other way. Two axles that follow each other in the train on the
two ways run forked, the vehicle between them (its bogies) or two coupled vehicles; the log tells
(`Switch "<switch>" thrown under <vehicle>: running forked, ...`). Once the bogies turn under the body more than in the
tightest curve the vehicle runs through (`Rmin` of its definition, 80 m for the bdhpumn coach; 150 m without one), or
the coupled ends are more than the 0.45 m of the buffer heads apart sideways, `physics.derailment new` (the default) derails
the vehicle (`Bad driving: <vehicle> derailed running forked, ...`): its brake hoses tear and the train stops in
emergency. With `monitor` the log tells it once (`derailment monitor: <vehicle> derailed running forked, ...`) and the
vehicle runs on forked, as before; the cases without `_derails` set `monitor` for that. The facing cases turn on the speed table of the AI in the log
(`debuglog 11`) to check the route it traces; `on_track` leaves out the vehicle that runs forked (`exclude`).

| case | throw | result |
| --- | --- | --- |
| `eu07_td_switch_facing_control` | none, set to track 1 from the start | stops before the signal of track 1 |
| `eu07_td_switch_thrown_facing_head` | `zwr01` to track 1 with the locomotive on the switch | the locomotive keeps to track 2, the first coach takes track 1: the two run forked, the monitor tells the coach derails (ends 0.46 m apart at 41 km/h); the AI scans again from the switch along the way of the locomotive and stops before the exit signal of track 2 |
| `eu07_td_switch_thrown_facing_head_derails` | as above, `physics.derailment new` | the first coach derails, the train stops after 224 m |
| `eu07_td_switch_thrown_facing_behind` | `zwr01` to track 1 with the locomotive just past it | the second coach runs with its bogies on the two ways, the monitor tells it derails (7.1 deg against the 7.0 of 80 m, at 46 km/h); the locomotive stops before the exit signal of track 2 |
| `eu07_td_switch_thrown_facing_behind_derails` | as above, `physics.derailment new` | the second coach derails first, nothing before it; its couplings then pull the first and the third coach off the rails, and the first coach the locomotive (the off-track motion of #451); the train stops after some 240 m |
| `eu07_td_switch_thrown_standing_facing` | `zwr01` to track 1 under the standing train, which then leaves facing | the last coach runs forked, the monitor tells it derails at 19 km/h; the AI traces its route from the last vehicle along the way its axles run on, through track 2 (`tdo_n109`), never through track 1 (`tor1p`); passes when the locomotive runs onto `tdo_n109` (shunting, the AI runs past `stacja1_k` at stop by a few metres with nothing thrown too, on `staging` as well) |
| `eu07_td_switch_thrown_standing_facing_derails` | as above, `physics.derailment new` | the last coach derails, the train stops after 51 m |
| `eu07_td_switch_thrown_standing_trailing` | `zwr02` to track 1 under the standing train, which then leaves trailing | the first wheels coming from track 2 push the switch back (as through any switch set against them from the frog end) |
| `eu07_td_switch_thrown_trailing` | `zwr02` to track 2 under the coaches of the timetable train leaving track 1 | the switch is pushed back, the train stops at Przystanek after 1402 m |

On `staging` f15ea405, before the switch fork, the six thrown facing cases fail: an axle left a switch thrown under it
by the way the switch was set to then (the locomotive jumped 0.78 m off its track at the end of the switch), the train
split onto the two tracks with nothing in the log, and the AI traced its route through the switch as set (after the
throw under the standing train through `tor1p`, track 1, while its head was on track 2).

The `eu07_td_switch_flank_*` cases (fragment `td_switch_thrown.scn` too) take two bdhpumn coaches standing on track 2 of
Stacja1 with their end towards `zwr01`, and the EU07 with three coaches running from the west line through `zwr01` set to
track 1 (`keyctrl02`) at about 25 km/h. Past the frog end of `zwr01` (z 370) the axes of the two tracks part by 0.114 m a
metre, from 1.93 m to the 3.50 m of the fouling point at z 384 (`physics.collisions new`, `physics.collisions.flank yes`):

| case | where the end of the coaches stands | what happens |
|---|---|---|
| `eu07_td_switch_flank_foul_buffers` | z 368, 2 m short of the frog end: the ends 1.7 m apart across | a pair of buffers meets: the search on the switch keeps the two in line (`flank::EndsMeet()`), the collision of the ends takes them (collided at 24 km/h, both override); no flank contact |
| `eu07_td_switch_flank_foul` | z 375.5, 8 m short of the fouling point: the ends 2.55 m apart across, the bodies 0.4 m into each other | only the corners meet: `flank collision: ... hit ..._foul2 at 27 km/h, ..., corner to corner`, the coach struck derails (`flank_collision`), the first coach of the train sweeping past it too |
| `eu07_td_switch_flank_clear` | z 390, past the fouling point | the train passes, no flank contact; the zones are made (`flank contacts: the fouling zones of 2 switches`) |

With `physics.collisions.flank no` the corner case gives a buffer crush of ends 2.55 m apart (both override), and the
bodies of the clear case are never looked at.

The `eu07_td_switch_run_through_*` cases (fragment `td_switch_run_through.scn`, see [A switch run through](#a-switch-run-through))
run through `zwr02` from its frog end: the route of track 1 sets it for the train, and as the train starts on track 1
(`event2` of `tdo_n1734`) it is thrown back to track 2. The fragment declares `__simulation.runthrough`, whose
event checks the switch and the way in the cell.

| case | what | result |
| --- | --- | --- |
| `eu07_td_switch_run_through_trailing` | the timetable train (EU07 and three coaches) runs through at 40 km/h; `physics.derailment monitor` | stays on the rails, the switch is told run through, the scenery is told; stops at Przystanek after 1403 m |
| `eu07_td_switch_run_through_trailing_new` | as above, `physics.derailment new` and `physics.derailment.runthrough yes`; the switch thrown back to track 2 under the coaches once the locomotive is on the line | under 60 km/h it stays on the rails; the throw is refused, the coaches go on along track 1 |
| `eu07_td_switch_run_through_backs` | an EU07 alone runs through at 26 km/h, stops on the line before a memory cell at stop at z 1500, changes direction and backs over `zwr02` from its points; `physics.derailment monitor` and `physics.derailment.runthrough yes` | backs onto track 1 on the rails, the log tells what `new` would do; passes on `tdo_n1744` |
| `eu07_td_switch_run_through_backs_new` | as above, `physics.derailment new`, `physics.derailment.runthrough` left at `no` | the run-through is told, the blades aren't pushed over: backs onto track 1 on the rails; passes on `tdo_n1744` |
| `eu07_td_switch_run_through_backs_derails` | as above, `physics.derailment new` and `physics.derailment.runthrough yes` | its leading wheel pushes the loose blades to track 2, the rear bogie takes it: forked, it derails (`split_switch`) at 32 km/h, which ends the test |

### Snapshot cases

A case with a `snapshot` section checks the simulation snapshots (above) on its scenery instead of a
physicslog:

```json
"snapshot": { "at": 90, "until": 240 }
```

The runner starts the simulator twice: from the start to `until` seconds, taking snapshots at `at` and at
`until`, then from the snapshot of `at` to `until`, taking one right after loading and one at `until`. The
four files stay in `out/<case>/` (`first`, `reference`, `resaved`, `continued`), the logs of the two runs as
`log_1.txt` and `log_2.txt`. Two checks follow:

- `snapshot_round_trip`: the snapshot saved right after loading holds, key for key, the text of the one
  loaded (`round_trip_differences` allows a number of keys to differ),
- `snapshot_continues`: at `until` the run loaded from the snapshot has every vehicle within
  `tolerances.position` metres and `tolerances.speed` km/h of the run which went on (defaults 0.01 and 0.01;
  `pipe` and `cylinder` in bar, default 0.001; a case with wider ones says why in its description), on the same tracks, coupled the same way, with the same
  memory cells, switches and counts of the isolated sections and the drivers at the same order and timetable
  position. The line of the check gives the measured differences either way.

`snapshot_td_portal_isolated` (fragment `td_portal_isolated.scn`) has a train which is gone before the
snapshot: an SM42 starts on the track of an isolated section added beside td.scn and runs into a portal next
to it about 30 s in. The snapshot of 90 s has it as removed; loaded, the section has to count no axles, as in
the run which went on (the log of the loaded run mustn't say a section "counted other axles").

`sm42_coaches_td_portal_isolated` (fragment `td_portal_consist.scn`) is the same with a consist and no snapshot: an
SM42 with two coaches leaves through a portal in an isolated section. The portal takes the whole consist away as the
locomotive gets there, the coaches still on the track before it: the section has to count out all its axles and its
event `:free` has to run.

`snapshot_td_switch_thrown` (fragment `td_switch_thrown.scn`) takes its snapshot at 69 s, while the last coach of
a train as in eu07_td_switch_thrown_standing_facing_derails, setting off with zwr01 thrown under it, runs with its
bogies on the two ways of the switch and hasn't derailed yet. Loaded, the coach has to derail running forked as in the
run which went on, without the throw under it being found again. The driver sets off up to a second sooner or later
by the seed (`--seed`): the coach runs forked for over seven seconds at this speed, so the snapshot falls in between with
any of them. Under a train running at 48 km/h, as the case had it before, that lasts about a second.

`snapshot_td_et21_shunt_red_signal` (fragment `td_shunt_red_signal.scn`) runs the ET21 of
`et21_td_shunt_red_signal`, whose independent brake valve is worked by time, and takes its snapshot at 8.7 s, as
it begins to brake: the AI asks for less than the full brake while the handle is at fill. The snapshot has to keep
the position the AI asks for apart from the handle's; without it the loaded run took the handle's fill for the ask,
filled the cylinder 4.1 bar higher and stood 0.8 m sooner.

`snapshot_td_bufferstop_friction` (fragment `td_off_track.scn`) takes its snapshot at 5 s, while the train of
eu07_td_bufferstop_friction_held pushes the sliding stop of autotest_stub along its run-out. Loaded, the stop has to
slide on from where it was and the hit has to go on as the same one: the loaded run logs it once, at the speed of the
first touch, with the whole slide.

`snapshot_td_model_state` (fragment `td_model_state.scn`) takes its snapshot at 90 s, while the arm of a barrier is
on its way down. Loaded, the arm goes on from where it was, and the event at the end of its animation writes to its
cell as in the run which went on. Another barrier has its arm shifted, another skin and is hidden, as is a track; a track hidden in the scenery is shown.

`snapshot_td_disconnector` (fragment `td_catenary_disconnector.scn`) takes its snapshot under a wire fed only through a disconnector which is
open in the scenery and closed by an event before: loaded, the locomotive drives on as with the wire alive. `snapshot_td_buckle`
(fragment `td_buckle_event.scn`) takes it after an event buckled the curve ahead of the train, which derails there in both runs.

`snapshot_td_turntable` (fragment `td_turntable.scn`, a turntable of its own away from the tracks of `td.scn`) takes its snapshot
once the bridge with a shunter on it was turned by 90 degrees and locked, `snapshot_td_turntable_turning` as it turns, and
`snapshot_td_traverser` has the bridge shifted to the side instead. Loaded, the shunter goes out onto the track the bridge was moved
to. In `snapshot_td_turntable_vehicles_swapped` the scenery loaded has another vehicle on the bridge than the snapshot. The turntable
is off the borders of the cells of the scenery (250 m): an end which turning leaves a hair over one isn't joined to its track.

`snapshot_td_timetable_given` (fragment `td_timetable_given.scn`) has a train which an event gave the timetable
`td/rozklad`, moved by two minutes. The snapshot is taken before the departure; loaded, the driver has to read the
same file again, by its folder and not by the name of the train in it, and to leave at the same time.

`ini` and `load_ini` in the section are settings of the first run and of the one from the snapshot only, over the `ini` of
the case. `snapshot_td_time_offset` saves a game moved two hours ahead, on a day in January, and loads it with neither in the
settings: the clock, the timetable and a launcher which hasn't fired yet have to stay those of the saved game. `snapshot_td_free_camera` has the free camera in another place in each
of the two: with no vehicle of the player, the camera has to be where it was in the saved game.

`snapshot_td_coupler_adapter` (fragment `td_coupler_adapter.scn`) loads a train coupled through an adapter over a scenery which
puts none on.

`snapshot_td_units_parted` (fragment `td_units_parted.scn`) has two locomotives whose driver goes over from the front one to the rear one,
uncouples the other and drives off, and `snapshot_td_crew_added` (fragment `td_crew.scn`) a driver put in an empty locomotive by an event.
Loaded, the driver has to be in the vehicle, though the scenery has nobody there nor in anything coupled to it.

`snapshot_td_switch_dead_end` (fragment `td_off_track.scn`) takes its snapshot after a locomotive ran off the end of a switch thrown
to a way nothing is joined to, while the way the switch is loaded at goes on: the end is the one of the way it was thrown to.

With `changes` in the section, a list of `{ "replace": ..., "with": ... }`, the scenery is changed between the two runs, as
its author could change it after a game was saved. Each text has to be in the scenery once. Instead of `snapshot_round_trip`,
as the things named by their places have other places by then, `snapshot_places` checks that the snapshot saved right after
loading names the tracks standing where those of the loaded one do. With `refused`, a pattern, the snapshot has to be refused
for the reason it matches in the log, and nothing else is checked. Seven cases on the fragment `td_changed_scenery.scn` use it,
a line of tracks without names with a train on it: `snapshot_td_track_added` and `snapshot_td_event_added` load,
`snapshot_td_track_moved`, `snapshot_td_track_doubled` and `snapshot_td_vehicle_removed` are refused. So is
`snapshot_td_vehicle_retyped`, another locomotive under the name of the one there was, while `snapshot_td_stub_moved` loads:
the track moved is one with a buffer stop which no vehicle met. New events which run by themselves at the start (`onstart`, a
negative delay) don't run in a game loaded so: the queue is the one of the snapshot. `snapshot_linia61_track_added` adds a track before
the first file of a mission of the game. `snapshot_td_spawn_kinds` (fragment `td_spawn_kinds.scn`) changes the car of a spawn point
of the road traffic into a bus, as the point itself may by drawing its cars anew: the snapshot has to load without the car.
`snapshot_td_spawn_missing` gives the point a vehicle it can't make, so the car of the snapshot isn't in the scenery at all.

Such a case writes no physicslog, has `convertmodels 0` in its settings, and of `checks` takes the log ones
only, which read the log of the second run. `expect` is the result of both runs, `timeout` by default.

### Cases on a mission of a scenery

The cases made from players' reports (eu07/maszyna#421, #506, #524, #525) run a whole mission
of a scenery of the game, among its own traffic: `strip_trainsets` `false`, `vehicle` the
mission's own locomotive or unit, every train driven by AI as always in the test mode. They are
`slow`, have `physicslog` `false` unless a check needs the black box, and `file.binary.terrain no`
in `ini`, so that no geometry cache of the copied scenery (hundreds of MB for these) is written
into the game dir. What they add to the scenery:

- nothing, when standing too long is the bug: `test.standstill` is set above the longest wait
  the mission has, and the run ends with `duration` (`baltyk_skm1_*`),
- `mission_state_probe.scn`: these sceneries steer each station with a state cell per train
  (text and two values, e.g. `deb_tme222158_stat` = `a 6 *`: the route of step 6 is set). The
  probe is a loop of two events that looks at the cell `vars.cell` every 5 s and reports the
  pass once it holds `vars.state` (a `memcompare`: `* 6 *`, `d * *`), with `vars.reason` as the
  text. No fail event: a train that never gets there ends the test with the standstill or the
  timeout. A periodic event launcher wouldn't do, the simulator polls those near the camera only,
- events named `<track>:event0`, `:event1`, `:event2` or `:eventall1`...: the simulator binds an
  event with such a name to the track by itself, so a fragment can hang events on tracks that
  live in the scenery's includes, where `track_events` doesn't reach (`wrzosy_pxe336080_couple.scn`).
  The name must not be one the scenery has already: a second event of the same name replaces the first.

A train whose trainset has velocity 0 has a driver that sleeps in `Wait_for_orders` when nobody
is in the cab: the player would drive it, so the fragment has to give the orders the player's
hands stand for, with `PutValues` from an event the vehicle itself sets off (`event0` of the
track it stands on). The first of them may be the one to couple (`Shunt -2 -3`): a driver whose
first order is `Connect` releases the hand brake a cold locomotive starts with
(`eu07_td_cold_connect`). The mission trains of velocity 0.1 wait for their signal and need nothing.

The cases and what they showed on master of 2026-11-11 (the two L053 poranek rows also on
staging f15ea405 of 2026-11-23):

| case | report | result |
| --- | --- | --- |
| `wrzosy_pxe336080_couples` | #524 | passes: ordered to, the locomotive couples to the rake (`couples`, 262 s) and takes it out of the depot (696 s). The scenery itself gives no such order |
| `baltyk_skm1_roj55324_shunting_signal` | #525 | passes, with four seeds: the unit on the siding is let into the platforms 4 minutes after the start, once the shunter beside it has done its first moves, and leaves at 10:42. Since SVN r9644 (2026-11-15) the mission's unit is ED78-019A instead of EN90-009A; with it the case passes on staging b7f2186a1 (one seed) |
| `baltyk_skm1_roj55321_departure` | #525 | passes, with three seeds: the unit in the platform leaves at 10:34. Since SVN r9644 (2026-11-15) the mission's unit is EN57AL-1230ra instead of EN71-014ra; with it the case passes on staging b7f2186a1 (one seed) |
| `l053_poranek_tme222158_debica` | #421 | passes: TME222158 gets the exit signal to Sandomierz (step 6 of `deb_tme222158_stat`) after 4086.2 s. On master of 2026-11-11 the station jammed 4 minutes after the start, the AI of EP07-338'16 passed the shunting signal Tm4 at stop at 29 km/h; #409 fixed that. On staging f15ea405 (2026-11-23) the station's SM42-1096 jammed it next: ordered to uncouple at step 10 of `deb_sm42_stat`, with its cut standing across `debica_k_sem_info` at stop, it stayed braked and never got the coupler off (standstill after 4347 s), until the AI kept the locomotive released while it pushes the buffers in to uncouple (`sm42_td_uncouple_past_signal`) |
| `l053_poranek_tme222158_debica_et21` | #421 | passes after 4131.6 s. On master of 2026-11-11, with an ET21 as in the report, the locomotive stopped for good at Debica Towarowa, on the headshunt 20 m past the end of the overhead wire, and its driver never got out of `Prepare_engine`. Since #409 the ET21 gets through Debica Towarowa (steps 1-5 of `dt_tme222158_stat`) to Debica; there it waited for the SM42 as `l053_poranek_tme222158_debica` did, until the same fix |
| `l053_poludnie_roj32134_debica` | #506 | passes: both trains run and the unit ends at Debica after 6134 s; no train in its way |

In the L053 sceneries the test mode logs a signal passed at danger for several shunting
locomotives within minutes, so these cases have `test.fail_if_stop_overran no`.

The simulation ran at 15 times real time on Baltyk and at 5-8 times on L053 (with another
build going on on the machine) with the physicslogs off, and at 3-4 times on Wrzosy with them
on (250 drivers, the road vehicles included: 740 MB of physicslogs in 900 s), after 30-150 s of
loading.

Checks (speeds in km/h, times in seconds of physicslog time, distances in metres). Most use
the physicslog Velocity column, which is the wheel speed: it stays at 0 while the wheels are
locked in a skid. The ones marked *vehicle speed* use the vehicle speed column at the end of
the row instead, logged by builds from this branch on.

- `starts` `min_speed`, `within` (`after`): reaches `min_speed` within `within` seconds (and not before `after` seconds,
  when given).
- `max_speed` `limit`, `tolerance`, `from_distance`, `until_distance`: never goes faster than `limit + tolerance`, in the
  whole run or between the two distances (metres travelled).
- `brakes` `min_pressure`: after moving off, brake cylinder pressure reaches `min_pressure` bar
  (physicslog pressures are in bar whatever its header says; the brake pipe runs at 5.0).
- `train_brake_alone` optional `min_applications` (1), `moving_speed` (2): the train brake is applied at least
  `min_applications` times above `moving_speed`, and while it's applied the independent brake isn't applied any further.
- `stops` `moving_speed`, `stop_speed`, `hold`, optional `min_distance`, `max_distance`, `max_time`,
  `nth`: after reaching `moving_speed`, stays at or below `stop_speed` for `hold` seconds; with the
  distances, that stop has to be between them (metres travelled, as in `distance`), with `max_time`
  it has to begin by then (seconds of the physicslog). `nth` (default 1) takes a later stop: each
  stop after the first counts once the train has reached `moving_speed` again.
- `stays_stopped` `moving_speed`, `stop_speed`: after moving off and stopping, never goes
  above `stop_speed` again.
- `distance` `min`, `max`: total distance travelled. The physicslog has no position, so the
  distance comes from integrating the vehicle speed (the wheel speed would count the slip of the
  wheels as way); on td.scn every vehicle's first stop after Stacja1 came out at 1400 m (+-4), and the red signal stop at 140 m.
- `security_light` `min_distance` `max_distance` `after`: the light of the security system comes on first between the two
  distances run, e.g. over an SHP magnet; not counting the first `after` metres (default 20), where the system tests itself.
- `slips` `within`: the lead vehicle's wheels slip or lock at some point (within `within`
  seconds if given), so a slippery rail case does what it's meant to.
- `slip_clears` `moving_speed`, `stop_speed`, `within` (*vehicle speed*): once stopped after
  moving off, the wheels stop slipping within `within` seconds.
- `holds_still` `moving_speed`, `stop_speed`, `max_distance` (*vehicle speed*): once stopped
  after moving off, moves no more than `max_distance` metres, e.g. no creeping on locked wheels.
- `ends_moving` `min_speed`: the last row of the physicslog is at `min_speed` or faster, e.g.
  the test ended without waiting for the train to stop.
- `traction_power` `max_kw`, optional `min_peak_kw` (*vehicle speed*): the power at the wheels, the
  traction force times the vehicle speed, never goes above `max_kw` and, given `min_peak_kw`, reaches
  it at least once; e.g. a dual-mode vehicle running on the power of its genset. The traction force
  column is in N, whatever the header says.
- `keeps_moving` `moving_speed`, `min_speed`, `until_distance`, optional `from_distance` (*vehicle speed*): once at
  `moving_speed`, the speed stays at or above `min_speed` between the two distances (metres travelled, from the vehicle
  speed), e.g. a heavy train doesn't come to a stand on a descent before a restriction. Reports the lowest speed.
- `starts_again` `after`, `min_speed`, `within`, optional `max_rollback` (*vehicle speed* for the rollback): standing
  at the time `after` (a signal that clears then), the train reaches `min_speed` within `within` seconds, and rolls back
  no more than `max_rollback` metres meanwhile.
- `log_contains` `pattern`: a line of the run's `log.txt` matches the regex, e.g. the
  `Bad driving: ... collided` message of a collision.
- `log_lacks` `pattern`, optional `before`: no line of the run's `log.txt` matches the regex; given `before`, none
  before the first line that matches `before` (which has to be there), e.g. nothing derailed before the vehicle that
  derails first.
- `couples` `vehicle`, `other`: the black box of the run has the two vehicles coupled to each
  other (the coupler itself, whatever else of the hoses and the cables) at some time after the
  start, and still coupled at the end. The vehicles go by their node names, with `{{vehicle}}`
  filled in as in the fragment, e.g. `{{vehicle}}_rb`. Fails when the two were coupled from the
  start, came apart again, or the run left no black box. The black box is looked at once a
  second, so the time given is that of the first look after the couplers caught.
- `parts` `vehicle`, `other`, optional `before`: the black box has the two vehicles, coupled to
  each other, come apart (the coupler itself let go: broken, or uncoupled), by the time `before`
  of the recording when given.
- `driver_changes` `vehicle`, `to`, optional `after`, `before`: the black box has the vehicle get
  the driver `to` (`none`, `ai` or `user`) at a time of the recording between the two, having had
  another one before, and keep it to the end.
- `stops_driverless` `vehicle`, `min_speed`, `within`, optional `stop_speed` (0.5), `max_creep`
  (1 m), `hold` (60 s): the black box has the vehicle lose its driver at `min_speed` or faster,
  stand `within` seconds later and stay within `max_creep` of where it stopped for the rest of
  the recording, or until it gets a driver again, at least `hold` seconds. The physicslog can't
  tell: the driver writes it, so it ends when the driver goes. Optional `min_deceleration`,
  `max_deceleration` (m/s²): the mean deceleration of that stop, from the speed the driver left at
  and the way to the stop (v²/2s), has to be within them, e.g. a train some of whose brakes are
  cut out stops slower.
- `moves` `vehicle`, `min_speed`, optional `direction` (`front`, or `rear`): the black box has the
  vehicle reach `min_speed` with that end leading (the physicslog speed has no direction).
- `no_jumps` `vehicle`, optional `max_jump` (5 m): from each state of the vehicle in the black box to the next it goes no
  farther than its speed takes it, give or take `max_jump`. `on_track` can't tell a track which lies in a wrong place: the
  vehicle is on it all the same.
- `traction` `from_distance`, `to_distance`, and one or more of `reaches`, `at_most`, `at_least`: the
  traction force in kN (the physicslog has it in N, whatever its header says) while the vehicle runs between
  the two distances (metres travelled, as in `distance`): its highest there reaches `reaches`, e.g. the power
  taken again behind a section without voltage; it stays at or below `at_most`, e.g. none under a dead wire;
  it stays at or above `at_least`, e.g. no power lost under an insulator.
- `master_controller` `from_distance`, `to_distance`, `at_most`: the master controller stays at or below the
  position between the two distances, e.g. at 0 where the scenery tells the driver to coast.
- `leaves_track` `vehicle`, optional `cause` (`flange climbed`, `overturned`, `end of track`, `pulled off`,
  `collision`), `min_offset`, `max_offset`, `min_distance`, `max_distance`, `lying`: with
  `physics.derailment new` the black box has the vehicle leave the track and come to rest off it; at rest its
  distance from the axis of the track (either side) and the distance it went on the ground are within the
  bounds, and it lies on its side, or not, as `lying` says.
- `derails_at` `vehicle`, `point` (`[x, z]` of the scenery), `max_distance`: the black box has the vehicle
  derail (with either derailment model) with its middle within `max_distance` metres of the point, in the plan:
  where along the track it ran off the rails, e.g. at a closed derailer with its leading axle.
- `consist_folds` `vehicles` (the names of the train front to back, comma separated), `min_bend`, optional
  `min_folds` (1), `alternate`, `both_sides`: with `physics.derailment new` the train came to rest folded up off
  the track: at least `min_folds` of the bends between neighbours at rest (the angle between their headings in the
  black box, either way along) are `min_bend` degrees or more; with `alternate` neighbouring bends of that size turn
  opposite ways (a zigzag), with `both_sides` some of the vehicles rest on either side of the track. A vehicle that
  stayed on the rails has no bend with its neighbours.
- `bufferstop`, optional `vehicle` (a regex of the name, any by default), `track`, `outcome` (`held`, `damaged`,
  `rode_up`, `demolished`, `overrun`), `min_speed`/`max_speed` [km/h], `min_deformed`/`max_deformed` (the frame of the
  stop) and `min_slid`/`max_slid` (a sliding stop) [m], `min_crushed`/`max_crushed` (the end of the vehicle) [m],
  `max_peak` [kN] (a check on the log): the first hit of the vehicle on a buffer stop, as the line
  `bufferstop: <vehicle> hit the buffer stop of <track> (<kind>) at <speed> km/h: <outcome>, ...` tells it.
- `no_overlap` `max_transient`, `max_at_rest` (a check on the log): with `physics.derailment new` the bodies of the
  vehicles off the track and of those near them don't go into each other. The simulator logs every second the most
  any two of them overlapped by (`derailment: the bodies overlap by up to ... m (which two, how they are related)
  over the last second, ... m now`), and once more when all vehicles off the track are at rest (`, all at rest`); the
  most on the way is at most `max_transient` m, the overlap at rest at most `max_at_rest` m.

- `on_track` `vehicles`, optional `max_offset` (0.75 m), `max_detour` (5 m), `exclude`: every vehicle whose name starts with
  `vehicles` (e.g. `{{vehicle}}`, the train of the case) keeps to the rails in the black box, in each of its states:
  its middle is within `max_offset` of the line of a track (level distance, the map of the tracks of the black box),
  and of two vehicles coupled to each other the way along the tracks from one to the other (through the ends of the
  tracks that meet) is no more than `max_detour` longer than the straight line between them. A vehicle with its
  bogies on two tracks that part, or thrown sideways, is off the line; a coach running on beside the locomotive it is
  coupled to, on the next track, has a way to it hundreds of metres long. A coach on a curve of 300 m, through the
  S of a switch, was up to 0.38 m off. The middle of a vehicle is the middle of the chord between its pivots, so on
  a curve of radius R a vehicle running right is a^2 / 8R off the track, a being the distance of the pivots: a 19.5 m
  coach 0.59 m at R 80, 0.79 m at R 60. The default suits curves down to about R 65 for such a coach; a case with
  tighter curves sets more. The black box lists a vehicle once a second, so a jump between two lists shows up only
  as it is at the next one. Vehicles whose name starts with `exclude` are left out (a coach that runs forked on
  purpose).

New check types go in `CHECKS` in `run.py`; each gets the physicslog rows and the check's
parameters and returns `(passed, detail)`. Checks on the log go in `LOG_CHECKS` and get the
text of `log.txt` instead of the rows. Checks on the black box (`docs/blackbox_doc.md`; the simulator writes it along with the physicslogs) go in `BLACKBOX_CHECKS` and get
what `read_blackbox()` read of it: the names of the vehicles, the coupling records, and the
states of each vehicle from the `vehicles` records (position, speed, driver; a vehicle is listed
when it moved, changed speed or got another driver, and all of them every 60 s). A check
on another kind of record has to add it there.
