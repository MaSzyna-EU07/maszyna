# Behaviour changes

Changes accepted in review that players, scenery authors or data makers can notice, for release notes and for
triaging new bug reports ("it worked differently before"). Each entry says what changed, who notices, what
data or eu07.ini it needs, and the pull request (#NNN, MaSzyna-EU07/maszyna). Written against `staging` as of
2026-11-24; the list starts at #266 (merged 2026-11-08). Keys marked "optional" change nothing until the data uses them.
#443 (2026-11-22) reverted #408 and merged `master` into `staging`; of the changes it brought from `master` only the
physics log ones, which replace those of #408, are listed here.

The last section lists the new optional data keys, so that data makers can find them; they change nothing for
existing data.

## Logs and files

- **physicslog has a new last column `VehicleVelocity[km/h]`** (#266). The header line of every physics log
  (`physicslog yes`, the black box tapes) changed: `WaterAuxTemp[Deg]` is now followed by a space and the new column,
  the vehicle's speed (the second column is the speed of the wheels, which stays 0 while they are locked).
  Notices: anyone parsing the logs by column count or by the exact header. The old columns keep their positions.
  Needs: nothing.
- **Passing a signal at stop is logged in every session** (#266). The line `<vehicle> passed signal <name> at danger`
  goes to the log for AI and player drivers alike, rail vehicles only, for a signal showing `SetVelocity 0 0`
  (not an automatic block signal with `SetVelocity 0 x`). Before it was only counted in test runs. Notices: log.txt
  of any scenery with trains running red signals. Needs: nothing.
- **The settings dump at the start of log.txt lists the `test.*` keys** (#266): `test.timeout`, `test.standstill`,
  `test.pass_on_standstill`, `test.fail_if_stop_overran`, `test.no_movement_before_pass` (and `test.wall_timeout`,
  `test.vehicle` when set), also in normal sessions, with their defaults. They are ignored outside the test mode.
- **A `pwm` entry of eu07.ini with a number out of 0-6 is passed over** (#1176), and `errors.txt` tells of it. The first
  number is the reading of the desk, the second one the output of the PoKeys55. Notices: owners of a desk with a mistake
  in the entry. Needs: nothing.
- **The physics logs are written every 2 s by a thread of their own** (#385 on `master`, on `staging` with #443).
  The files are opened only for the moment of writing; a crash loses the last 2 s. A log whose file can't be written
  keeps its lines and is retried (up to 64 MB in all). `physicslog yes` still logs every driver, road vehicles
  included. The closing writes out everything left, with no time limit; only the test mode stops waiting after 2 s.
- **Characters illegal in Windows file names are replaced by `_` in log file names, on every system** (#385, with
  #443): a spawned vehicle `spawn_ezt:12` logs to `spawn_ezt_12.dat`.
- **`physicslog.trains yes`** (#385, with #443, new): `.dat` logs of the drivers of rail vehicles only (no passengers,
  no road vehicles). **`blackbox yes|no`** (#385, with #443, new): the black box on its own; with no entry it goes with
  `physicslog` (or `physicslog.trains`) as before.
- **Events which do nothing are told in the log** (eu07/maszyna#597, eu07/maszyna#598): the text of a `message` event as
  it runs, and an `animation` event of the `digital` type, in `errors.txt` too, as the scenery is read. Neither is
  supported, and both passed in silence. Notices: scenery authors. Needs: nothing.
- **A failed start ends with exit code 1 and the reason in the log** (#425); a closing from the player's side still
  ends with 0. The crash dump written by the Windows crash handler is small by default (stacks and data segments,
  tens of MB instead of the whole memory); `crashdump.full yes` brings back the full one.
- **An object lost outside the region is named in errors.txt** (#1193). Models, tracks, wires, event launchers and sounds with a range
  were left out without a word when placed beyond 250 km from the zero of a scenery; only shapes and lines were told of. Each
  is told of once now, the first 50 of them. Memory cells and sounds without a range (0 or below, as -1) work out there as
  before, so they aren't told of. Notices: new lines in errors.txt for sceneries with such lost objects. Needs: the places of
  those objects corrected in the scenery.
- **The region cache `<scenery>.sbt` is written through a temporary file and checked whole when read** (#351): a
  damaged file is turned down ("Bad file: ... ignored") and the scenery loads from the text and writes the cache again.
  Format unchanged.
- **Test mode** (#266, `--test`; see `tests/scenarios/README.md`): takes no input from outside, does not read the
  player's own eu07.ini, writes only its verdict to the standard output, and has exit codes of its own (kept clear of 1
  and 3).
- **A derailment is logged in one line of its own** (derailment event PR): `derailment: <vehicle> derailed (<cause>) on
  track <track> at <speed> km/h`, once each time a vehicle leaves the rails, with any `physics.derailment`, next to the
  `Bad driving` lines that were there before. The black box writes it too, as a derailment record (0x38) with phase 2,
  and every derailment record gets the finer cause and the track name at its end (see `blackbox_doc.md`). Notices: log
  checks that count lines with "derailed"; readers of the black box that took every 0x38 record for one off the track.
  The settings dump at the start of log.txt has `test.fail_on_derailment` (default `no`); with `yes` a derailment of
  a tested train ends a test run with the new exit code 15. Needs: nothing.
- **The null renderer of `--test` and `--build-caches` reads the materials** (#770): the `.mat` files and what the files
  of their textures say of them (alpha, the traits after the name), with no texture made, so that the cache of the shapes
  (`world.terrain`) and the `.sbt` come out as a drawing renderer makes them. Of a DDS or KTX2 file only the header is
  read (and of BC7 the level of up to 256x256 texels its alpha is checked on); other image files are read whole. Notices:
  whoever runs the test mode with the assets. A material named again is the one read before, where the null renderer made
  a new one at every use, so the shapes of a material merge as with a drawing renderer: a `--test` run of
  `linia_107_poludnie` (1298 DDS files) loads in 42 to 47 s with 4.0 GB at the peak, against 303 to 305 s and 7.1 GB
  before. Its log gets the lines of missing or broken textures and materials that a drawing renderer logs (not the checks
  of the bindings against the shader, which only the drawing renderers make). It reads the programs of the materials from
  `shaders/vk14` (or their compiled binaries in `shaders/vk14bin`), and without them the run fails to start (exit code 14),
  as the cache it would write would have no materials. A random set in a material file (`texture1: [a b c]`) doesn't move
  the random numbers of the run, so the physics logs stay as they were. `--test-no-assets` reads no material nor texture
  file, as before. `--build-caches` keeps `world.terrain` as the settings give it and writes the cache of the shapes; its
  packages of the source then come from a pass without `world.terrain` (`--world-source-only`), which it starts ahead of
  its load and which logs to its own files in `logs/`, as a `world.source` load reads them. Needs: nothing.
- **`--build-caches` writes the `.sbt` of the package itself and keeps it** (#775): a run without
  `--keep-binary-terrain` removes the `<scenario>.unbounded.sbt` it finds before the load, writes its own and ends
  with 16 ("run again"); the run after it, with `--keep-binary-terrain`, records the caches for a load with that
  `.sbt` and keeps it, so the package carries it and the caches are current from a player's first start (before, the
  run removed the `.sbt` at its end and every player's first start wrote one). `--keep-binary-terrain` now means
  that the `.sbt` found is trusted rather than that it isn't removed at the end, and the editor's compile after a
  save always passes it, so the player's own `.sbt` stays. A run whose load writes no `.sbt` (`file.binary.terrain
  no`, `world.planet`; with `world.terrain` its pass without it does the removing and the writing) leaves the one there. Notices: a release tool that runs `--build-caches` again
  after 16 adds `--keep-binary-terrain` to the second run (the same arguments would remove the `.sbt` again and end
  with 16 once more). Needs: nothing.
- **A damaged `.e3d` is a bad model, not a crash** (#929). A binary model cut short or with counts past its data is
  told in the log as a bad model, and the text model (`.t3d`) is read in its place where there is one; with
  `convertmodels` a new `.e3d` is written over the damaged one. Notices: players whose game stopped on such a file,
  and data makers, whose damaged `.e3d` gets rewritten. Needs: nothing.
- **A name of the data doesn't lead out of the folder of the game** (#1144). A model, texture, material, sound, include,
  terrain file or animation is looked for only by a relative path which stays in the folder of the game: `..` which stays
  inside works as before (`models/../dynamic/...`), a drive letter, a network share or a step up above the folder of the
  game is a missing file, with a line in the log (`Bad file: "..." leads outside of the folder of the simulator`). The
  `config` block of a scenery no longer changes `fmradio.stations`, `sceneryfile` and `multiplelogs`, which only eu07.ini
  sets. Notices: authors of private sceneries which name files elsewhere on the disk. Needs: such files copied into the
  folder of the game.
- **A scenery load in play keeps what it reads until it ends, `file.loadcache`** (#1183; on by default). Before, only
  test runs did. The files the parser reads of up to 1 MiB (templates, the `.fiz` and `.mmd` of the vehicles) are read
  once for all their uses, and whether a file of `dynamic/`, `sounds/`, `models/` or `textures/` exists is answered by
  one listing of its folder. What the load writes itself (TreeGenX trees, power lines, converted models) is looked for
  on the disk each time. Notices: a file of the assets added or removed while a scenery is loading is seen only by
  the next load; the editor keeps the cache off. `file.loadcache no` reads and looks for every file on the disk each
  time, as before. Needs: nothing.
- **The timetable and the screens of the cab on a phone or a tablet** (feat/phone-timetable). A new window of the driver mode,
  "Mode windows" > "Phone / tablet", shows a QR code; a phone in the same local network opens it in its browser, sees the timetable
  or a screen of the cab, and a tap there is a click on the screen. Opening the window starts a small server on port 7424
  (`remotetimetable.port` in eu07.ini), which goes on until the simulator closes; with the window never opened nothing
  listens. See `docs/phone-timetable.md`. Notices: whoever opens the window; the firewall may ask. Needs:
  `lang/phone_pl.po` in the `lang` folder of the game for the Polish texts, English without it.
- **The files the last load of a scenario opened are opened ahead of its next load, `file.openahead`** (#1206; on by
  default). A load that ends whole writes the files it opened into `filesahead/<scenario>-<hash>.txt` in the user's
  cache folder; the next load of that scenario has 8 threads open them in that order, without reading them, from the
  start of the program where the scenario is given with `-s`. A cold start pays the first opening of each file (several
  milliseconds) on those threads rather than in the load. Notices: a faster cold load from the second load of a scenario
  on, a new line in the log with the counts, and the lists in the cache folder. `file.openahead no` neither notes nor
  opens anything, as before. Needs: nothing.
- **Classic trees placed as models as trees of TreeGenX, `treegenx.classicmodels`** (off by default). `treegenx.classic` turns
  only the trees of `tree.inc`, `treesmall.inc` and `treebig.inc`; with this key the nodes of `tree.t3d` and `tree_small.t3d`
  with the texture of a tree are drawn as TreeGenX trees too, as tall as they were. Grass and other plants on these models
  stay as they are, and so does everything in a scenery opened for editing. Notices: whoever turns it on; a scenery with
  hundreds of thousands of such trees takes more memory and GPU time. Needs: `treegenx.classicmodels yes` in eu07.ini.

## AI

- **The AI holds a passive vigilance device and presses the SM42's button of the shunting** (#1157). With
  `AwareSystem=Passive` it keeps the device pressed all the time it drives, and lets it go when a person takes over. With
  `ShuntButtonFirst`, on the last position at the speed of `Iup` of the first row of `MotorParamTable`, it takes the
  controller back to the button's last position, waits until the engine is down to the revolutions of that position,
  presses the button and notches up again; once the controller is back, it goes on with the button down to 0.9 of that
  speed. After the current relay of `ShuntCurrentBlock` has taken back the field it shunted, it begins again only from
  1.1 of that speed, until a press holds or the line contactors open. Only vehicles with the new keys; none in the
  present data.
- **AI on a diesel with a shunting gear drives in the shunting mode** (#275). For a `DieselEngine` with
  `ShuntModeAllow` (the SM03's 2Ls150 gear) the AI sets the shunting mode when its order is Shunt/Loose_shunt or the
  consist is over 224 t. Before, `CurrentSwitch()` took the call for the motor overload relay threshold and the mode
  was never set, so the AI always ran in the running mode. Notices: trains of SM03 on a shunting order or over 224 t
  get another speed/power curve, so running times in timetables can change. The same PR makes the first move of the
  SM42/SP42 switch set the shunt mode at once. Needs: nothing.
- **A Connect first order releases the hand brake** (#339).
- **`ShuntVelocity 0 0` stops a shunting train on the move** (#1335). A script (`dynobj_putvalues`) can tell a driver who shunts to
  stand. Before, that kept a standing one from setting off, but one on the move drove on, as the speed of shunting was taken anew
  at every update. Now it stops where it is and stands until `ShuntVelocity` with a speed, `Shunt` or `Change_direction` comes,
  or a signal ahead lets it go. Notices: scripts; an event of a scenery never sends `ShuntVelocity`. Needs: nothing.
- **The AI's wagon inspector sets G/P/R by Cw-1 par. 18-19 and cuts out the brake of wagons without G in a G train**
  (#282 and its review commits). A cut-out skipped on the run is done once the train stands. `ai.brakesetting.cw1 no`
  in eu07.ini restores the earlier behaviour (default yes). Notices: another brake setting of formed freight and
  passenger trains, brakes cut out on some wagons. Needs: nothing.
- **A locomotive hauled dead counts into the length and mass for G/P** (#634): with `ai.brakesetting.cw1 yes` a freight
  train hauling a dead locomotive can now get G instead of P. One with a crew that drives it, or worked by multiple
  control, still doesn't count. Notices: another brake setting of some freight trains. Needs: nothing.
- **Locomotives coupled by control are braked with the train brake** (eu07/maszyna#733). The AI braked a consist made
  only of powered vehicles coupled by control (two EU07 in multiple, a light ET40, whose halves are two vehicles coupled
  by control) as a light engine, with the independent brake of the occupied one, which acts on that vehicle alone: the
  pair slowed at about half the rate of one EU07 and ran past signals at stop. Now only a leading vehicle with induction
  motors, which spreads its braking over the vehicles coupled to it by control, brakes such a consist as a light engine;
  the others use the train brake once it acts on all of them: after a cold start, while a control reservoir of the
  consist is more than 0.5 bar short of the working pressure (an EU07 moves off with it at 3.0-3.5 bar, when a service
  application doesn't brake it), they keep the independent brake as before. A Westinghouse distributor (`BrakeValve=K`
  or `W`, as the EU04's) has no control reservoir and goes by the auxiliary one, which drops as the brake applies, so an
  applied one counts as acting. Notices: AI multiple-unit locomotive pairs, light ET40s (and EMUs whose every car is
  powered, without induction motors) brake with the train brake. Needs: nothing.
- **A standing AI train takes the end of the track for a stop, as a moving one does** (#857). With nothing else ahead it draws up
  towards the end, unless that is close. Before, it could stand for good where the last track began within some 11 m of it, as
  behind a short derailer opened again. Needs: nothing.
- **Braking for a stop**: making for a passenger stop leaves room for the brake's fill time only, no look-ahead floor
  (#297); the passenger-stop flag no longer flips on every scan (#295); the W4 stop point is shifted by the margin the
  stop is judged by (#321); the shunting AI brakes for a stop point again (#409); gradients of 2.5 per mille and more
  count as up gradients for the hold and the start (#265). Notices: stops at platforms and signals look different,
  running times can move a little.
- **Shunting, locomotives with an independent brake worked by time brake sooner for a stop** (after #409). With
  `LocBrakeHandle=Knorr` in the .fiz (ET21, SM03, EU04, EP01, SM40 and the like) the cylinder fills seconds after the handle
  is moved. At 10 km/h or less the AI braked only some 11 m before a signal at stop and could run past it; it now starts
  sooner by the distance run while it fills: 4 s for the ET21 (11 m at 10 km/h), longer the lower the pressure the cylinder
  gets, 5.4 s for the EU04 and EP01. Only where the driver brakes with the independent brake (#1222): a train with wagons,
  or two EU04 coupled by control, is braked with the train brake as before. Notices: these locomotives stop before the
  signal in shunting.
  Other vehicles, train running and coming up to other vehicles are as before. Needs: nothing.
- **A banking AI driver stops before a signal at stop or a vehicle in the way** (eu07/maszyna#589, #1178). The order `Bank`
  had no distances of its own and kept those of the order before it, after coupling -1 m and 0 m: an EU07 pushing three
  coaches stopped 1 m past a signal at stop and ran into standing wagons at 9 km/h. Now it keeps the distances and the
  speed margins of `Obey_train`, but not its last approach: within 50 m of the place to stop at it only brakes to a stand,
  so it stops some 30-45 m short, where a train aims at 8-15 m before a signal, and doesn't draw up closer. A locomotive
  banking without being coupled, as after `Loose_shunt -1 0`, takes the train it pushes for a vehicle in the way: behind a
  standing one it no longer sets off, it waits until that train leaves. Notices: sceneries which give `Bank` or
  `Loose_shunt -3`. Needs: nothing.
- **`pt` in the station ware makes a maintenance stop again** (#757). Since 0d0e299a2 (2020) the timetable reader
  looked for `pt` in the number of tracks, so no station was a maintenance stop. At the 132 `pt` station rows of the
  game's timetables an AI passenger train now counts the stop as done as soon as it stands there, as cargo trains
  already did: it doesn't open the doors, and it may leave before the departure time if its signal allows. The driver
  panel marks these stops as always valid to depart from. Example: Przystanek on td.scn, where every td timetable case
  leaves 4-18 s earlier. Trains that reach a `pt` stop after its departure time, cargo trains and rows passed without
  a stop are unchanged. Notices: missions with `pt` stations, which can run ahead of the timetable there (on the
  missions compared the signal held the train, and the departure moved by 0-4 s). Needs: nothing.
- **A train held by its brake down a gradient no longer slows to a crawl before a speed limit** (#263). The demand on the
  train brake grows as the point ahead comes near, by up to ten times in the last 10 m, also for a train already below the
  speed asked for there; the AI then braked far too hard. Now it grows only for a train faster than that. An ET41 with
  25 loaded coal wagons, 20 per mille down into a limit of 20 km/h, came to a stand; now its lowest speed is 13.9 km/h. Coming up to a
  stop is as before. Notices: running times on gradients with speed limits can get shorter. Needs: nothing.
- **Passengers get off at the last stop they can use, not at a technical one after it** (#1187, eu07/maszyna#600). With a
  timetable ending with technical stops (`pt`) everybody stayed on at the last passenger station and got off at the
  technical one. In the same way the first passenger stop is the first one which isn't technical: nobody gets off there
  and the group which gets on is the larger one of the start of a run. Points passed without a stop between these
  don't count. Where one stop is both the first and the last one, as on a return of empty coaches with a technical stop
  at its end, it counts as the last: everybody gets off and nobody gets on. With a timetable of technical stops alone
  the passengers stay on, where they used to get off at the end. Notices: scenarios whose train goes on to a siding or
  a depot by its timetable. Needs: nothing.
- **The pressure switch of the pantographs of a multiple unit switches the heating off too** (eu07/maszyna#620), not only the
  converter. It comes back on its own once the pantographs have 4.6 bar again, its switch isn't moved. It's the heating of the
  car with the pantographs; cars fed through the train line keep theirs. Notices: players of electric multiple units low on
  air. Needs: nothing.
- **One coach without the heating line no longer leaves the whole train cold** (eu07/maszyna#590). With one engine the
  AI switched the heating on only if the line went through to the last vehicle. Now it's enough that it gets to a vehicle
  with heaters. Notices: passenger trains with a vehicle at the end, or a part of the train, coupled without the heating.
  Needs: nothing.
- **A reduced signal speed ends at a marked end of the interlocking area** (#305): only where the scenery puts the
  `SignalAreaEnd` putvalues event. Without it the old rule holds.
- **The SHP magnet acts on the vehicle driven from** (eu07/maszyna#592, #1179). In a train pushed by its locomotive the
  cab signal came on as the first vehicle got to the magnet, by the place of the magnet in that vehicle: with three
  coaches ahead, 75 m too early. Now it comes on as the occupied vehicle gets there. Notices: trains pushed or driven from
  a vehicle other than the first, for the player as well as the AI. Needs: nothing.
- **A reduced speed of a signal written as a statement ends past its switches**: the AI keeps to S6 to S13 until the whole
  train has left the switches between the signal and the next one, and to Sz of an entry signal up to the next signal. Where
  a W5 board stands past the switches, the reduced speed ended there before too. Notices: only sceneries with
  `node ... signal`; the other signals are read as before. `ai.signalscope no` in eu07.ini turns it off (default yes).
- **No multiple-unit control between electric and diesel traction vehicles** (#279): `Attach()` leaves the control
  connection out, also for the scenery and the AI (a Vectron and an SM42 no longer run in multiple); logged.
  `controlcoupling.enginecheck no` in eu07.ini brings the old behaviour back (default yes).
- **The AI throttles down when the emergency contactor of a diesel-electric's main circuit holds the engine idling**
  (#768). The latch of `EmergencyContactor:` (the water or the oil too hot, the brake pipe under `PipePressure`, the
  vigilance device braking, an overcurrent relay of a group) counts as an open motor overload relay: the AI puts the
  controller back to 0, which drops the latch, and notches up again. Before, only the overcurrent relay reached the AI,
  and with any other cause it kept the controller up with the engine idling. While the cause lasts, it trips again on
  the next notch, as for a driver. Notices: only vehicles with `EmergencyContactor:` (none in the SVN until the ST43's
  file of #768 goes in). Needs: nothing.
- **A shunting AI driver goes by the nearest signal behind it** (eu07/maszyna#587, #1207). With two signals of the opposite
  direction on one track it took the one whose event comes first in the track: with the farther one at stop there, it didn't
  change direction for the nearer one at proceed and stood for good. Notices: sceneries with more than one such signal on
  a track. Needs: nothing.
- **`SetSignal` sent to a driver by the scenery stays with the driver** (#750). A `PutValues ... SetSignal` (or the
  same from Lua) was also copied into the vehicle's command slot, where it overwrote a command still waiting there (a
  `Load=`/`UnLoad=` being worked off at a stop) and was run by the driver a second time. Notices: sceneries that send
  `SetSignal` to a train standing at a stop; the map's own `SetSignal` is not affected. Needs: nothing.
- **The order `Bank` makes a second driver push the train of the first** (eu07/maszyna#49, #1225). A driver coupled to a
  train with the brake pipe, in which another driver leads, used to fall asleep on that order. Now he cuts out his brake
  valve and works the power alone: he pushes once the leader pulls, no harder than his part of the power of the two and
  than half the strength of the buffers, eases off near the speed allowed, and takes the power off as the leader does or
  brakes. `Shunt 0 0` lets him uncouple once the train stands. A leader driven by the player is followed in the same way. In a
  scenery the order for him goes by `eventall0`, `eventall1` or `eventall2` of a track: `event0` to `event2` are set off by
  the leader alone.
  Notices: sceneries which give `Bank` or `Loose_shunt -3` to a driver in the train of another; none of the 6283 scenery
  files looked through on 2026-12-24 does. Needs: nothing.
- **Road vehicles of the AI keep their distance to the one ahead** (#963). The rules of the AI made for trains let a car go
  at 40 km/h within 100 m of a slower one and brake from 50 m short of it whatever the speeds, and the driver of a car
  standing behind one that set off looked around once in 2 s: cars ran into the ones ahead, which the road collisions of
  #688 make wrecks of. Now a road vehicle keeps a gap of 2 m plus 1.5 s at the speed of the one ahead, comes down to that
  speed braking at about 2 m/s², brakes harder, up to 6 m/s², as it reaches the gap it keeps or to miss the one ahead,
  goes a little slower than the one ahead inside that gap to open it again, and looks around every 0.1 s within 50 m
  of it while either moves. Rail vehicles are not affected. Notices: road traffic of every scenery keeps longer gaps and
  queues differently, with or without `physics.collisions.road`; on the Tomaszewo traffic scenery the rear-ends of a
  6000 s run went from 9 to none. Needs: nothing.
- **The AI driver of a car finds a signal past crossroads where it is** (eu07/maszyna#588). When the event reading it is
  on the road before the crossroads, the distance was counted to the crossroads only: a car stopped 50 m short, before them.
  Now the way across and along the road the signal lies by is added. The way across is taken straight, and the signal counts,
  as before, for a car which will turn into another road, too. A signal less than 3 m past the end of the road the car comes by
  is taken for one before the crossroads. Needs: nothing.
- **The AI drives a road vehicle no harder than 3 m/s²** (#1040). The traction of a road vehicle the AI drives is held to
  3 m/s² times the mass of the vehicle, about 0 to 50 km/h in 5 s. Before, the AI had all the force of the `.fiz`, for many
  of them far more than tyres can take: 16.7 m/s² for `passat.fiz`, 9.7 for the Defender, 6 to 7 for `a4`, `golf`, `ka` and
  `arosa`, and 8 to 22 for the pedestrians, the cyclists and the horse, which are road vehicles too. A road-rail vehicle
  (`Category=unimog`) is held on rails as well. A human driver keeps all the force, rail vehicles are not affected.
  Notices: these vehicles set off more slowly in every scenery, so the traffic meets elsewhere than before, and a car or a
  person an event waits for may come a little later. Needs: nothing.
- **The AI turns at crossroads at the speed the curve allows** (eu07/maszyna#637, #1254). A car turning at crossroads went at
  30 km/h whatever the radius, over a lower limit of the crossroads and over a stop there as well. Now it goes at the speed
  which gives 2.5 m/s² to the side on the mean radius of its way, between 10 and 30 km/h (18 km/h at 10 m, 25 km/h at 20 m),
  and no faster than the limit of the crossroads. Straight on is as before. Notices: road traffic turns more slowly, so it
  meets elsewhere than before, and a car an event waits for may come a little later. Needs: nothing.
- **The AI brakes a road vehicle whose engine has stalled** (#1117). The AI worked the brakes only with
  the engine running, so a tractor whose engine had stalled rolled on with the brake off into the vehicle ahead.
  Human drivers and vehicles standing are left as they were; for trains see the next entry. Notices: road traffic with
  tractors and other vehicles whose engine stalls on the way. Needs: nothing.
- **The AI brakes a train whose line breaker is open or whose engine has stopped** (#1154). Before, a train whose line
  breaker had opened for good, as with the voltage of the overhead line gone, or a diesel with its engine stopped, coasted
  with the brake off past signals at stop and through speed limits: an EU07 with three coaches passed a signal at
  70 km/h. Now the driver brakes such a train as any other, while it moves, once it has orders to drive by: `Obey_train`,
  `Shunt`, `Loose_shunt`, `Connect`, `Disconnect`, `Change_direction` or `Bank`. The releaser of the locomotive is let go
  and the high pressure filling of the brake pipe ended, too, if the voltage goes while the driver works them. A train
  still being prepared (`Prepare_engine`) or braked by the radio-stop, slipping wheels, human drivers and trains standing
  are left as they were. Notices: sceneries which cut the voltage or open the line breaker under a moving AI train; it now
  stops at the signal, where it used to coast on. Needs: nothing.
- **The AI saves the air of a train whose line breaker is open or whose engine has stopped** (#1173). Without the
  compressor each release of the brake takes air from the main reservoir that doesn't come back. An ET22 with 25 loaded
  wagons going down 5 per mille at 60 km/h without the voltage braked and let go until, after six minutes, less than
  5 bar were left; from there on the driver let the brake off at every look, the train ran up to 102 km/h and passed a
  signal at stop. Now the driver of such a train keeps the brake on once less than 6 bar are left (5.3 bar with the
  electro-pneumatic brake) and the train comes to a stand, to go on when the engine runs again. In G the brake is not let
  off on the last 100 m before a stop either, where it was put on again too late, and no high pressure filling is begun.
  A rail vehicle with a hand brake alone (`BrakeSystem=Individual`, as `dl2.fiz` and `asf.fiz`) has no air to save and lets
  its brake off as before.
  With the engine running, a train on the move no longer has its brake let off for less than 5 bar in the main reservoir.
  Notices: trains without the voltage for more than some minutes on a gradient, which now stop on the way, and heavy ones
  braking to a stop without it, which may stand some 40 m before the signal until the voltage is back. Needs: nothing.
- **The AI notches up a diesel-electric by its ammeter where the motor groups have overcurrent relays**
  (#1061). On a diesel-electric whose main circuit has overcurrent relays of its own
  (`MotorGroups:` `Overcurrent=`: the ST43, the SM41 and the SP32 with the files of `docs/`) the AI took the next position
  at every look, whatever the current. With a heavy train under about 10 km/h the current of a high position goes on
  rising for seconds as the engine runs up, a relay of the ST43 tripped at 1250 A, the AI took the controller to 0 and
  began again: 25 coal wagons of 40 t restarted on 10 permille tripped the relays 33 times, the train rolled back up to
  13 m and reached 10 km/h 158 to 332 s after the signal cleared. Now the AI takes no further position once the greatest
  current of a group is at 0.88 of the setting of its relay (1100 A on the ST43, as `docs/st43-physics.md` tells a
  driver) and goes a position back at 0.94 (1175 A). From 0.8 of the setting on it also reads the rise of the current
  2 s ahead: no further up when that comes to 0.94, a position back when it comes to the setting. Notices: the ST43 with
  that train restarts with no relay tripped and reaches 10 km/h in 75 s, and starts 40 wagons on the level with none
  tripped instead of two; the SM41 holds a position where its current is over 0.88 of its 1350 A, two of its runs with
  heavy trains on `td.scn` end 2 and 8 s earlier. The SP32 on those runs, never over 0.8 of its 1500 A, and vehicles
  without such relays (the SM31, the ST44, every vehicle of the present data) are driven as before. Needs: nothing.
- **A trainset with a driver in more than one vehicle is driven from the end that goes ahead** (#1192). The timetable and
  the orders went to the last driver of the trainset, so with two locomotives coupled by control and a driver in each the one
  behind drove. From its front cab the commands go only to the vehicles behind it, the line breaker of the locomotive ahead
  stayed open, and the train placed cold never started. Now the driver farthest ahead who looks the way the train goes drives it,
  a standing trainset taken to go the way its first vehicle is at, and the others stay passive from the start. Notices:
  sceneries with two or more drivers in one trainset, none of the 4441 trainsets of the game data of 2026-12-24; a player who
  takes a locomotive with a driver other than the leading one finds the timetable with the leading one. Needs: nothing.
- **The AI keeps a diesel-electric under the speed of the overspeed relay of its excitation**
  (#1068). On a vehicle with `OverspeedExcitationOff=` (the SM31 with the file of `docs/`, 80 km/h)
  the AI, allowed that speed, ran into the relay at full power: the excitation and the line contactors went, the AI
  took the controller to 0 and notched up again, and the load regulator needed about 18 s to bring 20 kN back, so the
  speed went between 73 and 80 km/h. Now the AI reads the speed 5 s ahead at the rate it rises, takes no further
  position from 1.5 km/h under the speed of the relay and takes a position back, one in 2 s, from 0.5 km/h under it.
  Notices: the SM31 running light holds 79 km/h on position 7 with a steady 12 kN, the relay not picking up. Vehicles
  without the key are driven as before. Needs: nothing.

## Cab controls

- **Both cabs of a unit nothing is known about show the same distance run.** The state of the odometer made up for such a
  vehicle came from its whole name, the letter of the car included, so the two cabs of a unit (EN76-022a and EN76-022d,
  EN57-001ra and EN57-001rb) started from different ones. It comes from the name of the unit now. The states saved in
  `eu07_odometers.txt` stay as they are. Notices: players of the electric units on their first run. Needs: nothing.
- **A lone two-state `main_sw` with a latch needs two presses to switch on after a trip** (#277). The single toggle
  lever of the line breaker (no `main_on_bt`/`main_off_bt` in the cab) stays where it was put; after the breaker was
  knocked out (the converter overload relay of the EP05) the first press puts the lever off, the second closes the
  breaker. Applies to every cab with a lone two-state `main_sw`: e6act, ep03, ep05, et21, et22-2000, eu05, wmb10 (list
  from the review; the cab files are in the SVN and were not checked here). Notices: whoever expects one press.
- **A `main_off_bt` declared `type: toggle` is the bistable hold coil lever of the ET22 and EP09** (#268): off opens the
  breaker and keeps it from closing, back on only feeds the coil. Cabs keep a push button unless their `.mmd` says
  `toggle`.
- **The cruise control has a switch of its own** where the secondary controller shunts the field (6Dg, ST45, BR285)
  (#391): `tempomat_sw`/`tempomatoff_sw` follow the cruise control, not `ScndCtrl`. Vehicles with only one of the two
  are unchanged. No new keys.
- **The off button of the converter (`converteroff_sw:`) only switches it off** (#1175). It sent the command of the on/off
  button, so with an impulse switch and no 110 V it switched the converter on. It sends `converterdisable` now; its tooltip
  shows the key of `convertertoggle`, which works both ways as before. Notices: players in the EN57, EN57-2000, EN71KM and
  ED72, the only vehicles with that button. Needs: nothing.
- **The compartment lights keyboard toggle** latches also in cabs without `compartmentlights_sw:` or with the on/off
  push buttons (#353); the light preset selector with `Wrap=Yes` turns past its end with animation and sound (#345).
- **The HUD shows the radio channel only with the radio fuse closed**; the radio has a fuse and a hint "Close radio
  fuse" (#280).
- **Door closure lamp (SOD) of the whole consist** (#291): the three-state lamp (lit locked, blinking released, dark
  open) works only on vehicles with `Doors: DoorClosureSignal=Yes` in the `.fiz`. Old EN57/ED72 consists without
  `DoorNeedPermit` do not get the key (they would blink at every standstill) and keep the old lamp that shows the lock
  of the vehicle's own doors. The eu07.ini switch `doorclosuresignal` was removed: the data decides. Needs: the key
  in the `.fiz` of the vehicle whose cab shows the lamp.
- **Separate engine start buttons work only with new data** (#294): the cab controls `mainb_*` and `mainc_*`
  (`_sw`, `_on_bt`, `_off_bt`) start the second and third vehicle of a train in multiple, and `Engine: JointEngineStart=No`
  stops the cab's `main_*` from touching the other vehicles. According to the data owners no cab in the SVN has
  `mainb_*`/`mainc_*` yet (not checked here); without them and without `JointEngineStart=No` nothing changes
  (default `Yes`). New commands `linebreakertoggleb/c`, `linebreakeropenb/c`, `linebreakercloseb/c`, no default keys.
- **The keys which run the events `keyctrl00`-`keyctrl09` of a scenery can be changed** (eu07/maszyna#622). They are commands now,
  `eventkey0`-`eventkey9`, on Shift with the digits as before; other keys are given in `eu07_input-keyboard.ini`, and a gamepad or
  a desk can have them too. A key the player's file gives to another command stays with that command. Ctrl+Shift with a digit
  no longer runs the event. In a network game the same is sent as before, so the version of the protocol stays. Notices:
  players of sceneries with such events. Needs: nothing.
- **The brake commands given beside the train, in the free camera, leave the other trains alone.** They went to the first
  vehicle within 10 m of the camera, so also to one of a train standing next to that of the player. The vehicles in charge of
  another driver are passed over now; the wagons nobody is in charge of, as those uncoupled, stay in reach. The coupling
  commands are as before. Notices: players who worked the brakes of a train driven by the AI or by another player this way.
  Needs: nothing.
- **The outside camera that goes with a vehicle stays out of its body** (#1270). In the first three views of Shift+F4 (the front
  of the train, its rear, the bogie) the camera moved with the keys could go through the walls. It now stops 0.2 m from the
  box of the vehicle (its width, height and length of the .fiz) and slides along it, so it can't be taken inside a coach or
  under the vehicle in these views. The free camera (F4, and the fourth view of Shift+F4) has no such bounds and still goes
  under a vehicle or into it, but it stays where it is when the train moves off. In the debug mode there are no bounds in the
  three views either. Notices: players who looked into or under a moving train this way. Needs: nothing.
- **On a PoKeys desk the analog brake handles follow only calibrated axes** (#747). With `feedbackmode 4` the driver's
  brake valve follows analog axis 0 only when that axis is calibrated (`calibratein`/`calibrate5din` with a linear
  term other than 0), and the local brake follows axis 1 only when axis 1 is; the master controller (axis 2) already
  worked that way. Before, an uncalibrated axis 0 held the brake handle at one position every frame, and the local
  brake went by the calibration of axis 0. Notices: drivers on PoKeys desks with some axes not calibrated: those
  handles go by the keyboard. Needs: nothing.
- **The first stage braking lamp of an EMU goes out by the cylinder of the cab's own vehicle** (#747). `i-braking-ezt:`
  lights at 1.45 bar and goes out under 0.75 bar in the brake cylinder of the occupied vehicle; it went out by the
  cylinder of the controlled (motor) car before. Notices: EMU drivers, the lamp can go out a moment earlier or later.
  Needs: nothing.
- **A Python screen whose script fails before its first image stays the grey of a screen without one**
  (fix/python-screen-without-image). An empty image was uploaded for it: with OpenGL the screen went black, with Vulkan the
  log got an error with every try of the script. The log also names the error of the script alone now, without a
  `SystemError` about `getCommands` after it, and what is touched on the screen meanwhile waits for the script to work again.
  Notices: authors of screens. Needs: nothing.
- **The Knorr independent brake handle has a detent at lap** (#897). On the ET21, EU04, EP01, SM03, SM04, 2Ls150,
  SM40, SM41 and EL204 (`LocBrakeHandle=Knorr`), the normal keyboard and gamepad commands and mouse dragging stop at
  lap from either direction; a held key stays there, and a new press passes it. The fast keyboard commands still go
  straight to full application or release. Hardware levers that set the position directly are unchanged. None of
  these vehicles has a joint controller; if one is added, its normal independent-brake steps get the detent too.
  Needs: nothing.
- **A quick click on a controller or a brake handle no longer leaves it following the mouse** (fix/controller-click-drag).
  With the button let go before the simulator found the control under the cursor (a frame or two), the handle was taken all
  the same and went after the mouse with no button held, until the next click. Such a click does nothing now; dragging
  with the button held is unchanged. Notices: drivers using the mouse, most at a low frame rate. Needs: nothing.
- **Commands of one server frame are no longer lost in multiplayer** (#929). A second command message of the same
  frame from a client for the same vehicle was dropped whole, so a key pressed and let go within one frame reached the
  server as pressed only. The commands are now added together. Notices: players of networked sessions. Needs: nothing.
- **`!! RADIO-STOP !!` is shown only for the vehicle the player sits in.** In a network game it came up as well when only the
  trains of the other players were stopped. A player with several manually driven trains in a scenery sees it only for the one
  they are in; the others are stopped as before, without the caption. Notices: players of networked sessions, and those with
  several trains of their own. Needs: nothing.
- **The multiplayer server takes commands only from the clients it accepted** (#1145). Commands sent before the client's
  hello, or with a parameter which isn't a finite number, are passed over. A client of another version of the protocol,
  one coming before the server has its scenery or one saying hello twice is disconnected, with the reason in the
  server's log; before, a refused client stayed connected and waited in silence, now it tries again about every 60 frames.
  A client no longer crashes on the first frame with commands. Notices: players of networked sessions, and authors of
  programs which connect to `network.server`. Needs: nothing.
- **The version of the network protocol is 3.** The numbers of the commands have changed since version 2, so a build with
  version 2 (`master`, and those of `staging` until now) and one with version 3 don't join each other: the server disconnects
  the client and writes both versions in its log. The client stays on the loading screen and tries again about every 60 frames.
  Notices: players of networked sessions, and authors of programs which connect to `network.server`.
  Needs: a build with the same version on every machine.
- **A player the server refuses is told so.** After three connections in a row which the server ended without an answer, the
  loading screen says that the server refuses the connection and to check that both games are of the same version; the log has
  one line. The game goes on trying, and the text goes once the server answers or is no longer there. Waiting for a server
  which isn't there yet shows nothing, as before. Builds from before this change don't show it. Notices: players who join a
  networked session. Needs: nothing.
- **A player who joins a networked session under way sees how far the game is with catching up** (eu07/maszyna#704): a bar at
  the top of the screen, while the game goes through what happened before. It was counted before, but shown nowhere. Notices:
  players who join a networked session. Needs: nothing.
- **The last day of a month is that day** (#1145). A day of the year set by `movelight` or in the time panel gave day 0 of
  the next month for the last day of a month (31: 0 February, 365: day 0 of a 13th month). It now gives 31 January and
  31 December; a day the year doesn't have gives the nearest one it has. Notices: the date shown and logged on those days.
  Needs: nothing.
- **Controls which spring back when let go, the BR 285's the first** (#1004). Three new keys, each off
  when not given, so no other vehicle changes: `UCList: ReturnPositions=Yes` makes the master controller of a
  universal controller (`EIMCtrlType=3`) go back to the position the 8th number of its line gives (`ReturnPosition`,
  read before and used by nothing); `Cntrl. BrakeHandleSprings=Yes` makes the driver's brake valve go back from the
  filling stroke to running and from the positions between running and the lap and between the lap and the emergency
  one to the lap; `Cntrl. LocBrakeHandleSprings=Yes` gives the independent brake of the Traxx kind five positions,
  released, less, const, more and applied (0, 1/4, 1/2, 3/4, 1), a press of a key moving it to the next one, and less
  and more go back to const. A control goes back 0.5 s after no command of its own holds it (a key, the mouse, a
  lever set by a command), so pressing a key twice within it passes over a position which springs back; never while
  the AI drives. A notch of the mouse wheel is a press which no release follows: it moves such a control and lets it
  go at once, so the control goes back 0.5 s after the notch; two notches within 0.5 s pass over a position which
  springs back as two presses of a key do (the BR 285 from Tconst over T+ to Tmax, which stays). A lever set by a
  command which is never let go (a desk over the UART or ZMQ, an axis of a gamepad, a Python or Lua screen) holds its
  control as before, and the wheel doesn't let go what such a command or a key holds. The press of a notch carries 1 as its second parameter
  for the commands of the master controller, of the train brake and of the independent brake, none of which reads it;
  for every other command it stays 0. Nothing else changes with the wheel: the master controllers of the ET40, of the
  EP05 and of the vehicles with a camshaft, which step back by themselves once a key is let go, still don't after the
  wheel. The BR 285 has all three, after the operating manual of the E186 D-A-PL (tables 3-10 and 3-11, the
  same TRAXX cab): its master controller has eight positions now (`MCPN=7`), EB+, EBconst, EB-, 0, T-, Tconst, T+ and
  Tmax, where it had EBmax, EBconst, EB-, 0, T-, Tconst and Tmax all held where left; EB+, EB-, T- and T+ spring back to
  their const, so the effort moves only while the driver holds them, and there is no EBmax, which the TRAXX doesn't
  have. Its handle of the train brake springs back from >5 bar to 5 bar and from B- and B+ to const; to reach 5 bar or
  SOS from const by the keyboard press twice quickly or use the keys of running and of the emergency application.
  The button on the head of the master controller, which the TRAXX needs pressed to go from 0 into traction and to
  raise the force, is taken as always pressed (no control of its own). The button on the head of the brake handle is
  the first universal brake button of the BR 285 (`UBB1=32`, a new flag `ub_EDPriority`, see Physics and scenery).
  Notices: drivers
  of the BR 285 hold the keys of the controller and of the brakes for as long as they want the effort or the pressure
  to change. The cab of the BR 285 in the SVN (`.mmd`) animates the master controller by its positions and needs an
  eighth; until it has, the lever shows the new positions on the old marks. Needs: the cab model of the BR 285.
- **The off button of the cruise control (`tempomatoff_sw:`) only switches it off.** It sent the command of the on/off button,
  so pressed with the cruise control off it switched it on. It has a command of its own now, `tempomatdisable`, without a key;
  the key of `tempomattoggle` works both ways as before. Notices: players in the 36WEa, the only vehicles with that button.
  In a network game every machine needs a build with the command: an older server disconnects the player who presses the
  button, and an older client loses its connection when the command reaches it. Needs: nothing.
- **A screen of the cab can send every command which has a name**. `aidriverenable`, `modernlightdimmerdecrease`,
  `modernlightdimmerincrease` and `trainsetmove` were missing among the names the screens (Python, Lua, WebAssembly) and
  the diagnostic channel know, and only the error log told of it. `none` isn't among them any more, because it is no
  command. Notices: authors of screens.
  Needs: nothing.

## Physics and scenery

- **`physics.collisions` defaults to `new`** (#379, with #377 and #378): rail vehicle collisions past the buffers
  crush the ends, a vehicle may ride up or be pushed off the track; road traffic keeps the old rule. `old` or
  `monitor` in eu07.ini bring back the earlier behaviour. Notices: harder collisions, derailments of struck vehicles,
  crushed ends that stay until repaired (resetconsist or repair). `physics.derailment` defaulted to `monitor` then
  (the legacy draw decides, the log tells what the criteria would do), `new` opt-in; it defaults to `new` since the
  entry below. `physics.trackcheck` and `couplerphysics` (slack, hysteresis and breaking of the coupler; commits
  c85aab4f to 226155d4, no PR number) are off by default.
- **`physics.derailment` defaults to `new`** (#631, after #546): the physical criteria
  decide (overturning, the flange climbing the rail, a train running forked on a switch thrown under it, a coupling
  pulling a vehicle off, the end of the track), and a derailed vehicle leaves the track and moves on the ground. The
  legacy draw of the lateral acceleration is no longer the default. With `physics.derailment.trustlimits` (the default
  `yes`, #546) a curve whose speed limit is too high for it derails nothing driven under 1.1 times the limit and
  5 km/h, the forces of the couplings of a train braking or pushing there included (#631); a buckle, the damage flags
  or the unevenness of the track still derail at any speed. The log names such a track once (`derailment monitor:
  data: ...`). On a curve without a speed limit the AI keeps to the highest limit the guard would take for right
  there, for the vehicles of its consist: the speed the curve overturns them or lets their flange climb at, less
  5 km/h, divided by 1.1 (#631; moczniki_eu06_eu07 overturned su46-041 at 94 km/h on such a 220 m curve, it now
  takes it at 75 km/h). A human driver is left to the criteria there, as before. An unknown name now means `new` as
  well. The damage of a switch run through from its frog end (#587:
  its throws refused, a train running onto it from its points split) has its own key, `physics.derailment.runthrough`,
  default `no`, so with this default such a switch obeys the signaller and is run over as before; only a run-through
  over 60 km/h derails.
  Notices: a train driven well over the limit of a curve overturns, a switch thrown under a train derails it, a train
  run off the end of a track goes on onto the ground, an AI train slows down for a curve without a limit that it would
  take too fast. Needs: nothing; `physics.derailment monitor` in eu07.ini brings
  back the previous default, `old` the legacy draw alone.
- **Collisions past the buffers calibrated against the head-on collision of Szczekociny 2012** (`physics.collisions
  new`, feat/collision-calibration). Ends without a crash zone crush for up to 4 m instead of 1.2 m (locomotive) and
  1.5 m (wagon, coach), the force packing down to at most twice the plateau (6 MN and 4 MN); crash zones (EN 15227)
  keep their 1.2 m. Two alike vehicles meeting level no longer both leave the rails at 0.6 m of crush of both ends,
  only once one end is crushed past its structure (0.8 m, 0.6 m for a locomotive); the lighter (by 1.3 times) or the
  higher (by 40 mm) one still climbs past 0.35 m. A vehicle off the rails sits 0.15 m lower, unless it got off them
  climbing; an anticlimber works for its own end; an end crushed back to its running gear (the outer axle) derails the
  vehicle, where the `L`, `Ad` and `Bd` of its `.fiz` put the running gear behind the crush zone of the end (0.6 m,
  0.8 m), the buffers left out. Where they don't (many shunters, steam locomotives and wagons give an `Ad` and a `Bd`
  that fill the whole length, such as the SM41 with 11.30 m, 1.75 m and 10.3 m), the rule doesn't apply. With
  `physics.derailment new` a vehicle that climbed stays on the line, carried by the underframe it rides,
  while the pair still closes in faster than 0.5 m/s, then goes off the track; its body off the track is shorter by
  the crush of its ends, also after a snapshot is loaded, and so is the body of a vehicle still on the rails. Off the
  track too, crushed ends press into each other as deep as they are crushed, with the force of the crush; past 1.5 m
  they were taken for ends gone past each other, and the bodies behind them hit each other with no limit to the force:
  a vehicle standing on the rails was knocked off them across, and more vehicles of a pile-up derailed. A pair whose ends
  crushed in the last second, in the hit, is never taken for one put down inside each other by the scenery (at 100 km/h
  and more the hit ran past that check in the game and stopped crushing); the crush left from an earlier hit doesn't
  count. Nor is a pair that met from outside, seen no deeper in than the stop of its buffers and the margin, however far
  in a frame takes it later (#753: in a pile-up such a pair goes on crushing instead of being pushed apart by the legacy
  collision, and the log no longer says "Bad scenery: ... inside each other" for it). Notices: in a hard
  collision the locomotives and the first vehicles crush for metres and fewer vehicles behind them derail in it
  (Szczekociny on td.scn: 6 of 13, all 13 did); a train hitting at 50-60 km/h crushes deeper; a rear-end hit at
  100 km/h on two EN57 crushes the two ends that meet and leaves the units coupled behind them.
  New optional `.fiz` key `BuffCoupl: FcrushMax` (kN), the most force the crushed end gives at, packing down to it;
  never below the peak (`FcrushPeak`) nor the plateau (`FcrushPlateau`). Needs: nothing.
- **Buffer stops at the free ends of the tracks** (`physics.bufferstops`, feat/buffer-stops, with `physics.collisions
  new`). A track end marked `bufferstop1 <kind>` or `bufferstop2 <kind>` in the scenery is a stop of that kind:
  `rigid` (rails bent up or concrete with a beam, BN-79), `buffered`, `hydraulic` or `friction` (sliding on brake
  elements over a run-out). A vehicle running into it is held by its buffers and the stop up to a few km/h; harder,
  the frame of the stop deforms, and a rigid stop is ridden up from about 9-12 km/h (Enfield 2021) and demolished past
  that (Kirkby 2021), the vehicle going on off the end; a sliding stop slides up to its run-out, then is overrun; a
  hydraulic one takes 336 kJ over 0.6 m and recovers. A `friction` stop whose setback leaves it no run-out is refused
  with `Bad track: ...`, and its end stays a free one. At load the log counts the stops in one line and lists each one
  only with `debuglog` (bit 4). A snapshot keeps the stops a vehicle met and the hits under way; older snapshots load
  with the stops as built. The log tells each hit (`bufferstop: ...`); a scenery that declares the memory cell `__simulation.bufferstop` or `<track>:bufferstop` gets the vehicle, the outcome, the track,
  the speed and the code of the outcome in it, and its events of those names run. With `physics.bufferstops auto` a
  free end with a model of a stop (`koziol*`, `*oporow*`, `prellbock*`, `bufferstop*`) standing within 3 m of it is a
  stop too, unless the track says `bufferstopN none`. The default is `marked`: only the ends the scenery marks; `off`
  turns the stops off. Any other free end keeps the derailment off the end of the track, and so does every end with
  `physics.collisions old`; `monitor` keeps it too and logs what the stop would have done. Notices: none until a
  scenery marks its ends or `auto` is set. Needs: the attribute in the sceneries (SVN), or `auto`.
- **The first image after a snapshot is loaded without a vehicle of the player is lit right**: it was drawn before the light
  of the day was worked out, black and white, for a moment. Notices: players who load snapshots to watch the scenery.
  Needs: nothing.
- **A snapshot of the simulation keeps the setting of the motor overload relay**: the switch of the high or the low threshold,
  the threshold in force and the current of the automatic start. Before, a locomotive loaded from a snapshot always had the
  low one, so it could trip in the heavy start it had been saved in, and an AI driver went on by other notches. Snapshots
  taken before load as they did. Notices: players who load snapshots. Needs: nothing.
- **A snapshot of the simulation keeps which couplers broke.** Before, a vehicle loaded had the damage and yet the driving aid
  (F1) didn't offer the repair which takes it off, and an automatic coupler torn off caught again. Snapshots taken before load
  as they did. Notices: players who load snapshots. Needs: nothing.
- **Welded track buckles in the heat** (#378) when the scenery or an event sets it; no effect otherwise.
- **A vehicle off the track (`physics.derailment new`) slides less far and no longer falls through the ground**
  (GH#556, #560). The friction on the ground goes from 0.3 to 0.45 on its wheels and from 0.5 to 0.7 on its side: an
  EU07 overturning at 130 km/h stops some 140 m on instead of 170 m. Where the terrain of the scenery has no ground
  under it (a hole, past what was gathered around it), the slope of the track bed ends 3 m under the ballast and the
  vehicle keeps its height beyond it, rather than sinking under the terrain. Needs: nothing; `old` and `monitor` are
  not affected.
- **A closed derailer derails a vehicle at its first bogie** (#855), with any `physics.derailment`. Before, the vehicle ran over
  it and derailed only as its trailing bogie got there, 9 m later for an EU07 and 20 m for a long coach. Notices: a vehicle
  standing with just its other bogie on a closed derailer derails now, and so does one whose derailer opens between its bogies.
  Needs: nothing.
- **The coupling of a vehicle off the track (`physics.derailment new`) pulls hook to hook** (GH#579). It drew the two
  ends together along the line between the faces of their buffers, which for ends side by side, almost touching along
  the track and 0.4 m apart across it, ran at 80-90 degrees to the vehicles: a coach derailing next to its neighbours
  pulled them off across the rails. Now it pulls along the line between the headstocks behind the buffers, some 1.2 m
  apart along, at about 18 degrees in that case. Notices: fewer neighbours pulled off by a coupling, more of the force
  of the coupling along the vehicles, a derailed train folding a little less (19 of 32 scattered trains of the unit
  test fold where 23 did). Needs: nothing; `old` and `monitor` are not affected.
- **Flank collisions at switches** (#591, `physics.collisions.flank`, default `yes`): with `physics.collisions new`, two
  vehicles on the rails on the two ways of a switch, short of its fouling point, meet by their bodies: they slow down,
  their sides crush, the corner that strikes may derail (new cause `flank_collision`, 16). Before, they went through each
  other. Notices: a train running past a vehicle that a scenery placed foul of a switch now hits it. With `monitor` the
  log tells of such contacts (`flank collision monitor:`) and nothing acts; `physics.trackcheck yes` lists at the start
  the vehicles standing foul of a switch (`trackcheck: <vehicle>: stands foul of the switch ...`). Needs: nothing;
  `physics.collisions.flank no` or `physics.collisions old` bring back the earlier behaviour.
- **Road collisions** (`physics.collisions.road`, default `yes`): with `physics.collisions new`, a road vehicle and a
  train meet at a level crossing by their bodies; with `physics.collisions.road.junctions yes` (default `no`, as the
  traffic of the sceneries doesn't give way at junctions and would wreck there) so do two road vehicles at a crossing
  of two roads. A train slows down a little and keeps to its rails; its end crushes only under a heavy lorry, and a
  push across it three times the climbing limit derails it. A car a train runs into, or a car in a hit closing in at 15 km/h
  or more, is a wreck (new derailment cause `road_collision`, 17): with `physics.derailment new` it leaves its lane thrown
  by the hit and slides to a stop on its tyres, otherwise it stops where it is; its driver no longer drives it. Two cars
  meeting slower, or a car running slower into the side of a train, only bump on their lanes. A car and a train closing
  in slower than 0.1 m/s don't hit (a car waiting with its nose a few cm inside a passing train), nor do a car and a train
  going along each other within 10 degrees (a tram street, a road beside the rails). A wreck thrown onto the road meets
  the traffic on its lane by the same rules. A car running into the one ahead on its lane at 15 km/h or more makes wrecks of both, whatever
  their masses (before, the legacy rule weighed by the masses derailed one or both). Before, road vehicles and trains
  went through each other. Notices: a train running through a crossing that a car stands on, or through road traffic
  crossing late. With `monitor` the log tells of the contacts (`road collision monitor: <train> would hit <car> at N
  km/h`) and nothing acts; `crashdamage no` and the debug mode leave only the log lines too. At the start the log says
  how many crossings the zones were made for (`road collisions: the crossing zones of ...`). Needs: nothing;
  `physics.collisions.road no` or `physics.collisions old` bring back the earlier behaviour.
- **Cars of the AI wait short of a level crossing while a train is on it or comes** (#964, `physics.collisions.road.yield`,
  default `yes`): with the road collisions acting (`physics.collisions new` and `physics.collisions.road yes`), a road
  vehicle of the AI stops 2.5 m short of the room of the rails while a rail vehicle is on the crossing or would come to it
  within 30 s, looked for 1.5 km along the rails to each side, also where the road of an older scenery tells it nothing of
  the trains. One too near to stop (it would need more than 6 m/s²) goes on over it. Before, the traffic drove on under
  the trains, which the road collisions make wrecks of. Notices: cars queue at the crossings before the trains; with
  `monitor` they drive on as before. Needs: nothing; `physics.collisions.road.yield no` brings back the earlier behaviour.
- **A switch run through from its frog end is told and kept** (#587): `switch <name> run through by <vehicle> at
  <v> km/h` in the log with any `physics.derailment`, the switch keeps it for the rest of the run (and in snapshots),
  and a scenery that declares the memory cell and event `__simulation.runthrough` is told. With `physics.derailment new`
  a run-through over 60 km/h derails the vehicle doing it (cause 14). What the damage does has its own key,
  `physics.derailment.runthrough`, default `no`: existing sceneries trail through switches set against the train in
  ordinary play (four td.scn cases do), so the switch obeys the throws and is run over from its points as before. With
  `yes` and `new` the switch refuses the throws of the events for the rest of the run and a vehicle running onto it from
  its points splits on its loose blades (cause 15); with `yes` and `monitor` the log tells both, once for a switch.
  Notices: one log line per run-through. Needs: nothing.
- **The cab shake is taken at the frame's moment** (#403, #414) and no longer moves in steps.
- **Station names keep their Polish letters** in the interface and timetables, a W4 finds its station by one key
  (#418). A station of departure written in capitals is still a stop (#343).
- **The map, the vehicle list and the vehicle panel show the letters of the names** (of tracks, signals, vehicles and
  trains); each such letter was a question mark or another sign there. Needs: nothing.
- **Timetable service flags** (#398): the header row `[ Flagi AI | ... ]` and station entries such as
  `kierownik=nie` change how the AI serves the train; a timetable without them drives as before. Old builds skip the
  header row.
- **The place of a `putvalues` event turns and scales with its include** (eu07/maszyna#599), as the nodes do. Before,
  only the origin moved it, so in a turned include a place other than `0 0 0` ended up elsewhere, and the AI saw the
  signal or the sign there. Notices: authors of turned or scaled includes with such events. An include which made up for
  it by giving the turned place needs the place as it is before the turn. Nine includes of the game (`pkp/w28.inc` and
  those of level crossings, `pkp/przejazd53n2t.inc` among them) give the place of the include once more after its
  `origin`, instead of `0 0 0`. Their events stay where they were, far from where they belong, and the error log names
  the files, with the number of the events of each.
- **New putvalues commands** for sceneries: `Crew:<vehicle> <cab> <flags>` puts an AI driver in a vehicle or takes
  it off (#422); `SignalAreaEnd` (#305, above); the parameter `H` after the coupling of a vehicle prepares it for
  hauling dead in a train, the "pullee mode" (#419).
- **A scenery can react to a derailment** (derailment event PR, optional): when it declares the memory cell
  `__simulation.derailment`, the simulator writes the vehicle, the cause, the track, the speed and the code of the
  cause into it on each derailment, then runs the event `__simulation.derailment` and the event `<vehicle>:derailed`
  when the scenery has them. Nothing is made or run for a scenery without them. See `tests/scenarios/README.md`.
- **`physics.fixedstep yes`** (#654, new, on by default; `physics.fixedstep no` brings back the steps split from the frame time): the simulation runs in frames of 20 ms of its own time,
  whatever the frame rate, and the vehicles, their headlights, the smoke and the cab shake are drawn between two of
  them, one such frame (20 ms) behind. The physicslog no longer depends on the frame rate. A drawn frame runs at most
  10 frames of the simulation and the simulation keeps at most 1 s of lag, both times the time acceleration. Off in a
  network session, whatever eu07.ini says. Notices with it on: the loading frames pass no time, so vehicles don't move
  while the scenery loads and a scenario can start differently (on td the EP07-424 consist under the entry signal
  drives into the station instead of out onto the line, and the free camera starts at rail height).
  The settings dump at the start of log.txt has the new line `physics.fixedstep`. With `test.step` the test mode
  shows it: the physicslog stays the same whatever the length of its frames.
- **`physics.lod`** (#657, new, off by default, `physics.lod 0`; `physics.lod 5000` turns it on): AI consists on a train run or shunting
  farther than this many metres from the player's train and from the camera, and from other vehicles, go kinematically:
  their driver decides as before, but the consist moves at one speed from the sum of its forces in ticks of 0.2 s, without
  the forces of each vehicle, the couplers and the brakes. Their axles still pass every track, so track events and isolated
  sections see them as before; in the fidelity checks the trains reach their stations within seconds of the full physics.
  Off in a network session, whatever eu07.ini says. The settings dump at the start of log.txt has the new line `physics.lod`.
  Not switchable, as it is a fix: an isolated section entered and left in one step no longer stays occupied for good (its
  free event waits in the queue behind its busy event).
- **`world.regions.release yes`** (new, on by default; acts only with `world.regions yes`, which is off by default;
  `world.regions.release no` keeps every region loaded, as before): a region of the logic (8192 m) that no vehicle with
  a driver or in motion has had within one region of it for 300 s of the simulation is let go of. Its tracks, wires,
  memory cells, models, sounds, events and launchers are deleted, and what the events changed of them (switches,
  speed limits, memory cells, lights, visibility, launcher timers) is kept; when a vehicle comes near again the region
  loads anew from the logic cache, gets that state back, and its `onstart` events don't run again. A region is kept,
  with the reason in the log, while anything outside it points at it: a vehicle or a driver's scan on its tracks, an
  event in the queue, an outside event, launcher, track or wire referring to it, a moving track, an isolated section
  shared with outside tracks. Nothing is let go of while a Lua script of the scenery runs. The log gets the lines
  `Logic regions: N let go of (world.regions), ...` and `Logic regions: N kept (world.regions), as ...`. On the
  synthetic Poland the physicslog stays the same bit for bit, and memory stays bounded however far the train goes.
- **`world.regions yes`** (off by default) now gives the vehicles and the events engines of their own for `Random()`,
  seeded from the run's seed and the frame and keyed by their names, as a test run without the assets already did; a
  vehicle or a trainset loading draws from one keyed by the name of its vehicle. Before, a consist standing with no
  driver in a region not loaded left out its draws, and every other vehicle got other random values (on
  l053_poludnie 74 of 76 physicslogs differed from the whole logic from the first frame). The values stay random, but
  are other ones than with `world.regions no` for the same seed; which regions are loaded, and when, no longer
  changes them.
- **`world.regions yes`: the statements of a trainset load together** (#767; `world.regions` is off by default). The statements
  of a trainset (`trainset`, `reversed`, `assignment`, its vehicles, `endtrainset`) now load together: those of a consist standing
  with no driver in the region of its tracks, unless the trainset holds a statement of a region other than those of its vehicles;
  every other trainset with the whole package. Before, a vehicle that made a track at the free end of its own
  (`TTrack::NullCreate()`) got the region of that track and loaded apart from its trainset, so the consist wasn't made and the log
  got `placed on nonexistent path` and `Bad trainset: empty trainset`. A consist with no driver whose trainset holds a statement of
  another region still loads with the whole package, and is made only when the region of its track is loaded at the start.
  Notices: on wrzosy_roj34800 the road car `auto_155` is there and drives, as with `world.regions no`, so it gets a
  physicslog, and in longer runs the road cars near it can drive otherwise than before. A trainset left open (no `endtrainset`
  before the next `trainset`) ends with the statement ahead of the next one.
  Needs: nothing.
- **`world.regions yes`: a load by regions keeps only what its regions can still replay, in temporary files** (#771;
  `world.regions` is off by default). Once the start is loaded, the statements of the regions waiting and of those that can be
  let go of stay, and the rest of the statement table goes. The tapes of the segments they are on move from memory into
  temporary files next to the logic cache of the scenario, `<scenario>.logic.eu07.<hex>.tape.tmp` (`.trainsets.logic.eu07.` with
  trainsets chosen in the launcher), tens of MB on the large
  sceneries, mapped read-only from there; the memory they held becomes pages backed by those files, which the system can drop and
  read again. The files go when the scenery is unloaded or the game ends; those a crash left go when a later load of that scenario
  writes its own or records its cache. When no region waits and none can be let go of, nothing is written and the state of
  the load goes. The log line `Logic regions: ... kept for them ...` tells what is kept. With `world.regions.release no`, or
  on a scenery that runs scripts, a region a snapshot had let go of now stays loaded when the snapshot is put over the scenery,
  and gets the state the snapshot kept for it, its deferred launches included; before, it was let go of again. Needs: nothing.
- **A snapshot of the simulation keeps what the events changed of the models** (Ctrl+Shift+F9, `--snapshot-at`). After
  `--load-snapshot` the barriers and the arms of the semaphores stand where they were, an animation under way goes on and
  launches the event at its end, and the skins changed and the models, tracks and wires hidden or shown by events stay so. Before,
  all of these were as at the start of the scenery. The turntables and the animation clips of models still aren't kept.
  The format of the snapshots is of version 4. Older ones load as before, with a line in the log, and one of a newer version
  is refused: before, it was used for what the game knew of it. Notices: players and testers who load snapshots. Needs: nothing.
- **A snapshot of the simulation keeps the weather changed since the start**: the described clouds, fog, wind and
  precipitation with the change under way, the snow, the state of the rails, the ice on the water and the tracks the trains
  cleared of the snow. Before, only the overcast, the range of the fog, the temperature and the wind of the moment were kept,
  and the snow which fell in the run was gone after `--load-snapshot`. With a weather chosen by the player (`weather.mode`)
  all of it is kept. The water and the ice on the brakes still aren't. Older snapshots load as before. Notices: players
  and testers who load snapshots. Needs: nothing.
- **A snapshot of the simulation keeps the lights and the radio of the cab the player is in**: the lamp of the cab, the
  lights of the instruments, the desk and the timetable, the volume of the radio, and the broadcast receiver with its
  station. Before, after `--load-snapshot` the cab was dark and its radio at the volume of the settings. The view of the
  camera still isn't kept. Older snapshots load as before. Notices: players who load snapshots. Needs: nothing.
- **The launcher of the game has a list of the saved games** ("Saved games", beside the list of the scenarios): the
  snapshots written with [Ctrl]+[Shift]+[F9], the newest first, with the vehicle, the time in the game and the date. One is
  loaded with its scenario, trainsets and seed, or deleted, after a question, its own file only. The list tells of a
  scenery whose files changed since, or are gone. When a game loaded from the list doesn't fit its scenery, a window says
  so and asks whether to start the scenario from the beginning or go back to the list, which starts the game again with
  `--saved-games`; `--load-snapshot` still tells it in the log only. Notices: players. Needs: nothing.
- **A snapshot of the simulation keeps the scenario and the trainsets it was started with.** Without `-s`,
  `--load-snapshot` loads that scenario, with the trainsets chosen in the launcher of the game. When the file of the
  scenario isn't what it was, which is so for each copy `$<scenario>.scn` after another start from Starter.exe or
  StarterNG, the text of the snapshot is written to that copy and loaded; the scenario itself is never written. Before,
  such a snapshot was refused, as the vehicles were other ones. With `-s` the file named loads, as before. A snapshot
  takes up more room by the size of the scenario, some 100 kB at most. Notices: players who load snapshots.
  Needs: nothing.
- **`world.streaming yes`** (off by default; acts only on a load from the cache of the shapes, with `world.binary` and
  `world.terrain` on and the Vulkan or OpenGL 4.6 renderer, not in the editor) makes the shapes of a section on the
  threads of the geometry streamer when the section comes near the camera, and lets go of their meshes after
  `modelstreaming.evictafter` seconds (30 by default) away from it, whatever `modelstreaming` says (#774). A section is
  drawn whole once its shapes are there. If they aren't yet, the far terrain stands in for it in the main view
  (`gfx.terrain.far` on, on the plane); elsewhere (shadows, reflections, without the far terrain, on a curved world)
  the section is missing till they come. The ring around the camera and the loading screen make this rare. A block that
  can't be read again leaves the section drawn without those shapes. The meshes of the sections don't count against
  `modelstreaming.budget`. The log gets `Shape cache: the shapes of the sections are made and let go of by the geometry
  streamer (world.streaming)`. Notices: memory and frame times on large sceneries; a section appearing late after a
  jump of the camera. Needs: nothing; `world.streaming no` behaves as before.
- **`world.binary.standalone yes`** (off by default; with `world.binary`): a source file of the logic cache of a scenario that
  isn't there counts as stamped, as the cache is its only source, so a scenery whose map files (`.scm`, `.inc`) are gone loads
  from its logic cache; a file that is there, even one that can't be read, still has to match its stamp, and the engine and the
  settings still have to match (#958). The log gets `World format: N of the M source files of the cache aren't there, the cache
  stands for them (world.binary.standalone)`. Needs: nothing; `world.binary.standalone no` behaves as before, a missing file
  making the cache out of date. With `world.source` too, a package of the world source none of whose map files is there is read
  in place of them, as long as it was made with the settings of the load (#965); the log gets `World source: the files of the
  map of the package "<folder>" aren't there, the package is their source`. With `world.source` too, the compiler writes the
  packages in their binary form, version 5, which a build before it doesn't read (docs/world-format-eu07.md, section 13, "The
  binary form of a package"); the packages of the text form are read as before, and with `world.binary.standalone no` they are
  what it writes.
- **The packages of the world source are read by default where a scenario has some** (`world.source.read`, on by default,
  #1033): a scenario one of whose include directives opens a file with a package in `scenery/source/` that it can read (the
  package stands for a part of its text, and it is current with the files of its map or none of them is there) is read as with
  `world.source yes`: its maps from the packages which stand for its text and are current (the files of the maps out of date
  against them are read instead, with the log line `World source: the package "<folder>" is out of date (...)`), and from a
  package whose map files aren't there (stage E3, as with `world.binary.standalone`), and a template, catenary or other file it
  reads as a file from its stored file in `scenery/source/files/` when that file isn't there (the log says `World source:
  "<file>" isn't there, read from its stored file "<stored file>"` unless `world.binary.standalone` is on). The scenarios without
  such a package (none, only those of other scenarios of the map, or only out of date ones), the editor, `--build-caches` and
  `EU07_WORLD_SOURCE=write` load as before. Notices:
  - Such a load uses no logic cache and no binary terrain file of the scenario (`.sbt`) and writes neither, and `world.terrain`,
    `world.streaming` and `world.regions` have no effect on it; the log says so: `World source: "<scenario>" includes maps with
    packages, read from them (world.source.read): ...`. It parses the scenario and the packages on every start, which costs
    time against a start from a current logic cache (see the numbers of #1033).
  - `world.source yes` alone now reads the packages whose map files are gone and the stored files too, which it did only with
    `world.binary.standalone yes` before, and `world.source no` set explicitly no longer keeps the packages out: that takes
    `world.source.read no`.
  - The editor reads the maps whose files are gone from their packages and the stored files with `world.source.read` too, not
    only with `world.source yes` and `world.binary.standalone yes`; with the files of the maps there nothing changes in it.
  - Needs: the packages in `scenery/source/`; without them nothing changes. `world.source.read no` brings the old loading back:
    packages only with `world.source yes`, and the editor as before.
- **`world.binary` is on by default** (#735; `world.binary no` brings the old loading back): the logic of a scenery
  is kept in a cache file next to it, `<scenery>.logic.eu07` (the parts of the maps it shares with other scenarios in
  `logic/` beside it), and read back from it while its sources are unchanged. Notices:
  - The cache is recorded on the first start after every update of the exe (the cache holds the build's identity, as
    the tokens it holds are the ones the loader of that build asked for), and after a change of the files of the
    scenery. That start takes longer on large sceneries (calkowo_v2 160 s instead of 63 s, null renderer, Steam data);
    the next starts are as fast or faster (calkowo_v2 45-60 s, line 107 3 s instead of 10-13 s, with less memory:
    0.8 GB instead of 2.2 GB). StarterNG starts `$<scenery>.scn`, which has a cache of its own: a start with other
    consists, time or weather than the last one (a random overcast too) records it again, but only the scenario file:
    the includes which are as they were (the same file, parameters, transformations and settings at the directive) are
    taken over from the shared segments of the cache out of date, or of the cache of `<scenery>.scn`, unless
    `world.terrain` is on (calkowo_v2 37 s
    instead of 101 s for a whole recording and 32-43 s with `world.binary no`; peak 3.9 GB, against 3.8 GB and 3.3 GB).
    The cache names the include each shared segment holds in a new block (`INCL`). The trainsets chosen in the
    built-in launcher go into `<scenery>.trainsets.logic.eu07`, which leaves the cache of the scenario as it comes.
    With `world.terrain yes` (or `gfx.geometry.compact.cache yes`) the caches of the shapes and of the heights are named
    the same way (`$<scenery>.shapes.eu07`, `<scenery>.trainsets.shapes.eu07`, `.heights.eu07` alike), one for each
    cache of the logic, instead of one per scenery shared by all of them, which every other start wrote over.
  - While the cache is replayed, the table of its statements and the parts of its tape under 64 MB are held until the
    load ends: calkowo_v2 (2.8 million statements, about 0.3 GB of table) peaks about 0.4 GB higher than without it.
  - The geometry files get names of their own: `<scenery>.unbounded.sbt` and `<terrain file>.unbounded.btf`. A
    `<scenery>.sbt` which is there and has nothing in the sections along the edge of the square of +-250 km is read in
    place of the first; otherwise the first start reads the scenery from its text and writes `<scenery>.unbounded.sbt`,
    and the cache is recorded on the second start, so a scenery without terrain files and without a usable `.sbt` has
    two slow starts. A scenery reaching past +-250 km gets no `.sbt`: its geometry is replayed from the cache on every
    start and loaded whole, with no `.sbt` to defer its sections. It keeps the nodes past +-250 km instead of leaving them out or putting them into
    the sections at the edge.
  - Turned off again, the classic `.sbt` and `.btf` files are written next to the `.unbounded` ones, which stay, as do
    the logic caches.
  - Where the folder of the sceneries can't be written, the scenery is read from its files as with `world.binary no`,
    with the log line `Logic cache not recorded`.
  - On td, Glinojeck, l053_poludnie, calkowo_v2, baltyk_skm1 and line 107 the physicslogs stay the same bit for bit.
- **With `world.terrain yes` an included `.sbt` that gives the geometry of the scenery is used** (#766; off by default
  until #772): where the load without the key takes the file of a `terrain x.sbt` directive (line 107), the key gives
  way to it, and the load goes on as without the key from there, with the default `.sbt` of the scenario where there is
  one; the log says `Included SBT file: ...: world.terrain gives way to it`. Such a scenery gets no cache of the shapes,
  and so no height layer (`world.terrain.heights`) and no far terrain (`gfx.terrain.far`). Two cases decide apart from
  the load without the key, and the key doesn't give way there: text shapes ahead of the directive while the scenario
  has its own `.sbt` (without the key they're skipped for it), and `FirstInit` ahead of the directive with no `.sbt` of
  the scenario. The only sceneries of the SVN with such a directive, the two of line 107, have neither. Needs: nothing.
- **A diesel-electric can have a main circuit of its own parts** (#768): the generator by its windings, the field
  regulator, the groups of motors with their overcurrent and wheel-slip relays, the relays of the field shunting and the
  emergency contactor, each from an optional section of the `.fiz` (see the table below and `docs/st43-physics.md`).
  Without the sections a vehicle runs as before; with some of them but not all it runs as before and the log says what
  is missing. Notices: nobody until `dynamic/pkp/st43_v1` takes `docs/st43_v1/st43.fiz`. The ST43 then pulls 9 to 16 %
  less between 20 and 100 km/h (it keeps the book's 1350 kW at the generator, not the engine's whole 2100 KM), its
  group relays trip at 1250 A when notched up too fast (above about position 9 standing), the motor blowers have to be
  on, the field shunting follows the current rather than fixed speeds, and on R the brake has two stages. Needs: the
  `.fiz` and the `hvcurrent1:` line of the `.mmd` of #768, after a build with it is out.
- **The main circuit of a diesel-electric can stand on an alternator with a rectifier** (branch `feat/sp32-de-physics`,
  #780, a model of its own in `physics/components/sp32/` on top of #787): `Alternator:` with `AlternatorLimit:` in place of
  `MainGenerator:`, a field
  regulator of plates without resistances which also watches the revolutions of the engine and the current
  (`Plates`, `SpeedBand`, `CurrentLimit`, `BoostProtection`), and stages of field shunting by the voltage of the
  alternator (`OnVoltage`, `OffVoltage`, `StageDelay`, `OffDelay` of `FieldWeakening:`), see `docs/sp32-physics.md`.
  Without the new sections and keys a vehicle runs as before, the ST43 included. The `.fiz` gives `LoPP=3.5` rather
  than the 0.34 MPa of the pipe at the full service braking, so that the LSt of MaSzyna, whose impulse chamber stops at
  1.5 bar, fills the cylinders to the 0.42 / 0.60 MPa of the manual (with 3.4 they stop at 3.94 / 5.63 bar).
  Notices: nobody until `dynamic/pkp/sp32_v1` takes `docs/sp32_v1/sp32.fiz`.
- **With the train heating raising the revolutions, the field regulator holds the load of the raised revolutions**
  (#780). On a vehicle with the SP32's main circuit (`Alternator:`), `HeatingRPM` and `HeatingP`, a position whose
  revolutions are under `HeatingRPM` now takes the power `LoadSchedule:` gives the first position that has them;
  before, the engine turned at `HeatingRPM` with the power of the lower position. Notices: no vehicle of the SVN (the
  ST43 has no `HeatingRPM`). Needs: nothing.
- **The train heating fed by a generator of the engine loads it by the voltage of that generator** (#780). With
  `DieselTorqueModel=Yes`, `Heating=Generator` and `HGeneratorMaxVoltage`, the heating takes `HeatingP` times the square
  of the generator's voltage to `HGeneratorMaxVoltage`, so less under `HGeneratorMaxRPM` wherever the voltage is lower
  there (on the SP32, whose two voltages are the same, only under `HGeneratorMinRPM`). Before it took
  the whole `HeatingP` at any revolutions, which stalled the SP32's engine when the heating was switched on at idling.
  Notices: no vehicle of the SVN (none has both). Needs: nothing.
- **The SP32 brakes with its motors on their resistors** (#1038).
  `RheostaticBrake:` (`Resistance`, `FieldCurrent`, `CurrentLimit`, `SwitchDelay`, `FanVoltage`) on a vehicle with the
  SP32's main circuit (`Alternator:`): the force of the rheostatic brake comes from the currents of the motors, each
  group on its resistor, the fields fed by the alternator, see `docs/sp32-physics.md`. Against the lever brake of
  `EDBrakeFmax` and `EDBrakePmax` it had before: at full effort about the same force over 44 km/h and under it a force
  that goes with the speed as before; on a lower position the force now rises with the speed up to the limit of 820 A
  rather than being a fixed share; the brake comes on 2 s after the lever, and the drive 2 s after the brake; the
  ammeters of the groups show the currents of the resistors, and the engine carries the fields. Without the section
  the SP32 brakes as before. Notices: nobody until `dynamic/pkp/sp32_v1` takes `docs/sp32_v1/sp32.fiz`. Needs: nothing.
- **The SP32 gives less power on the positions under the last** (#1038). The
  `LoadSchedule:` of `docs/sp32_v1/sp32.fiz` goes with the cube of the revolutions, as the power curve of a published
  characteristic of the M820SR does, rather than with their square, which was an assumption: 120 / 174 / 284 / 431 /
  623 / 778 kW on positions 1 / 3 / 6 / 9 / 12 / 14 where it had 239 / 307 / 425 / 562 / 719 / 834, and at 30 km/h a
  tractive effort of 9.6 / 15.1 / 26.2 / 41.4 / 61.0 / 76.8 kN. The last position is as it was. No code changes with
  it. Notices: nobody until `dynamic/pkp/sp32_v1` takes `docs/sp32_v1/sp32.fiz`. Needs: nothing.
- **The main circuit of a diesel-electric can be excited by an exciter with a carbon-pile regulator, and its engine can
  have a centrifugal governor with steps of the fill** (#773, on #768): the exciter with its three
  windings, the regulator and its tachogenerator, two groups of motors with their fields ahead of their armatures, a
  resistor shunting the fields of each and a bridge between them for the wheel-slip relay, the field shunting by the
  field current of the generator with its thermal relay, the map of the engine at its part fills, the compressor and the
  fans on its shaft, each from optional keys, sections and tables of the `.fiz` (see the table below and
  `docs/sm41-physics.md`). Without them a vehicle runs as before. With some of the circuit's sections but not all it
  runs without the circuit, its current and force by `WWList`, and the log says what is missing; the keys of the
  governor are the engine's and act with the circuit or without it, with `DieselTorqueModel=Yes` only (`GovernorDroop`
  with `DieselFillSteps:` in place of the PI governor, `DieselPartLoad:` for the moment and the fuel, `CompressorShaftPower` and the auxiliary powers on the
  shaft). With the steps of the fill, the governor goes by the step of position 0 whenever the engine is held idling
  (`dieselEngineHeldIdle()`, the same condition as the revolutions set: the pressure switch unless
  `PressureSwitchExcitation=Yes`, the load shedding of #769, or the main circuit); no file has both. Notices: nobody until `dynamic/pkp/sm41_v1` takes `docs/sm41_v1/sm41.fiz`. The SM41 then:
  runs its engine up to 900 rpm on S with nothing closed, closes its line contactors on X (only there: opened over it, they wait for the controller back on X) and excites from 1a; holds the
  revolutions of each position (845 to 1100 rpm) with the generator at 150 to 355 kW in place of the 180 to 412 kW of
  its `WWList`; pulls 175 kN at 4 km/h, 60 kN at 20 and 16 kN at 80 km/h on 7i, by its circuit and not by
  `Ftmax`, `Vhyp` and `Vadd`; shunts its field at 31 km/h on any position which reaches the top of the voltage, not
  only on 7i, the engine falling to its first step for the second and a half it takes; its ammeter shows the current of
  the generator (standing on 7i 2110 A with the windings at 60 °C, 1910 A at 90 °C); its brake blocks press with a third of
  the force (cylinders of 10" as the book has them, not of 0.236 m radius); its group relays trip at 1350 A; its
  wheelsets slip each on its own (`AdhesionModel=Polach`) and a bogie spinning hands its current to the other through
  the bridge. Cold, on 7g to 7i the engine is pulled down to 1030-1070 rpm between 12 and 40 km/h. The file changes besides,
  each by the books (`docs/sm41_v1/sm41.fiz` says where from): 62.5 t (`M`, was 62 t) and `Mred` 8155 kg (was 10 000);
  the bogies `Ad` 2.2 m, `Bd` 5.5 m, `Rmin` 50 m (were 1.75, 10.3 and 100 m); the hand brake `MBF` 51.2 (was 85);
  `BCS`, `BRE`, `BVV`, `BDelay1`/`3`/`4` 18/52/24 s (were 15/35/25) and `MinCP` 7.5 bar; the compressor is driven by the
  engine (`CompressorPower=Engine`, was `Main`), so it stands with the engine; the local brake `MaxLBP` 4 bar; the sand
  `SandCap` 300 (was 400); the controller's step `SCDelay` 1.25 s (was 0.4); the water and the oil of the engine have their limits, so it can overheat.
  Needs: the `.fiz` and
  the `hvcurrent:` line of the `.mmd` of `docs/sm41_v1`, after a build with it is out.
- **The AI notches a diesel-electric past the positions under the one which closes its line contactors** (#773). It used to wait for the contactors from the first position on; with `ExcitationSteps:` closing them
  later (the X of the SM41 after its S) it goes on up to that position and waits there. Notices: nobody without
  `ExcitationSteps:`. Needs: nothing.
- **Folding doors move as the coach ones do** (#597). A door with `DoorOpenMethod=Fold` no longer turns at a constant
  speed: opening, it is fastest at the closed door, slows down around half way and creeps to a stop; closing, it
  swings to half way and then shuts. Its position follows its wings, so it counts as open or closed only when they
  are. Without the new optional `DoorFoldHold=<s>` in the `Doors:` line of the `.fiz` the times are the same as
  before (range / `OpenSpeed`, range / `CloseSpeed`), only the shape of the motion changes. With it, a closing door
  holds at half way for that many seconds, the wings rocking a little, and is closed only after the hold, so the AI
  departs later. With the data proposed for the SVN (the 45 coach `.fiz` files with folding doors in `dynamic/pkp`:
  `11xa_v2`, `14xa_v1`, `110a_v2`, `111arow_v1`, `11xa-techniczne_v1`, `bdhinu_v1`, going from `OpenSpeed=70
  CloseSpeed=400` to `OpenSpeed=32 CloseSpeed=53` with `DoorFoldHold=3.3`) every stop of a train with these coaches
  gets about 1.4 s longer opening, 1.3 s longer closing and the 3.3 s hold, about 6 s in all; worth checking the
  slack of AI timetables with many stops of them. The rocking draws random numbers only for a hold, so vehicles
  without the key keep their sequence; with it, the values drawn after the first hold differ, and so do runs compared
  byte for byte from there on. Other kinds of doors (`Shift`, `Rotate`, `Plug`) move as before, and so does a wing set
  to `Fold` by `animdoor:` on a vehicle with doors of another kind. Notices: players and AI timetables on trains with
  folding doors. Needs: the `DoorFoldHold` data for the hold; nothing otherwise.
- **A diesel engine over its `EngineMaxTemperature` sets the fault and doesn't start** (#747). The engine too hot lights
  the malfunction lamp (`PA`) as too hot water or oil do, and a start isn't possible until it is 8 degrees under the
  limit; an engine already running keeps running. Before, it only lit the overheat lamp. Notices: vehicles with the
  optional `.fiz` key; none of the Steam install has it. Needs: the key.
- **Road vehicles: the collision search gives back the coupler of the vehicle found** (#747). A car passed by beside the
  lane (oncoming, or parked on the other side) nearer than the car ahead made the search give the coupler of the one
  passed by with the car ahead, and a hit then took the speed of the car ahead the wrong way round (the case
  `eu07_td_road_pass_by_coupler`: 55 km/h instead of 36). Notices: road traffic hits with `physics.collisions new`.
  Needs: nothing.
- **A session started while the local date and the UTC date differ starts on the local date** (#750). In Poland that
  is the first hour after midnight (two in summer); before, the simulation began a day earlier at the right hour.
  Notices: a session started then has another day and weekday, and without `movelight` another season and sun; the
  snapshots record another weekday. At any other time nothing changes. Needs: nothing.
- **The clock taken from the system keeps its seconds** (#1195). With `scenario.time.current yes` or the live weather the
  simulation started at the full minute, up to 59 s behind the clock of the system; now it starts at its second, still
  behind by the time the scenery takes to load. Notices: the start against the timetable, up to 59 s later than before.
  With the time of the scenery or `scenario.time.override` nothing changes. Needs: nothing.
- **The disconnectors of the catenary on the back or the side of the pole, their leads movable** (this branch,
  `siec-odlaczniki`). An assembly across the track (odd cards) now stands behind its pole, away from the track, and one along
  the track (even cards) on a side of it; `other_side` in its `disconnector` entry, a checkbox in the editor, puts the latter
  on the other side. Before, both stood in front of the pole, towards the track, which there practically never is. The
  leads clamp onto the wires `from_at` / `to_at` m from the pole along the span (sliders in the editor, up to the length of the span or short of a section insulator in it, negative
  - in the span on the other side of the pole); without them 1.5 m as before. A disconnector the editor puts between two
  chains starts open. One with "from" and "to" at the same point bridges the section insulator at it (its leads before and after it, closed); without an insulator there the editor won't add it and the log says it does nothing. On a gantry its lead runs along the beam on the supports on its top chord. In the editor a disconnector can be renamed (the outlets of the substations follow it, events of the scenery switching it by name don't), a section insulator can get a name (`name <name>` at the end of its `insulator` entry, written only when set), and after renaming a chain the editor offers to name its poles after it (`<chain>_S1`, `_S2`, ... in their order, with every reference in the file, the shared running and the pull-offs going on from them included; it drops the undo steps, so it asks; a pole already named after another chain stays, a chain with its default name changes nothing), and new poles put into such a chain get such names. Chain names differing only in case are refused: the spans are named in lower case. A tension overlap of two chains is shorted (connectors 0640, current) unless the ends of the chains
  at it are insulated, whatever their power sources are called; before, other names kept it apart without insulators, and
  the insulation of either chain at its other end took the connectors off too. A shorted overlap on staggered poles (no
  ends within 3 m) now joins the nearest ends in the circuit; before, the current didn't go through it. The log names the
  overlaps of chains with other power sources that aren't insulated. The editor's Power page places a disconnector,
  feeder or between two chains, from lists of chains and poles (or the pole selected), and moves the ends of one already
  placed the same way; its lists of disconnectors and section insulators fold, filter and scroll, and the Wires page lists
  the chains, with the name of the selected one editable (its disconnectors and connections follow). The insulators of an
  insulated overlap can be left out of the drawing ("isolated start|end ... hidden"; on the line there is nothing left to
  short going off to the anchor): no insulators and no break in the wires, the overlap still insulated. Notices: scenery
  authors of the new catenary (#703).
  Older builds report the new entries of a disconnector as unexpected tokens. Needs: nothing.
- **The catenary's Y rope at a low suspension, and a suspension without one** (this branch, `siec-y-niskie-hk`). Where
  the system height at a suspension (the messenger over the contact wires) is under 1 m, the Y rope there takes the
  shortest length of the table of its type (`y_length` of `traction_*.txt`: 7 m for YwsC120-2C, after card 23-0587,
  execution 7) rather than the one by the span; the catalogue has its tables for 1.70 m only. A suspension can also have
  no Y at all: `no_y` in its `node … suspension` entry, set in the editor ("No Y suspension here", under Adjustments),
  writes `noy start|end` to the spans on both sides. Before, a low suspension got the full Y, which ran down into the
  hangers and the contact wires. Notices: scenery authors of the new catenary (#703), at low bridges and the like.
  Older builds skip `noy` of a span; a suspension with `no_y` gives them an error in the log. Needs: nothing.
- **The exact pi where the code had a rounded one** (#872). The nozzle areas of the `TEStED` valve (3.14159) and of the
  Oerlikon distributors and relay valves (0.7854 for pi/4), the angular speed of the engines and the power of the
  inverter drives (2 pi rounded to a `float`), the phase of the rocking of the folding doors (6.283), the angles of the
  sun and the moon, the volume of the drops on the windscreen and the angles in the shaders now come from the exact value.
  In the physics the difference is in the 5th significant digit (the doors) or further. Notices: nobody by eye; anyone
  comparing physics logs or the results of scenario tests digit by digit with those of an older build. Needs: nothing.

- **Every other deer is a herd of five wild boars** (#890). With the deer on (`deer yes`, the default since #573), each
  time an animal is put ahead of the train it is, at random half the time, a herd of wild boars rooting on the track
  instead of a deer. Frightened by the horn or the train coming near (the same `deer.*` keys), they gallop away along the
  track ahead of the train and veer off it to the side with ground to run over, then root again where they stopped. Like
  the deer, they are not part of the scenery (not saved, not edited). Notices: players, without changing anything;
  `deer no` turns off the boars with the deer. The log has `Wild boars put at ...` and `Wild boars not put at ...: <reason>`
  lines next to those of the deer. Needs: the models `models/animals/dzik_ryje`, `dzik_zryw`, `dzik_start`, `dzik_galop`,
  `dzik_stop` with their `.mat` and VAT textures (in the SVN); without them only deer are put, quietly.
- **A weighing valve loaded at the empty mass brakes** (#929). A `.fiz` whose `MaxBPMass` equals the empty mass of
  the vehicle made the load coefficient of the distributor divide by 0: the brake never applied. Such a valve now
  weighs nothing and gives the whole of `MaxBP`. Notices: drivers of vehicles with such a `.fiz`, which brake now.
  Needs: nothing; other values give the same coefficient as before.
- **`world.planet`: a scenery goes to its place on the planet, the sun of the planet is that of the place** (#981).
  Before, every scenery went onto the fictional planet with its zero at latitude 0, longitude 0, so the sky over the
  camera (`sky.cameraplace`) was that of the equator: days of 12 hours all year, a high sun, local time about 1 h 16 min
  off. Now the `//$g` line of the main `.scn` (only that file, not its includes) decides: `PUWG1992 <E> <N>` puts the
  zero of the scenery at its real latitude and longitude, turned so that its north lies along the north of the grid,
  with the lengths of the file kept; `EU07-424` puts the fictional grid around 52° N 19° E (its point of 500/500 km
  there), so its sceneries still join each other; a scenery with no line, or with a system the game doesn't know,
  goes to 52° N 19° E, so its sun is the one of the plane (19° E 52° N). The log says which placement was used
  (`world.planet: the scenery goes onto the fictional planet ... by its //$g ... line` or `with no georeference`).
  Notices: players with `world.planet` on: the sun, the moon and the length of the day. The logic caches and the
  world source packages made on the planet before are not read and are made again once, on the first load (the
  place on the planet, or `world.planet.ecef` and the body, is now a part of their key; those of the plane are untouched).
  `world.planet.ecef` places the scenery as it did.
  Needs: nothing.
- **A lines node without `endline`, or a material of a triangles node without `endmaterial`, ends where the text
  ends** (feat/world-source-geometry-records). Before, the loader read on past the end of the file forever and the
  game hung while loading; the triangles node already stopped there. Notices: authors of a broken file, whose load now
  goes on (the node takes what was read). Valid files load as before. Needs: nothing.

- **The BR 285 apart from the other vehicles, on purpose** (#1004). The BR 285's physics is a model of its
  own in `physics/components/br285/` (namespace `physics::br285`), read only from sections of its own (`TraxxDrive:`,
  `TraxxLoadLine:`, `TraxxBrakeResistor:`, `TraxxSlipControl:`, `TraxxMotors:`, `TraxxInverters:`, `TraxxBrakeDiscs:`,
  `TraxxCooling:`), as the SM41, ST43, ST44 and SP32 have theirs. Its cooling (`physics::br285::EngineCooling`,
  `TraxxCooling:`), its emergency start (`TraxxDrive: EmergencyStartTime, EmergencyStartTemp`) and its sand before the
  outer wheelsets (`TraxxSlipControl: SandMu0Gain, SandMu0GainTrailing`) are its own too: the shared `Cooling:`, `Engine:` and `Polach:`, which the ST44 and every vehicle with the law of Polach read, `dieselengine.h` and `devices.h` are as on `staging`, and `dieselcooling.cpp` only takes the formulas of its heat exchangers from `physics/components/heatexchange.h`, where the BR 285's cooling takes them too, unchanged.
  The shared code has only hooks which do nothing for any other vehicle: `physics::EngineCooling`, the interface the
  vehicle steps and reads a cooling by, which the shared `DieselCooling` implements as it was, and `OwnCooling()`,
  `UpdateStart()`, `StartsCold()` and `Sand()` of `DieselElectricMainCircuit`. Why: the diesels differ from the
  electrics and from each other (the heat of their engines, their losses, their pumps and fans), and a law shared by
  all of them, fitted to one, moves the numbers of another; a fix to one type of locomotive is a change of its own directory and leaves the others as they were. What the BR 285 still has in shared code, and why, is listed in
  `docs/br285-physics.md` ("The BR 285 apart from the other vehicles"). The BR 285's own snapshot record
  `dieselcircuit` has 44 numbers (the state of its cooling at the end); the shared record `cooling` is never
  written for it. Notices: nobody; every number of the BR 285 is as it was, every other vehicle runs as before
  (the golden traces of the base of this branch match exactly). Needs: `docs/br285_v1/br285.fiz`.
- **BR 285 (TRAXX F140 DE): a main circuit driven by the effort set, not by positions** (#1004): a
  diesel-electric whose `.fiz` has `TraxxDrive:`, `TraxxLoadLine:`, `TraxxBrakeResistor:`, `TraxxSlipControl:`,
  `TraxxMotors:`, `TraxxInverters:` or `TraxxBrakeDiscs:` gets the main circuit `physics::br285::MainCircuit`
  (`physics/components/br285`): the integrated controller (`EIMCtrlType` over 0, here 3 with `UCList:`) sets a tractive
  effort, the circuit gives the force at the rims by the envelope `F0 + Fslope * v` and `Pwheel`, loads the engine
  along `TraxxLoadLine:` and sets its revolutions by the power asked for; the DC link has `Udc` at the rated
  revolutions and never under `UdcMin`. The force changes by `ForceRate`; `EtaConv` and `EtaMotor` are the efficiencies
  of the converters and the motors, `AuxPower`, `ConverterPower` and the fans of the motors (`MotorFanHigh` over
  `MotorFanForce`, else `MotorFanLow`) are taken from the DC link, `LineMargin` and `Anticipation` set how the engine
  is led up its load line (every key with its unit and default in the table "Data keys that need new data"). There
  is no `WWList` and no `MotorParamTable`; the engine is that of `DieselTorqueModel=Yes` with `DieselFullLoad:`. Such
  a circuit is in charge with the integrated controller too (`DieselCircuitInCharge()`), which no other model is.
  The numbers of the drive are those of the file alone: left without one of its sections, without `F0`, `Pwheel`,
  `ForceRate`, `EtaConv`, `EtaMotor` or `Udc`, or with a load line which doesn't rise, the circuit logs one line
  naming what it needs and the vehicle has no tractive force; the drive by the table of the positions is not taken
  in its place. The engine then idles at the revolutions of the first row of `TraxxLoadLine:`, and without any row
  it has no idling revolutions and is not run. With the effort under 0 the motors brake (the dynamic brake): the
  force, against the motion whichever way the reverser is set, is the share the controller sets of the envelope
  `DynBrakeForce` (from `DynBrakeFullSpeed` up, falling evenly to none at rest under it) and `DynBrakePower`, times
  the share of their rated power the braking resistors can take; it changes by `ForceRate` like the tractive force,
  and there is none with the engine stopped, the line breaker open or the reverser in neutral, and none standing. A
  force which would drive the vehicle is never kept while the brake is asked for: with the reverser turned round at
  speed the force of the brake starts again from none, against the motion. What the motors give
  the DC link feeds its auxiliaries first, the rest goes to the braking resistor of `TraxxBrakeResistor:`, the chopper
  holding the link at `Udc`; the rectifier then gives nothing and the engine idles, carrying only the fan of its
  cooling (and what the auxiliaries still miss where the motors give less than they take). Each of the `Branches` of
  the resistor warms by its power (`Capacity`) and is cooled by the one fan of the resistor, of two speeds (`UA`, `UALow`, `UAStill`; fast
  over `FanHighPower` or `FanHighTemp`, slow over `FanLowPower` or `FanLowTemp`, stopping under `FanStopTemp`, taking
  `FanHighDraw` or `FanLowDraw` from the DC link, once for all the branches); its resistance is `R20` rising by `Alpha`, and between `Tderate` and
  `Tmax` the power it may take, and the force of the brake with it, is taken back to nothing. Rolling against the
  reverser with a tractive effort set the force at the rims stays that of the envelope from rest, the motors give its
  power back the same way, and the force is no more than the resistors and the auxiliaries take the power of (217.7 kN
  at 30 km/h); this limit is an assumption, the maker's papers and the reference model say nothing of this case. A
  file with `DynBrakeForce` and no `DynBrakeFullSpeed`, or no `TraxxBrakeResistor:`, or with that section without `Branches`,
  `R20`, `Power`, `Tmax`, `Capacity` or `UA`, leaves the circuit undefined with the one line in the log; with neither
  the vehicle drives and has no dynamic brake. While the motors brake by the effort the vehicle's dynamic brake shows
  as on (`brakes.electrodynamic.on`: the lamps `i-dynamicbrake:` and `i-braking:`, and the engine voltmeter of the cab,
  which shows 5 times the motor current then, as for every vehicle), and the sound `brakingresistorventilator:` plays
  while the fans of the resistor run, at either speed; for both the vehicle asks its circuit
  (`DieselElectricMainCircuit::IsDynamicBraking()`, `BrakingResistorFanStage()`), and only a circuit which takes the
  effort is asked. The motors brake by the train brake too (the entry on the friction brake of the BR 285 below); the
  control of the slip holds it back as it does the tractive force (the entry on the adhesion of the BR 285 below). Where this departs from the maker's papers and from the reference model: the
  model sends all the 1451.9 kW of the full brake to the resistors and counts the auxiliaries nowhere, here they and the
  fan of the resistor (12 + 4 + 2.2 or 14, and 16 kW: one fan for both branches) are taken off it, so the resistors get
  1417.7 kW and settle at 250.4 deg C in air of 20 deg C (model 255.9); the pace of the effort is that of `UCList:` (0.25 a second) and of
  `ForceRate`, with no separate pace of the brake. No vehicle in the game changes: a circuit says it takes the effort
  (`DieselElectricMainCircuit::TakesEffort()`), and only this one does. The data is `docs/br285_v1/br285.fiz`, which
  goes to the SVN in place of the BR 285's old file; tests `tests/unit/test_br285.cpp`, `tests/unit/test_br285_brake.cpp`
  (`br285: dynamic brake envelope`, `br285: the dynamic brake by the effort set ...`, `br285: braking resistor`,
  `br285: long descent on the dynamic brake`). Notices: nobody until `dynamic` in the SVN takes that file. The whole
  model, its numbers against the maker's papers and the physics model, and where it departs from them are in
  `docs/br285-physics.md`; what the `.mmd` of the BR 285 takes from it is in `docs/br285_v1/br285.mmd`.

- **Running resistance from the file: `Dimensions:` `Ra`, `Rb`** (#1004): a vehicle of any kind may give the
  rolling part of its running resistance on a straight level track instead of having it by the kind of its bearings and
  its driven axles. `Ra` [N for each kN of weight] is the part that doesn't change with the speed, in place of the
  2 N/kN; `Rb` [N for each kN of weight and each (km/h)^2] the part that goes with the square of the speed, in place of
  the 0.0015 (roller bearings) or 0.005 (plain ones) N/kN per (m/s)^2, with 0.0025 more for a vehicle with driven axles.
  The weight is that of the vehicle with its load (`M` and the load, times 9.81 m/s2); the masses turning (`Mred`), which
  the resistance by the bearings counts as weight, are not in it. Each key stands for its own part and for nothing
  else, so one may be given without the other; 0 is a value (a text that isn't a number reads as 0, as for every key),
  one under 0 is told in the log and left out. What stays as it was, on top of both and by the weight the code has
  always taken it by (with `Mred` in it): the 0.5 N/kN more of a vehicle standing, the resistance of a curve
  (`500 Tw / R` N/kN), what a damaged bearing adds (0.5 N/kN moving, 1 N/kN standing, 0.001 N/kN per (m/s)^2), and the
  drag of the air (`Cx` times the area, less behind another vehicle), so a file whose `Rb` has the air in it
  (a formula `w = a + b v^2` of a whole vehicle) gives `Cx=0`, and such a vehicle then has no wind in the weather
  physics. Without the keys nothing changes for any vehicle. `docs/br285_v1/br285.fiz` uses them (3.669 kN +
  3.842e-4 kN per (km/h)^2 of the maker's charts); tests `br285: the running resistance ...`, `br285: without the keys
  ...`, `br285: a curve, a damaged bearing and standing ...`, `br285: balancing speeds`, `br285: balancing speeds on a
  gradient ...`, `br285: start of 1000 t` in `tests/unit/test_br285.cpp`. Seen while testing, not changed: the force of
  a gradient is taken by the weight with `Mred` in it, for every vehicle, while the maker's charts take it by the mass.
  With wagons without masses turning the BR 285 keeps 92.74 / 61.74 / 59.81 km/h with 1000 t on 2.5 and 7.5 per mille
  and 2000 t on 2.5 per mille (charts 92.9 / 62.0 / 59.9: -0.17 / -0.42 / -0.15 %, the locomotive's own 6694 kg); with
  wagons of 4 % of masses turning 92.04 / 60.43 / 59.08 km/h (-0.93 / -2.53 / -1.36 %). On a level track the speeds
  don't depend on it. Notices: nobody until a file has the keys.

- **Brake data from the file: `Brake:` `DiskMuV`, `KEFillG`, `KEFillPR`, `KEReleaseG`, `KEReleasePR`; `Cntrl.`
  `LocalBrakeTraxxRate`** (#1004). `DiskMuV` is the share of its friction at rest which the friction pair of
  the brake (blocks or pads, whatever `BM`) loses with each km/h, on top of what the material has itself: the
  coefficient is multiplied by `1 - DiskMuV * v`, not under 0. The four `KE...` keys are the nozzles of the impulse
  chamber of a `BrakeValve=KE` distributor valve, in the unit its flows are counted in, which set the times its
  cylinders fill and empty in: `KEFillG` and `KEReleaseG` are those of G, `KEFillPR` and `KEReleasePR` open beside
  them in P and R (the inshot under 0.5 bar stays as it is). `LocalBrakeTraxxRate` is the pace of an independent brake
  with `LocalBrakeTraxx=Yes`, the share of its whole it goes up or down by in a second. Without a key everything is as
  it was: no loss with the speed, the nozzles 0.113 / 0.636 / 0.139 / 0.283 the valve always had, the pace 0.17 a
  second; a value which can't be (under 0, or 0 for a nozzle of G and for the pace) is told in the log and left out.
  `DiskMuV` counts where the vehicle itself takes the friction of its brake; the blending of the brakes of a multiple
  unit (`ConsistBrakeBlending`) hands `TBrake::GetFC` the force on a block where the speed belongs, as it did before
  the key, so a vehicle braked that way shouldn't be given `DiskMuV` until that is put right. The latches of a `KE`
  valve in a snapshot are the five numbers they were; the limit described below is kept under a key of its own,
  `brakeownlimit`, written only while a valve is held, so the entry of every other vehicle is the one it was and a
  snapshot taken before reads as it did. `docs/br285_v1/br285.fiz` uses all of them; tests `br285: the brake of the
  file is the one of the papers`,
  `br285: without the new keys of the brake a vehicle has the brake it had` in `tests/unit/test_br285_pneumatic.cpp`.
  Notices: nobody until a file has the keys.

- **The BR 285 brakes with its motors by the train brake, and its friction brake is the one of the papers** (#1004). With the keys `TrainBrakeForceR`, `TrainBrakeForcePG` [kN], `TrainBrakeMinDrop` [bar],
  `EmergencyBrakeForce` [kN], `EmergencyPipePressure` [bar] of `TraxxDrive:` the locomotive brakes by the brake pipe
  with the share of 130 kN (distributor valve in R) or 100 kN (P, G) which the drop of the pipe is of the drop to the
  full service application (`HiPP` to `LoPP` of `Brake:`), once the drop is over 0.15 bar. The motors give of it what
  the dynamic brake can at the speed and with the resistors as hot as they are; the friction brake gives the rest: the
  distributor valve is held to the cylinder pressure of that force (a new limit of the `KE` valve,
  `TBrake::SetOwnPressureLimit()`, which no other valve takes), never over what the valve would give by itself. So at
  the full application with cool resistors the cylinders stay empty from about 9 to 44 km/h in R and from about 7 to
  58 km/h in P and G (under that the dynamic brake fades to none at rest), and have 2.45 bar (R) or 1.36 bar (P, G) at
  80 km/h. The limit is taken off as soon as the motors don't brake: standing, with the line breaker open or
  the reverser in neutral, with the engine stopped, and in an emergency application (the pipe under 2.5 bar), where the
  motors give 30 kN beside the whole friction brake. The independent brake and the anti-slip brake are never held. The file has `Cntrl. ASB=Yes`, the anti-slip brake
  of the game (the wheel slide protection of the short description 5.6): while a wheelset slides under the braked
  vehicle moving over 1 km/h, its cylinders are let out. Without it (`Automatic` does nothing by itself) the
  wheelsets of a BR 285 alone lock under a full service application from 100 km/h on a rail of fallen leaves, for 37 s
  (P) and 43 s (R); with it the deepest slip is under 3 km/h and it stops in 630 m instead of 720 (P) and in 605 m
  instead of 755 (R). On a wet rail the same stop in R with the motors braking is 340 m instead of 319 (test
  `br285: the anti-slip brake keeps the wheels turning under the train brake on a slippery rail`).
  While the train brake asks the motors to brake the controller gives no tractive force, and of the brake set by the
  controller and that of the train brake the greater holds. As the brake is let go the motors go on braking until the
  pipe is within 0.15 bar of its 5 bar; the distributor valve has the pressure of the application for longer (17 s in
  P and R, 50 s in G), so cylinders the motors held stay held, with nothing, from then until the train brake is applied
  anew or an emergency application is made: letting the brake go never fills them. Applied anew while the motors
  can't brake, the valve is its own again. A part of the service application standing, or with the motors out, is the
  valve's own: the share of its greatest pressure, which is less force than the share of the 130 or 100 kN (29 kN
  against 52 kN in P with the pipe at 4.16 bar). Without the keys the brake pipe does nothing to the drive, as before. The
  friction brake itself: 32.57 kN/bar at the rims over 0.573 bar at rest, falling to 30.23 kN/bar at 120 km/h
  (`DiskMuV=6.0e-4`, `BCM=4.8 BCS=1.8`), fitted to the 21 stopping distances of the maker (it was the reference model's
  29.99 kN/bar over 0.338 bar, falling to 26.22, which left P from 50 km/h 6.7 % short); cylinders 3.6 bar in R and
  2.55 bar in P and G; in an emergency application they reach 95 % in 2.95 s (P), 3.04 s (R), 17.8 s (G) (papers 3 s
  and 18 s) and from a full service application they are down to 0.4 bar in 16.4 s (P), 18.2 s (R), 50.0 s (G) (papers
  17 s and 50 s). The spring brake holds with 36.1 kN at the rims (`SpringBrake: MBF=3.484`, kN for each bar its
  cylinders miss to `MinFP`, on a pad), the force of the cylinders in P at rest by the braked weights, 46 t against
  82 t. Let go, its springs are wholly released at 4.8 bar (`MinFP`) after 28.0 s (`ValveOnArea=0.000013`,
  the operating manual 4-2: up to about 30 s; it was 1.9 s): a BR 285 set ready in a scenery, whose spring cylinders
  start empty as every vehicle's do, stands braked by its springs for that long. A full service application fills them in 7.1 s in P and
  R, because the driver's valve `MHZ_6P`, which this step doesn't change, takes 6.7 s to bring the pipe down to 3.4 bar.
  Emergency stops of the locomotive alone without the dynamic brake are within 4.3 % of the maker's: from 80 km/h
  514 m in G, 359 m in P, 254 m in R; from 140 km/h 1299 / 1038 / 728 m. The independent brake
  goes up and down with the time its handle is held, all of it in 5 s. The compressor is an electric one
  (`CompressorPower=Converter`, `CompressorSpeed=0.0449`): it fills the main reservoir from 8.5 to 10 bar in 30.0 s whatever the revolutions of
  the engine, stops at 10 bar and starts under 8.5 bar, and takes its 26.1 kW from the DC link while it runs, at any revolutions (`TraxxDrive: CompressorDraw`, see the entry of the BR 285's engine). With the universal controller of `UCList:` the handle of the independent brake also sets the dynamic brake of the controller for every vehicle with `EIMCtrlType=3`; the BR 285's doesn't (`LocalBrakeED=No`, see the entry of its interlocks). Tests `br285: dynamic brake from the train brake`, `br285: emergency braking
  adds 30 kN of dynamic brake`, `br285: emergency stopping distances`, `br285: brake cylinder fill and release times`,
  `br285: main reservoir 8.5 to 10 bar`, `br285: letting the train brake go never brings the friction brake back`,
  `br285: the spring brake holds with the force of its braked weight` and those beside them in
  `tests/unit/test_br285_pneumatic.cpp`. Notices: nobody
  until `dynamic` in the SVN takes `docs/br285_v1/br285.fiz`.
- **The first stage of the MHZ_6P, the watch over the independent brake of the Traxx kind** (#1004). New
  optional keys of `Cntrl.`, each off without it, so every vehicle without them is as before.
  `BrakeHandleFirstStage=<bar>`: the MHZ_6P set to braking takes its control pressure at once that much under the
  working pressure, then further while held (the operating manual of the E186 D-A-PL, 4.1.2: 0.4 bar).
  `LocalBrakeTraxxSpeed`, `LocalBrakeTraxxTime`, `LocalBrakeTraxxDistance`, `LocalBrakeTraxxWarning`: the independent
  brake of the Traxx kind applied (over 4 %) while running brakes the vehicle by itself, as its emergency application,
  after the time over the speed and after the distance under it; the braking holds until the vehicle stands. The warning distance is read and kept by the watch (`IndependentBrakeWatch::IsWarning()`), but nothing in the cab shows or sounds it yet (9.2.6: 4 s over 60 km/h, 700 m under, the warning after 500 m; a new part
  `physics/components/independentwatch.h`, its state in the snapshot of the brake). `LocalBrakeTraxxAck=<s>`: the
  traction the brake applied holds (as before) is let have for that long after the controller is moved from 0 into
  traction (2 min). The BR 285 has them all. The AI brakes a light engine with the watch (`LocalBrakeTraxxSpeed` given)
  with the train brake, not with its independent brake, except in loose shunting; without the key it brakes it as before
  (test `br285: the independent brake applied while running`). Notices: its full service application fills the cylinders in 5.8 s, not
  7.15 s; a player who drives with its independent brake applied gets an emergency application, and has to move the
  controller to 0 and back to pull against it. Tests `br285: the first stage of
  the train brake`, `independent brake watch: the brake computer of the TRAXX over its independent brake`, `br285: the
  independent brake applied while running`.
- **The sand of the BR 285 before the leading wheelset of the locomotive, and at the emergency braking** (#1004). `TraxxSlipControl: SandMu0GainTrailing=<gain>`, the BR 285's own: with it the sand goes before the leading
  wheelset of the vehicle in the direction of travel (the first wheelset going forward, the last going back), which
  takes `SandMu0Gain` of the same section, and the other wheelsets run on what it leaves at this gain; without it all
  the wheelsets take `SandMu0Gain`. No shared section has these keys: no other vehicle can have them. The BR 285 has four sanders of 60 l, whatever the direction of travel, and its sand goes
  only before the outer wheelsets (the description S2 5.7, the data sheet S5). `TraxxSlipControl: SandPipe=<bar>`: the BR 285
  sands, with the switch of the automatic sanding on, whenever its brake pipe is under it, whatever the speed: the
  rapid, the emergency and the automatic braking (the E186 D-A-PL, table 3-10; the BR 285's operating manual S1 3,
  the switch of the sanding, position R). The BR 285: 1.25 and 1.12 (the reference model's numbers, which had been
  1.25 for every wheelset), `SandPipe=2.5`. Notices: 1000 t start on the wet rail later, 104.3 / 171.0 / 276.1 /
  496.2 s to 40 / 60 / 80 / 100 km/h (99.3 / 163.7 / 268.5 / 488.6 s with the leading wheelset of each bogie sanded,
  95.9 / 158.5 / 263.3 / 483.4 s with every wheelset at 1.25); the sand runs out at an emergency stop unless the
  switch is put off.
- **The cold start of a diesel engine, the Webasto, the heat of an engine standing** (#1004). New optional
  keys of the BR 285's own sections, so no other vehicle has them. `TraxxDrive: EmergencyStartTime=<s>
  EmergencyStartTemp=<deg C>` (the BR 285's circuit counts the start held, `DieselElectricMainCircuit::UpdateStart()`
  and `StartsCold()`, which do nothing for any other circuit): an engine
  whose water is only too cold for it to start (`WaterMinTemperature`) starts when its start is held that long, with
  its water no colder than the second (a start asked for at every step of the cab without a break of 0.5 s is held).
  `TraxxCooling: HeaterOwnPump=Yes`: the water heater runs its water by a pump of its own, without the water pump, and
  isn't damaged without it. `TraxxCooling: WaterThermostatOpen, WaterThermostatFull` [deg C]: the thermostat lets the
  engine's water to its radiator only from the one temperature, wholly from the other. `TraxxCooling: StandingFlow`
  [share, default 0.05]: the flow of the pumps driven from the engine with the engine stopped. `TraxxCooling:
  BlockOilConductance` [W/K]: the heat between the block and the oil in it. `TraxxCooling: BlockCapacity` [J/K,
  default 0: the block is in the heat capacity of the water], `BlockConductance` [W/K]: the block of the engine as a
  heat capacity of its own, which the water warms and cools through the conductance; the losses of the engine to the
  air and the heat to the oil are then taken from the block, and the water heater warms the water alone (its
  temperature in the snapshot record `dieselcircuit` of the BR 285). `TraxxCooling:` is the BR 285's own cooling
  (`physics::br285::EngineCooling`), see the entry "The BR 285 apart from the other vehicles"; the shared `Cooling:` of
  `CoolingModel=HeatBalance` (the ST44) has none of these keys. The BR 285 (the operating manual of the
  BR 285, 7.10, 9.15, 3.3.7): its engine starts from 25 deg C of its water (it was 7), under 40 deg C held to 800 rpm
  as before, from 7 deg C by the emergency start held 5 s; the Webasto of 35 kW (it was the code's 30 kW with the water
  pump) between 40 and 45 deg C with its own pump; the thermostat 79 to 92 deg C; the water of the engine
  `EngineCapacity=1.368e6` as before and its block of 7900 kg apart (`BlockCapacity=3.792e6`, 0.48 kJ/(kg K),
  `BlockConductance=400`, fitted to the Webasto's "about 10 deg C in 10 min" of the operating manual 6-1), the oil of
  330 l (`OilCapacity=0.58e6`, it was 0.7e6), the losses of the engine 200 W/K (were 20), the pumps still with the
  engine stopped, the oil coupled to the block by 300 W/K. The Webasto brings the water from 10 to 40 deg C in 24 min
  and from -20 deg C in 60 min, and then holds it while the block and the oil warm behind it; the engine standing at
  0 deg C from 80 deg C has its water at 75.2 / 59.0 / 39.6 deg C after 1 / 3 / 6 h. Notices: a BR 285 placed with no temperature has its water, its oil and the metal of its
  engine at 50 deg C, warm; one whose water is at 20 deg C doesn't start until the Webasto has warmed it to 25 deg C or
  the start is held 5 s; the AI warms it with the heater, as it does
  any engine whose water is under its least temperature, and waits; the engine of the BR 285 warms up more slowly
  after the start. Tests `br285: the engine started cold`, `br285: the Webasto warms the standing engine`, `br285:
  the standing engine cools by the air`.
- **The BR 285's button of the precedence of the dynamic brake** (#1004). A new action of the universal
  brake buttons, `ub_EDPriority` (32 in `UBB1`..`UBB3` of `Brake:`): each press of the button, with the master
  controller at 0, turns off the precedence of the dynamic brake over the train brake, and a press again turns it on
  (the operating manual of the E186 D-A-PL, table 3-11 and 4.3). With it off the motors of the BR 285 don't brake by
  the train brake and the friction brake takes the whole of it. Only the BR 285's circuit reads it; the state goes
  through its snapshot. The BR 285 has it on its first button (`UBB1=32`), which has no key
  by default: bind `universalbrakebutton1` or click `universalbrake1_bt:` in the cab. Notices: nothing changes until
  the button is pressed. Tests `br285: the button on the head of the brake handle turns the precedence of the dynamic
  brake off`.
- **The BR 285's interlocks of the traction, its engine held cold, its train protection over 145 km/h and an
  independent brake of air alone** (#1004). New keys of `TraxxDrive:`, each doing nothing when it isn't
  there: `MainReservoirOff`, `MainReservoirOn` [bar] (no tractive force from the main reservoir under the first until it
  is back at the second; the state goes through the snapshot of the circuit), `BrakedTractionSpeed` [km/h] (no tractive force from the handle of the train brake set off running, at B-, the lap
  (const), B+ or SOS, at any speed, until the handle is back at running (5 bar) or at the filling stroke with the
  controller at 0 or on the side of the dynamic brake, which acknowledges it; nor with the train brake applied over that
  speed; up to it, the handle at running, the locomotive pulls against the train brake still releasing to start on a
  gradient, and the motors then leave the train brake to the friction brake. The interlock of the handle goes through
  the snapshot. Before, only B+ and SOS held the traction, and with the handle at the lap the locomotive pulled against
  an applied brake up to 3 km/h; the operating manual of the E186 D-A-PL 4.3 and 9.3.1, the same TRAXX cab and brake,
  and the drivers have the traction held at B-, const, B+ and SOS),
  `ColdEngineTemp` [deg C], `ColdEngineRpm` (the set revolutions held to the second while the water of the engine is
  under the first; not latched), `OverspeedBrakeSpeed` [km/h] (the train protection vents the brake pipe from that speed
  and stops under it, as the alerter does). The BR 285 has 6.0 / 7.5 bar, 3 km/h, 40 deg C / 800 rpm and 145 km/h
  (papers: the operating manual 9-6, 9-7, 9-37 and the short description 1-68). The brake pipe under 3.0 bar takes the
  tractive force away by the pressure switch of the game (`Engine: PressureSwitchOff=3.0
  PressureSwitchBrakeCylinder=No`), which the circuit of the BR 285 honours as no tractive force while the brake still
  works; the spring brake by the existing cut-off of the drive. Rolling against the reverser has no interlock: the
  papers give none, and the motors give back only what the braking resistors take (assumed). In multiple traction a
  unit coupled for control goes by the brake handle of the unit with the master desk, not by its own, which stays at
  the lap with no driver and would hold its traction for good; the handle set off running holds every unit, and a
  unit driven from another one has the precedence of the dynamic brake as the button on the head of that handle has
  set it in the unit with the master desk, not by a button of its own (assumed: the papers don't say how the button
  goes over the control line). Shared code: the circuit
  of a diesel-electric is given the pressure of the main reservoir, the temperature of the water of the engine and
  whether the handle of the train brake is at running or at the filling stroke
  (`DieselElectricMainCircuit::Inputs`, read only by the BR 285's), and may ask for the emergency application
  (`DieselElectricMainCircuit::BrakesForOverspeed()`, false for every other circuit) as one more cause of
  `ownemergency`. New key `LocalBrakeED` of `UCList:` (Yes when not given, as before): with `No` the handle of the
  independent brake doesn't set the dynamic brake of the universal controller, unless `SplitFromPneumatic` asks for it.
  Every other vehicle with `EIMCtrlType=3` keeps it. The BR 285 has `No`: its independent brake at 40 km/h is 3.6 bar
  in the cylinders and no force of the motors, where it was 144 kN of them before; with the train brake applied too the
  motors give the 100 kN of the train brake (P), not 144 kN. Every cause the vehicle has for holding the excitation (the pressure switch, and also the relay of the oil pressure and the load shedding at the temperature of the water) takes the BR 285's tractive force away in the same way. Driven over 5 km/h with its spring brake applied the BR 285 brakes by itself (the existing key `SpringBrakeDriveEmergencyVel=5` of `Cntrl.`, the operating manual 9-4, 9-6). The independent brake holds the traction by the existing rule of `LocalBrakeTraxx` (any application over 4 %), acknowledged for 2 min from 0, and brakes by itself after 700 m under 60 km/h and after 4 s over it (see the watch over the independent brake). Not modelled (assumed): the train protection at 145 km/h works in every BR 285 whose circuit takes the effort, also a second one of a multiple unit, not only the one driven from. Notice for players: a BR 285 whose entry in the scenery gives
  no temperature starts with the water of its engine at 50 deg C, warm; one set there to the temperature of the air,
  when that is under 40 deg C, is held to 800 rpm until its water is at 40 deg C. The AI starting a train uphill with a
  locomotive whose circuit holds the traction by the handle of the train brake
  (`DieselElectricMainCircuit::IsTractionHeldByBrakeHandle()`, false for every other circuit) doesn't wait for the power
  to hold the train before it releases the train brake: it releases first, keeps the controller at 0 until the
  interlock lets go, and then puts the power on against the brake still releasing. Every other vehicle starts uphill as
  before (test `uphill start: the train brake is released once the power holds the train`). Tests `br285: traction interlocks`, `br285: cold engine is held to 800 rpm`,
  `br285: the train protection brakes at 145 km/h`, `br285: the independent brake is the air brake alone`, `br285: the
  controller table` and those beside them in `tests/unit/test_br285_controls.cpp`. Notices: nobody until `dynamic` in
  the SVN takes `docs/br285_v1/br285.fiz`.
- **The BR 285's engine: its fuel by a map, its two circuits of the cooling with the charge air, the power it may give
  by the air, the height and the charge air, its protections, and its compressor on the DC link** (#1004).
  `docs/br285_v1/br285.fiz` gets `DieselPartLoad:` (199 / 196 / 205 g/kWh at 1000 / 1500 / 2400 kW on its load line,
  within 1.6 % of the physics model from 100 kW up, 11.25 kg/h idling with its auxiliaries; the moments of the map lie
  on the line of the governor without it, so the engine runs as before), a `Cooling:` of two circuits (the HT one of
  the engine, the NT one of the charge air and the oil, 920 / 540 kW at full power, one hydrostatic fan of 55 kW turned
  by the thermostats from 88 / 48 deg C, full at 95 / 53 deg C; in air of 40 deg C at full power for 30 min: HT 96.4,
  NT 52.9, charge air 77.9 deg C) and `WaterMinTemperature=7` (the engine doesn't start with its water under 7 deg C).
  Keys of the BR 285's own `TraxxCooling:` (the keys of the shared `Cooling:` and these): `OilThermostat=Water` (the shutters and the
  fan of the second circuit go by its water, not by the oil), `ChargeAirRise` [K] (the charge air that much over the
  water of the second circuit at the rated power, in proportion to the power; without it the charge air is that
  water; it goes through the snapshot record `dieselcircuit` of the BR 285) and `HydrostaticFan=Yes` (the fan gets the speed its thermostats ask for at any
  revolutions of the running engine, not in proportion to them; the BR 285 has it, so idling with a hot engine its
  fan takes up to its whole 55 kW, as the physics model's does). New
  optional keys of `TraxxDrive:`: `CompressorDraw` [kW] (the auxiliary converter takes it from the DC link while the
  compressor runs, at any revolutions; the BR 285 26.1 kW: idling the engine gives 45.5 kW with the compressor working, 18.7 kW without), `DerateAlt` [m], `DerateTemp` [deg C], `DerateSlope` [m/K], `DeratePer100m`, `DerateLeast` (the whole power up
  to 1200 m in air of 30 deg C, 80 m less for each degree over it, 1 % less for each 100 m over that, no less than
  half: in air of 50 deg C the BR 285 has 0.96 of its power, 2319 kW at the shaft; the height of the track is taken
  as 0 m, the game has none of its own), `ChargeAirLimit`, `ChargeAirReset` [deg C], `ChargeAirDerate` (0.8 of the
  power from 81 deg C of the charge air until it is under 76; the state goes through the snapshot of the circuit). Shared code: the protections of the engine
  (`LoadSheddingWaterTemperature` and the safety governor) worked only for a vehicle with an emergency excitation; now
  also for one whose circuit asks for them (`DieselElectricMainCircuit::GuardsEngine()`, true only for the BR 285's),
  so the BR 285 idles from 99 deg C of its HT water until it is under 95 (forced idle: no tractive force, 600 rpm; the
  dynamic brake stays); every other vehicle as before. The circuit of a diesel-electric is given the charge air, the
  height, whether the compressor runs and whether the load is shed (`DieselElectricMainCircuit::Inputs`, read only by
  the BR 285's). Tests `br285: power and DC link at full load` (T2: 1772.1 rpm and 2333.0 kW where the
  physics model has 1773.0 and 2335.3, as the game's NT water warms through the oil and lags 0.7 K at 40 s; held within
  0.1 % and 0.2 % of the model) in
  `tests/unit/test_br285.cpp`; `br285: fuel consumption on the load line`, `br285: power derating with heat and
  altitude`, `br285: cooling at +40 deg C full power`, `br285: charge air alarm and forced idle` and those beside them in
  `tests/unit/test_br285_engine.cpp`; `br285: the compressor takes its power from the DC link ...`, `br285: what the
  compressor takes of the engine idling` in `tests/unit/test_br285_pneumatic.cpp`. Notices: nobody until `dynamic` in
  the SVN takes `docs/br285_v1/br285.fiz`.

- **The BR 285's adhesion, its control of the slip and its sand; the sand of a dry rail by a Polach key; the engine's
  revolutions held at full power** (#1004). `docs/br285_v1/br285.fiz`: `Polach:` `DryMu0=0.3525` (with the
  shared law and its loads the locomotive starts with 270.0 kN on a dry rail without sand, the reference model 270.53),
  `WetMu0=0.2243` (0.70 of the 1.10 of a dry rail, Z-26), `CouplerHeight=1.06`,
  `PivotHeight=0.30`; and a new section `TraxxSlipControl:` ... `END-TSC` with `SlipTarget=0.85 SlipGain=1.5
  SlipRecovery=0.10 SlipLeast=0.05 SandSlip=1.5 SandRelease=0.98 SandHold=3 SandMaxSpeed=60` and rows of the speed
  [km/h] and the slip [km/h] at which the rail gives the most: the reference model's own (Z-28) 0.6 (its dry rail) at
  rest and 0.9 (its wet rail) at 10 km/h, and from 20 km/h on the slip at which the dry rail of the file gives the
  most by the shared law, which is more there: `0 0.6`, `10 0.9`, `20 0.91`, `40 1.29`, `80 1.80`, `140 2.28`. The
  control doesn't see the rail; the dry rail of the file gives the most at 0.27 km/h at rest and 0.64 km/h at 10 km/h
  by the shared law, so up to 10 km/h the control aims past that. The rail's own peak moves with the speed (the creep
  is the slip over the speed; the wet rail's at 2.36 km/h at 10 km/h and 4.79 km/h at 40 km/h), so the reference
  model's constant 0.9 km/h beyond 10 km/h took less and less of it (0.76 of a wet rail at 40 km/h, 0.66 at 80 km/h). The control (`physics::br285::SlipController`, the converter of each bogie on its own): the slip of the
  bogie is that of its wheelset which slips the most in the direction of its force (braking: the one which slides the
  most); the share of the force of the bogie falls by `SlipGain` [1/s for each km/h] for each km/h of that slip over
  `SlipTarget` times the slip of the row for the speed, and rises again no faster than `SlipRecovery` [1/s], never under
  `SlipLeast`; the force of the motors, the tractive one and that of the dynamic brake, and the power the circuit
  takes for them, go by it. It asks for the sand when the slip of a bogie is over `SandSlip` [km/h] or its share under
  `SandRelease`, under `SandMaxSpeed` [km/h] only, and keeps it while the effort set is no less than it was when it
  asked (the train starting on a dry rail keeps its sand, it doesn't sand on and off), then `SandHold` [s] more. The
  vehicle sands for it as its automatic sanding (`SandDoseAuto`), where that is allowed in the cab and there is sand;
  without the section there is no control of the slip and nothing sands by it, and a section without its four keys,
  with no row, with the speeds not rising or a slip not over 0 leaves the circuit undefined, with one line in the log.
  Its state goes through the snapshot of the circuit (the shares of the two bogies, whether it sands, the time left and the effort it sands for). With all this the BR 285 starts 1000 t
  on a dry rail with its sand to 40 / 60 / 80 / 100 km/h in 58.3 / 114.6 / 216.5 / 436.7 s (the reference model
  58.25 / 115.0 / 216.7 / 436.9), its wheels slipping no more than 0.81 km/h, the sand on for 110.9 s; from rest it
  gives 300.09 kN with the sand (the envelope), 257.9 kN without (the reference model 270.53; 270.0 kN with rows of the
  dry rail's own slips, which took only 0.849 of a wet rail), the wheels slipping up to 2.02 km/h on the way; on a wet
  rail at 10 km/h the control takes 0.908 of what the rail can give (the reference model 0.883 with its own law of the
  slip; the plan asks 0.85), the slip 0.765 km/h on the mean, 1.45 km/h at the most; at 20 / 40 / 80 km/h it takes
  0.826 / 0.821 / 0.836 of a wet rail and 0.997 of a dry one. 1000 t start on that wet rail with the sand to 40 / 60 /
  80 / 100 km/h in 95.9 / 158.5 / 263.3 / 483.4 s (the reference model 87.9 / 146.65 / 248.35 / 468.55), the sand on
  for 156.0 s. `TraxxSlipControl:` `SandMu0Gain=1.25` (over 0, default 1; the BR 285's own, `DieselElectricMainCircuit::Sand()`): with the sand the rail gets at least that many times its mu0, a dry
  one too; any other vehicle's sand helps as before (`SandMu0Add`, never past a dry rail). `DieselElectricMainCircuit::SandRequested()` (false but for the BR 285's): a circuit which takes the effort
  and asks for the sand switches the automatic sanding of the vehicle on and off (`SandboxAuto`), and off when the
  vehicle can't drive. The governor of the revolutions: for a circuit which takes the effort (only the BR 285's) the
  ramp coming down stops at the revolutions asked for, as going up, instead of a whole step of 4.5 rpm under them,
  which the next step took back: the BR 285 at full power held 1773.4 and 1768.9 rpm by turns, now 1773.45 rpm for 20
  min; the ramp of every other vehicle is as it was (it still comes down a step under where a vehicle's revolutions
  asked for change by less than a step; seen, not changed). Not modelled: the adhesion falling with the speed by its
  own key (`SpeedMu`), the reference model's sand of 1.25 on the leading wheelset and 1.12 on the others (the law has
  one rail for the vehicle: 1.25, as the leading wheelset of the leading bogie decides). The loads of the wheelsets
  are those of the shared law, 189.2 / 223.9 / 211.2 / 245.8 kN at 300 kN, where the reference model has 168.5 /
  203.1 / 199.1 / 233.7 (its force at the couplers, without `Mred`, and the height of the pivots counted twice; the
  shared law isn't changed for it). Tests `br285: starting force needs sand`, `br285: axle loads under 300 kN`, `br285:
  slip control on wet rail` and those beside them in `tests/unit/test_br285_adhesion.cpp`, `br285: start of 1000 t` in
  `tests/unit/test_br285.cpp`, `br285: the engine at full power stays at its revolutions for 20 minutes` in
  `tests/unit/test_br285_engine.cpp`. Notices: nobody until `dynamic` in the SVN takes `docs/br285_v1/br285.fiz`.

- **The BR 285's traction motors and converters warm, hot motors take the force back, and a converter too hot switches
  its bogie off** (#1004). Two new sections of `docs/br285_v1/br285.fiz`, each making the circuit the BR
  285's as the other `Traxx` sections do. `TraxxMotors:` (`physics::br285::MotorHeat`, the four motors as one body):
  `ContinuousForce` [kN] at `ContinuousSpeed` [km/h] with the fans fast brings the motors `ContinuousRise` [K] over the
  air, of whose losses `CopperShare` go with the square of the force and the rest with the speed (held from
  `LossSpeedMax` [km/h], half of them with the force up to the continuous one); `HeatTime` [s] to come to their
  temperature, `LowFanCooling` the share of the heat the fans take away slow (they run fast over `MotorFanForce` of
  `TraxxDrive:`); between `DerateFrom` and `DerateTo` [deg C] the force asked for is taken back evenly to
  `ContinuousForce` at rest, the whole envelope by the same share, the dynamic brake not. The BR 285: 240 kN, 150 K,
  50 km/h, 0.7, 140 km/h, 660 s, 0.6, 180 / 190 deg C: at 240 kN and 30.64 km/h (the fastest it gives 240 kN at) in air
  of 30 deg C the motors come to 162.6 deg C; at 300 kN and 10 km/h to 203 deg C, 180 deg C after 1330 s, and at 190
  deg C the locomotive gives 0.8 of its envelope, 239.6 kN from rest and 98.0 kN at 60 km/h. `TraxxInverters:`
  (`physics::br285::InverterHeat`, the converter of each bogie): it loses `1 - EtaConv` of the power of its bogie, is
  `BogieRise` [K] over the air at `BogiePower` [kW], comes to it in `HeatTime` [s], keeps `UncooledShare` of its cooling
  without it, switches its bogie off at `TripTemp` and on again under `ResetTemp` [deg C]. The BR 285: 1125 kW, 45 K,
  240 s, 0.1, 155 / 100 deg C: 85 deg C at 1125 kW in air of 40 deg C. With one bogie off the drive has half its
  envelope of the power the engine may give (61.3 kN at 60 km/h; 49.3 kN with the alarm of the charge air, which leaves
  it 0.8 of its power; half the power of its load line at 800 rpm cold), not of the power it gives at the moment, so
  that it can come up to give it, and half its dynamic brake (48 kN at 60 km/h); as a converter switches off the force
  is at once that of the bogie left; the motors of the bogie off give nothing and the other two the whole force; of the
  train brake the motors take what the bogie left gives and the friction brake the rest (R, full service, 60 km/h: 48 +
  81.9 kN). In air of 40 deg C at full effort and 60 km/h the converters come to 80.8 deg C. A section without its keys
  (`DerateFrom`, `DerateTo`, `TripTemp` and `ResetTemp` among them) leaves the circuit undefined, with one line in the
  log; without the sections
  nothing warms and nothing is taken back. Not modelled: anything in the vehicle which stops the cooling of the
  converters (a test switches it off); the friction brake of the bogie off alone at its full pressure (the vehicle has
  one brake cylinder pressure; the reference model shares it too). The temperatures go through the snapshot (the
  entry below). No shared code changes. Tests `br285: traction motors temperature`, `br285: overheated motors limit the force to
  the continuous one`, `br285: inverter trips and resets` and those beside them in `tests/unit/test_br285_heat.cpp`.
  Notices: nobody until `dynamic` in the SVN takes `docs/br285_v1/br285.fiz`.
- **The BR 285's whole state goes through a snapshot; the current of a phase of its motors, the screens of its cab, its
  smoke and the AI's started engine** (#1004). The record `dieselcircuit` of the BR 285's circuit keeps, besides the control, the DC link, the braking resistor and the control of the slip,
  the temperature of the traction motors, those of the two converters and whether each has switched its bogie off,
  the engine held cold and the share of the power it may give, the train protection braking over its speed, and the
  slips of the two bogies the control of the slip went by. A vehicle restored from it runs on the same as the one
  saved, step for step (1000 steps braking with the motors at 80 km/h with the resistor at about 250 deg C, and driving
  with a converter switched off and the motors hot). A record of another length (the vehicle's record takes the circuit's numbers and then exactly the shares of the force, with or without the fuse), or with a mark other than
  0 or 1, a share of the power outside 0 to 1 or a temperature of the resistor, the motors or a converter under
  -273.15 deg C or over 1000 deg C, restores nothing. The
  current of the vehicle's motors (`Im`, the dictionary's `im`, the lamps by it) is with `TraxxMotors:` `RatedMoment`
  [N m] and `PhaseCurrent` [A] (both or neither) the current of a phase of the motor with the greatest moment, in
  proportion to it, under 0 while they brake: the BR 285 250 A at 7088 N m, 250 A at 240 kN; without the keys the
  share of a motor in the current the converters take from the DC link, as before. The fan of the braking resistor
  stands while the DC link has no voltage (it takes its power from it): a hot resistor of a BR 285 whose main switch
  opens cools by the air alone. New keys of the dictionary of the Python screens for a main circuit which has
  indications of its own (`DieselElectricMainCircuit::Indications()`, none but for the BR 285's), only while it is in
  charge: `engine_power_limit` (the share of its rated power the engine may give), `t_motor`, `t_inverter1`,
  `t_inverter2`, `t_brake_resistor` [deg C], `brake_resistor_fan` (0 standing, 1 slow, 2 fast), `slip_bogie1`,
  `slip_bogie2` [km/h], and of its engine `t_nt`, `t_charge_air` [deg C] (with `CoolingModel=HeatBalance`) and
  `fuel_rate_lh` [l/h]. Such a circuit with a control of its own fills the cab's row of the force as a vehicle with
  induction motors does (`DieselElectricMainCircuit::DriveIndications()`, none but for the BR 285's): `eimp_t_fd`,
  `_fdt`, `_fdb` the force asked for [kN] in place of the effort times the full force of induction motors, which a
  diesel-electric hasn't (they were 0), and of its unit `eimp_cN_fr*` the force at the rims, `_pr*` its share of the
  force at full effort, `_im`, `_ihv` (and `eimp_t_itothv`) and `_uhv` of its DC link; every other vehicle's
  dictionary is as it was. The smoke of a diesel-electric's engine goes up
  to the revolutions its drive rates it against (`TractionDrive::SmokeRatedRpm()`), which are those of its last
  position as before but for a circuit which sets the revolutions itself (the BR 285's, 1800 rpm, with no `WWList`);
  the AI takes such a vehicle's engine as started over 0.8 of the idling revolutions its drive gives
  (`TractionDrive::AiIdleRevolutions()`): those of the load line (600 rpm), where it took the empty first position's 0;
  every other vehicle's as before (a diesel engine its `nmin`, any other the first row of `DElist`). An engine counts
  as starting (`diesel.spinningUp`, by which the smoke and the exhaust of a start go) until 0.95 of the same
  revolutions: the BR 285's until 570 rpm, where against the empty first position it stopped counting in the step it
  began; every other vehicle's until the revolutions it did before. The smoke of an
  engine under load goes with the square root of the size of the motors' current (`|Im|`), so it goes on while the
  motors brake: with `Im` under 0 (the BR 285 braking with its motors, and any diesel-electric whose DC link feeds its
  braking resistors) the root was not a number, and the engine of such a vehicle stopped smoking from the first step
  of the braking until its source stopped. Where `Im` is 0 or over, the smoke is as it was, to the bit.
  Not done (for later): a fuel tank and `fuel_level_*`, `tractionacmotor:` and
  `inverter:` sounds for a diesel-electric, a second fan sound of the resistor. Tests `br285: snapshot round trip` and
  those beside it in `tests/unit/test_br285_snapshot.cpp`. Notices: nobody until `dynamic` in the SVN takes
  `docs/br285_v1/br285.fiz`; the TRAXX screen script (SVN) may read the new keys.
- **The BR 285's brake discs warm, and hot they take a share of the friction of its brake** (#1004). With
  `TraxxBrakeDiscs:` (the BR 285's circuit, `physics::br285::DiscHeat`) the rings of the discs are two bodies: a layer
  `SurfaceLayer` deep under the faces, which takes `HeatShare` of the power of the friction brake of the step before
  (the force of the brake at the rims times the speed, as the weather of the brakes takes it), and the core behind it,
  which the layer passes its heat to; the faces give it the air by `Convection + ConvectionSpeed * v ^
  ConvectionExponent` [W/(m2 K)], v in km/h, and by their glow (`Emissivity`). Between `FadeFrom` and `FadeTo` [deg C]
  of the faces the pads lose evenly up to `FadeLoss` of their friction, by a second factor of the friction of the
  distributor valve beside that of the weather (`TBrake::SetHeatFactor()`, 1 unless the vehicle's circuit has discs).
  The vehicle hands its circuit the power of the brake every step, whatever the drive does
  (`DieselElectricMainCircuit::UpdateBrakeHeat()` and `BrakeHeatFactor()`, nothing and 1 but for the BR 285's). The BR
  285: 16 rings of 1040 by 660 by 25 mm of cast iron (92.59 kg each), 3 mm, 0.93, 10 + 3.5 * v ^ 0.8, 0.6, 300 to 450
  deg C, 0.15. Two emergency stops from 140 km/h in R on the friction brake alone with 60 s standing between them warm
  the core to 128.8 deg C by the end of the second (the reference model with the same 0.93: 129.0), far under the 400
  deg C the discs may have, and the faces to 154.0 deg C at the most (the reference model: 154.0), so the brake loses
  no friction by its heat in them. `FadeFrom` and `FadeTo` are both needed with the section. The ice on the discs is
  not this part's: it stays with the weather of the brakes (`physics.weather.brakes`). The record `dieselcircuit`
  grows from 30 to 33 numbers (the temperatures of the faces and of the core and whether they are the discs' own yet);
  a record of 30 restores nothing. Tests `br285: disc temperature after two stops from 140 km/h` and those beside it
  in `tests/unit/test_br285_discs.cpp`. Notice: nobody until `dynamic` in the SVN takes `docs/br285_v1/br285.fiz`.

## Sound

- **The output device can be chosen in a run** (#73). The menu at the top of the window has a new entry, Windows > Sound, with the devices of
  the system and "System default", which follows the default output of the system. The sound moves at once, and the choice
  is kept in `eu07.ini` (`sound.openal.renderer`; the default takes the key out), the rest of the file staying as it is.
  A device which doesn't play leaves the sound where it was. Notices: whoever has headphones and speakers. Needs: OpenAL
  Soft 1.22 or newer to change the device in a run; with an older library the choice works from the next start.

- **The rails sing as a train comes** (#584, #655, #661, #685, #786 and the change that took it away from the train), on
  by default. A listener by the track hears the rail next to them ring with the trains coming or going along it, a heavy or
  fast train from about 2 km on a welded rail, much nearer on a jointed one. Near the train the singing is lost in its
  noise: from 60 m it fades, from 20 m it's silent, and beside or under a train, or in its cab, it isn't heard. A listener
  moving along the rail hears it higher towards the train it comes from and lower away from it (the Doppler effect of
  `sound.doppler`). In a closed cab it loses 20 dB, as measured cab levels say a cab takes. The volume follows CNOSSOS-EU
  (Directive (EU) 2015/996): it rises with the speed about as 30 lg(v), every axle of the train adds to it, and a heavier
  axle is a little quieter; no sound up to 50 km/h. See `docs/rail-singing.md`. Notices: everyone, on every scenery, from
  50 km/h. Needs: nothing; the sound is made in code. `sound.railsinging no` turns it off and the simulator sounds as before
  it; the keys `sound.railsinging.volume`, `.range`, `.full`, `.decay` and `.nearboost` are read and do nothing.
- **A caption goes away at its own end when sounds overlap** (#1191, eu07/maszyna#606). A caption which came later and ended
  sooner stayed on the screen until the earlier one ended. Notices: players with the captions on. Needs: nothing.

## Rendering

- **The loading screen turns its wheel all the time and stays from the start to the first picture of the simulation.** The
  wheel of `textures/ui/loading_wheel` turns, where its place was left empty before. The window is black rather than white
  until the renderer is ready, and the loading screen is there before the scenario is opened. It's drawn by a thread of
  its own, which the renderer (OpenGL or Vulkan, on Windows and on Linux) lends the window to: it goes on while the main
  thread links the shaders or includes a large file. On macOS, with a headset, and where the window can't be lent, the
  main thread draws it between the long steps of the loading, as well as it can. Windows no longer lays its pale picture
  of a program not responding over the game, from the first loading to the end of the program. At the end the loading
  screen stays until the simulation is drawn from the cab, where the screen went black before, and fades into it. That
  includes the first frames of the simulation, slow while the textures are made (long with the `.tga` ones compressed on
  the way): it goes once eight frames in a row take under 0.15 s, or after 200 of them. The time of the simulation stands
  still until it's gone, except in the client of a network game, so the vigilance device no longer brakes the train before
  the cab is seen. One bar covers the whole loading; it used to start anew for the graphics and for the surroundings of
  the start. The log has a line with the number of the frames of the loading screen and the longest of them. Notices:
  every player. Needs: nothing.
- **macOS: the system's full screen, the resolution as the size drawn at, and `gfx.retina`** (#889). `fullscreen yes`
  (and `fullscreenwindowed yes`) now hands the window to the system's full screen, a Space of its own, as Game Mode
  needs; the display mode of the screen isn't changed any more. In full screen `width` / `height` are the size the
  game draws at, in points as macOS gives the size of the screen, and the system scales the image up to the screen;
  only the width counts, the height follows the shape of the screen. `fullscreenwindowed yes` draws at the full size of
  the screen. `gfx.retina no` (new, `yes` by default, as before) draws one pixel for a point of the screen rather than
  the 2 of a Retina screen, about half the time of a frame of the GPU there. Notices: players on macOS, as a full
  screen that switches Spaces rather than the display mode, and a sharper or softer image by the resolution picked.
  Other systems don't change. Needs: nothing; the starter has the switch (MaSzyna-EU07/StarterNG#88).

- **No ground truth ambient occlusion on parallax materials** (#737). With `gfx.postfx.ao gtao` and
  `gfx.postfx.ao.lighting yes` (the default), a surface the depth pass before the colour leaves out gets no occlusion
  in its light. That covers every material with a `*parallax*` shader (`parallax`, `parallax_specgloss`,
  `detail_parallax`, `pbr_parallax`, `trackblend_parallax`) and glass. Before, such a surface took the occlusion of
  whatever the depth held within 5% of its distance behind it. The parallax skins of the Impuls (EN90, 31WE, 36WEa)
  showed the seats of their interior through the body (issue 569 on git.eu07.pl). A parallax surface lying just above
  a surface the depth holds, such as a parallax road over terrain with a non-parallax material, also loses the
  occlusion it got from that surface. Ground and ballast with the usual parallax textures (`grass`, `ground*`,
  `tpb*`, `tpd*`) were never in that depth and look as before (checked on td). Notices: the skins of vehicles with
  parallax materials have no occlusion from their own bogies or roof equipment either. Needs: nothing.
- **A light of a model lit by the time of the day (states 3 and 4) is drawn whole** (eu07/maszyna#602). It could stay
  dark after an event had switched it off before, and the submodels below it kept the brightness of another instance of
  the same model. Notices: players at dusk and at night, near lamps and houses with such lights. Needs: nothing.
- **A light set lights the scene only from the lamps that are lit** (#748). A side lamp of a light set lights for its
  own headlight or high beam. This fixes a regression of the lights overhaul of January 2025 (69e29bf83): since then
  every light set with any lamp on lit from the left, the upper and the right position. Now a set with only the upper
  headlight (shunting signals, for example), or with one side lit, lights only from those lamps. Notices: players at
  night, as darker track sides beside such vehicles. Sets with all three headlights on look as before. Needs: nothing.

- **Lights which blink go by the clock, not by the frames their model was drawn in** (eu07/maszyna#616). The lights of a level
  crossing are switched on together and stay together; before, those out of sight stood still and came back out of step.
  Lights blinking since the scenery was loaded, as the green of the automatic block signals, start each at another moment of
  the period instead of all at once. Notices: players, by the look only. Needs: nothing.
- **Flocks of sparrows at the tracks** (#891, new, on by default). In the daytime and not in a heavy rain, the horn
  flushes a flock off the wires of the catenary ahead (`sparrows.flushchance`, default 0.35 at each sounding), and every
  `sparrows.crossinterval` metres (default 3000) the train may meet a flock flying across the track ahead
  (`sparrows.crosschance`, default 0.3). `sparrows no` turns them off. Like the deer, they are not part of the scenery.
  The height of a flock is taken from the rails only, so in a cutting or beside a hillside the birds can fly through
  the ground. Notices: players, without changing anything; the log has `Sparrows ...` lines. Needs: the model
  `models/animals/wrobel_lot` with its `.mat` and VAT textures (in the SVN); without it there are no sparrows, with one
  line in the log.
- **Ravens in the sky** (#892, new, on by default). In the daytime and not in a heavy rain, loose flocks of ravens fly
  across the track ahead of the train, mostly slantwise and away from it, now and then along it towards the train:
  up to `ravens.maxflocks` flocks at once (default 4), up to `ravens.flocksize` ravens in one (default 12), the next one
  within `ravens.interval` seconds (default 20). `ravens no` turns them off. Like the deer, they are not part of the
  scenery. Notices: players, without changing anything; the log has the first flock of a scenery (`Ravens put at ...`).
  Needs: the model `models/animals/kruk_lot` with its `.mat` and VAT textures (in the SVN); without it there are no
  ravens, with one line in the log.
- **The insects on the glasses go by the end of the vehicle and the way the glass faces** (#941, fix of issue #938). The glasses
  with `bugs_windscreen` of the occupied cab ahead of the camera along the vehicle meet insects only while it goes forward, those
  behind it only while it goes back; what a glass has stays on it when the direction changes. This holds for a cab at each end as
  for one cab off the middle with windows both ways (SP32, SM42). A glass takes them as much as it faces along the vehicle (as the
  cosine of the angle): the windscreens as before, a slanted glass less, a side window nearly parallel to the way none (before they
  all got as many as the windscreens, and the windscreen of the rear cab got new ones while the train went back). Each cab keeps
  the memory of its own blades: going to the other cab and back finds the glass as its blades left it, for the insects and the
  drops of the rain (before the blades of the cab gone to took over the memory of the other one). The cab is the one the crew is in,
  or the driven one when no one is in a cab. The glasses of the other vehicles take the insects as before. Notices: players, on the
  side windows, the rear cab and the cabs with windows both ways. Needs: nothing.

- **The far sun shadow cascades take turns while nothing moves** (#914, new, on by default). With
  `gfx.shadow.cascade.interval 2` (the default) the second and the third cascade of the sun shadows are drawn every other
  frame, and in between keep the map of the frame before, while it still holds the slice of the view and while neither
  the view nor the vehicle of the player moved since it was drawn: in the editor and at a standstill. On a moving train
  every cascade is drawn every frame, as before. `gfx.shadow.cascade.interval 1` draws every cascade every frame always.
  Notices: a passing train seen from a still view casts its far shadows at half the frame rate. Needs: nothing.
- **With `gfx.precipitation.gpu no` the rain which turns to snow looks like snow at once** (eu07/maszyna#604), and the
  other way round. The texture was changed only with the clouds. Notices: players with that setting. Needs: nothing.
- **OpenGL: the clouds are marched in a quarter of their pixels a frame** (#914), as the Vulkan renderer already did
  (`gfx.clouds.interleave`, now read by both renderers; `no` gives the old clouds). Notices: the same grain of the far
  clouds as in Vulkan, settling over 4 frames after a jump of the camera. Needs: nothing.
- **Vulkan: the clouds and the fog leave out what the scenery hides without the GPU culling too** (#914):
  `gfx.weather.occlusion` (on by default) worked only with `gfx.gpucull yes` before. Notices: nothing but the time of the
  frame. Needs: nothing.
- **The depth prepass draws without the alpha test what the test keeps whole** (#914): a texture every texel of which
  passes the alpha test of the shadow maps, on a material whose opacity tests no higher than that, has its depth drawn
  by the program without the test, in both renderers. The depth is the same. Notices: nothing but the time of the frame.
- **Vulkan: the colour pass draws the walk of the scene its depth pass recorded** (#914), as the OpenGL renderer does:
  `gfx.depthprepass.replay` (`yes` by default) now applies to both renderers; `no` walks the scene twice, as before. Notices:
  nothing but the time of the frame.
- **`gfx.shadow.smallcasters`** (#914, new, 0 by default, off): models smaller than this many texels of a cascade cast
  no sun shadow in it.
- **Fixed: the steel ropes of the new catenary didn't age with its fittings** (#1050): the ropes of the tensioning devices, the steel cords of
  the cantilevers and the guys take one of four looks (new, used, old, extreme) by the texture of the fittings of their anchor or
  suspension; they were always drawn as new galvanised steel. Notices: everyone, in sceneries with the new catenary and used or
  old fittings. Needs: nothing.
- **Fixed: disconnectors, connections and arrester leads of the new catenary were missing after a load** (#1050) until their span was
  changed in the editor; they stand from the start now. The thimble of a pull-off rope lies flat at the pole and at the insulator.
  Notices: everyone, in sceneries with the new catenary. Needs: nothing.
- **The messenger goes straight past the pole of a holder standing beside it** (#1050): where another cantilever listed in the
  chain next to it holds the messenger (a messenger only cantilever between spread pull-offs, or one named by `messenger_from`),
  the messenger goes straight from that holder to its next point rather than bending at each cantilever, and the contact wires go
  straight between the cantilevers holding them. Notices: everyone, in sceneries with such cantilevers. Needs: nothing.
- **The group earthing goes through the tension overlaps found from the points of the wire** (#1050), at both ends of a chain,
  rather than from the spans at its very ends: the poles of two chains overlapping get into one section more often, and its wire
  can be drawn where it was missing. Notices: everyone, in sceneries with group earthing. Needs: nothing.
- **`gfx.catenary.far_supports`** (#1050, new, `no` by default): with `yes` the poles, gantries and beams of the new catenary
  whose models have phases of detail (`_LOD<n>`) change them twice as far, and the last one is seen to 2000 m rather than 500 m.
  Read as the scenery loads. Models without phases keep their range.
- **`gfx.catenary.pole_numbers`** (#1050, new, `yes` by default): the number plates of the supports with a `number` in their
  entry; no existing scenery has any.
- **A texture used with other traits (`name:st`) is a texture of its own** (eu07/maszyna#605). Whoever asked for it first
  decided for all how its edges are treated. A file used both ways is now loaded twice. Notices: data makers whose
  texture is used with traits in one place and without them in another. Needs: nothing.
- **Greyscale TGA textures load** (issue #960). A `.tga` of image type 3, or 11 with run length encoding, with 8 bits a
  pixel was turned down with `Bad texture: failed to load texture`, and the material went without it. It's read now, its
  grey in all three colours, opaque, as a truecolour file of the same picture. Notices: authors of height maps, roughness
  and masks saved as greyscale; the game data (pctga) has no such file as of December 2026. Needs: nothing.
- **`.ktx` textures and png, jpg and bmp files which hold another format no longer load** (#1143). Of `.ktx` files only
  the ETC2 ones with alpha were ever read; the file is now passed over, so the texture comes from the next of its formats
  (`.png` and the like) or is missing. A file named `.png`, `.jpg` or `.bmp` must hold one of these three: a Photoshop file
  (psd), a Radiance one (hdr) or a pnm renamed to it is reported as a bad texture. Notices: authors of add-ons outside the
  game's data, which has none of these. Needs: textures saved as `.ktx2`, `.dds` or a real `.png`.
- **Fixed: a hole where the ballast of two joined tracks lies at different heights** (feat/ballast-joints): another shift
  of the ballast in `sleepermodel`, a switch (whose ballast takes no shift) next to a track with one, another rail profile,
  or tracks of other measures joined end to end. The ballast of each goes half of the way over a ramp of 30 degrees, so the
  two meet at the joint; a step of 8 cm takes 7 cm on each side. Ballast which met before is as it was. Notices: everyone,
  at such joints, e.g. at the ends of the switches of `td.scn`. Needs: nothing.
- **The ballast of the `pbr_parallax` materials can be blended** (feat/ballast-joints) by `blendballast` and `blend` of the
  track, which left it sharp before. Where a track is joined to one other `pbr_parallax` material, all of its textures are
  blended in; to several, or to a ballast of the older shaders, their colours alone, over the relief of the track. The
  textures blended in are laid at the `size` of the track they are drawn on, so between materials of different sizes, or
  between an older ballast and a pbr one, the joint still shows. A ballast with an emissive texture isn't blended. Notices: scenery authors who set the blending lengths. Needs: the lengths in the
  scenery, at both sides of the joint; nothing blends without them, as before.
- **The smoke worked out on the processor has a cap on the particles drawn** (GE#623): with `gfx.smoke.gpu no`, or where the
  programs of the smoke of the graphics card can't be made, a view draws up to 32768 particles, those of the sources nearest
  to the camera first; before, all of them, however many. The smoke of the graphics card, the default, has had its own cap.
  Notices: who plays with `gfx.smoke.gpu no`, by the furthest smoke or whirled up snow missing in a very smoky view, e.g.
  at `gfx.snow.wake max`. Needs: nothing.
- **Vulkan: a glass of the cab the driver crashes on is left out** (fix/vulkan-guard-windscreen-pipelines): the NVIDIA driver
  610.62 took the simulator down as it compiled the glass with the snow (`mat_snow_windscreen`). On Windows the fault is caught
  now and the session goes on without that glass: no snow, water, insects or reflections on it, the view through it stays clear.
  `errors.txt` tells of it, `driver_crashes.txt` in the cache of the renderer lists it, and another version of the driver is tried
  again. Notices: players whose game ended as the cab was drawn first. Needs: nothing.

## Editor

- **The editor: the orthophoto is on ~ again, the power lines are on F8, F10 and F11 are free, and the window has its own
  buttons.** ~ turns the orthophoto on and off (Ctrl+Shift+~, downloading first, is unchanged), the field of work of the power
  lines is F8 where it was Ctrl+Shift+F7, and the keys of "Quit" (F10) and "Leave the editor" (F11) are gone: the two
  commands stay in the menus. At the right end of the menu bar are the buttons of a window: minimise, the whole screen
  of the monitor (and back to the window it was), and close, which asks about the changes that aren't saved first and
  closes at once without them. Shift+F11 (drive the nearest vehicle) is unchanged, so is F10 outside the editor. Notices:
  everyone who uses the editor (the keys moved). Needs: nothing.
- **The keys which fly the camera of the editor can be changed in `eu07_input-editor.ini`** (eu07/maszyna#622). The file goes in
  the folder of the player's settings, or in that of the game, and has the form of `eu07_input-keyboard.ini`: a command and
  its key in each line, for `moveforward`, `moveback`, `moveleft`, `moveright`, `moveup` and `movedown`. What it leaves out
  goes by the scheme chosen in the settings of the editor. F1-F12, Esc, Tab, Enter, Backspace and Delete can't be used, and
  Shift and Ctrl are left out of the keys, as they speed the camera up. The other keys of the editor, and those of the ride
  along a track, are as before. Notices: nobody without the file. Needs: nothing.
- **The keys of the scenery editor come from one table, and most single-letter keys now need Ctrl+Shift** (#829).
  The commands, their keys and the fields of work they act in are listed in `editor/editorCommands.cpp`, and the
  editor's window of the shortcuts and the launcher's shortcuts panel list them from there. Among others: the gizmo
  Q / W / E / R, the tools 1-5 outside the tracks, the track tools (L, G, C, T, N, U, I, X, B, P, J, M, H, K) and Y
  (ride along a track) take Ctrl+Shift with the same letter; V of the tracks (speed) is Ctrl+Shift+S; O (top view) is
  Ctrl+Shift+A; ~ (orthophoto) is F8 and F8 (wireframe) is Ctrl+Shift+O; Ctrl+~ is Ctrl+Shift+~, Ctrl+M (minimap) is
  F12, Ctrl+Space (unpin the docks) is Ctrl+Shift+Space, Ctrl+G / Ctrl+Shift+G (group / ungroup) are Ctrl+Shift+G /
  Ctrl+Shift+U. In the Catenary field of work C (continue the chain) is Ctrl+Shift+C, X (swap the cantilevers) is
  Ctrl+Shift+X and M (next span step) is Ctrl+Shift+D. Since #1050 the letters, digits and End pressed alone run their
  commands again, in every field of work (see below). AltGr with a letter no longer acts as Ctrl with it. Notices:
  everyone who uses the editor ("key X stopped working"). Needs: nothing. Unchanged: F1-F7, F11, Ctrl+S,
  Ctrl+Z / Ctrl+Y, Del, Ctrl+C / Ctrl+V; nothing is written to a scenery differently.
- **A letter, a digit or End pressed alone runs its command again** (#1050), in every field of work: the one of its
  Ctrl+Shift key, except that O is the top view and V the speed of the tracks, as before #829, and A and S alone do nothing.
  The Ctrl+Shift keys work as well. Notices: everyone who uses the editor. Needs: nothing.
- **Splitting a track (K) keeps its heights** (#1050): the point of the split took the height of the ground and the ballast, a
  break of the grade; that is an entry of the menu of the track now ("Split here, a break of the grade"). Notices: authors
  laying tracks; nothing already in a scenery changes. Needs: nothing.
- **The catenary editor writes entries the current release can't read** (#1050), only where their features are used: in a
  suspension `number`, `sign2`, `foundation_lift`; in an anchor `file`, `shift`, `number`, `foundation_lift`, `safety`; in a
  gantry `reversed`, `number`, the beam `none`. The release logs an error for them. A catenary saved without these features is
  read by it as before. Notices: authors who give such a scenery to players of the release. Needs: the next release.
- **Renaming a chain, a disconnector, a substation, or the poles after their chain clears the undo and the redo of the
  catenary** (#1050): their steps have the old names. Notices: authors of catenary. Needs: nothing.
- **A shortcut with two modifiers no longer switches the input language of Windows, in the editor and in the game**
  (#691). After a key pressed with Ctrl+Shift or Alt+Shift held (Ctrl+Shift+…, Alt+Shift+…), the window of the
  simulator refuses the switch of the language or keyboard layout that Windows asks for. Ctrl+Shift or Alt+Shift
  pressed alone still switches it as before. Notices: players and editor users on Windows with more than one input
  language. Needs: nothing. Windows only.
- **A scenery save stops when a `.bak` can't be made** (#929). The first save of a scenery file copies the original to
  `.bak`; a copy that failed (a full disk) was passed over and the file replaced anyway. The save now stops with the
  message the copy before the terrain already gave, and no file is replaced. Notices: authors saving on a full or
  read-only disk. Needs: nothing.
- **The cut of the track bed follows its slopes to their foot** (#968, #1062). The pieces of the embankments and cuttings
  stopped short, often about a metre out of the edge, depending on how the edge lay on the 2 m grid of the terrain and on
  the natural shape of the slope. Notices: scenery authors, when they cut the track bed along the formation modifiers.
  Needs: nothing; pieces cut before keep their width until the track bed is cut again.
- **The formation of a track with no name follows it** in the editor. The formations drawn to the terrain model are
  found by the names of the tracks, and of a track with no name (`none`) by where it lies, so when it was moved,
  removed or given another grade line the embankment or the cutting stayed where it was, and a second one could be made
  beside it. It goes along or goes away now, as with a named track. The pieces a track is split into and a switch put into
  it take over its formation, also of a named track, where only the first piece kept it. Notices: scenery authors with
  "the terrain follows the tracks" on. Needs: nothing; what was left behind before goes when the terrain is shaped to all
  the tracks.
- **The surface of a junction goes along its main road** (#994). Without `texangle` the image of a junction's surface
  was laid along the axes of the world; now it goes the way it goes on the main road through the junction (of the two
  arms nearest to one straight road, the pair with the right of way first, otherwise the widest arm), carried on from
  the station where that road meets the junction, so the road meets it without a seam. Where the road at that arm has
  a `texangle`, another surface or another `texlength` than the junction, the image starts at the arm instead. A
  junction with `texangle` is laid out as before. Notices: everyone, in the junctions already in the sceneries (their
  ruts and slabs are turned to follow the main road), and editor users, as the junction is drawn anew when that road
  is edited. Needs: nothing.
- **A road of another surface led out of a junction takes a short arm** (#994). In the road editor a road led out of
  a road or junction of another surface (dirt from asphalt or the other way round) gets an arm of 0.5 m past the edge
  rather than 4 m of the junction's surface. The surface of the junction is that of the road it was made on. Notices:
  authors laying roads; only junctions made from now on, the ones in the sceneries keep their arms. Needs: nothing.
- **The structure gauge widens no further in the curves under 50 m, and the fouling points widen down to them** (#1194). The
  table of the standard ends at 150 m, but its formula went on below it without an end: 2.3 m on the inner side at a radius
  of 20 m, 13 m at 3.8 m. A curve under 50 m now gets the widening of 50 m, 0.82 m on the inner side and 0.98 m on the outer
  one. The models laid along such a curve with `widen` or `platform` (platforms, walls) stand nearer to the track, and the
  gauge check of the editor draws a narrower outline there and shows fewer objects in it. The fouling points stopped at the
  widening of 150 m (0.15 and 0.18 m); in the curves under it they now have the same one as the gauge, so they lie farther
  from the switch. Notices: authors and players of sceneries with tram curves and other curves under 150 m. Needs: nothing;
  an offset lowered to make up for the old widening under 50 m has to be raised back.

## Data keys that need new data

All optional; without the key everything is as before. The data files are in the SVN, not here.

| Key / file | What it does | Data to change | PR |
|---|---|---|---|
| `.fiz` Cntrl `SBDReleaseDelay` (s, default 0) | The holding brake of a unit with the MED (SBD) lets go only after power was demanded for that long. | Elf files with SBD would get `1.0` (its `IniCDelay`). | #424 |
| `.fiz` Engine `PressureSwitchBrakeCylinder=No`, Cntrl `EmergencyBrakeMainOff=<bar>` | Pressure switch of the EP05 with the brake pipe alone; an emergency application on a power position opens the line breaker (pantographs drop with `PantRequiresMain`). | `ep05_v2/ep05.fiz`, `ep05v1.fiz`: `No` and `2.5`. | #421 |
| `.fiz` Cntrl `PantRequiresMain=Yes` | Line breaker closes before the pantographs, on the low voltage; pantograph valve stays open only with the breaker closed; the AI closes the breaker first. | `ep05_v2`, `ep05v1`, `181_cz1.fiz`. | #272 |
| `.fiz` Cntrl `ScndCtrlResistiveLock=Yes` | The field shunt can't be stepped up or down at zero or on a resistive position; it drops to 0 there. | ET21, ET22, EP09 files. | #278 |
| `.fiz` AI `ShuntPantstate=1/2/3` | Pantographs the AI keeps up while shunting. | ET41 files (`203e-a.fiz`, `203e-b.fiz`, `_dsa150`). | #281 |
| `.fiz` Engine `EDBrake`, `EDBrakeFmax/Pmax/V0/V1/Rate/Blending` | Dynamic brake of diesel-electric vehicles. | BR285 and the like. | #394 |
| `.fiz` Doors `DoorClosureSignal=Yes` | SOD lamp of the whole consist, see above. | Vehicles with `DoorNeedPermit`. | #291 |
| `.fiz` Doors `DoorFoldHold=<s>` (default 0) | A closing folding door holds at half way for that long, see Physics and scenery. | The coach files with folding doors in `dynamic/pkp`: `OpenSpeed=32 CloseSpeed=53 DoorFoldHold=3.3`. | #597 |
| `.fiz` Engine `JointEngineStart=No`, `.mmd` `mainb_*`, `mainc_*` | Separate engine start per vehicle (ST43, SP32, SN61), see above. | Cabs and `.fiz` of those vehicles. | #294 |
| `.fiz` security system `AwareOffInShuntMode=Yes` | The SM42's vigilance device (CA) is off in the shunt mode. | SM42/SP42 files. | #275 |
| `.mmd` `animdoor` per door wing | Door wings of different kinds on one side. | Vehicles with mixed doors. | #397 |
| `.mmd` `i-compartmentlights`, `radioon_sw:` etc. | New lamps and radio fuse switches. | Cabs that have them. | #352, #280 |
| scenery `track`: `bufferstop1` / `bufferstop2 <kind>[;<a>[;<b>[;<setback>]]]` | A buffer stop at the free end 1 or 2 of the track, see Physics and scenery; `none` keeps the models of `physics.bufferstops auto` off the end. | The tracks of the stubs ending in a stop. | feat/buffer-stops |
| eu07.ini `physics.bufferstops auto\|marked\|off` | Whether the models of the stops at the free ends make them stops too (`auto`), only the marked ends are (`marked`, the default), or none (`off`). | Optional. | feat/buffer-stops |
| `.fiz` WiperList `Drive=Pneumatic`, `MinPress=<bar>` | A wiper switched off stops where it is instead of going back to park, a new speed applies at once, and the wipers work on the air of the main reservoir above `MinPress` (default 0) instead of the battery. The pressure is only an on/off threshold: the wipers take no air from the reservoir and stroke at full speed at any pressure above `MinPress` (the air they use is not modelled, as for the doors and the pantographs). | Vehicles with pneumatic wipers (SM31, SM42, SM48/TEM2, GE#545). | feat/pneumatic-wipers |
| `.fiz` WiperList `Control=Single` | Each of the first four wipers has its own switch (a valve or a knob) going through the rows of WiperList; a row with a mask other than 0 runs it, from either cab. Commands `wiper1switchincrease` .. `wiper4switchdecrease`, cab `wiper1_sw:` .. `wiper4_sw:`. Wipers 5 and up stay on the common switch (`wiperswitchincrease` / `wiperswitchdecrease`, `wipers_sw:`), counted from the active cab. Without `Control=Single` the `wiperN` commands move the common switch. The `N` of `wiperN` in the cab labels and the commands numbers the wipers of the model, not of the cab: the second cab of a two-cab vehicle binds the numbers of its own wipers. | Same. | feat/pneumatic-wipers |
| `.mmd` cab `wiper1cutoff_sw:` .. `wiper4cutoff_sw:`, commands `wiper1cutofftoggle` .. | A valve (or an isolating switch) that cuts one wiper off its drive, electric or pneumatic. A wiper cut off stops where it is; switched off or without the battery, an electric wiper still goes back to park. | 401Da and the like. | feat/pneumatic-wipers |
| `.mmd` cab `wiper1drive:` .. `wiper4drive:`, commands `wiper1handle` .. , `.fiz` WiperList `ManualTime=<s>` (default 1; zero or less is ignored) | The handle on the drive turns with the wiper; held, it moves a pneumatic wiper its air doesn't drive out and back, one stroke in `ManualTime`, and ends the stroke when let go. No keys are bound by default. | SM42 (`mech_wyc_raczka01..04`). | feat/pneumatic-wipers |
| `.fiz` WiperList `CabWipers=<n>` | For a vehicle with a cab at each end and n wipers at the glass of each, the first n at the front cab and the next n at the rear one: the channels of the wiper masks of the glasses follow the wipers of the cab the crew is in, in their order in both cabs (R the first wiper of the cab, G the second ..), so both cabs of one cab model take one mask; the channels past n follow nothing. The masks are read in the occupied cab whichever cab is activated, so a glass no longer wipes after the wipers of the other end. Without the key, or with n at least the number of the wipers (one cab), the channels follow the wipers counted from the end of the activated cab, as before (R the last wiper in the rear cab). | ST43 (`CabWipers=2`; `dynamic/pkp/st43_v1/szyby_wipermask.tga`: the right glass R, the left G). | feat/wiper-mask-per-cab |
| `.mmd` cab `drag: <up\|down\|left\|right>` in `wiper1drive:` .. `wiper4drive:`, commands `wiper1handleset` .. `wiper4handleset` | The handle is dragged with the mouse instead of held: a pneumatic wiper its air doesn't drive follows it to any position between park and the far end, one stroke in `ManualTime` at the most, and stays where the handle is let go. Without `drag:` the handle works as before. | ST43 (`raczka_wycieraczki_1..4`). | feat/wiper-drive-handle-drag |
| model `<prefix>N_guma` (`animwiperprefix:`), a child of the arm `<prefix>N_p1`, or of the blade `<prefix>N_p3` of a blade kept parallel | The rubber of the blade of each wiper. The masks of the wipers of the glasses of the occupied cab are then worked out from where the rubbers go, seen from the place of the driver, into textures of their own (on a thread of their own, once when the cab is taken and again when the driver moves in it, kept while the cab isn't seen), and the rain, the insects, the snow and the water on the glass read them in place of the texture of the mask. Channels without a rubber, and vehicles without them, read the texture of the mask as before. The materials of the glasses are shared: while the cab is seen, another vehicle drawn with the same glass material (a second unit of the type seen through the window) reads the same mask, laid out for the uvs of this cab. A mask from the rubbers needs each texel of the uvs of a glass material to belong to one glass: two glasses sharing uvs in one model get the places of only one of them. Each rubber wipes only the glass it falls on first thrown straight along the axis of its arm (a glass facing that axis, under 60 degrees from it): the side glasses and the glasses of the other end of a cab with wipers at both ends (the SP32) are not wiped by it, and seen from the eye the blade is only past the glass. When the weather changes the materials of the cab or their shaders (a glass with a windscreen shader only under `rain:`), the glasses are found again from the materials the cab has then, so the masks go into the glasses which have a mask of the wipers in that weather, in its unit. | Optional: a rubber submodel for each wiper in the model of a vehicle, e.g. the ST43. The materials of its glasses keep their `texture_wipermask` entry and its texture: a windscreen shader draws the glass only with it, and only glasses whose material has one get the masks of the rubbers (a small empty texture will do once all its wipers have rubbers). Both ways stay: vehicles whose masks are only in textures read them as before until they are given rubbers. | feat/wiper-rubber-masks |
| `.fiz` WiperList `ReducerMax=<bar>`, `.mmd` cab `wiper1reducer:` .. `wiper4reducer:` (optionally with `drag:`), commands `wiper1reducerincrease` .. `wiper4reducerincrease`, `wiper1reducerdecrease` .. `wiper4reducerdecrease`, `wiper1reducerset` .. `wiper4reducerset` | Each pneumatic wiper works on the air of a reducer valve of its own, whose knob sets its outlet from 0 to `ReducerMax` (never above the main reservoir); the knobs start fully open. Closed a knob shuts the air off; its whole turn spans the pressures the wiper works at, from the least that moves it (a tenth of the range over `MinPress`) to the full outlet. The speed follows the pressure over `MinPress`: the strokes of the rows at the full outlet, twice as long at half the pressure over `MinPress`, and so on; below a tenth of that range the wiper stands where it is, as with the air gone. A knob turns while held (closed to open in 3 s) or is dragged with `drag:`. The switches of the wipers still switch them. Without `ReducerMax`, or with `ReducerMax` not above `MinPress`, the pressure stays an on/off threshold, as before. Snapshot keys `wiperreducer1` .. `wiperreducer4`. | ST43 (`MinPress=1.5 ReducerMax=5`, `pokretlo_reduktora_1..4`). | feat/wiper-pressure-regulator |
| `.fiz` WiperList `Angle1` .. `Angle4`, `.mmd` `animwipers: <arm>[\|<arm2>[\|<blade>]] ...` | The sweep of each wiper as given instead of every other one turned the other way; the parts of the wipers by their names in the model instead of `animwiperprefix:`. `animwipers:` needs one entry for each wiper the model animates (their count in `animations:`); with fewer, the next keyword is read as a part name. | SM42 (`wycieraczka01..04`). | feat/pneumatic-wipers |
| load model: submodels `ciagly_00`, `ciagly_01`, ... and `ciagly_00_daleko`, ..., load name ending in `_<metres>` | A load longer than one wagon (long welded rails), laid along the coupled wagons carrying the same load and bending with the track; each wagon draws the pieces lying over it. The number at the end of the load name is the length of a bundle, without it one bundle covers the row. How the pieces are to be modelled is in `vehicle/continuousload.h`. | A rail model and the wagons carrying it (Rs). | #1034 |
| `.mmd` sounds `wiperair:` | Looped while the air moves a pneumatic wiper. | Sound files for the vehicles above. | feat/pneumatic-wipers |
| eu07.ini `sound.*` | The OpenAL Soft options, each defaulting to what the simulator did before. | Optional. | #404 |
| `.fiz` `MainGenerator:`, `TractionMotor:`, `MotorGroups:`, `FieldRegulator:`, `FieldRheostat:` ... `END-FRH`, `LoadSchedule:` ... `END-LSCH`, `FieldWeakening:`, `EmergencyContactor:` | The main circuit of a diesel-electric of its own parts, see Physics and scenery. `FieldWeakening:` `ReturnCurrent` (default 0.85 of `DropCurrent`) is the current under which a stage taken out by the current may come in again. | `dynamic/pkp/st43_v1/st43-272.fiz`, `st43-r004.fiz` take `docs/st43_v1/st43.fiz`; the `.mmd` take its `hvcurrent1:`. | #768 |
| `.fiz` Brake `RapidOnSpeed`, `RapidOffSpeed` (km/h) | The rapid step of an `LSt` valve (only `BrakeValve=LSt`) comes in over the first speed and stays until the speed falls under the second; without them, at 55 km/h either way as before. | The ST43 (60 and 50). | #768 |
| `.fiz` `Alternator:`, `AlternatorLimit:` ... `END-ALT`, FieldRegulator `Plates`, `SpeedBand`, `CurrentLimit`, `BoostProtection`, FieldWeakening `OnVoltage`, `OffVoltage`, `StageDelay`, `OffDelay` | The main circuit of a diesel-electric on an alternator with a rectifier, see Physics and scenery and `docs/sp32-physics.md`. | `dynamic/pkp/sp32_v1` takes `docs/sp32_v1/sp32.fiz`. | #780 |
| `.fiz` `RheostaticBrake:` `Resistance`, `FieldCurrent`, `CurrentLimit`, `SwitchDelay`, `FanVoltage` | The rheostatic brake of the SP32's main circuit (`Alternator:`), see Physics and scenery and `docs/sp32-physics.md`. Without it the lever brake of `EDBrake=Lever` as before. | `dynamic/pkp/sp32_v1` takes `docs/sp32_v1/sp32.fiz`. | #1038 |
| `.fiz` Engine `GovernorDroop`, `GovernorDeadBand`, `AuxiliaryCubicPower`, `AuxiliaryQuadraticPower`, `CompressorShaftPower`, `CompressorIdleShare`; `DieselFillSteps:` ... `END-DFS`, `DieselPartLoad: Fill1=...` ... `END-DPL` | With `DieselTorqueModel=Yes`: a centrifugal governor with a droop in place of the PI one, for each position the revolutions it holds with no load and the stop of its rack; the moment and the fuel of the engine at its part fills; the fans, gears and compressor the engine drives. | The SM41. | #773 |
| `.fiz` `Exciter:`, `ExciterMagnetisation:` ... `END-EXM`, `PileRegulator:`, `TachoGenerator:` ... `END-TG`, `ExcitationSteps:` ... `END-EXS`, `FieldShunting:`, `GeneratorMagnetisation:` ... `END-GM`, `GeneratorIronLoss:` ... `END-GIL`; `MainGenerator:` `ArmatureReactionSq`, `WindingsFollowArmature`, `ShuntWindingRes`, `ShuntOpenRes`, `SeriesWindingRes`, `HeatRes`; `TractionMotor:` `FroelichSlope`, `FroelichBend`, `FluxResidual`, `FieldTempRise`; `MotorGroups:` `ByBogie`, `FieldShuntRes`, `LeadRes`, `BridgeRes`, `BridgeCurrent`, `BridgeDelay`, `BlowersSpeed`, `OneGroupRack` | The main circuit of a diesel-electric excited by an exciter with a carbon-pile regulator, see Physics and scenery and `docs/sm41-physics.md`. | `dynamic/pkp/sm41_v1/sm41-111.fiz`, `sm41-126.fiz`, `sm41-164.fiz` take `docs/sm41_v1/sm41.fiz`; their `.mmd` take its `hvcurrent:`. | #773 |
| `.fiz` `DEMotor:` (the keys of `TractionMotor:`, `FieldShare1`..`4`), `DEGenUIShunt:` ... `END-DGUS`; Engine `ShuntButtonFirst`, `ShuntButtonLast`, `SecurityEngineIdle=Yes`; Security `AwareSystem=Passive` | With `DEGenUI:` the generator's balance takes the traction motor by its magnetisation curve instead of `MotorParamTable`, and the generator its characteristic with the field shunted; the driver's button of the shunting works on its positions only, the current relay of `ShuntCurrentBlock` taking the field back; a vigilance device held pressed, braking `AwareDelay` after it is let go out of neutral; the engine idling while the security system brakes. See `docs/sm42-physics.md`. | `dynamic/pkp/sm42_v1` takes `docs/sm42_v1/sm42.fiz` (keeping its `BuffCoupl.` line and the mass of `6da.fiz`), after a build with it is out; the `.mmd` need no change. | #1157 |
| `.fiz` Engine `DEExcitation:`, `DEExcitationSettings:` ... `END-DXS`, `DEMotors:`, `Cooling:`, `CoolingModel=HeatBalance`; Engine `RelayType=4`, `ShuntResistanceOn/Off/Delay`, `PressureSwitchOff/On/Excitation`, `OilExcitationPressure`, `LoadShedding*Temperature`, `EngineOverspeedRpm`, `Starter*`, `Cranking*`, `OwnNeedsCubicPower`, `OwnNeedsLinearPower`, `OwnNeedsCompressorPower`, `OwnNeedsCompressorLightShare`; Polach `SpeedMuA/B/C`; `.mmd` `emergencyexcitation_sw:`, `coolingauto_sw:`, `watershutters_sw:`, `oilshutters_sw:`, `radiatorfan_sw:`, `i-loadoff:` | The ST44 (M62) by its book: the generator excited by the amplistat, a branch of the circuit and a current for each motor on its own wheelset, field shunting by U/I of the generator (about 38 and 54-57 km/h on position 15 instead of fixed speeds), slip relays that take the excitation off at the limit of adhesion, the pressure switch of the brake pipe taking the excitation under 3.0 bar (back over 4.5), the load taken off over 93 degrees of the water or 73 of the oil, the engine started by the generator on the battery for about 12 s, the radiators by the heat balance and, with the automatic control off, by hand from the desk. On position 15 the force is 7 and 16 % under the present file's at 12 and 16 km/h, within 6 % of it from 20 km/h up, and within 3 % of the book's fig. 1-2 from 20 km/h up (docs/st44-physics.md). With `PressureSwitchOff/On` on a vehicle that also watches its brake cylinders, the hysteresis holds only the pipe's own trip, not one by the cylinders. In `Cooling:` a radiator with no air through it (`NaturalFlow=0`, the fan and the vehicle standing) or with no conductance gives no heat. `AmplistatMin` over `AmplistatMax` is logged and both take their defaults (0.5 and 8.5). Without `DEExcitation:` with `SelectiveExcitation=Yes`, `DEMotors:`, `DieselTorqueModel=Yes` and `DEExcitationSettings:` up to the last position all together, the log says what is missing and the vehicle runs as before. A build without these keys drives the new file by `WWList`, `MotorParamTable` and the relay speeds. | `dynamic/pkp/st44_v2/st44.fiz.inc` and `st44.mmd.inc` (the files of `docs/st44_v2/`), after a build with it is out; `lang/*.po` for the five new switches. | #769 |
| model submodels `highbeam11_*`, `highbeam21_*` (`_on`, `_off`, `_xon`) | The upper high beam, front and rear. With a high beam position of the `DimmerList` it is lit when the upper headlamp is switched on, and `headlamp11` / `headlamp21` goes dark then, as the lower headlamps do; a vehicle without it keeps the upper headlamp lit. The model needs the upper headlamp too. | EMUs with an upper high beam (Impuls). | #1099 |
| model submodels `highbeamXX_xon` | The high beam dimmed (`yes yes no` in the `DimmerList`), shown instead of `highbeamXX_on`, which stays when there is no `_xon`. Before, a model with both showed `_xon` with the high beams at full light as well; no vehicle in the SVN has one. | Vehicles with dimmed high beams. | #1099 |
| `.fiz` `TraxxDrive:` with `F0` [kN], `Pwheel` [kW], `ForceRate` [kN/s], `EtaConv`, `EtaMotor` (over 0 to 1), `Udc` [V] (all needed, each over 0), `Fslope` [kN per km/h, at most 0, default 0], `UdcMin` [V, default 0: not held], `AuxPower`, `ConverterPower`, `MotorFanHigh`, `MotorFanLow` [kW, default 0], `MotorFanForce` [kN, default 0], `LineMargin`, `Anticipation` [kW, default 0], `DynBrakeForce` [kN, default 0: no dynamic brake], `DynBrakePower` [kW, default 0: the force not held under a power], `DynBrakeFullSpeed` [km/h, over 0, needed with `DynBrakeForce`]; `TraxxLoadLine:` ... `END-TLL`; `TraxxBrakeResistor:` with `Branches`, `R20` [ohm], `Power` [kW], `Tmax` [deg C, over 20], `Capacity` [kJ/K], `UA` [kW/K] (all needed with the section, each over 0), `Alpha` [1/K, default 0], `Tderate` [deg C, default `Tmax`], `UALow`, `UAStill` [kW/K, default `UA`], `FanHighPower`, `FanLowPower` [kW], `FanHighTemp`, `FanLowTemp` [deg C] (without one its condition never holds), `FanStopTemp` [deg C, default: the fan stops at once], `FanHighDraw`, `FanLowDraw` [kW, of the one fan of all the branches, default 0] | The main circuit of the BR 285 (TRAXX F140 DE), driven by the effort of the integrated controller, see Physics and scenery. A row of the load line is the share of the rated power of the engine and the revolutions [rpm] it is given at, two rows or more, both rising. Any of the sections `TraxxDrive:`, `TraxxLoadLine:`, `TraxxBrakeResistor:`, `TraxxSlipControl:`, `TraxxMotors:`, `TraxxInverters:`, `TraxxBrakeDiscs:` makes the vehicle's circuit this one; without a needed key it is left undefined, with one line in the log. The powers and the heat of `TraxxBrakeResistor:` are those of one branch, but for `FanHighDraw` and `FanLowDraw`. | `docs/br285_v1/br285.fiz` in place of the BR 285's file. | none yet |
| `.fiz` Dimensions `Ra` [N per kN of the weight with the load, without `Mred`], `Rb` [the same for each (km/h)^2] (each optional, at least 0; without it the part by the bearings and the driven axles as before) | The rolling part of the running resistance from the file, see Physics and scenery; the curve, the standing vehicle, a damaged bearing (all three by the weight with `Mred`, as before) and the drag (`Cx`) stay on top. | `docs/br285_v1/br285.fiz` (`Cx=0 Ra=4.5605 Rb=4.7763e-4`); wagons meant to match the maker's charts would take `Cx=0 Ra=2.5016 Rb=2.4999e-4`. | #1004 |
| `.fiz` Brake `DiskMuV` [1/(km/h), at least 0, default 0], `KEFillG`, `KEReleaseG` [over 0, defaults 0.113, 0.139], `KEFillPR`, `KEReleasePR` [at least 0, defaults 0.636, 0.283]; Cntrl `LocalBrakeTraxxRate` [1/s, over 0, default 0.17] | The friction of the brake falling with the speed; the nozzles of the impulse chamber of a `KE` valve, which set the times of its cylinders; the pace of an independent brake with `LocalBrakeTraxx=Yes`. See Physics and scenery. | `docs/br285_v1/br285.fiz` (`DiskMuV=6.0e-4 KEFillG=0.072 KEFillPR=0.45 KEReleaseG=0.110 KEReleasePR=0.225`, `LocalBrakeTraxxRate=0.20`). | #1004 |
| `.fiz` `TraxxDrive:` `TrainBrakeForceR`, `TrainBrakeForcePG` [kN, default 0: the motors don't brake by the train brake], `TrainBrakeMinDrop` [bar, default 0], `EmergencyBrakeForce` [kN, default 0], `EmergencyPipePressure` [bar, default 0: no emergency application seen] | The BR 285 braking with its motors by the brake pipe, the friction brake for the rest, see Physics and scenery. Needs `DynBrakeForce` and `HiPP` over `LoPP` to do anything. | `docs/br285_v1/br285.fiz` (`TrainBrakeForceR=130 TrainBrakeForcePG=100 TrainBrakeMinDrop=0.15 EmergencyBrakeForce=30 EmergencyPipePressure=2.5`; also `Brake:` `CompressorPower=Converter CompressorSpeed=0.0449`, `Cntrl.` `LocalBrakeTraxx=Yes`). | #1004 |
| `.fiz` `TraxxCooling:` (the keys of `Cooling:` and) `OilThermostat=Water` (any case), `ChargeAirRise` [K at the rated power, at least 0, default 0], `HydrostaticFan=Yes`; `TraxxDrive:` `CompressorDraw` [kW], `DerateAlt` [m], `DerateTemp` [deg C], `DerateSlope` [m/K], `DeratePer100m`, `DerateLeast` [0 to 1], `ChargeAirLimit`, `ChargeAirReset` [deg C], `ChargeAirDerate` [0 to 1] | The second circuit of the cooling by its own water and the charge air over it, a fan whose speed doesn't go with the revolutions of the engine; the BR 285's compressor on the DC link, its power by the air and the height and by its charge air, see Physics and scenery. `ChargeAirLimit` needs `ChargeAirReset`, and `DeratePer100m` needs `DerateAlt` and `DerateTemp` (each over 0): without them the circuit is left undefined, with one line in the log. | `docs/br285_v1/br285.fiz`. | #1004 |
| `.fiz` `Cntrl.` `BrakeHandleFirstStage` [bar], `LocalBrakeTraxxSpeed` [km/h], `LocalBrakeTraxxTime` [s], `LocalBrakeTraxxDistance`, `LocalBrakeTraxxWarning` [m], `LocalBrakeTraxxAck` [s] | The first stage of the MHZ_6P; the watch over the independent brake of the Traxx kind and the acknowledging of its traction lock. See Physics and scenery. | `docs/br285_v1/br285.fiz`; the other TRAXX (E186, EU47 and the like in `e186_v2`): `0.4`, `60`, `4`, `700`, `500`, `120`. | #1004 |
| `.fiz` `TraxxSlipControl:` `SandMu0GainTrailing` [at least 0, default 0], `SandPipe` [bar] | The sand before the leading wheelset of the vehicle; the sand at the emergency braking. See Physics and scenery. | `docs/br285_v1/br285.fiz`. | #1004 |
| `.fiz` `TraxxDrive:` `EmergencyStartTime` [s], `EmergencyStartTemp` [deg C]; `TraxxCooling:` `HeaterOwnPump`, `WaterThermostatOpen`, `WaterThermostatFull`, `StandingFlow`, `BlockOilConductance`, `BlockCapacity`, `BlockConductance` [J/K, W/K] | The emergency start of a cold engine, the Webasto with its own pump, the thermostat, the heat of a standing engine and the block of the engine apart from its water. See Physics and scenery. | `docs/br285_v1/br285.fiz`. | #1004 |
| `.fiz` `UCList:` `ReturnPositions` [Yes/No, default No]; `Cntrl.` `BrakeHandleSprings`, `LocBrakeHandleSprings` [Yes/No, default No] | The positions of the master controller, of the driver's brake valve and of the independent brake of the Traxx kind which spring back when let go. See Cab controls. | `docs/br285_v1/br285.fiz` (all three `Yes`, `MCPN=7` with eight lines of `UCList:`). | #1004 |
| `.fiz` `TraxxDrive:` `MainReservoirOff`, `MainReservoirOn` [bar], `BrakedTractionSpeed` [km/h], `ColdEngineTemp` [deg C], `ColdEngineRpm` [rpm], `OverspeedBrakeSpeed` [km/h] (each default 0: not done); `UCList:` `LocalBrakeED` [Yes/No, default Yes] | The BR 285's interlocks of the traction, its engine held cold, its train protection over a speed; the handle of the independent brake of the universal controller without the dynamic brake. See Physics and scenery. | `docs/br285_v1/br285.fiz` (`6.0`, `7.5`, `3`, `40`, `800`, `145`; `LocalBrakeED=No`). | #1004 |
| `.fiz` `TraxxSlipControl:` `SandMu0Gain` [over 0, default 1], with `SlipTarget` [over 0], `SlipGain` [1/s per km/h, over 0], `SlipRecovery` [1/s, over 0], `SlipLeast` [over 0 to 1] (all needed with the section), `SandSlip` [km/h, default 0: no sand], `SandRelease` [0 to 1, default 1], `SandHold` [s, default 0], `SandMaxSpeed` [km/h, default 0: no sand], rows of the speed [km/h, rising from 0] and the slip [km/h, over 0] ... `END-TSC` | The sand of any rail by a factor of its mu0; the BR 285's control of the slip and its sand, see Physics and scenery. | `docs/br285_v1/br285.fiz`. | #1004 |
| `.fiz` `TraxxMotors:` with `ContinuousForce` [kN], `ContinuousRise` [K], `ContinuousSpeed` [km/h], `CopperShare` [0 to 1], `LossSpeedMax` [km/h], `HeatTime` [s], `LowFanCooling` [0 to 1], `DerateFrom`, `DerateTo` [deg C] (all needed with the section), `RatedMoment` [N m] and `PhaseCurrent` [A] (both or neither); `TraxxInverters:` with `BogiePower` [kW], `BogieRise` [K], `HeatTime` [s], `UncooledShare` [0 to 1], `TripTemp`, `ResetTemp` [deg C] (all needed with the section) | The heat of the BR 285's traction motors and converters and the current of a phase of its motors, see Physics and scenery. | `docs/br285_v1/br285.fiz`. | #1004 |
| `.fiz` `TraxxBrakeDiscs:` with `Rings`, `OuterDiameter`, `Thickness`, `SurfaceLayer` [m], `Density` [kg/m3], `SpecificHeat` [J/(kg K)], `Conductivity` [W/(m K)], `HeatShare` [over 0 to 1], `FadeFrom`, `FadeTo` [deg C] (all needed with the section, `OuterDiameter` over `InnerDiameter`, `Thickness` over `SurfaceLayer`, `FadeTo` over `FadeFrom`), `InnerDiameter` [m, default 0], `Convection` [W/(m2 K)], `ConvectionSpeed` [W/(m2 K) per (km/h)^`ConvectionExponent`], `ConvectionExponent` [default 0], `Emissivity`, `FadeLoss` [0 to 1, default 0] | The heat of the BR 285's brake discs and the friction it takes, see Physics and scenery. | `docs/br285_v1/br285.fiz`. | #1004 |
