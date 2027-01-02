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

- **The export of the scenery from the editor tells of a file it can't write** (#1578). With a full disk or a read-only
  file the log said the export was done, and the previous one could be lost. The export now stops at that file, names it
  in the editor and in `errors.txt`, and leaves it as it was. Notices: scenery authors who export from the editor. Needs:
  nothing.
- **An include without its `end` is told of in `errors.txt`** (#1594, #1601), with the name of the file and the line,
  where another include follows it or where it takes the rest of the file. What stands after it, up to the next `end`, is
  read as its parameters, as before: only the message is new. One closed by the `end` of something else, with no include
  on the way, still passes in silence. The includes, the random sets (`[ a b ]`) and the blocks of a material read inside
  one another have a limit, far past what any file of the data has; going past it is told of once. Correct files are read
  as before. Notices: authors of sceneries and vehicles. Needs: nothing.
- **More mistakes of a scenery are told in `errors.txt`** (#1349). A terrain file which isn't a `.txtf`, `.btf` or
  `.sbt` one, an unknown colour of the markings or kind of the median of a junction and an unknown anchor of a sweep
  passed in silence. They are read as before: the file is left out, the sweep takes its origin. Notices: scenery
  authors. Needs: nothing.
- **A camera of a scenery without `endcamera` no longer hangs the loading** (#1366). It ends where the file does, and
  `errors.txt` tells of it. A camera given by six numbers, without the seventh one for its place, takes the place after
  that of the camera before it instead of the first one. Notices: authors of a scenery with several such cameras. Needs:
  nothing.
- **The date in the names of the log files has its seconds** (#1362), `..._hhmmss` and the milliseconds in place of
  `..._hhmm` and the milliseconds, and on Linux and macOS the right year and month. Notices: programs which read the
  date from the name. Needs: nothing.
- **A file read with `-ini` keeps the day of the year of `eu07.ini`** (#1352), unless it gives its own `movelight`; it
  put today's date back. `pause` takes `true` and `1` as well as `yes`. Notices: players who start the game with `-ini`.
  Needs: nothing.
- **The black box tells the right cause and the right vehicle** (#1352). A vehicle derailed by a hit from the side or by
  a road vehicle is recorded as derailed in a collision (5), not by its flange (1) or pulled off by a coupling (4). The
  flags of the train protection and the acceleration are those of the vehicle the cab is in: with the cab away from the
  motors the flags were always 0. A vehicle which derails at once has its number and its record. Notices: readers of the
  black box. Needs: nothing.
- **The crash report names the vehicle the player took last** (#1362), not the one of the start. When the memory runs
  out, a window says so. The report of a model opened from Explorer lands in `crashdumps` of the game folder. Notices:
  whoever sends reports. Needs: nothing.
- **A scenario started from the list of the launcher has all of its vehicles** (#1416). Left out were those whose skin
  isn't in the `textures.txt` of their type (the SU46 of `calkowo_v2_osobb_jar_noc`) and those of a type with a dot in
  its name (`9-107.4`, in 25 scenarios). Couplings written below zero (`-63`) keep their meaning. Notices: players who
  start from the launcher. Needs: nothing.
- **F9 and F10 work on the list of scenarios of the launcher** (#1361), which took these keys for itself.
  [Ctrl]+[Delete], which empties a trainset, closes the window of its vehicle as well. Notices: players who start from
  the launcher. Needs: nothing.
- **The task of the driver stays with a scenario started from the list of the launcher** (#1412). The `assignment` of a
  trainset was left out there, so the F3 window didn't show it. It stays when the vehicles of the trainset are changed as
  well. Notices: players and authors of scenarios which have one; none of the current data does. Needs: nothing.
- **The launcher lists each group of scenarios once** (#1374). A group whose files have different line ends (Windows and
  Linux ones) was listed twice, with a part of its scenarios in each. Notices: players who start from the launcher.
  Needs: nothing.
- **Mistakes in the data of a scenery or an add-on which closed the game no longer do** (#1394). An attribute of a `.mat`
  file without its number stays as it was, and the log tells of it; the attributes after it may be lost as well. A
  `getvalues` event whose memory cell isn't in the scenery reads as one without data. Notices: authors of sceneries and
  textures. Needs: nothing.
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
- **`inactivepause yes` works again, and without the entry it is off** (#1460). The game pauses when the player
  goes to another program and goes on when they return; a pause the player made stays. It had not worked outside of a network
  game since September 2025. Going to another window of the game (an extra view, a screen of the cab, a panel taken out) isn't
  leaving it, and a game left while the scenery loads starts paused. A network game is paused for everyone when the host
  leaves it, as before, and not when a player who joined does. Without the entry in eu07.ini the setting was on, and is off now.
  Notices: whoever has `inactivepause yes`; hosts of a network game without the entry, whose game no longer pauses. Needs:
  `inactivepause yes` in eu07.ini for the pause; the eu07.ini of the package has `no`.
- **`eu07 -generate-vehicle-minis` draws the miniatures of the vehicles** (new, #1342). A side view from the model with a
  transparent background, a 32-bit `.bmp` 120 pixels high (`-height`) in the scale of the ones drawn by hand, saved in
  `textures/mini` (`-output`). Without options every miniature the `textures.txt` files name and which isn't there yet;
  `-force` replaces the ones there too, `-folder pkp/303e_v1` keeps to a folder, `-consist <file>` draws the vehicles of
  a consist written as in a scenery. Notices: nobody, until it's run. Needs: OpenGL 4.6, as the node bank previews do.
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
- **A link of a scenario opens a document or a web page.** (#1382) The buttons of the built-in launcher made of the lines `//$f` open
  a document from the folder of the simulator (pdf, html, txt, a picture, a text or a spreadsheet of an office), found in any
  case of its name, or an address with `http://` or `https://`. Anything else isn't opened, with a line in the log
  (`Bad link: "..."`). Notices: authors of scenarios whose link names a file of another kind. Needs: nothing.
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
- **A tap on a phone presses the buttons of the cab which lie over the image of a screen** (#1478), as a click of
  the mouse there does: the right screen of the Impuls, the screen of the 218Md. Before, only the script of the screen was told of a
  tap, and these screens did nothing. The buttons on the frame beside the image, as in the Elf, aren't on the phone. Notices:
  whoever uses the "Phone / tablet" window. Needs: nothing.
- **The two displays of the Vectron are two screens on a phone** (#1507), the diagnostic one and the ETCS one, each a choice of
  its own. They lie so close to each other on one texture that they were taken for one display. The screens of the other vehicles
  are divided as before. Notices: whoever uses the "Phone / tablet" window in the Vectron. Needs: nothing.
- **The radio of the cab on a phone** (feat/phone-radio-sound). At the display of a radiotelephone in the "Phone / tablet" view a
  button "Radio sound" moves the messages of the radio and the signal of the radio-stop to the phone; the computer doesn't play
  them as long as a phone does, and plays them again when it stops or goes away. Without a touch of the button everything
  sounds as before. See `docs/phone-timetable.md`. Notices: whoever uses the button. Needs: the new `lang/phone_pl.po` in the
  `lang` folder of the game for the Polish text of the button, English without it.
- **The window of the transcripts opens on the right side of the screen.** (#1461) Before, it opened in the same place as the scenario and
  the driving aid, over them, and the texts showed one through another. Notices: players who start with a new layout of the
  windows; the one kept in `imgui.ini` stays as it is. Needs: nothing.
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
- **A shunting driver whom the signal ahead lets go doesn't turn round for one behind them** (#1336). With a farther
  signal at stop, the AI took its way ahead for closed and turned to a signal behind it which let it go; there it found
  the same the other way, and turned there and back every 4 s for good, e.g. told to couple to vehicles past a shunting
  signal. It now goes on up to that farther signal. Where vehicles just past the signal ahead leave it no way to go, it
  turns round as before, and no longer turns back at once for the vehicles now behind it. Notices: engines shunting
  between two signals which both let them go. Needs: nothing.
- **The W4 of a stop doesn't hold an engine told to shunt there** (#1337). A driver told `Shunt` by a command while
  standing at the W4 of the next stop of their timetable was made one of a train again at once, and waited for the
  departure; so was an engine which had left its coaches elsewhere at the station and came by the W4 on its way round
  them. Now that W4 doesn't count for a driver told to shunt at it or to leave vehicles (`Shunt x 0`) until they drive a
  train again, by `Shunt -3 ...` or a main signal; at the W4 they then wait for the departure as before, and so they do at
  the W4 of the next stations, also one they come to by a shunting signal. A whole train on its way to its first station
  by shunting still becomes a train at the W4 there, and the last station of a timetable is as before. Notices: sceneries
  and scripts which give `Shunt` to a train with a timetable at its stop, without `@` there. Needs: nothing.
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
- **The AI shuts off the current before a section run without power**, not once its pantograph is on it: a track with
  `overhead 0` (between We8 and We9) or above 0 (between We2 and We3, the pantographs down). From 20 km/h up it winds the
  controller back 5 s ahead of the section and lowers the pantographs 12 s ahead, and keeps so from the head of the train on
  (Ie-1 § 17 ust. 20) until the last pantographs driven from there are past it, also with the engine at the back. Slower, it
  shuts off as before. The vehicles with induction motors take no power there either, from 20 km/h up: a Traxx ran over such a
  section on its cruise control. Notices: the sceneries with `overhead` tracks (Bałtyk, Drawinowo). `ai.powerlessahead no` in
  eu07.ini has the AI go only by the track under its pantographs (default yes).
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
- **The buses driven by the AI stop in the bays.** They turn off the lane into each bay on their way, stand there for 60 s, with the
  doors on that side open until 3 s before the end, and come back once there's a gap in the traffic. After 8 s without one the
  vehicles behind slow down to 20 km/h until they're past the bus, and after 25 s they stop ahead of the bay and let the bus in.
  They also stand while a bus let out is on its way back to the lane. The others pass a bus in the bay by without slowing down; one
  whose rear sticks out of the bay stops them. A second bus stands behind the first and has its own 60 s once it's the first; one
  there's no room for waits on the lane ahead of the bay, and the traffic behind it with it. A bus which was let out and doesn't go
  for 10 s gives the lane back to the traffic, and is let out again after 30 s, then after twice as long each time, up to 10
  minutes. A bus is a road vehicle with the new optional key `PublicTransport=Yes` in `Param.` of its `.fiz`; without the key, a
  road vehicle for 15 passengers or more; with `PublicTransport=No` it passes the bays by. The key changes nothing in how the
  vehicle drives. The paths into a bay and out of it are made by the game from the bay, they aren't saved, and they go away with the
  bay. A bay can be closed to the buses in the panel ("The buses stop here", `:nostop` at the end of the entry). There's no way into
  a bay which reaches over to the next piece of the road, lies on a piece which gains or loses lanes, is less than 2.5 m deep, has
  less than 10 m to stop or to drive in or out, or comes less than 20 m of the lane after the one before. A lane with such a bay is
  cut into several paths: only the part before the first bay keeps the name of the lane. A bus a person drives isn't led into the
  bays, and one taken over in a bay is left to them: its doors aren't touched, and the lane isn't held for it as it stands there. It
  takes its place in the bay, though: the buses there's no room for behind it wait on the lane until it goes, and the cars from a
  spawn point behind them are taken off the road after 15 s, like any which stand for no reason. On its way out of the bay it stops
  the traffic like any other bus, for as long as it's there. A vehicle nobody drives which is left in a bay takes its place the same
  way, and for good: a bus it leaves no room for waits on the lane, and the traffic behind it. Notices: nobody with a scenery without
  bays. Needs: nothing; the key can be added to the buses in the SVN at any time.
- **A bus in a bay goes on from a saved game as it would have without it** (#1640). How long it had stood, waited for a gap in the
  traffic or been let out wasn't kept, so after the load it stood its 60 s anew, and the ones waiting for it with it. Games saved
  before load as they did. Notices: whoever loads a game with buses in the bays. Needs: nothing.
- **A game saved while a road vehicle of the AI heads for a junction or a level crossing of a road loads again.** The orders the
  roads give the drivers aren't events of the scenery, and the saved game was refused over them ("the event ... isn't in the
  scenery"). They are found by their names where they stood, and a driver whose order is gone looks at the road ahead anew. Games
  saved before this keep being refused.
  Notices: whoever saves a game with road traffic. Needs: nothing.
- **The traffic at a junction of roads goes on from a saved game as it would have without it** (#1616). The junction didn't keep
  which car it had let in, how long the others waited, who made its stop at the stop sign and who the traffic lights let go on, so
  a car about to turn could be stopped at its line after the load, and the cars behind it with it. Games saved before load as they
  did. Notices: whoever loads a game with road traffic. Needs: nothing.
- **A locomotive pushing wagons it isn't coupled to takes the command of the memory cell past them** (#1375,
  eu07/maszyna#643). With the orders `Loose_shunt` and `Bank` the command was left to the wagons, which are nearer to
  the cell but have nobody to carry it out. A train ahead with a driver keeps it as before, and so does any vehicle
  ahead under the other orders. Notices: sceneries with loose shunting past a cell with a command. Needs: nothing.
- **The AI slows down for a speed limit just before the last track of a line** (#1376, eu07/maszyna#637). It could miss
  that limit when the last track had no speed of its own. Before a last track closed with the speed 0 it plans the stop
  at its beginning from afar, and a train standing at the end of a track goes on once a turntable is set to it. Notices:
  the AI at dead ends and turntables. Needs: nothing.
- **A train taken over by walking to the cab of its AI driver keeps its timetable and orders** (#1405). The driver of
  the player, who has none, took the place of the AI one, so the AI given the controls back drove on without a
  timetable. The driver of the train stays now, as after taking the controls with the key in its cab. A player already
  in charge of a train of their own keeps their own driver, as before. Notices: players who walk through a train the
  AI drives. Needs: nothing.
- **A player walking through a train the AI drives leaves it the cab it drives from** (#1411). Each vehicle the player
  came to took the train over with its own cab: with that one facing the other way the direction of the train turned
  round on the move, its power went off, and two motor cars could work against each other. A player who drives the
  train takes the cab as before. Notices: players who walk through a multiple unit driven by the AI. Needs: nothing.
- **The AI given the controls back in a standing train keeps to the speed limits** (#1413). It could set off without
  knowing its direction, take its speed for zero and keep the power on past the limits, the stops and the signals, or
  not set off at all. Notices: players who take the controls at a stand and give them back; seen in the EN57. Needs:
  nothing.
- **Taking over the cab of an AI driver on the move no longer ends the game** (#1393). The other vehicles of the train kept
  the driver deleted at the takeover, and the game closed at the next event of a track. They belong to the driver of the
  player now. Notices: players who walk to a cab the AI drives, as from the rear vehicle of an EN57. Needs: nothing.
- **The AI goes on with the genset of a dual-mode vehicle where the wire gives no voltage** (#1484), but only
  one with `GensetTakeover=Yes` (`AI:`) beside its `GensetPower`. Standing for 10 s with the pantographs up and no voltage,
  or where they have to stay down, with fuel in the genset, no fault, and no engine in multiple that needs the wire (one without a
  genset which can run, nor a high voltage line from this one), it opens the line breaker, turns the traction selector to the genset, starts it,
  lowers the pantographs and drives on with the power it gives. At a stop under a wire it raises them, and with voltage
  there goes back to the catenary and stops the genset; a wire without voltage is tried for 20 s, once at each stop. Both
  times are assumptions. It takes the genset only standing: a train losing the wire on the move coasts to a stop first. A
  genset selected by the scenery or a player stays selected, but the AI counts it as power now: it prepares and starts such
  a vehicle away from the wire, takes half of `GensetVoltage` for the least voltage in place of `MinV`, and doesn't report
  that it waits for the wire while the genset runs or starts, unless such an engine in multiple does. On a section run without power (`overhead` 0 or above) it keeps
  the power on while on the genset, which takes nothing from the wire; where they have to be down, the pantographs are. A stop there is no place to try the wire. A player who takes over
  such a train isn't told to lower the pantographs. One selected but not started it starts after the same 10 s, and
  from one which can't run it goes back to a wire with voltage. With `GensetHeating=Yes`, where the heating takes more than half of the power of the genset
  (six coaches of 40 kW on one of 370 kW, the last one not counted), what is left hardly moves the train, so the AI switches
  the heating off, the coaches' too, says so in the log, and switches it on again back on the catenary, also
  where a player goes back there. The traction of another motor car on the line isn't counted as heating. The half is an
  assumption too. The AI doesn't lower its speed to `GensetVmax`, the train just gets no traction over it. The log says of
  each change. Notices: trains of vehicles with the key, none in the game yet. All the others, those with `GensetPower` alone
  too, are driven as before. Needs: the key.
- **The AI switches the shunting mode of an induction motor drive off** (#1484), on every engine in multiple. Left on by a player
  (`ShuntVmax`, the switch `maxcurrent_sw:`), it would hold a train of the AI at the speed of shunting. Notices: vehicles
  with `ShuntVmax`, none in the game yet. Needs: nothing.
- **The AI takes the controller to zero for the traction to come back** (#1484), once a vehicle with
  `TractionCutZero=Yes`, any of those in multiple, has slowed down to `TractionCutReset`; kept on power, it would run without traction for good. It
  doesn't keep its speed under `TractionCutSpeed`. Notices: vehicles with the key, none in the game yet. Needs: nothing.

## Cab controls

- **The driving aid no longer shows or asks for an independent brake the Elf doesn't have** (eu07/maszyna#555). An Elf placed
  standing with a driver has that brake applied in the physics, where it does nothing, so the driving aid (F1) went on
  showing `+10` beside the train brake. The hints to apply and to release it are left out too. The same goes for any
  vehicle with induction motors and `EIMCtrlType` 1 or 2, without `LocalBrakeTraxx`, `SplitEDPneumaticBrake` or
  `EIMCtrlEmergency`, whose cab has no lever of it. How the vehicles brake stays. Notices: players in the Elf. Needs: nothing.
- **The lights `i-instrumentlight_a:` are lit only in the cab the train is driven from** (#1368, eu07/maszyna#583). They
  were lit wherever there was low voltage, in the other cab and in the other units too. Notices: players in the
  EN57AL and the Impuls family, by dark instruments before the cab is activated. Needs: nothing.
- **Fixed: switches of the cab which did nothing or showed another state** (#1343). The switch of the rear coupler
  (`couplingdisconnectback_sw:`, the el16_v2) uncouples. The switch of the selected pantographs no longer lowers both of
  them in a cab without a selector (e186_v2, 102e of ep08_v1, et41_v2). The heating switch shows how it was switched,
  also with no voltage in the line, after a change of cabs. At the last place of a selector that switch no longer moves
  the selector one step back. The off button of the compartment lights works after the AI has driven: the lights went
  out only while it was held (EN57, EN57AKL, EN57AL, EN57KM, EN71AKS, ED72, the 21xm family, SA134). The
  switches of the brake operation mode and of the door control mode have their tooltips. Notices: players in these
  vehicles. Needs: nothing.
- **A diesel engine stopped while it is being started stays stopped** (#1343), and the stop button turns the ignition
  key back. The engine started all the same, that of the SN61 again a moment after it was stopped. An engine which stops
  in a multiple unit also cancels the start of the coupled ones. Notices: players in diesel vehicles, who start such an
  engine anew. Needs: nothing.
- **A movement key bound with Shift or Ctrl moves the camera** (#1357), and the other commands of that key keep working;
  such a binding did nothing. A movement bound without them works with Shift and Ctrl held, as before. Notices: players
  with a keyboard file of their own. Needs: nothing.
- **The joystick of `headtrack` is found whatever the case of its name** (#1357). When it isn't there, the log lists the
  ones plugged in. Notices: players with head tracking. Needs: nothing.
- **Apply in the window of the time and the weather leaves the clock alone** (#1367) unless the hour or the date was
  changed there. It put the clock back to the moment the window was opened. Notices: players who change the weather
  while they drive. Needs: nothing.
- **The windows of the cab screens opened from the vehicle window show their image** (#1358), and its arrow between the
  powers goes the way the vehicle is turned. Notices: players with the vehicle window open. Needs: nothing.
- **The hints tell the driver to hold the force of the EP brake** (#1398, eu07/maszyna#629). Once the force is right, "Lap
  train brake" is shown until the handle is in the position which holds it. Only with the FVel6 handle, the one of most
  EN57 and of the ED72. Notices: players of these units with the hints on. Needs: nothing.
- **A click on any part of a control of the cab works it** (#1457), and hovering over it shows the tooltip. Before,
  only the submodel named in the `.mmd` took it, not the ones under that one: the handle of the brake valve and the
  grip of the reverser in the EP07, or the lit cap of a push button. A right click there gives the command of the
  right button where the control has one, in place of looking around. A part which is a control of its own stays that
  control, a screen is clicked for itself, and what stands on a desk named for a control the vehicle doesn't have
  isn't a part of it. Notices: drivers using the mouse. Needs: nothing.
- **A mission can teach driving in the cab, one command at a time** (#1456). With a file `<name>.lesson.json` beside
  `<name>.scn` a bar at the top of the window shows the number of the step, a command and the key the player has for
  it. A yellow glow follows the shape of the control or the gauge meant, outside of it, and when that is out of view
  an arrow at the edge of the window points to it. The game sees by itself that a step is done, passes over the ones
  done already and goes back to one undone since, unless the file has it done once for all. At the end "Lesson
  completed" shows for 6 seconds, or for 20 with the closing text of the file; "Stop the lesson" ends it at any time.
  A mistake in the file goes to `errors.txt`, and the mission starts without the lesson. Notices: players of missions
  with such a file; without it nothing changes. Needs: the file, see the data keys.
- **Both cabs of a unit nothing is known about show the same distance run.** The state of the odometer made up for such a
  vehicle came from its whole name, the letter of the car included, so the two cabs of a unit (EN76-022a and EN76-022d,
  EN57-001ra and EN57-001rb) started from different ones. It comes from the name of the unit now. The states saved in
  `eu07_odometers.txt` stay as they are. Notices: players of the electric units on their first run. Needs: nothing.
- **A lone two-state `main_sw` with a latch needs two presses to switch on after a trip** (#277). The single toggle
  lever of the line breaker (no `main_on_bt`/`main_off_bt` in the cab) stays where it was put; after the breaker was
  knocked out (the converter overload relay of the EP05) the first press puts the lever off, the second closes the
  breaker. Applies to every cab with a lone two-state `main_sw`: e6act, ep03, ep05, et21, et22-2000, eu05, wmb10 (list
  from the review; the cab files are in the SVN and were not checked here). Notices: whoever expects one press.
- **`driverNangle:`, `driverNpos:` and `driverNsitpos:` of a `.mmd` go in any order** (#1363, eu07/maszyna#646), still
  right behind the dimensions of the cab. Out of the order angle, position, sitting position the later ones were left out
  without a word. Notices: vehicle authors, and players in the corridor of a 27WE-a whose older `.mmd` has the place before
  the angle: the view there turns by 180 degrees, as the file asks. The present files of the vehicles keep the order.
  Needs: nothing.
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
- **A train no longer pulls on by itself after a control desk is gone** (fix/desk-power-left-behind). A desk which sets
  the master controller in per cent (`uart` with `mainpercentage`, or `mastercontrollersetpercent` of the protocol v2)
  left its last value behind when it was unplugged or fell silent. In the vehicles which drive by the share of the
  controller (`EIMCtrlType` 0) it went over the position of the controller, so the power stayed on with the controller
  at 0. It goes with the desk now, so the power is that of the position the controller was left at. It goes as well when
  the player leaves the cab and when the AI takes the controls over, which couldn't take the power off either. Notices:
  players with such a desk. Needs: nothing.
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
- **The commands of a network session keep to their ranges.** (#1383) An obstacle is deleted from the map only if it was put in from the
  map, the weather, the clock and the moves of a consist take the values the windows of the game offer, or a little beyond them,
  and frames sent faster than the connection takes them come whole and in their order. Commands of the clients above what one
  frame can take wait for the next frames. An address of `network.server` or
  `network.client` which isn't a number of an address and a port stops the start with a text which says so. Notices: players of
  networked sessions, and authors of programs which connect to `network.server`. Needs: nothing.
- **In a network game the players who join drive, and the host looks after the game.** (#1455) A player who joined gets into the vehicles,
  drives them and works on the train as before, and may pause. The weather, the date and time, the events of the scenery (also
  by the keys of the scenery and from the map: signals, switches, obstacles, orders to the drivers of the AI), the debug mode and
  saving the state of the simulation are the host's: the server passes such commands of the others over and names each of them
  once in its log. In the windows of a player who joined they are greyed out, with the reason. Quitting ends only the game of the
  player who quits; the host quitting ends it for everyone, as before. Programs which send commands to a game which joined
  (messages of Windows, `zmq.address`) have the rights of its player, so one which sets signals belongs on the host's machine.
  `input/commandrights.h` lists who may give each command. The version of the protocol stays. Notices: players of networked
  sessions. Needs: nothing.
- **A WebAssembly screen has the limits of a Lua one.** (#1383) Its memory goes up to 128 MB, and the image functions and the files read in
  one call have a limit as well (docs/script_screens_doc.md). A module over them is switched off, with the reason in the log.
  Notices: authors of WebAssembly screens. Needs: nothing.
- **The version of the network protocol is 4.** The numbers of the commands have changed since version 2, and version 4 adds the
  commands of the blinds of the cab (`blindset`, `blindroll`), so a build with version 2 (`master`) or 3 (those of `staging`
  until now) and one with version 4 don't join each other: the server disconnects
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
- **The mode buttons of a gamepad choose the mode of their number.** (#1357) `button4 mode 1` in `eu07_input-gamepad.ini` chose
  mode 4, the number of the button, so a mode could only sit on the button of its own number. Notices: a file written around
  it, with the axes given the number of the button. A mode button let go before the stick also lets go of the horn or of the
  brake the stick held, which went on.

## Physics and scenery

- **With `physics.snow` the snow on the track holds a train back all the way through it** (#1553), and with
  `physics.weather.adhesion` takes the grip of its leading vehicle all the way too. The axles looked for the snow at the
  very place they had just cleared, so they met it only in the first frame on a track and now and then. Up to the heads of
  the rails the snow holds back little; 20 cm over them, at 72 km/h, some 40 kN when it is new (150 kg/m3) and 70 kN when it has
  settled (280 kg/m3). With `physics.weather.brakes` the snow the leading vehicle throws up ices its brakes all the way as
  well, so they grip less. None lies in a tunnel. A train which stood for over 30 s and goes back over a track it hadn't
  left meets the snow there again. Notices: players with `physics.snow yes`, by heavier trains, longer starts and wheelslip
  in deep snow, and longer braking. Needs: `physics.snow yes` (off by default), for the grip and the brakes
  `physics.weather yes` too.
- **The full braking position of the Elf asks for all of the ED and EP braking at once** (#1540, eu07/maszyna#738), with
  the brake pipe left charged. The brakes worked so already, but the demand behind them went up with time as in the
  ordinary braking position: the driver's aid showed it, and back in the holding position the braking fell to what the
  demand had reached. Now 100% stays there until the releasing position lets it go. The ordinary braking still goes up
  with time. Notices: players in the Elfs, who get the full braking until they release it even after a short touch of that
  position. The AI doesn't use it. Needs: nothing.
- **The switch of the current of the automatic start works again in a coupled locomotive or EN57 unit** (#1347) which
  got that command from the other one with the same setting on: it was set back at once. Notices: players in coupled
  vehicles after a change of cabs. Needs: nothing.
- **A vehicle put back on the rails no longer brakes through the hoses torn as it derailed** (#1347), unless its coupler
  is broken as well: that one waits for its own repair. Its train couldn't release the brakes. Notices: players with
  derailments on. Needs: nothing.
- **Motor blowers switched by hand run in the whole multiple unit** (#1371). With `MotorBlowersStart=Manual` those of
  the second locomotive stood still. Notices: players in two coupled SP45, SU45 or SU46, by the sound of the second one.
  Needs: nothing.
- **A compressor fault holds with `MinCP_B` and `MaxCP_B` given** (#1347) in the `.fiz`: the compressor went on working.
  **The repair of a vehicle mends its torn couplers and takes the equipment faults off whole**; a vehicle repaired after
  a collision couldn't be coupled. Notices: players with faults or collisions on. Needs: nothing.
- **The dimmer switched off leaves the red markers of the other end lit** (#1347) after a change of cabs. Notices:
  players who change cabs of a Vectron. Needs: nothing.
- **The power of a vehicle with induction motors counts only the inverters which work** (#1347), as its force did.
  Notices: players of units with an inverter off, by the sound of the motors; whoever reads the power in the debug
  window or the black box. Needs: nothing.
- **A `.fiz` with a `Trans` without both numbers of teeth gives a transmission of 1:1** (#1347), and the log tells of
  numbers out of range. Notices: vehicle authors. Needs: nothing.
- **A load given by the scenery has its own sound and is seen as it grows** (#1345). With the commands `Load` and
  `UnLoad` the sounds of the loading and the unloading were swapped, and the pieces of the load, as the passengers seen in
  the compartments, didn't follow the amount until the next exchange at a station. The pieces of a load of another kind
  show at once. A vehicle which leaves before the end, or gets another command, is no longer loading (#1346): the sound
  stops, and doors with a time to close (`DoorStayOpen`) close after it again. Notices: players at loading places, and on
  sceneries with these commands. Needs: nothing.
- **A road vehicle which goes back in the middle of a junction returns to the road it came by** (#1364). It was put on
  the road at the other end of its way. With `world.planet yes` the ways through the junctions stay in their place
  (#1349). Notices: players on sceneries with road traffic. Needs: nothing.
- **A road vehicle which starts on crossroads no longer ends the game** (#1392). The game closed when the AI driver looked
  at the road ahead from there: at the start of a scenario with the vehicle placed on crossroads, or after a change of its
  direction. The look goes by the way the vehicle is on. Notices: sceneries with road traffic. Needs: nothing.
- **A radio call whose launcher names an event which doesn't exist no longer ends the game** (#1350). Notices: scenery
  authors, by the line in the log at the load as before. Needs: nothing.
- **A scenario starts at the minute asked for** (#1350), not one before it, and its timetables and launchers go by the
  same clock. **The date goes on past midnight**, for the sky, the black box and the screens of the cab. Notices:
  players who shift the hours of a scenario or drive through midnight. Needs: nothing.
- **Hail in a METAR report doesn't turn a storm into a snowfall** (#1367). `GR`, `GS` and `PL` go with the rain or the
  snow of the report, and alone with the temperature. Notices: players with the live weather in summer. Needs: nothing.
- **Models which a scenery edited since its last compile refers to are made at the start** (#1468). In a scenario
  loaded from its packages, with the surroundings streamed around the camera, an event, a signal, a support of the
  catenary, a turntable or a Lua script (`model_settexture_n`) added later could name a model which wasn't made yet:
  the event did nothing, or the log said `can't find model instance`. For a name it doesn't have, the load reads
  through the tiles of the surroundings, 0.4 to 1.1 s on the largest sceneries at hand, and at each load as long as
  the name is nowhere. A new event made in `eu07-package` goes into the logic, not into a tile read only near the
  camera. Notices: scenery authors. Needs: nothing.
- **Past a section insulator without a power source the wires take the source of the chain** (#1365), as the editor
  showed it, not that of an insulator before it, and of several insulators the nearest one counts, whatever their order
  in the file. Notices: authors of the new catenary, and players by the voltage past such an insulator, where one before
  it names another source. Needs: nothing.
- **With `world.regions yes` and `physics.trackbuckling auto` the heat buckles the tracks of the regions loaded later
  too** (#1351), and a released region no longer can end the game there. Notices: players with both on in hot weather.
  Needs: nothing.
- **The motion telemetry tells the acceleration and the turning over the time between its samples** (#1352), not over
  one frame. From the rear cab the heading is that of the cab, half a turn from the one of the front, instead of that
  with its sign changed, and a turn to one side has the same sign from either cab. Notices: owners of motion platforms,
  by other, steadier values. Needs: nothing.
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
- **A game saved without a vehicle of the player goes on where the free camera was.** Its place and direction are kept, and what is around
  it is loaded before the first image. Before, the camera was at the first camera of the scenery, or at the point 0, 0, 0 of one
  without cameras. With the player in a vehicle, seen from outside too, the game goes on in the cab as ever. Older saved games load as
  before, and older versions of the game load the new ones without the camera. Notices: players who save while watching the scenery, or
  after their vehicle was removed. Needs: nothing.
- **A level crossing of a road closed when the game is saved is closed when it loads** (#1626). It didn't keep that: it opened for
  the moment it took to see the train again, so the cars standing at it could move up a little, and one closed for the last seconds
  after a train opened at once, while its memory cell went on telling the scenery it was closed, until the next train. Games saved
  before load as they did. Notices: whoever loads a game at such a crossing. Needs: nothing.
- **A saved game keeps the disconnectors of the catenary and the tracks buckled during the game.** A disconnector switched by an event
  or a click comes back in the state it had, and so does a track an event (`trackbuckle`) or the heat buckled, or straightened. Before,
  both were as at the start of the scenery: a section of the wire was live or dead against the saved game, and a buckled track straight.
  With `world.regions yes` a region with such a track also stays loaded, as the track came back straight with it. Saved games made before
  load as they did. Notices: whoever saves a game on a scenery with either. Needs: nothing.
- **A saved game keeps the turntables and the traversers.** Where the bridge stands or how it moves, whether it's locked, and the
  tracks it joins come back. Before, it stood as at the start of the scenery: a vehicle on it was put back where the scenery had it at
  the start, without its state, or was left on the bridge turned the wrong way, and the controls of the turntable took it for standing at
  the track chosen last. Saved games made before load as they did. Notices: whoever saves a game at a turntable (`linia61`, sceneries with
  one placed in the editor). Needs: nothing.
- **A car a spawn point sends again no longer collides with one far ahead.** A car taken off the road waits for its next turn. As it
  was put back at the point, the distance to the car ahead was measured once from where it had been taken off. With another car
  there by then the two collided, tens of metres apart, and both were wrecks. Notices: scenery authors and players with road
  traffic of spawn points (`zmigrodtd`). Needs: nothing.
- **A game saved with cars of a spawn point on the road loads every time** (#1638). A point with vehicles of several types draws
  anew, as the scenery loads, which of its cars is of which type, and the saved game was refused when a car on the road was of
  another type than its name has now ("the vehicle ... was a ..., it's a ... now"). A scenery with a few such points hardly ever
  loaded. The cars aren't put back, as before: the points send new ones, so their types don't matter any more, nor does a car the
  scenery hasn't now, as the point got fewer of them or the files of a vehicle are missing. The game loads for a player who sat in
  such a car too, but the player starts outside, with the free camera. Saved games made before load as well. Refused
  still, with a car missing altogether: a game saved before this if the point has another name now or none, and any in a scenery
  which has rail vehicles without names.
  Notices: whoever loads a game saved in a scenery with road traffic. Needs: nothing.
- **A saved game goes on with the AI driving the player's train when the AI drove it** (#1404; [Shift]+[Q]). Before, the player always
  took the train over on loading, and it ran on with nobody at the controls; [Q] takes it over as ever. A game saved with the player
  driving loads with the player driving, and with the player in another cab of the train the AI drives, the AI keeps the train and
  its timetable. Older saved games tell who drove too, and load the same way. Notices: players who load saved games. Needs: nothing.
- **A snapshot of the simulation keeps the setting of the motor overload relay**: the switch of the high or the low threshold,
  the threshold in force and the current of the automatic start. Before, a locomotive loaded from a snapshot always had the
  low one, so it could trip in the heavy start it had been saved in, and an AI driver went on by other notches. Snapshots
  taken before load as they did. Notices: players who load snapshots. Needs: nothing.
- **A saved game keeps the energy meter of a vehicle and the lock of its automatic couplers.** The energy drawn and returned started
  from zero after loading. Two vehicles which had hit each other too fast to couple, or had just been uncoupled, stay locked until they
  part, as without the saved game; before, they coupled as soon as it loaded if they still touched. Games saved before load as they did.
  Notices: players who load saved games. Needs: nothing.
- **A saved game keeps the selector of the pantographs and three switches of the cab**: the fans of the resistors forced on, the
  mirrors kept folded, the water circuits of a diesel joined. Before, they stood after loading as the scenery starts with
  them. Games saved before load as they did. Notices: players who load saved games. Needs: nothing.
- **A saved game keeps the timetable an event gave, the date and the grip of the rails.** (#1380) A train given a timetable of a folder
  (`Timetable:folder/name`) while the scenery ran had none after loading, and now has it with the shift of its hours. The sun and
  the trees are those of the day of the save, also with the clocks changed since, the grip set by an event of the kind `friction`
  comes back, and an AI driver charging the brakes before it starts goes on with that. The grip is the one of the save also when
  no event set it: another `friction` in eu07.ini works on the games started anew, not on those saved before the change. A car
  near a level crossing notices the train at the moment it would have without the loading, not up to a second off it. Games
  saved before have the sun and the trees of their day too, and otherwise load as they did.
  Notices: players who load saved games. Needs: nothing.
- **A snapshot of the simulation keeps which couplers broke.** Before, a vehicle loaded had the damage and yet the driving aid
  (F1) didn't offer the repair which takes it off, and an automatic coupler torn off caught again. Snapshots taken before load
  as they did. Notices: players who load snapshots. Needs: nothing.
- **A saved game keeps the adapters of the couplers.** An adapter the player put on to couple a locomotive to a unit with
  automatic couplers was gone after loading: the pair stood its length further apart than its coupler allows, and jerked. One
  the scenery put on and the player took off came back. Games saved before load as they did.
  Notices: players who load saved games. Needs: nothing.
- **A saved game keeps an AI driver who isn't where the scenery puts one.** A driver who went over to the other locomotive or unit of the
  train before the two were uncoupled, or whom a crew event (`Crew:`) put in a vehicle, was gone after loading: the vehicle braked to a
  stop with nobody in it. Now the driver goes on with the orders and the timetable of the save, also from games saved before. An entry
  of such a driver which is damaged is left out, with a line in the log, and the rest loads.
  Notices: players who load saved games. Needs: nothing.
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
- **Cars of the AI see the road they turn into at a crossroads** (#1458). They looked for the
  vehicles ahead and for a closed level crossing along the first path of the crossroads, whichever way they went: a car
  which turned off drove into the side of a train at a level crossing just behind the turn, or into the vehicles standing
  there, and one which went straight on slowed down for those it was never to meet. On the crossroads itself a vehicle on
  another way counts by the end the two ways have in common. Notices: cars queue behind a turn, and no longer slow down for
  the road they pass by; the traffic of a scenery with crossroads (`track cross`) runs otherwise than before. Trains: no
  change. Needs: nothing.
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
- **The cheaper physics is on by default.** `physics.sleepheld`, `physics.roadlod`, `physics.roadsimple`,
  `physics.parallelupdate` and `physics.parallelchecks` are `yes` and `physics.lod` is `5000` where `eu07.ini` doesn't say
  otherwise; they were `no` and `0`. Wagons standing on their brakes aren't worked out, AI trains over 5 km away go
  without the forces of each vehicle, the cars of the AI go by a light model, and the vehicles are updated by several
  threads (also while a train goes without its forces). Each key turns its part off again (`no`, `physics.lod 0`). Notices: players on sceneries with many vehicles,
  by the frame rate. Needs: nothing.
- **`physics.lod`** (#657, new, `physics.lod 5000` by default since the entry above, `physics.lod 0` turns it off): AI consists on a train run or shunting
  farther than this many metres from the player's train and from the camera, and from other vehicles, go kinematically:
  their driver decides as before, but the consist moves at one speed from the sum of its forces in ticks of 0.2 s, without
  the forces of each vehicle, the couplers and the brakes. Their axles still pass every track, so track events and isolated
  sections see them as before; in the fidelity checks the trains reach their stations within seconds of the full physics.
  A running consist without power goes by its forces: one whose driver has the engine off (the line breaker open),
  and one whose raised pantographs have had no voltage for 10 s. Its brakes then use up the air its compressor doesn't give
  back, so its driver stops it on the way as with `physics.lod 0`; it used to run on to the next signal at stop.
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
  event in the queue, an outside event, launcher, track or wire referring to it, an outside model whose movement ends
  with its event, a moving track, a lane of a road, an isolated section shared with outside tracks. Nothing
  is let go of while a Lua script of the scenery runs. The log gets the lines
  `Logic regions: N let go of (world.regions), ...` and `Logic regions: N kept (world.regions), as ...`. On the
  synthetic Poland the physicslog stays the same bit for bit, and memory stays bounded however far the train goes.
- **`world.regions yes`: the regions around the camera load too** (off by default). Before, only those around the vehicles did, so
  a free camera flown some 8 km away from the train came to ground with no tracks, wires, signals or models on it, from the second
  load of a scenery on. The regions within one of the camera's now load as well, also while the game is paused, and stay as long as
  the camera is there (`world.regions.release`). Not in a network session nor in the test mode. Notices: whoever flies the camera
  around large sceneries. Needs: nothing.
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
  all of these were as at the start of the scenery. The animation clips of models still aren't kept.
  The format of the snapshots is of version 6. Older ones load as before, with a line in the log, and one of a newer version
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
- **A saved game keeps the dimmer of the headlights** of a vehicle with a switch of its own for it (`moderndimmer_sw:`, the
  Vectron). Before, it went back to its default position as the cab was made after loading. The games saved before hold the
  position too, and get it back as well. Notices: players who load saved games. Needs: nothing.
- **A saved game keeps the measurement of the length of the train** started with the button in the cab (`distancecounter_sw:`):
  the distance gone so far, and the first press where two are needed. Before, it was off after loading, and the signal that
  the whole train has passed never came. Older saves load as before. Notices: players who load saved games. Needs: nothing.
- **A saved game keeps how the cars of the AI drive** (#1600; `physics.roadsimple`, on by default). Which cars go by the light model,
  what their drivers asked for last and the acceleration weren't kept, so after a load the cars went by the forces of the
  train model until their drivers decided again, and drove otherwise than in the game which was saved. Trains weren't
  touched by it. Older saves load as before. Notices: players who load saved games. Needs: nothing.
- **A saved game keeps the weather around the vehicles, and the water and the ice on their brakes** (#1608; with
  `physics.weather` or `physics.snow`, both off by default). After a load the brakes were dry, so wet or iced ones braked better than in the game
  which was saved, and the first frame went without the wind and the snow. The cars of the AI which go by the forces also
  went that frame with all the force of their engine, instead of that of a driver in traffic. Older saves load as before.
  Notices: players who load saved games. Needs: nothing.
- **The launcher of the game has a list of the saved games** ("Saved games", beside the list of the scenarios): the
  snapshots written with [Ctrl]+[Shift]+[F9], the newest first, with the vehicle, the time in the game and the date. One is
  loaded with its scenario, trainsets and seed, or deleted, after a question, its own file only. The list tells of a
  scenery whose files changed since, or are gone. When a game loaded from the list doesn't fit its scenery, a window says
  so and asks whether to start the scenario from the beginning or go back to the list, which starts the game again with
  `--saved-games`; `--load-snapshot` still tells it in the log only. Notices: players. Needs: nothing.
- **The game saves itself every five minutes of play** (#1381), and when it's left, to `autosave_1.snapshot`, `autosave_2.snapshot` and
  `autosave_3.snapshot` in the folder of the saved games: the oldest of the three is written over, whatever scenery it's from. The
  games the player saves are never touched. It doesn't when the player has no vehicle or its train is off the rails, in the editor, with
  `--test` or `--snapshot-at`, on a computer joined to a network game, and on the way out of a game played for less than a minute. Notices: players;
  the list of the saved games. Needs: nothing; `autosave <minutes>` in eu07.ini sets another time, `autosave 0` turns it off.
- **The window of the pause saves the game and opens the list of the saved games** ("Save the game", "Load a game"). A scenery loads
  once in a run, so for another game the simulator closes and starts again with the list, after a question which can save the game
  first. A game which couldn't be saved then isn't left. On a computer joined to a network game both are off, and
  [Ctrl]+[Shift]+[F9] saves on the server only; before, each of the computers wrote a file. Notices: players. Needs: nothing.
- **Saving a game no longer holds the picture until the file is written.** (#1386) The state is taken between two frames, and the file is
  put together and written in the background; the line on the screen comes once it's there. Leaving the game waits for it. The time
  the taking of the state holds the game for isn't made up for: the train goes on from where it was. The log says how long both
  took. What a game cut off in the middle of a save left behind (`.snapshot.tmp`) is deleted at the next save.
  `--snapshot-at` waits for the file as before. Notices: players who save on large sceneries. Needs: nothing.
- **A saved game loads after small changes of the scenery.** Until now a track, an event, a memory cell or a vehicle more or
  less refused it. A snapshot now also keeps where each track it names stands and which events it names, and what it needs is
  looked for in the scenery: a track where it stood (within 1 cm, of the same kind and length, a switch with both its ways),
  the vehicles and the events by their names. When all of it is there, the game goes on, and what is new in the scenery is as
  at its start, but new events which run by themselves at the start (`onstart`, a negative delay) don't run; a window tells the player who loaded it from the list. When a track isn't there or two stand in its place, a
  vehicle or an event is gone, a vehicle is of another type now, or a new vehicle stands where a train of the saved game does, it is refused as before and the
  log says why. **A track moved under a train now refuses the snapshot** also when nothing else has changed; before, the train
  was put on the moved track. Snapshots taken before, and those taken with `world.regions yes`, are still refused after any
  such change. Notices: players who load saved games, authors of sceneries. Needs: nothing.
- **A damaged saved game is read more carefully.** A number of a snapshot which isn't finite isn't taken, nor is a list with one in
  it: what it stands for stays as the scenery has it, and the log names the value. A vehicle whose saved place isn't made of
  numbers stays where the scenery put it, the state of a driver and what a vehicle does (its speed, its forces, the position of
  the driver's brake valve) are taken within the ranges the game reaches, a driver said to couple with no vehicle given looks for it again, a region of the logic with numbers its things can't have is left out, a timetable is
  looked for in the folder of the game only, for the sceneries too, and a file above 128 MB isn't read. Files the game wrote
  load as before. Notices: players who load saved games. Needs: nothing.
- **A snapshot of the simulation keeps where the things without a name stand** which it names by their places in the
  scenery ("#12"): tracks, models, wires, power sources and launchers. A model added to a scenery or taken out of it
  doesn't refuse a snapshot, but moved those places, and the lights, the moved parts or the hiding of one model could go
  to another. Such a model is now found where it stood; if none or more than one is there, its entry is left out and the
  log tells so. Snapshots taken before load as they did. Notices: players who load snapshots. Needs: nothing.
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
- **A part of the new catenary cut off from its substation has no voltage** (#1463). Behind an open
  disconnector, or with the substation named in its chains and no feeder going into it, the vehicles got the nominal voltage of
  the chain; the editor showed it grey, with no supply, all along. Now they get 0 V. A substation with a capital letter in its name
  is found under the name the spans have (they are read in lower case); its chains counted as ones with no substation before. A net with no substation, section cabin or
  power source at all, nor a connection to one, keeps the nominal voltage as before. A power source of the scenery
  (`tractionpowersource`) with no disconnector of its own feeds each separate part of the net which names it, such as the two tracks
  of a line; only one of them was in the circuit before, the others took the voltage straight from the source. The log counts the spans cut off. Notices: drivers and the AI
  under such a part; scenery authors with the supply of the new catenary half done: a chain takes its current through a
  disconnector of a feeder, a connection or a tension overlap that isn't insulated. Needs: nothing.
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
- **A cable between two disconnectors of the catenary** (#1464). The cable of a disconnector can go to
  another one instead of a feeder of a substation: `to cable <disconnector>` in the entry of either of the two, "Cable to" in the
  editor. The catenary at one of them then feeds that at the other while both are closed, through the resistance of the cable (its length in the plan, two aluminium
  cables of 500 mm²) and with no breaker of its own, as with a bypass cable to a side line that has no feeder; one earthed is a break and shorts its
  own side. The two can be in different files of the catenary. An entry with a name of no such disconnector is logged and gives no current;
  `to cable -` is the cable of a feeder as before. Notices: scenery authors of the new catenary. Older builds take the cable for that of the power source of
  the chain. Needs: nothing.
- **The wires of the catenary each on its own way** (this branch, `drut-jako-drut`). A suspension can let go of the messenger wire or of
  the contact wires (`free <suspension> messenger|contact` in a chain, "Holds the messenger wire" / "Holds the contact wires" in the
  editor): they go past it to the next one, the droppers counted over the whole length. A `suspension` with `clamp_only` holds the wires at
  its points with no pole and no cantilever, under a bridge or in a tunnel ("Clamp the contact wires here" at a selected span). A catenary with two
  messenger and two contact wires can be anchored in pairs (`pair <1|2> start|end <suspension>`): from there on the chain has one
  messenger and one contact wire, the other two are a chain of their own. A card of a tension overlap says it with `pair_anchor`. An anchor with
  pulleys in series can have the safety device 4600 of two arms (`limiter messenger|contact|both`). A cantilever with
  `messenger_clamp_low` (120x of the CMK line) holds the lower messenger wire on a clamp of its own, with no Y there. Notices: scenery authors
  of the new catenary; what is there already stays as it was. Older builds report the new entries as unexpected tokens. Needs, for the
  parts of it which are data: `traction_overlaps.txt`, `traction_tensioners.txt`, `traction_cantilevers.txt`, `traction_catalog.txt`.
- **Old gantries and disconnectors of the catenary put together from parts** (this branch, `siec-stare-bramki-i-odlaczniki`). The gantries
  from before 1968 (ESN-834 to ESN-842) get a beam of repeated bays for each span from a few models, and keep to the textures of their own.
  A disconnector on a mast which has the supports for it in the data stands on the bracket 4750, with its rod, its box and a lever which
  goes with the state; `drive <box>` in its entry picks the box. There it stands as on the cards 23-0541/0542, across the track on a side of the mast
  and along the track behind it, so one in an existing scenery moves once the data has the supports. Cantilevers spread on the bracket 4890 take
  the mountings -16 where the data has them. In the editor every list of the catenary opens at the item chosen, and only the textures which fit the
  model are offered. Notices: everyone, in sceneries with disconnectors of the new catenary, once the data is there; scenery authors. Without
  the data nothing changes. Older builds don't read `drive`. Needs: the entries `girder`, `socket`, `skins`, `named`, `gap`,
  `disconnector_mounting`, `disconnector_drive` and `disconnector` in `traction_supports.txt`, `traction_catalog.txt`, and their models and
  textures; they go in after this build, as an older one refuses a pole with an unknown word.
- **Section breaks of the catenary, and the older tension overlaps of Kolprojekt** (this branch, `siec-przerwy-sekcyjne`). The section breaks
  of the cards 0071, 0073 and 0075 are placed with one click, like the tension overlaps: two poles, one messenger wire with an insulator past the
  first of them, the contact wires of the two sections side by side between them. Each is lifted at one of the poles, has an insulator there and goes
  on as a single wire to a clamp on the wires of the other section; there are no anchorings. The two chains name each other
  (`section_break start|end <pole> <chain>`), the droppers, the insulators in them and the jumpers come from the cards of the fittings (0431-0433,
  0435), and the clamped ends follow the wires they are clamped to. A card in `traction_overlaps.txt` is a section break when it has `break <m>`, how
  far past the poles the clamps are. New cards there: 0061, 0065, 0066, 0068 with SKB70-C, 0077, 0079 and the breaks. The second network of the
  crossing cantilevers 0181, 0182, 0184 and 0192-0194 goes into their second clamps, not beside them; a scenery which has one gets its wires there.
  The editor puts the messenger wire of the cantilevers 011x, 013x and 015x over the axis of the track, with the two contact wires on the two sides of
  it. Notices: scenery authors of the new catenary. Older builds report `section_break` and a card with `break` in the log, and draw the chain without
  its droppers and insulators there. The editor puts no pole and no clamp among the points of a section break, as the break would be gone.
  Needs, for the parts of it which are data: `traction_overlaps.txt`, and `traction_catalog.txt` for the right names
  of 0181-0184 and 0192-0194.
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
- **Tension overlaps from a template as on the cards** (this branch, `siec-przesla-naprezenia`). The template of the Wires page of the
  catenary tool put the wrong network on the cantilevers of the crossing poles of the four-pole cards, none on the anchor poles, and a
  single anchor where the card has a split one (0482); on tracks laid the other way round the poles went over to the other side of
  the line. Now each pole has what its card draws for each network: the family of the cantilever, the system height, the stagger and
  its side, on a bend from the tables 0027, the messenger anchored a pole before the wires (0060-20, 0062-35). A button takes the
  overlap just placed to the other side of the track. Another one, by a selected
  pole, does the same with the pole and all that is on it, the wires staying where they are. Going on with a chain keeps the Wires page open. Notices: scenery authors using the templates; overlaps already in a scenery stay as they are. Needs:
  `data/traction_overlaps.txt` of this repository, which goes with the build, with the settings of the networks behind the poles (older
  versions of the game don't read them); with the old file the poles stay as it has them.
- **The clamps of the catenaries with two messenger wires** (this branch). The clamp 5430 by the hangers stood turned by 90 degrees and inside
  the clip of the hanger; it now holds both wires, 4 cm beside the clip. Where the lower wire leaves the upper one and goes on as the Y
  there is the parallel clamp 5500 instead of a box. The mount of the horizontal tube of the cards 100x and 101x follows the height of the
  messenger wire. Notices: everyone, by the catenaries `2C120-2C` and `2C95-2C`. Needs: `catenary_stack: 0.05` and `y_junction_drop: 0.03`
  in the six `data/traction_2C*.txt` of the SVN, for the wires to lie in the seats; any version of the game reads them.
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
- **The heating loads the genset of a dual-mode vehicle with `GensetHeating=Yes`** (`Power:`, #1484). With the
  traction selector on the genset the power of the heating, its own and that of the coaches on the high voltage line, and what a powered
  car fed through that line takes, is given first: the traction has `GensetPmaxRatio` of what is left. The genset burns
  fuel for it, sounds and smokes by it, and speeds up from idle when it doesn't give enough there. Without the key it is
  counted nowhere, as before, so a train is heated for free. The compressor, the fans and the converter load it no more than before (through
  `GensetPmaxRatio`), as the simulator knows no power of theirs, nor does a heating with a generator of its own or a line
  fed by another vehicle at a higher voltage; the last car of the high voltage line isn't counted, as
  it isn't on the catenary; more taken than the genset gives is cut in its output, not
  shown as a falling voltage. Notices: vehicles with the key, none in the game yet; all the others, those
  with `GensetPower` alone too, run as before. Needs: the key.
- **A lines node without `endline`, or a material of a triangles node without `endmaterial`, ends where the text
  ends** (feat/world-source-geometry-records). Before, the loader read on past the end of the file forever and the
  game hung while loading; the triangles node already stopped there. Notices: authors of a broken file, whose load now
  goes on (the node takes what was read). Valid files load as before. Needs: nothing.
- **The braking energy of induction motors: the resistors have a power of their own** (#1481). With `PhRes`
  in the `Engine:` line `Ph` is the power of the electrodynamic brake with all of the energy going back to the line, and
  `PhRes` with all of it going to the braking resistors; in between, the brake gives what keeps the share of the resistors
  within `PhRes`. `PhRes=0` is a vehicle without resistors, whose brake fades as the line stops taking the energy.
  `RecupOff=Yes` sends nothing back, and `RecupVMax` is the voltage from which the line takes no more (`MaxVoltage`
  before). With any of the three keys the share of the resistors grows over the last 4 % under that voltage and follows it
  with a lag of a second, so the brake holds its force into a line whose voltage answers the current; the vehicles without
  them keep the sudden start of the resistors at `MaxVoltage`. Notices: nobody without the keys, whose vehicles brake as before. Needs: the keys.
- **The electrodynamic brake of induction motors by the setting of the brake delays** (#1481). The section
  `EimEDLevel:` gives the most force of the electrodynamic brake at G, P and R, whether the train brake, the lever of the
  electrodynamic brake or the blending of the consist asks for it. The air brake fills up to that force, not to `Fh`. The
  blending of a unit
  (`Blending:`, MED) shares its forces by `Fh`, so the section isn't meant for units with it. Notices: nobody without the
  section. Needs: the section.
- **A limit of the current from the line, set by the driver** (#1481). A vehicle with induction motors and
  `LineCurrentLimit` has a setting of the most current it takes in traction, less `LineCurrentReserve` for the
  auxiliaries; braking and running on a genset aren't limited. The vehicle command `LineCurrentLimit` [A] sets it, 0 takes
  it off, and it goes to all the locomotives in multiple; the screens get it as `line_current_limit`, 0 for none. There's
  no command of the cab for it yet, and the AI doesn't set it. Notices: nobody without the key. Needs: the key, and a
  scenery which gives the command.
- **The fans of the braking resistors by the current of the resistors** (#1481). With
  `ResistorFansByCurrent=Yes` in the `Engine:` line the fans run while the braking resistors take more current than
  `Imaxrpc` [A] (0 without it), and a vehicle without resistors (`PhRes=0`) has none. The condition without the key stays as
  it was, though it takes a current from a power. Notices: nobody without the key. Needs: the key.
- **The rotating masses of a vehicle out of its weight** (#1481). With `MredWeight=No` in the `Param.` line
  `Mred` counts in the inertia alone, and the force of a gradient, the running resistance by the weight and the adhesion go
  by the mass and the load. Without the key `Mred` weighs too, as before. The branch `fix/rotating-mass-weight`, put aside,
  does it for every vehicle; see `docs/br189-physics.md`. Notices: nobody without the key. Needs: the key.
- **Vehicles for more than one supply system** (#1481). The sections `SupplySystem1:` .. `SupplySystem4:` of
  a vehicle with induction motors give the voltages of a system and what is different on it: the power, the current, the
  voltages of the motors, the electrodynamic brake and the winding in delta (`Delta=Yes`). The vehicle picks the system by
  the voltage of the wire while its line breaker is open; where two take the voltage, the one whose nominal voltage is
  nearer. A closed breaker keeps the system, and opens at a voltage out of its range (under it only without
  `PantRequiresMain`, as before; over it at the overvoltage trip). On its genset the vehicle has the values
  of `Power:` and `Engine:`. A vehicle with other motors leaves the sections out. `TripVoltage` in `Power:` sets the
  overvoltage trip of an induction motor drive (`MaxVoltage` + 200 V before). The screens get `supply_voltage_nominal` [V],
  0 without the sections and on the genset. Notices: nobody without the keys. Needs: the sections.
- **An induction motor drive can have the losses of its electrodynamic brake counted** (#1480). With
  `EDLosses=Yes` in `Engine:` `Fh` and `Ph` are the force and the power on the wheels, whatever `TransEff` is, and the
  losses of the gear, of the motors (as `cim`, `cfu` and `p` have them for driving) and of the converter (`DU`) come off
  the energy given back, so the line gets less than the wheels lose. Without the key the braking has the formulas of the
  driving, as before, to the last bit. Notices: nobody without the key. Needs: the key in the .fiz of the vehicles.
- **The electrodynamic brake can hand over to the electropneumatic one by time before a stop** (#1480).
  With `EdFadeRate` in `Blending:` the ED brake of a unit with induction motors goes out at that rate once under the
  speed of its full force (`Vh1`), instead of with the speed (`Vh0` to `Vh1`), and the EP brake comes in at the same
  rate, ahead of it by `EdFadeDelay`, the time its cylinders take to fill. The ED brake comes back once the unit is
  2 km/h over that speed, and nothing is asked of it under `Vh0`. With `SplitEDPneumaticBrake=Yes` in `Cntrl.` the key
  is ignored, with a line in the log: the ED brake follows its own lever there. Notices: nobody without the key.
  Needs: the keys in the .fiz of the vehicles.
- **The motors of a unit stay off until its holding brake lets go** (eu07/maszyna#576). With `SBDReleaseDelay` in `Cntrl.`
  the motors took the first 1% of the demand at once, against the brake, and the inverters were heard as soon as the
  lever moved. Now they have no current until the delay is over, and then come in from nothing, up to 40% of their force
  in a second. The demand in the cab shows as before, and under way nothing changes. A brake with `HoldingRelease`
  waits for the motors, so they aren't held back there. Notices: players starting off in the Elf, the only one
  with the key so far. Needs: nothing; `SBDReleaseDelay=2.0` in the Elf files has the brake let go when it does in the real EN76.
- **The holding brake of a unit can come in at a speed of its own, and wait for the motors to hold the grade**
  (#1480). `HoldingSpeed` in `Cntrl.` is the speed it comes in under, 0.5 km/h without it; it's off over
  twice of that. With `HoldingRelease` it lets go only once the motors give that many times the force the grade pulls
  the whole train back with, a vehicle hauled dead among it too, besides `SBDReleaseDelay`. Notices: nobody without the
  keys. Needs: the keys in the .fiz of the vehicles.
- **A vehicle hauled dead can take its air from the brake pipe, and one with air springs fills them**
  (#1480). With `HaulSupply` in `Brake:` the brake pipe feeds the main pipe of a vehicle prepared for
  hauling (the parameter `H`) through a check valve. With `SuspVolume` the main pipe fills the reservoir of the air
  springs; with `SuspMinPress` too, only over that pressure, so the brakes fill first. Notices: nobody without the
  keys. Needs: the keys in the .fiz of the vehicles.
- **Files for the Newag Impuls 36WEa by its documentation** (#1480). `docs/36wea/` has the physics of its
  three cars, with the figures of its technical and operating documentation and the assumed ones marked, see
  `docs/36wea-physics.md`. Notices: nobody until the files of the variants in `dynamic/` take them. Needs: a merge of
  each with the lights, the sounds and the AI of its variant.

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

- **A sound given as a set of recordings draws one for every playing** (#1403, eu07/maszyna#501), as
  `soundmain: [ a.wav b.wav ]` of a contactor or a coupler. One was drawn as the vehicle was loaded and played to the end
  of the run. A loop, a sound with `soundbegin:` and one given by `soundset:` keep the recording drawn at the load. A
  recording of the set which isn't there no longer silences it. Notices: players in vehicles with such sets. Needs: nothing.
- **The sounds of the ETCS come from the cab** (#1344), not from the middle of the vehicle. Notices: players in the cab
  of the Impuls family, of the Vectrons and of one EP09. Needs: nothing.
- **The closing sound of the motor blowers plays from its beginning** (#1370). It could start at a random
  place. Notices: players in the cab. Needs: nothing.
- **The hiss of the driver's brake valve fades out** (#1269, eu07/maszyna#650) in up to about half a second; it was
  cut off at once. One with a recording of its own for the end (`soundend:`) is ended by that, as before. **The
  recording of the stop of the motor blowers starts as they are switched off**, not once the fan has nearly stopped,
  some seconds later. Blowers without that recording, or with a sound made of several samples, follow the revolutions
  down as before. Notices: players in the cab. Needs: nothing.
- **The sounds of a pantograph come from where it stands** (#1410, eu07/maszyna#377). They came from the same distance
  on the other side of the middle of the vehicle, over the cab in the end cars of the Elf and the Impuls, and in some
  vehicles, as the EN71AKS, the touch of the wire and the drop weren't heard at all. A pantograph the model doesn't
  have makes no sound. Notices: players near a vehicle whose pantographs aren't placed alike at both ends. Needs:
  nothing.
- **The permit to open the doors is heard only at the side it was granted for** (#1397, eu07/maszyna#647), also in a vehicle
  turned round in the train. It was heard at both. Notices: players at the platform or in the cab of the Impuls and the
  EN57AL. Needs: nothing.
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
- **The wheels clatter axle by axle, at the joints and gaps of switches and double slips** (#575), on by default. Each
  axle counts the rails of the track under itself, so the axles behind the centre no longer clatter all at once where the
  rail length changes, as at every switch. On a switch or a double slip the clatter falls on its joints with the other
  tracks and on the gaps of its frogs and crossings, besides the joints `gfx.railjoints` gives it; a double slip laid as
  four parts `X_a` … `X_d` is taken as one, with the short tracks leading to it, and has no clatter where they meet
  its parts, unless the track there is one without clatter. Inside a vehicle its far axles are heard louder against the near ones, and all of them together as loud
  as before. Notices: everyone, on every scenery, at switches and in the cab. Needs: nothing. `sound.switchclatter no`
  brings back the old clatter on the track and `sound.clatterinside no` the old loudness inside.
- **A caption goes away at its own end when sounds overlap** (#1191, eu07/maszyna#606). A caption which came later and ended
  sooner stayed on the screen until the earlier one ended. Notices: players with the captions on. Needs: nothing.

## Rendering

- **The game makes a DDS file beside a TGA texture which has none** (#1715), and uses it from then on, already in the same
  session. All are in BC7, colours, normal maps and the other maps of values, and look as the TGA ones. The maps take a
  quarter of the memory of the card they took; opaque colours with Vulkan, which were in BC1, take twice theirs. The files are made in the background; where the folder can't be written to, nothing
  changes. They hold a mark of the game with the size and the date of the TGA file, and are made anew once it changes. A DDS
  file without the mark is used as before and never written over, so the textures which had both files look as they did.
  None are made for the textures with the trait `r`, nor with `ddsupperorigin yes`. Notices: players, by new files in
  the folders of the textures and by the memory; authors of textures: a DDS file made by hand has to be put over the game's.
  Needs: nothing; `compresstex no` turns it off.
- **The textures left behind are let go of after a minute, not ten, and the textures are always streamed** (#1713). What stands or
  runs farther than the draw range and 500 m from the camera gives its textures back a minute after it was last within
  reach or drawn, those which were loaded at the start and never drawn too (these stayed for the whole session before). What
  is within reach stays, in view or not. The data of a DDS or KTX2 texture isn't kept in the memory after it went to the
  card: it is read from its file again when it is needed. This was so with Vulkan already, and is new with OpenGL. The
  other files (TGA, PNG, BMP) keep theirs, with `gfx.resource.move yes` too, which dropped it. The keys
  `gfx.resource.sweep`, `gfx.resource.move`, `gfx.textures.streaming`, `gfx.textures.releasedistance` and
  `gfx.vulkan.releasetextures` are read past: none of this can be turned off. Notices: players, by the memory of the card
  and of the process. After a jump of the camera of over 500 m to a place at least 100 of whose textures and models aren't
  in the memory, the loading screen covers the scene until they are read and those in view are drawn, then fades; the
  simulation goes on beneath it, and it covers the windows of the game too. Needs: nothing.
- **The outlines of the clouds no longer jump, and some clouds change their shape faster** (#1353). The edges of all
  clouds of a layer changed at once every few kilometres they moved over the camera: 1.8 to 5.6 km for altocumulus,
  stratocumulus and cumulus, 10 km and more for the other thick clouds. For that the slow change of the shapes goes about 6 times faster for cumulonimbus, 5 for altostratus, 4 for nimbostratus, 3 for stratus and 2.4 for towering
  cumulus, still below 1 m/s, and the outlines are a little different. The amount of the clouds and where they gather
  stay as they were. Notices: everyone, on both renderers. Needs: nothing.
- **OpenGL: the light points of signals and lamps keep their size at night** (#1353). From the first frame with stars
  each was a single pixel. Notices: players on OpenGL, by larger points of the far lights. Needs: nothing.
- **The rear headlights follow the gradient** (#1353). On a gradient the lights of the rear cab shone above the track or
  into the ground. Notices: players at night on steep lines. Needs: nothing.
- **No snow is drawn on the vehicles** (#1558). With `gfx.snow` it lay on the roofs of the wagons, the locomotives and the cars,
  and in a wind stuck to their walls in white streaks, which looked bad. Both renderers leave it out, on their loads too; the
  snow on the glasses of the cab stays, and so does the wet (`gfx.wetsurfaces`). A vehicle put in the scenery as a model of its
  own still takes the snow. Notices: players with `gfx.snow`. Needs: nothing.
- **Tracks buried in the snow stay buried** (#1353). With `gfx.snow` and `physics.snow` the rails showed for up to a
  second about once a minute. Notices: players in deep snow. Needs: nothing.
- **The snow on the tracks lies right up to the wheels** (#1564). With `gfx.snow` and `physics.snow` it was drawn gone up
  to a metre past the pivots of the bogies: short of the first wheels of a vehicle with long bogies, and past those of one
  with two axles; behind a moving one it went up to a second later, and it came back under vehicles standing for over 30 s once
  one of them moved. Now it goes by the wheels themselves, by the half a metre or the metre of the maps it is drawn from
  (`gfx.skyvisibility`), read twenty times a second where wheels clear it (at a lower frame rate less often) and worked out over a few frames, so
  behind a fast train it goes a few metres late. It stays gone until more falls, and a snapshot keeps it; the snow which holds
  the trains back is as it was. The wheels are where the `wheel_clatter:` of the `.mmd` has them if that agrees with the `Bd` of
  the `.fiz`, otherwise by its `Ad`. On a switch both ways are cleared at once, as before. Notices: players in the snow. Needs: nothing.
- **OpenGL: with a second window on another monitor (`extraviewport`) the smoke, the rain and the snow are worked out on
  the processor** (#1353), as those of the graphics card broke the picture of the main window. Notices: players with a
  second window, by simpler smoke, rain and snow. Needs: nothing.
- **Rails buried in the snow are white as far as they are seen** (#1559). With `gfx.snow` and `physics.snow` the rails of a
  track under more than 17 cm of snow stood out as dark lines past the drawn drifts (some 130 m from the camera, 65 m at the
  low level of `gfx.skyvisibility`), and everywhere without them. A track the trains cleared shows its rails as before; of a
  long one a train is on, the part in view decides, and with both parts in view the rails stay dark. Under a roof or a
  bridge whose track isn't a tunnel they are white too past the drifts. The snow lies over the rust and the tints of the
  materials as well (`weathering`), which darkened it. Not in the editor. Notices: players in deep snow. Needs: nothing.
- **A submodel `SmokeSource_...` written with capitals gives its smoke** (#1353). Notices: authors and players of models
  which had none for that. Needs: nothing.
- **A large texture of an odd width isn't skewed when it is reduced** (#1353) to the size limit. Notices: whoever has
  such a texture. Needs: nothing.
- **The blades of the grass are buried by the snow at every distance** (#1561). With `gfx.snow` it stood out
  green of the white ground where the surface of the drifts isn't drawn: everywhere with `gfx.snow surfaces` or without
  `gfx.skyvisibility`, under thin snow, and past the edge of the drifts (some 130 m from the camera, 65 m at the low level of
  `gfx.skyvisibility`), which showed on the crops and with the grass drawn farther than by default. Notices: players on sceneries with
  grass in the snow, by shorter blades. Needs: nothing.
- **The guys of the catenary poles stay in the ground** (#1365) when the temperature turns the cantilevers. Notices:
  everyone near a tensioned chain on a hot or a cold day. Needs: nothing.
- **The images of the cab screens leave the graphics card once their cab is gone** (#1399, eu07/maszyna#711), after about ten
  minutes; those of every cab visited stayed until the end of the game. Notices: players who change between vehicles with
  screens, by less video memory taken. Needs: nothing.
- **The wipers clear the glass of the cab the player is in** (#1092) also when the other cab is the active one
  (`AutomaticCabActivation=No`). The water on the glass went by the wipers of the other end. Notices: players in the
  rain in a cab they haven't activated. Needs: nothing.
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

- **The materials of the `pbr` shaders look matte where they are matte** (`pbr`, `pbr_detail`, `pbr_parallax`, `pbr_coat`; #1114). In the
  occupied cab with its probe (`gfx.cabprobe`) a rough surface reflects the windows and the walls as blurred as its roughness makes
  them, where it showed them nearly sharp, and its ambient light comes from the side it faces (the windows and the bright walls give
  more of it than the dark ones), where it was the same all around. Outside, a surface of a roughness above 0.3 reflects what the
  screen holds close to it (`gfx.ssr`, up to `gfx.ssr.roughness`), where it reflected the sky even under the body of a vehicle. The
  snow and the water lying on such a surface (`gfx.snow`, `gfx.wetsurfaces`) change its roughness, and the snow covers the varnish
  of `pbr_coat`. Notices: the vehicles with these materials, such as the EU200. Other materials don't change. Needs: nothing.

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
- **A shorter light of the surfaces for weak cards** (`gfx.shading simple`, new; `full` by default, as before). Harder
  edges of the shadows of the sun and no highlights on rough surfaces. It turns off what it can't draw: the reflections
  of the scene, the contact shadows, the ambient occlusion in the light, the probe of the cab and the shadows of the
  lamps and headlights. Notices: nobody who doesn't set it. Needs: nothing.
- **Without the shadows of the sun the inside of a vehicle is in shadow** (`gfx.shadowmap.enabled no`, `yes` by default).
  The sun lit cabs and interiors through the roof there; now they are as dark as under a roof, with `gfx.shading full` too.
  Notices: players who have the shadows off. Needs: nothing.
- **Without the environment map the reflections aren't brighter than the sky** (`gfx.envmap.enabled no`, `yes` by default).
  They were the same grey by day and by night, so the windows of dark trains shone at night. Notices: players who have
  the map off. Needs: nothing.
- **Simplified models from afar** (`gfx.models.simplify`, new, off by default). With a value above 0 the models of `.e3d` and
  `.t3d` get up to four simplified levels of their meshes as they load (meshoptimizer), and are drawn, in the shadows too,
  with the coarsest one which lies at most that many pixels from the full mesh. For slow graphics cards: 1 is meant not to
  be seen, 2 and more trades the look for the frame rate. The levels take memory and a little of the loading time. The
  models of EU07M, the skinned ones and the trees of TreeGenX are drawn as before. Notices: nobody till it's turned on.
  Needs: nothing.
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
- **Fireworks in the night of the New Year's Eve** (new, on by default). By the clock and the date of the simulation, shells
  burst at random places up to 2.2 km around the camera from 23:45 on the 31st of December, slowly more and more of them,
  the most from 23:58 to 00:02, the last ones at 00:07. Every burst is heard as late as the sound needs to come. `fireworks
  no` turns them off. Notices: players of a scenario of that night (`movelight 365`, 366 in a leap year, or the date of the
  system), without changing anything; the log has how many recordings were found (`Fireworks: ...`). Needs: the sounds
  `sounds/fireworks/launch_1` .. `launch_8`, `burst_1` .. , `crackle_1` .. and `distant_1` .. (to be added to the SVN, any
  number of each); without them the fireworks are silent.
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

- **`gfx.geometry.compact` is on by default.** The terrain and the triangles of the scenery go to the card in 28 bytes a
  vertex instead of 48, their vertices welded where they are the same. The picture is the same up to the 16 bits of the
  packed normals. `no` keeps them as before. Notices: players with an integrated card, by the frame rate. Needs: nothing.
- **The shadows of the scenery are kept for a few frames, while driving too.** With `gfx.shadow.cascade.interval 2` (the
  default) the scenery of the second and the third cascade of the sun shadows is drawn every other frame, and in between
  its map stays, while it holds the slice of the view. The vehicles on the move are drawn over it in every frame, so the
  shadow of a train doesn't lag. Before, the maps were kept only while neither the view nor the vehicle of the player moved.
  `gfx.shadow.cascade.interval 1` draws every cascade whole in every frame. Notices: players, by the frame rate; the
  shadow of an animated model (a barrier, a turntable) farther than the first cascade may be a frame late. Needs: nothing.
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
- **Vulkan: a scenery without models no longer comes out white or black** (#1632). Until the first model was drawn the
  tracks and the terrain could take a light which was never set, at random from one start to the next, with the sky as
  it should be. Notices: scenery authors who start a new scenery in the editor. Needs: nothing.
- **Faces of old models no longer go black with a normal map** (#1650). 1775 of the 5025 `.e3d` of the game hold
  vertices saved without a direction for the normal map (NaN), mostly on faces which show one spot or one line of
  their texture. With a material that has a normal map (`normalmap`, `parallax`, `pbr` and the like) such a face was
  black whatever the light. It gets a direction across its normal now, as a model without stored directions already
  did. Notices: everyone, on some gables, edges and small parts; makers of materials. Needs: nothing; there is no
  switch, as it's a fix.
- **Vulkan: roads just over the ground no longer vanish away from the camera** (#1477). With the depth
  of the scene drawn before its colour (`gfx.ssr`, `gfx.postfx.ao.lighting`, `gfx.contactshadows` or `gfx.depthprepass.scene`),
  roads, lines and crossings a few centimetres over the terrain were lost under it from some 80 to 130 m on, a crossing laid
  over the ballast of a track even from close by, and stickers a millimetre off a body drawn with `colored` as well. They are
  drawn now as they are without that depth. The OpenGL renderer never had this fault. Notices: everyone who plays with the
  Vulkan renderer and one of these settings. Needs: nothing; there is no switch, as it's a fix.
- **Water drawn opaque keeps its colour with `gfx.water.realistic yes`** (#1477), in both renderers. With
  the same depth drawn before the colour it came out as a pale mirror, as it took itself for its bottom. The water materials
  shipped with the game are blended, and look as before. Notices: authors of water materials with an opaque texture. Needs:
  nothing.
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
- **Fixed: a long span of the new catenary from its last suspension to the anchoring had no droppers.** The long ones have
  the few their cards draw there (13-0078-30, 13-0078-35, 13-0060-36): every 12.25 m from the suspension, while 18 m of the wires are left, a cord
  to each contact wire, so a span of 59 m has three. A shorter one, from 18 m on, has one, so also the usual 22 to 24 m, where the cards draw
  none: that one is added on purpose. The wires hang as they did. Notices: everyone, in sceneries with the new catenary
  and tension overlaps. Needs: nothing.
- **`gfx.catenary.pole_numbers`** (#1050, new, `yes` by default): the number plates of the supports with a `number` in their
  entry; no existing scenery has any.
- **A texture used with other traits (`name:st`) is a texture of its own** (eu07/maszyna#605). Whoever asked for it first
  decided for all how its edges are treated. A file used both ways is now loaded twice. Notices: data makers whose
  texture is used with traits in one place and without them in another. Needs: nothing.
- **Greyscale TGA textures load** (issue #960). A `.tga` of image type 3, or 11 with run length encoding, with 8 bits a
  pixel was turned down with `Bad texture: failed to load texture`, and the material went without it. It's read now, its
  grey in all three colours, opaque, as a truecolour file of the same picture. Notices: authors of height maps, roughness
  and masks saved as greyscale; the game data (pctga) has no such file as of December 2026. Needs: nothing.
- **The one-sided double switches (Rpj) of the catalogue have their second switch on the diverging track of the first, as Id-4 has
  them.** The second switch started on the main track, 5 m behind the first one, which no such switch does. Now both diverging tracks
  run together to the second blades, as in fig. 6 of Id-4, with the main dimensions of its tables 8-2 and 8-3 within 2 mm and the frogs
  within 4 cm: the 49E1 one is a common arc of R 190 m, then one track on along the arc and one straight on before its own. A template
  of the user can be made so too (`second diverging`); one written before keeps its second switch on the main track. The symmetric
  double switches (Rps) are no longer offered: Id-4 shows the scheme and has no type of it, these two were made up. Notices: who puts
  these switches in the editor; the ones already laid stay as they are, and a project with them opens as before. Needs: nothing.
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
- **Tracks sunk into the ground** (feat/sunken-track), with the new optional word `sunken` of a plain track or a switch
  (`docs/scenery-nodes.md`): the ground comes up over the sleepers and along the rails, uneven, and the edge of the ballast breaks up
  into the ground under it. Set in the editor, "Shape of the trackbed", with a list of ready shapes. In the binary form such a track is in a
  new layout, and the builds before refuse a package with one, so sceneries should use it only once a release reads it. In a text
  scenery they log an unknown property and draw the ballast as usual. Its sides go on to where they meet the ground beside. The blades
  of a switch push the ground aside as they move, and one sunk over 0.75 is covered till they and the wheels break it open. With
  `gfx.ballast.scatter yes` (new, `no` by default) the stones of any other ballast thin out over the ground at its foot. The snow lies
  level over a sunk track until wheels go over it, then in a trench with ragged edges and a low ridge beside (`gfx.snow drifts`,
  `physics.snow`); in snow about 30 cm deep the blades moving under it aren't seen, as at any other switch. A saved game keeps what the
  wheels and the blades uncovered. The ground is drawn in three grades of
  detail by the distance from the camera. What it costs is mostly its material over the screen it takes: with one with parallax mapping
  (`ground02`), 20 such tracks abreast filling the lower half of the screen take about 1.4 times the time of the graphics card of plain
  ones, 12 ms instead of 9 on a GeForce RTX 5060 Laptop at 1920x1080 with 4x MSAA, and without the parallax mapping about 1 ms more.
  Sceneries without any cost the same as before. Notices: nobody until a scenery uses it. Needs: nothing.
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
- **The editor puts the drive of a switch on its timbers.** A template of a drive can say where the arms it is screwed to the timbers
  with are (`bay`, `across` and `seat` in `//$e switch:`, see `docs/scenery-includes.md`): it goes between the first two timbers past
  the tips of the blades then, its arms on their tops, and moves along when another model of timbers is set. One which doesn't goes by
  the tips as before. Notices: who puts switches in the editor; drives already in a scenery stay until their switch is changed. Needs:
  nothing; `bay`, `across` and `seat` in the templates of the drives in the SVN, whose rods lie 57 to 63 cm past their zero.
- **Vulkan: a glass of the cab the driver crashes on is left out** (fix/vulkan-guard-windscreen-pipelines): the NVIDIA driver
  610.62 took the simulator down as it compiled the glass with the snow (`mat_snow_windscreen`). On Windows the fault is caught
  now and the session goes on without that glass: no snow, water, insects or reflections on it, the view through it stays clear.
  `errors.txt` tells of it, `driver_crashes.txt` in the cache of the renderer lists it, and another version of the driver is tried
  again. Notices: players whose game ended as the cab was drawn first. Needs: nothing.
- **Jointed track with its gaps and fishplates** (feat/rail-joints), turned off with `gfx.railjoints no` (new, `yes` by default). A plain
  rail track whose sound distance, the one the wheels clatter by, is over 6 m and up to 60 m has a joint every so many metres,
  running on through the tracks joined with the same distance. Other distances (`-1`, `0`, `999`) and tracks with `cwr` are
  welded. The gap goes by the temperature of the rails (the air, up to 17 K more in full sun): rails of 25 m stand about 7 mm
  apart at 20 C, meet at 45 C and open no wider than 20 mm. The figures are assumed, not of an instruction. The wheels clatter
  where the gaps are; before, tracks without `uneven` had the clatter wherever each axle's own count put it. It is the louder the
  wider the gap: as before at 7 mm, half of it with the gap closed in the heat, up to twice in a hard frost. No joints are
  drawn within rails cut by a crossing, on grooved rails without room for fishplates and where a fishplate would lie over the tip
  of a blade, as by the start of a switch without the key `frogs` when `frogs no` is set. Switches clatter by the sound distance of their entry (before,
  every 10 m whatever it said), so one with `-1` has no clatter of its own. A switch whose sound distance is over 6 m and up to 60 m has a
  joint at each of its ends and where its blades end in the rigid rail, and past them at every such distance: the wheels clatter
  there and not along the blades (before, wherever each axle's count put it). The joints at its ends are drawn where the track
  beside it is jointed. The parts of a double slip have none inside of the slip. Notices:
  everyone, on such tracks; those a scenery gives 25 or 30 for the sound, though they are welded, get joints too. Needs: the
  model `models/tory/elementy/lubek_60e1_sruby.t3d` in the SVN, a fishplate with its bolts; without it plainer ones made by the
  code are drawn.
- **Every switch has its frog, wing rails and check rails made from its rails, and so has every crossing of plain tracks**
  (`frogs`, now `yes` by default). Before, `frogs` was off by default, and a switch needed the key `frogs` of its own too. The
  blades of every switch are shaped from their tip to the heel as well. `frogs no` in eu07.ini draws the switches as before.
  A scenery needs no key at its switches: one there already is read and kept, the editor has no field for it any more and
  leaves it out of new switches, which the releases before this one draw without a frog.
  Notices: everyone, all switches and crossings of tracks look different; where a scenery has a model of its own of a frog,
  the two overlap. Needs: nothing.
- **A car taken off the road takes its lights and its shadow with it** (#1541). The red trace of its tail lamps at night
  and its shadow by day stayed where a `despawn` point took it off, until a `spawn` point put it on the road again. The
  shadows in the light of the lamps and the light of the arcs at the pantographs of vehicles taken off go with them too.
  Notices: players of sceneries with road traffic. Needs: nothing.
- **Puddles on the ploughed and the harrowed fields in a downpour** (#1562). A rain of an intensity over 0.55 leaves dark puddles a
  few metres across in random places of the bare soil, which reflect the sky and soak in over a few hours after it; before,
  the fields had none. By the texture: `uprawy/zaorane`, `uprawy/zbronowane`, `farm02`, `farm03`, `farm08` and
  `field_plowed_*`. Notices: players in heavy rain. Needs: nothing; `gfx.puddles no` leaves them out.
- **A wing rail and a check rail are two pieces, and the check rails are as long as in Id-4.** Where the wing rail of a frog ended beside
  a check rail of the same rail, as in a scissors crossover, it went on in place of the check rail to its far end, bent up to 1.4 m
  off its own rail. It now ends as any other, and the check rail starts at least 10 cm past it. A check rail is straight from 0.3 m
  before the throat to 0.3 m past where the nose is 40 mm wide (PKP PLK Id-4 gives 100-300 mm), 3.2 m long at 1:9 where it was 4.5 m
  and more. Notices: everyone with `frogs` on. Needs: nothing.
- **The clips of the timbers no longer stand in the rails of a frog, nor in the stock rails beside the blades.** Where the rails lie too
  close for a plate with its clips, it was squeezed or stretched with the clips on it; a stock rail had a second bolt in its foot at
  every timber along the blade. A plain plate as wide goes there now, made of the slide plate of the model (`slide`), and
  the rails are held on the sides with room for a clip, if the model of the timbers has the new part `clip`: one clip with its bolt, its
  origin under the middle of the foot of the rail, on its +x side. A model without `clip` has no clips in those places, one without
  `slide` is drawn as before. Notices: sceneries with timbers that have fastenings. Needs: the part `clip` in the models of the
  timbers in the SVN, only after the release with this change: a build without it draws the clip in the middle of every timber.
- **The timbers set on the switches in the editor go under the piece between the two of a double switch too.** The button setting a model
  of timbers left out the metre of plain track there. Notices: who sets the timbers in the editor. Needs: nothing.
- **No timbers are missing under the uneven tracks of a scissors crossover.** With `uneven` on the tracks the timber led along one main
  track took the diverging ones and left out the other main track, whose own timbers had no room and were left out as well: 8 of them
  at each such place in Tomaszewo. A timber takes every track too close to one it already carries, and one under several uneven
  tracks lies as close to the feet of all their rails as it can, not on the cant of the one it's led along. Notices: sceneries with
  sleepers laid by the program and `uneven`. Needs: nothing.
- **Shared timbers go on past the end of a switch** (#678). A plain track with sleeper models of its own, up to 20 m past a switch or a
  crossing with a model of timbers (`timbermodel`), takes these timbers where its sleepers would meet the ones of the track beside
  it; before, only a track with the model of timbers set on it did, and the sleepers of the others ran into each other. The ballast
  under such timbers lies at least 6 cm under the foot of the rail, also in the switch itself; before, on a track with sleeper models
  of its own it covered them unless its shift was set by hand. Notices: sceneries with `timbermodel` on their switches. Needs: nothing.
- **The grass is brown and muddy green in winter, with some lush blades in it** (#1563). From the late autumn till the early
  spring (it comes in over October and November and goes in the last third of March) four blades in five are brown or, where they dried out
  less, a muddy green, and every fifth is a lush green; before, all of them turned the dry colour of their kind. Dry
  grass has no green of its own. The less a kind follows the seasons, the weaker it is. The ground beyond the blades (`gfx.grass.far`) has the
  colour of both. The grass of the terrain has it. The crops, the young winter
  cereals among them, and the kinds which follow the seasons by less than half don't. Notices: players.
  Needs: nothing; `gfx.grass.winter no` brings the old colours back.
- **The grass can be drawn as a sward** (`gfx.grass.natural yes`, off by default): thin bowed blades in tufts, taller and lower by the
  patch and lying one way in patches, flowering stems with loose heads, some blades dead, dark under it. It brings
  `gfx.grass.light` and `gfx.grass.far` with it; the crops are drawn as before. A kind of grass in `terrain.yaml` may give
  `stems`, `stem_height` and `dead`; the ones which don't have them worked out, and a release without the setting passes over
  the keys. Notices: whoever turns it on. Needs: nothing.
- **The trees of TreeGenX can be lit as leaves are** (`treegenx.leaflight yes`, off by default, with `treegenx.translucency yes`). The
  colour of their leaves and bark was taken twice, from the texture and from the material of the model, so an oak was nearly black
  and a maple garish; with the setting it's taken once, and the leaves let the light from behind them through. Notices: whoever
  turns it on. Needs: nothing, the models stay as they are.
- **The game no longer puts the new grass into the older sceneries by itself.** `gfx.grass.ground` put blades on every nearly
  level surface whose material had grass in its name, where the author of the scenery had put none, and `gfx.grass.classic` drew
  the tufts of the author as blades near the camera. Notices: whoever had them on; the scenery looks as its author made it.
  Needs: nothing; both keys are read past, with a line in the log. An author who wants the
  grass paints it in the editor (F4 Terrain, Grass).
- **PBR materials with a low `param_specular` no longer turn grey against the light** (#1662). Seen at a flat angle against the
  sun or a bright sky, a surface of a `pbr` material reflected all of the light whatever its `param_specular` was, so dark roofs
  and roads came out up to twice as bright as they are. Under `param_specular: 0.5` this reflection now fades with the parameter,
  and with 0 there is none. Metals darker than any real one fade the same way. From 0.5 up nothing changes, nor do the
  materials of the other shaders. Notices: makers of `pbr` materials; the SVN has none yet. Needs: nothing.
- **The blades of grass no longer stand in rows** (#1475). Each blade of the grass of the heightmap terrain has another place
  than before. They stood in straight rows, seen best on lawns from some 20 m on; now they are scattered. The crops of the
  fields take their places the same way. How many blades are drawn, how far, and their shapes and colours are as they were.
  With `gfx.grass.light yes` the furrows 25 cm apart stay, as its tufts make them; the sward of `gfx.grass.natural` has places
  of its own and is as it was. Notices: everyone, in the look of the grass. Needs: nothing; there is no switch, as it's a fix.

## Editor

- **Grasses of the line side among the presets, and the stems of a kind in its panel.** F4 Terrain, Grass: eight more kinds to add
  (lush grass, brome, dry fescue, reed grass, broad-leaved grass, a mown path, goldenrod, yellow herbs), and for a chosen grass
  its flowering stems, their heads and its dead blades, drawn with `gfx.grass.natural`. Notices: scenery authors. Needs: nothing.
- **Bays for the buses beside a road, with shelters.** In F4 Roads a selected piece has a section "Bus bays": a bay is added on the
  left or on the right of the road, or on both, with its place, length, depth and the lengths of the ways in and out. The edge of
  the surface goes around it with its kerb, sidewalk, shoulder and bank, a safety barrier on that side is broken along the bay, and
  the line along the edge is dashed there. The editor keeps a bay 15 m from a junction and clear of other bays and of other roads
  with their sidewalks, and puts the shelter behind the sidewalk; a bay longer than the piece goes on along the pieces next to it. A new bay is made
  shorter to fit on a short piece where it can, as the buses stop only in a bay which lies on one piece (see AI). A bay can have a shelter: `miejskie/wiata_szyby`,
  `miejskie/wiata_blaszana` or any other model, put in as an ordinary model of the scenery; it goes with
  the bay when that is changed or removed, not when the points of the road are moved. A junction put in later cuts a bay off
  where it cuts the road, and a shelter whose bay it takes out stays. Pedestrian and level crossings and bridges are as wide as
  the lanes, also along a bay. Notices: authors who add a bay; a scenery with one shows no bay in an older release, which
  logs two unknown properties for each. Needs: nothing, the models are in the game data.
- **Undo and redo of models.** A model put back by them keeps its identifier and layer, and is in the scene hierarchy again; also one
  added, taken back and added again. Undo and redo refuse to change the paths of the buses under vehicles. Notices: authors. Needs:
  nothing.
- **Bridges carrying a road.** In F4 Roads a selected piece has a section "Bridges", under "Structures and equipment" with the
  signs, the bus bays and the barriers. A bridge is put where a road or a track goes under the piece, or where the piece is the
  highest over the ground: a concrete slab or steel girders, on abutments with wings and on columns between the spans, with a
  railing or a wall. The abutments, their wings and the columns keep 3 m from the axis of a track and 1 m from the sidewalk or the
  shoulder of a road, and the panel gives the clearance over each road and track and warns of a support which is too close. There's no bank along a bridge, and the terrain shaped to the road is let go of under it. Bridges of
  two pieces which meet are one bridge. The supports are square to the road also where it's crossed at an angle, and they go down to
  the ground as it was when the bridge was last changed. The traffic doesn't take notice of a bridge. Notices: authors who add
  one; an older release shows the road without it and logs two unknown properties for each. Needs: nothing.
- **Road signs beside a road.** The section "Road signs" of the same panel lists the signs which are in the game data
  (`textures/znaki`, `models/znaki`) and puts one past the sidewalk, the shoulder and the barrier, facing the traffic of its side. A
  sign is an ordinary model of the scenery, so older releases show it too, and it stays where it is when the road is moved. The
  traffic doesn't go by the signs, only by the speed limits and the junctions set in the roads. Notices: authors who add one.
  Needs: nothing, the signs are in the game data.
- **The menus of the editor are put in order: what is about the looks is in the View menu, and the windows of the right column
  can be closed.** The View menu has five submenus: Camera (the top view, its speed, the keys which move it, the cursor drawn
  into the picture), Show (what is drawn over the scenery: the names and the colours of the tracks, the lanes, the gauge, the
  wireframe, the plain names, the gizmo, the catenary), Map and underlay (the minimap, going to a place, the orthophoto),
  Weather and renderer (the weather and the time, the settings of the renderer) and Interface (the colours of the editor, the card of
  the right click and all the windows). The Map and the Windows menus of the bar are gone, their entries are in these; the
  plain names went from the Tools menu to Show, and the camera movement and the gizmo are in the menu as well as in the
  settings window. This leaves the bar to the big blocks of functions which come next (each gets its place in the menu
  where it belongs, not a menu of its own). The tool options and the selection of the right column have a button to close them
  and come back from View > Interface > Windows; with the tool options closed the selection takes the whole column, with
  the selection closed the tool options stay as high as their content, and with both closed the view takes the column. The menu of a road (a short click of the right
  button on a piece of a road, with the road window open and the select tool) takes and pastes the layout of a piece and has
  its surface, lanes, sides and barriers as sections of the road window, and the menu of a track has its events, which can be
  added, renamed and taken off; a name of an event is one word without spaces, ; , | or quotes, without // or /*, and not a
  number alone, and is written in lower case, as the loader reads it; the Events section of the track window now holds
  to the same, where it took any text. Notices: everyone who uses the editor (the entries
  moved). Needs: nothing.
- **The editor: the power lines (F8) have the pages SN and WN.** WN puts down the lattice towers of the 110, 220 and 400 kV
  lines (series B2, C3, H52, Y52, E33) with their strings of long rod insulators, and hangs their phases, bundles and earth
  wires with the sag worked out as for the nN lines. SN (15 kV) puts down the concrete poles with a crossarm and the bare
  conductors. A bare conductor is now checked for 5.10 m over the ground instead of 5.00 m, and may cross the catenary
  between two towers or two poles with a crossarm: a low voltage line is refused there as before, whatever its conductor, and
  so is a conductor that would hang as low as the wires of the catenary; the others get a warning with their height over
  them. A span which lets one hung before it down too low is warned of. A tower of type M ends a tension section. A conductor
  is drawn through the strings of such a tower, without jumpers. Every span over 100 m, of the lines already in the sceneries
  too, is drawn with more points and from farther: the distance to it is counted from its middle, so the simplified tube of a
  long one was drawn already beside its pole. The conductors of the high voltage lines aren't listed on the pages nN and SN.
  Whether a lattice tower bears the conductors isn't checked, as the sources don't give what it bears. Notices: who builds
  sceneries. A `powerpole` of the family `lattice` isn't read by the releases before this one: they log it and leave the
  tower out. Needs: `data/powerline_catalog.txt` of this version.
- **GeoTools, a new field of work of the editor** (F10, or its button beside the other fields). Four pages. *Map layers*: the
  maps of the public WMS services (roads, tracks, forests, parcels, networks, the relief, scanned maps) are turned on by
  what they show, with no address to type. *Insert from the map*: roads with their junctions, forests, bushes and tracks
  are laid from the topographic database BDOT10k on the chunk of the terrain under the camera or in a rectangle drawn; the
  whole terrain at once is a separate choice. It works only where the scenery has a heightmap and its origin in PUWG 1992.
  Forests and bushes are filled with models drawn from a set chosen for each kind, with a density, a spacing and a distance
  kept from the tracks and the roads; rows of trees and hedges with models along their lines, a set distance apart; single trees and clumps of
  bushes at their points; orchards, allotments, nurseries and plantations in rows along the longer side of each. Ponds and lakes
  become bodies of water of the terrain with a bed dug under them and their islands left dry, rivers and streams ones whose surface goes down with the ground
  (`levels` of a `water` in `terrain.yaml`; an older version shows such a stream flat at its lowest level). Bridges, viaducts and
  footbridges become models of concrete with railings, written to `models/editor_structures/<scenery>/` with a file `.deck` beside
  each; the ground led to a road or to the formation of a track, by any tool, stops at such a bridge, and the bed
  of a stream goes on under it. A bridge is no wider than what goes over it needs, and deleting it brings the embankment and the
  ground under it back. A road of the map which goes under a bridge is laid on the ground without the embankment, whether the
  bridge is put up already or not. A road on a bridge is laid whole, also where the bridge goes on past the area. *Green strips*
  and *Field photos*: the entries below. The map of a county is fetched once, some tens of
  megabytes, to the cache of the user. An area filled with a distance kept has a line `clear` in its file, rows a line
  `rows`, single plants a line `points`. An older version doesn't know these lines: it shows the models as they stand, but takes
  the rows and the points for outlines of ordinary areas, and once any area in that file is changed and saved with it, the lines
  are gone, with the areas of fewer than three points. Notices: scenery authors. Needs: nothing. (#1476)
- **Green strips along a line** (#1476; GeoTools, Green strips). The textures of the ground, the 3D grass and bushes or trees are laid
  along a section of a line in zones, side by side from the edge of the track bed outwards: each with its width, texture, kind of
  grass, models, transition and uneven border. The line is taken by the camera: with the km where it has a kilometrage, else along
  the tracks joined to the nearest one. Fields and other surfaces drawn by hand, roads, water, other tracks and the ground under
  the bridges of the tracks are left. Four recipes are ready to start from (they use the groups Krzaki and Male drzewka of the
  node bank where it has them), and the user's own are kept in the settings of the editor.
  The models keep off the rails (6 m from the outermost one by default, as § 1a of the regulation of 7 August 2008, Dz.U. 2020
  item 1247, asks on level ground), off the roads (3 m, a choice of our own) and out of the lines of sight to the signals whose
  track is known (400, 200 or 50 m by their kind, after § 9 of WTB-E10; 1.5 m to each side of the line is a choice of our own).
  The edge of an embankment, a cutting or a ditch, the fire breaks in the woods and the sight at level crossings aren't worked out.
  Laid only by its button, one step of the undo. Strips laid can be opened, laid again or removed: the ground goes back to what it
  was before them, and what was changed by hand since stays (the ground painted, the models moved, turned, scaled or removed),
  unless that is turned off. Where two strips lie over each other, removing one leaves the other. For that the strips are kept
  beside the terrain in `terrain/<name>/verge.yaml` and `verge.mem`, which only the editor reads and which aren't there
  without strips; where they can't be read whole, the log says so and the next save keeps them under other names (`.old`). A
  strip has 20000 models at most: its models are areas of the area fill with a line `plants` in their file, which an older
  version treats as the lines `rows` and `points` above. Without the two files the strips are only ground and models like any other.
  Notices: scenery authors. Needs: a scenery with a heightmap.
- **Field photos on the scenery** (#1476; GeoTools, Field photos). A folder of photos from a phone is read, and
  each photo becomes a small camera where its EXIF says it was taken, looking the way it was taken. A click shows it in a small
  window, a double click puts the camera there with the field of view of the photo. The place, the direction, the tilt and
  the height over the ground can be corrected. Kept next to the scenery in `<scenery>.zdjecia`, with the names of the photos,
  their places and times; the folders they are in stay in the settings of the editor, so on another computer the folder is read
  once more there. The photos are only read, and nothing goes into the scenery files. Needs: a scenery with its origin in PUWG 1992, photos in JPEG with the place
  (GPS) in them: those without it are left out, and the window names them. A direction told
  from the magnetic north is turned by an approximate declination for Poland, good to about a degree.
- **The rework of the track editor** (#678). New in the scenery editor: tracks laid through points in bends or in a curve, a station
  traced from the photo, a report of the norms, the assumptions of a project (norms, speed, rail), and, with "Editing on the model"
  turned on in the settings (off by default), lines edited as a whole. The model of the lines is kept in the binary file of the
  world source its tracks are in; a scenery of text has none. A file with a model, the panels of level crossings (`@cbp/`) and an own
  switch template with `frog movable` can't be read by the builds before this; they are written only where these are used.
- **A road the editor lays over a level crossing is cut along the rails** (#678). Such a piece has the new word `crossing` in its
  `node ... road`: only a piece with it has its surface cut at the rails and under the crossing panels, and its lanes led over the
  heads of the rails. The roads of the sceneries made before have no such word and stay as they were, looks and lanes. The builds
  before this log an unknown property of the road and draw it whole. Notices: nobody until a crossing is laid. Needs: nothing.
- **New optional words in the comments the editor keeps its data in** (#678): `aligned` at the end of `//$o` (the photo was set
  onto the scenery by hand) and the line `//$j setup ...` (the norms, speed and rail of the project) in a scenery of the wizard.
  Older builds pass over them.
- **The editor shows the frogs made from the rails always** (#678), also with `frogs no` in the `eu07.ini` of the user, and the
  movable nose of a switch can be set. The game goes by `frogs`. Notices: those who edit with `frogs no`: switches and tracks
  crossing on the level are drawn with their rails cut. Needs: nothing.
- **A new scenery of the wizard is in the binary format** (#678): `scenery/source/files/<name>.scn.eu07` with its index, no `.scn`.
  Notices: whoever looked for the text file, which File / "Export to .scn" gives. Needs: nothing; older builds don't open it.
- **The editor: the orthophoto is on ~ again, the power lines are on F8, F10 and F11 are free, and the window has its own
  buttons.** ~ turns the orthophoto on and off (Ctrl+Shift+~, downloading first, is unchanged), the field of work of the power
  lines is F8 where it was Ctrl+Shift+F7, and the keys of "Quit" (F10) and "Leave the editor" (F11) are gone: the two
  commands stay in the menus. At the right end of the menu bar are the buttons of a window: minimise, the whole screen
  of the monitor (and back to the window it was), and close, which asks about the changes that aren't saved first and
  closes at once without them. Shift+F11 (drive the nearest vehicle) is unchanged, so is F10 outside the editor. Notices:
  everyone who uses the editor (the keys moved). Needs: nothing.
- **The export of the scene and the saves of the editor write what was lost or changed in them** (#1366). In the
  `_export` files `departuredelay` came out as `nan`, so the event waited for the departure of the train, the rate and
  the extra move of a `switch` event and the question of a `whois` event were left out, and the places of memory cells,
  launchers and `putvalues` events were rounded by up to half a metre. In both, a model with a missing file became
  `none`, the events a track gets by its name were written with it, once more by each save, a value with a semicolon of
  a point of the train protection was cut there when it was read back, and the ends of the wires were rounded by
  centimetres (#1365). The conversion of the old catenary finds the power sources whatever the case of their names
  (#1365). Notices: scenery authors. Needs: export anew the `_export` files; in scenery files saved by the editor look
  for models `none` and for events `<track>:event1` and the like written at their own track.
- **A track named `name@section` keeps the last letter of its name** (#1366). Events and switches which name it find it
  now, and the editor writes it whole. Notices: scenery authors. Needs: nothing, unless the scenery names such a track
  without that letter, or was saved by the editor so.
- **Fixed: catenary chains lost their fittings in the editor** (#1365). A chain joined, cut or moved to another file
  keeps its disconnectors, section insulators and connections. Notices: authors of the new catenary. Needs: nothing.
- **The catenary goes up and down with the tracks edited.** Poles, gantries, pull-offs and anchorings follow the height of
  the rails under them once the change of the tracks is over, and Ctrl+Z on the tracks brings them back. What stands over
  many tracks goes as a whole, by the track which rose the most; where the tracks went apart, the Catenary tab lists it.
  Moving a track sideways doesn't move the poles. Can be turned off by "The catenary follows the tracks edited" in the
  Catenary tab and with the terrain of the tracks. Notices: authors of the new catenary. Needs: nothing.
- **A catenary file typed in another case is the file the scenery has already** (#1467), also with other slashes or
  with `./`: in "Target file" of a chain moved and in "Catenary file" of new poles. `NET.txt` beside `net.txt` counted
  as a second file, and on Windows the save wrote one over the other, so the entries of one of them were lost.
  Notices: authors of the new catenary. Needs: nothing.
- **A `terrain.yaml` which couldn't be read whole isn't written over** (#1360), also when only its file of the patches
  is missing. The editor says so as it opens and saves the scenery without the terrain; the changes of the terrain count
  as not saved. Before, the next save of a changed terrain put a nearly empty description over the file. Notices:
  authors with a damaged file. Needs: repair the file and load the scenery again. With the file moved away the terrain
  is saved anew, without the layers, waters, embankments and grass described in it, and a `patches.txt` left there is
  kept.
- **The ground of templates and removed layers is right after a save** (#1360). The triangles of a template placed
  didn't show in the next session, and those of one removed came back. The terrain is no longer shaped to roads removed,
  and a field given back leaves no ruts. Notices: scenery authors. Needs: where the ground is wrong already, delete
  `<scenery>.unbounded.sbt` and `<scenery>.sbt` once; the next load, longer than usual, makes the file again.
- **A balise group which only announces something isn't given the authority of the signal ahead when it is moved in the
  editor** (#1358). A group of a crossing warning disc isn't bound to a main signal, and a stop marker stays one after a
  change in its panel. The SHP points are placed at both signals of a track, one for each direction. The list of the
  last check checks a point anew once it is changed, or the change is undone or redone. Notices: authors of the ETCS and
  the SHP. Needs: nothing; groups moved and stop markers changed before are worth a look.
- **A value typed for one signal no longer goes to another** (#1358), and a signal moved beside a track of a template or
  of a locked layer keeps the track which reads it. Notices: scenery authors. Needs: nothing.
- **The bridges put in from the map leave out the roads removed in the editor** (#1492), also those whose laying was undone
  with [Ctrl]+[Z]. A bridge could take its place, height and width from such a road. Notices: scenery authors who use
  GeoTools. Needs: nothing.
- **The forest data asked for TreeGenX are used** (#1360), also by the menu and with the window closed, and the trees go
  where they were asked for. Notices: whoever plants by the forest data. Needs: nothing.
- **The number and the km of a switch can be cleared, and new or copied switch templates get a name of their own**
  (#1359). With two of one name "Place this switch" laid the first. Notices: scenery authors. Needs: nothing.
- **One undo takes back a turntable placed, and one a track led to it** (#1359). The tools work with the history of
  changes full, at 200 steps (#1358, #1469): a line laid anew with its crossovers or a slip of another template isn't
  taken back at once, a signal moved by its handles takes its indicators along, and new track is fitted to the terrain.
  Laying track then drops up to 12 of the oldest steps at once. **Discard in the Models window goes back to the last
  save** (#1358), not to the opening of the model, and the level a part glows below follows a slow drag. Notices: editor
  users. Needs: nothing.
- **The origin of the scenery set in the editor counts at once** (#1359) for the maps, the parcels, the forest data and
  the live weather, without a new load. Notices: scenery authors. Needs: nothing.
- **The fouling points around the camera follow the camera** (#1359), and the list stays while a click on a row flies
  there. A point of the km clicked in the list is the one edited, Enter in the search of Open scenery opens the one
  found, and an error of the minimap goes away with the next tile (both #1358). Notices: editor users. Needs: nothing.
- **A part of a model renamed keeps the parts under it** (#1358) whatever the case their parent is written in, and a
  narrow cone of a light is saved as it is. Notices: authors of models. Needs: nothing.
- **Deleting or changing things in the editor no longer closes the game later on** (#1394): a signal shown on the map,
  structures under a track after undo and redo, models selected together, or a span of the catenary above a raised
  pantograph. Nothing stays selected after leaving the editor. An animation started by an event stops when a power pole
  is changed. Notices: authors who use the editor. Needs: nothing.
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
- **Fixed: a disconnector stayed on the list and in the file after its pole was removed.** The disconnectors standing on the pole, or joined to
  the wires at its suspension, go with it, and Ctrl+Z brings all of it back at once. One which only stands there stays while another
  cantilever of the pole does. Notices: scenery authors of the new catenary. Needs: nothing.
- **C (continue the chain) keeps the pages of the gantries and semi-gantries open** rather than going over to the poles. Notices: scenery
  authors of the new catenary. Needs: nothing.
- **The catenary editor writes entries the current release can't read** (#1050), only where their features are used: in a
  suspension `number`, `sign2`, `foundation_lift`; in an anchor `file`, `shift`, `number`, `foundation_lift`, `safety`; in a
  gantry `reversed`, `number`, the beam `none`. The release logs an error for them. A catenary saved without these features is
  read by it as before. Notices: authors who give such a scenery to players of the release. Needs: the next release.
- **"Span colours by the circuit" has a colour for each feeder of a substation** (#1465). All that one substation
  fed was in one colour, so the two sides of an open disconnector between its feeders looked connected. A section up to the busbars of the
  substations and the cabins has the colour of the feeder its current comes in by now, as on the sectioning diagrams. Notices:
  authors of catenary. Needs: nothing.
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
| scenery `junction`: `signs`, `lights <green [s]>` | What stands beside the roads of a junction of three or four. `signs`: the signs of the right of way (`models/znaki`: D-1, A-7, B-20) as the `priority` of each arm says. `lights`: traffic lights too, their model made by the game, with a fixed program worked out of the layout: the roads facing each other are green together; where more than one lane leads in, a mast with an arm over the road has a head over each lane, and a lane whose `turns` are `l` has lights with an arrow and, against traffic from the opposite side, a phase of its own. The program goes by the clock of the scenario. Between 22 and 6 the yellow lights flash instead and the `priority` of the arms counts. The AI drivers know of the lights 250 m ahead, stop at red, and at yellow when they can; one too close to stop drives on alone, and the crossing traffic waits for it, also where a loaded game finds it before a red light. A car which stops more than 0.75 m past the line drives on. They brake for the signs and the lights as for a closed level crossing, to stop 2 to 6 m short of the line; with the program running the `priority` of the arms is only for the signs. At an arm with `priority <arm> stop` of a junction with either word a car stands for a second; without them it drives on as soon as it has halted, as before. The road tool of the editor sets either on the junctions it makes, and gives the last 40 m of the roads which it attaches to a junction a speed limit of 30 km/h, unless theirs is lower; a piece which gains or loses lanes can't be cut and gets it all the way. | Optional; a junction without them looks and works as before. | feat/road-junction-lights |
| eu07.ini `physics.bufferstops auto\|marked\|off` | Whether the models of the stops at the free ends make them stops too (`auto`), only the marked ends are (`marked`, the default), or none (`off`). | Optional. | feat/buffer-stops |
| `.fiz` WiperList `Drive=Pneumatic`, `MinPress=<bar>` | A wiper switched off stops where it is instead of going back to park, a new speed applies at once, and the wipers work on the air of the main reservoir above `MinPress` (default 0) instead of the battery. The pressure is only an on/off threshold: the wipers take no air from the reservoir and stroke at full speed at any pressure above `MinPress` (the air they use is not modelled, as for the doors and the pantographs). | Vehicles with pneumatic wipers (SM31, SM42, SM48/TEM2, GE#545). | feat/pneumatic-wipers |
| `.fiz` WiperList `Control=Single` | Each of the first four wipers has its own switch (a valve or a knob) going through the rows of WiperList; a row with a mask other than 0 runs it, from either cab. Commands `wiper1switchincrease` .. `wiper4switchdecrease`, cab `wiper1_sw:` .. `wiper4_sw:`. Wipers 5 and up stay on the common switch (`wiperswitchincrease` / `wiperswitchdecrease`, `wipers_sw:`), counted from the active cab. Without `Control=Single` the `wiperN` commands move the common switch. The `N` of `wiperN` in the cab labels and the commands numbers the wipers of the model, not of the cab: the second cab of a two-cab vehicle binds the numbers of its own wipers. | Same. | feat/pneumatic-wipers |
| `.mmd` cab `wiper1cutoff_sw:` .. `wiper4cutoff_sw:`, commands `wiper1cutofftoggle` .. | A valve (or an isolating switch) that cuts one wiper off its drive, electric or pneumatic. A wiper cut off stops where it is; switched off or without the battery, an electric wiper still goes back to park. | 401Da and the like. | feat/pneumatic-wipers |
| `.mmd` cab `wiper1drive:` .. `wiper4drive:`, commands `wiper1handle` .. , `.fiz` WiperList `ManualTime=<s>` (default 1; zero or less is ignored) | The handle on the drive turns with the wiper; held, it moves a pneumatic wiper its air doesn't drive out and back, one stroke in `ManualTime`, and ends the stroke when let go. No keys are bound by default. | SM42 (`mech_wyc_raczka01..04`). | feat/pneumatic-wipers |
| `.fiz` WiperList `CabWipers=<n>` | For a vehicle with a cab at each end and n wipers at the glass of each, the first n at the front cab and the next n at the rear one: the channels of the wiper masks of the glasses follow the wipers of the cab the crew is in, in their order in both cabs (R the first wiper of the cab, G the second ..), so both cabs of one cab model take one mask; the channels past n follow nothing. The masks are read in the occupied cab whichever cab is activated, so a glass no longer wipes after the wipers of the other end. Without the key, or with n at least the number of the wipers (one cab), the channels follow the wipers counted from the end of the activated cab, as before (R the last wiper in the rear cab). | ST43 (`CabWipers=2`; `dynamic/pkp/st43_v1/szyby_wipermask.tga`: the right glass R, the left G). | feat/wiper-mask-per-cab |
| `.mmd` cab `drag: <up\|down\|left\|right>` in `wiper1drive:` .. `wiper4drive:`, commands `wiper1handleset` .. `wiper4handleset` | The handle is dragged with the mouse instead of held: a pneumatic wiper its air doesn't drive follows it to any position between park and the far end, one stroke in `ManualTime` at the most, and stays where the handle is let go. Without `drag:` the handle works as before. | ST43 (`raczka_wycieraczki_1..4`). | feat/wiper-drive-handle-drag |
| model `<prefix>N_guma` (`animwiperprefix:`), a child of the arm `<prefix>N_p1`, or of the blade `<prefix>N_p3` of a blade kept parallel | The rubber of the blade of each wiper. The masks of the wipers of the glasses of the occupied cab are then worked out from where the rubbers go, seen from the place of the driver, into textures of their own (on a thread of their own, once when the cab is taken and again when the driver moves in it, kept while the cab isn't seen), and the rain, the insects, the snow and the water on the glass read them in place of the texture of the mask. Channels without a rubber, and vehicles without them, read the texture of the mask as before. The materials of the glasses are shared: while the cab is seen, another vehicle drawn with the same glass material (a second unit of the type seen through the window) reads the same mask, laid out for the uvs of this cab. A mask from the rubbers needs each texel of the uvs of a glass material to belong to one glass: two glasses sharing uvs in one model get the places of only one of them. Each rubber wipes only the glass it falls on first thrown straight along the axis of its arm (a glass facing that axis, under 60 degrees from it): the side glasses and the glasses of the other end of a cab with wipers at both ends (the SP32) are not wiped by it, and seen from the eye the blade is only past the glass. When the weather changes the materials of the cab or their shaders (a glass with a windscreen shader only under `rain:`), the glasses are found again from the materials the cab has then, so the masks go into the glasses which have a mask of the wipers in that weather, in its unit. | Optional: a rubber submodel for each wiper in the model of a vehicle, e.g. the ST43. The materials of its glasses keep their `texture_wipermask` entry and its texture: a windscreen shader draws the glass only with it, and only glasses whose material has one get the masks of the rubbers (a small empty texture will do once all its wipers have rubbers). Both ways stay: vehicles whose masks are only in textures read them as before until they are given rubbers. | feat/wiper-rubber-masks |
| `.fiz` WiperList `ReducerMax=<bar>`, `.mmd` cab `wiper1reducer:` .. `wiper4reducer:` (optionally with `drag:`), commands `wiper1reducerincrease` .. `wiper4reducerincrease`, `wiper1reducerdecrease` .. `wiper4reducerdecrease`, `wiper1reducerset` .. `wiper4reducerset` | Each pneumatic wiper works on the air of a reducer valve of its own, whose knob sets its outlet from 0 to `ReducerMax` (never above the main reservoir); the knobs start fully open. Closed a knob shuts the air off; its whole turn spans the pressures the wiper works at, from the least that moves it (a tenth of the range over `MinPress`) to the full outlet. The speed follows the pressure over `MinPress`: the strokes of the rows at the full outlet, twice as long at half the pressure over `MinPress`, and so on; below a tenth of that range the wiper stands where it is, as with the air gone. A knob turns while held (closed to open in 3 s) or is dragged with `drag:`. The switches of the wipers still switch them. Without `ReducerMax`, or with `ReducerMax` not above `MinPress`, the pressure stays an on/off threshold, as before. Snapshot keys `wiperreducer1` .. `wiperreducer4`. | ST43 (`MinPress=1.5 ReducerMax=5`, `pokretlo_reduktora_1..4`). | feat/wiper-pressure-regulator |
| `.fiz` WiperList `Control=Groups` with `Groups=<n>,<n>,...` | The wipers go in groups, each with a switch of its own and, with `ReducerMax`, a reducer of its own: `Groups` gives the switch (1 .. 4) of each wiper in their order, so `Groups=1,1,2,2` gives two desks working two wipers each. The switch of a group is moved by `wiperNswitchincrease` / `wiperNswitchdecrease` (cab `wiperN_sw:`) and its reducer is `wiperNreducer:`, N the number of the group. A wiper not listed, or listed with a number outside 1 .. 4 or not a number, goes by the common switch and a reducer open fully, and the log says so (`Bad fiz: WiperList Groups entry ...`). Without `Control=Groups` nothing changes. | SP32 (two desks, four pneumatic wipers). | feat/wiper-groups |
| `.fiz` WiperList `Angle1` .. `Angle4`, `.mmd` `animwipers: <arm>[\|<arm2>[\|<blade>]] ...` | The sweep of each wiper as given instead of every other one turned the other way; the parts of the wipers by their names in the model instead of `animwiperprefix:`. `animwipers:` needs one entry for each wiper the model animates (their count in `animations:`); with fewer, the next keyword is read as a part name. | SM42 (`wycieraczka01..04`). | feat/pneumatic-wipers |
| load model: submodels `ciagly_00`, `ciagly_01`, ... and `ciagly_00_daleko`, ..., load name ending in `_<metres>` | A load longer than one wagon (long welded rails), laid along the coupled wagons carrying the same load and bending with the track; each wagon draws the pieces lying over it. The number at the end of the load name is the length of a bundle, without it one bundle covers the row. How the pieces are to be modelled is in `vehicle/continuousload.h`. | A rail model and the wagons carrying it (Rs). | #1034 |
| `.mmd` cab `blind: { <submodel> <axis> <length> manual }`, `blind: { <submodel> <axis> <length> cord <submodel> }`, both with `grip <submodel>` and `state <0..1>` after them, commands `blindset`, `blindroll` | A roller blind dragged with the mouse to any position, and rolled up by hand or for as long as its cord is held. The model moves along its axis and is cut at the roller, not scaled; see "Blinds" in `docs/vehicle-mmd.md`. Each vehicle keeps the positions, and a snapshot those of the vehicle of the player. An older version skips the entry and shows the blind all the way down. | Models of the cabs with the blind (and its cord and grip) as submodels, and their `.mmd`. | #1714 |
| `.mmd` sounds `wiperair:` | Looped while the air moves a pneumatic wiper. | Sound files for the vehicles above. | feat/pneumatic-wipers |
| `data/smokesource_*.txt` `max_particles: <n>` | The most particles one source of the smoke has at a time, 500 without the key or with a number under 1, and 8192 at most, times `gfx.smoke.fidelity`. A source which gives off more than its cap replaces its oldest ones, so a dense or a long lived smoke needs a higher cap; the particles cost time. | The templates of such smoke. | #1489 |
| `.mmd` `internaldata:` `destinationsigntype: electronic\|printed` | The kind of the destination sign. An `electronic` one is blank without power and on a carriage left without an engine; a `printed` one shows its destination all the time, also when it is lit from behind and the light is off. Without the key a sign is electronic if its submodel gives light. Any other word is reported in `errors.txt`. | Vehicles with a printed sign lit from behind. | #1490 |
| `<name>.lesson.json` beside `<name>.scn` | A lesson of driving in the cab, see Cab controls. What a step and the end can have is in `application/drivinglesson.h`, the names in the file in `drivinglesson.cpp`. | Missions which are to teach. | #1456 |
| eu07.ini `sound.*` | The OpenAL Soft options, each defaulting to what the simulator did before. | Optional. | #404 |
| `.fiz` Power `GensetHeating=Yes`, AI `GensetTakeover=Yes` | Vehicles with `GensetPower` only, each key for itself: the heating and the high voltage line load the genset (see Physics and scenery); the AI takes the genset by itself where the wire gives no voltage, and goes back (see AI). | Gama 111Ed (`docs/gama111ed_v1/gama111ed.fiz`). | #1484 |
| `.fiz` Engine `TractionCutSpeed`, `TractionCutReset` (km/h), `TractionCutZero=Yes`; `ShuntVmax` (km/h), `ShuntForceRatio` (0..1, default 1); Power `GensetVmax` (km/h) | Induction motor drives (`EngineType=ElectricInductionMotor`) only: over these speeds there is no traction, while the electrodynamic brake works as before. The three thresholds don't depend on each other. `TractionCutSpeed` always holds; the traction comes back under `TractionCutReset` (without it, under `TractionCutSpeed`), with `TractionCutZero=Yes` only once no power was asked for under that speed with the line breaker closed, braking or not. `ShuntVmax` gives the drive a shunting mode, set by the switch of the motor overload relay threshold (`maxcurrent_sw:`) along the train, with the share `ShuntForceRatio` of the force. `GensetVmax` holds with the traction selector on the genset (`GensetPower`). The force falls and comes back at the rate of the drive. | Gama 111Ed (`GensetVmax=40`, `docs/gama111ed-physics.md`). Meant for the BR 189 and the Dragon too, whose numbers come with their own files. | #1484 |
| `.fiz` `MainGenerator:`, `TractionMotor:`, `MotorGroups:`, `FieldRegulator:`, `FieldRheostat:` ... `END-FRH`, `LoadSchedule:` ... `END-LSCH`, `FieldWeakening:`, `EmergencyContactor:` | The main circuit of a diesel-electric of its own parts, see Physics and scenery. `FieldWeakening:` `ReturnCurrent` (default 0.85 of `DropCurrent`) is the current under which a stage taken out by the current may come in again. | `dynamic/pkp/st43_v1/st43-272.fiz`, `st43-r004.fiz` take `docs/st43_v1/st43.fiz`; the `.mmd` take its `hvcurrent1:`. | #768 |
| `.fiz` Brake `RapidOnSpeed`, `RapidOffSpeed` (km/h) | The rapid step of an `LSt` valve (only `BrakeValve=LSt`) comes in over the first speed and stays until the speed falls under the second; without them, at 55 km/h either way as before. | The ST43 (60 and 50). | #768 |
| `.fiz` `Alternator:`, `AlternatorLimit:` ... `END-ALT`, FieldRegulator `Plates`, `SpeedBand`, `CurrentLimit`, `BoostProtection`, FieldWeakening `OnVoltage`, `OffVoltage`, `StageDelay`, `OffDelay` | The main circuit of a diesel-electric on an alternator with a rectifier, see Physics and scenery and `docs/sp32-physics.md`. | `dynamic/pkp/sp32_v1` takes `docs/sp32_v1/sp32.fiz`. | #780 |
| `.fiz` `RheostaticBrake:` `Resistance`, `FieldCurrent`, `CurrentLimit`, `SwitchDelay`, `FanVoltage` | The rheostatic brake of the SP32's main circuit (`Alternator:`), see Physics and scenery and `docs/sp32-physics.md`. Without it the lever brake of `EDBrake=Lever` as before. | `dynamic/pkp/sp32_v1` takes `docs/sp32_v1/sp32.fiz`. | #1038 |
| `.fiz` Engine `GovernorDroop`, `GovernorDeadBand`, `AuxiliaryCubicPower`, `AuxiliaryQuadraticPower`, `CompressorShaftPower`, `CompressorIdleShare`; `DieselFillSteps:` ... `END-DFS`, `DieselPartLoad: Fill1=...` ... `END-DPL` | With `DieselTorqueModel=Yes`: a centrifugal governor with a droop in place of the PI one, for each position the revolutions it holds with no load and the stop of its rack; the moment and the fuel of the engine at its part fills; the fans, gears and compressor the engine drives. | The SM41. | #773 |
| `.fiz` `Exciter:`, `ExciterMagnetisation:` ... `END-EXM`, `PileRegulator:`, `TachoGenerator:` ... `END-TG`, `ExcitationSteps:` ... `END-EXS`, `FieldShunting:`, `GeneratorMagnetisation:` ... `END-GM`, `GeneratorIronLoss:` ... `END-GIL`; `MainGenerator:` `ArmatureReactionSq`, `WindingsFollowArmature`, `ShuntWindingRes`, `ShuntOpenRes`, `SeriesWindingRes`, `HeatRes`; `TractionMotor:` `FroelichSlope`, `FroelichBend`, `FluxResidual`, `FieldTempRise`; `MotorGroups:` `ByBogie`, `FieldShuntRes`, `LeadRes`, `BridgeRes`, `BridgeCurrent`, `BridgeDelay`, `BlowersSpeed`, `OneGroupRack` | The main circuit of a diesel-electric excited by an exciter with a carbon-pile regulator, see Physics and scenery and `docs/sm41-physics.md`. | `dynamic/pkp/sm41_v1/sm41-111.fiz`, `sm41-126.fiz`, `sm41-164.fiz` take `docs/sm41_v1/sm41.fiz`; their `.mmd` take its `hvcurrent:`. | #773 |
| `.fiz` `DEMotor:` (the keys of `TractionMotor:`, `FieldShare1`..`4`), `DEGenUIShunt:` ... `END-DGUS`; Engine `ShuntButtonFirst`, `ShuntButtonLast`, `SecurityEngineIdle=Yes`; Security `AwareSystem=Passive` | With `DEGenUI:` the generator's balance takes the traction motor by its magnetisation curve instead of `MotorParamTable`, and the generator its characteristic with the field shunted; the driver's button of the shunting works on its positions only, the current relay of `ShuntCurrentBlock` taking the field back; a vigilance device held pressed, braking `AwareDelay` after it is let go out of neutral; the engine idling while the security system brakes. See `docs/sm42-physics.md`. | `dynamic/pkp/sm42_v1` takes `docs/sm42_v1/sm42.fiz` (keeping its `BuffCoupl.` line and the mass of `6da.fiz`), after a build with it is out; the `.mmd` need no change. | #1157 |
| `.fiz` Engine `DEExcitation:`, `DEExcitationSettings:` ... `END-DXS`, `DEMotors:`, `Cooling:`, `CoolingModel=HeatBalance`; Engine `RelayType=4`, `ShuntResistanceOn/Off/Delay`, `PressureSwitchOff/On/Excitation`, `OilExcitationPressure`, `LoadShedding*Temperature`, `EngineOverspeedRpm`, `Starter*`, `Cranking*`, `OwnNeedsCubicPower`, `OwnNeedsLinearPower`, `OwnNeedsCompressorPower`, `OwnNeedsCompressorLightShare`; Polach `SpeedMuA/B/C`; `.mmd` `emergencyexcitation_sw:`, `coolingauto_sw:`, `watershutters_sw:`, `oilshutters_sw:`, `radiatorfan_sw:`, `i-loadoff:` | The ST44 (M62) by its book: the generator excited by the amplistat, a branch of the circuit and a current for each motor on its own wheelset, field shunting by U/I of the generator (about 38 and 54-57 km/h on position 15 instead of fixed speeds), slip relays that take the excitation off at the limit of adhesion, the pressure switch of the brake pipe taking the excitation under 3.0 bar (back over 4.5), the load taken off over 93 degrees of the water or 73 of the oil, the engine started by the generator on the battery for about 12 s, the radiators by the heat balance and, with the automatic control off, by hand from the desk. On position 15 the force is 7 and 16 % under the present file's at 12 and 16 km/h, within 6 % of it from 20 km/h up, and within 3 % of the book's fig. 1-2 from 20 km/h up (docs/st44-physics.md). With `PressureSwitchOff/On` on a vehicle that also watches its brake cylinders, the hysteresis holds only the pipe's own trip, not one by the cylinders. In `Cooling:` a radiator with no air through it (`NaturalFlow=0`, the fan and the vehicle standing) or with no conductance gives no heat. `AmplistatMin` over `AmplistatMax` is logged and both take their defaults (0.5 and 8.5). Without `DEExcitation:` with `SelectiveExcitation=Yes`, `DEMotors:`, `DieselTorqueModel=Yes` and `DEExcitationSettings:` up to the last position all together, the log says what is missing and the vehicle runs as before. A build without these keys drives the new file by `WWList`, `MotorParamTable` and the relay speeds. | `dynamic/pkp/st44_v2/st44.fiz.inc` and `st44.mmd.inc` (the files of `docs/st44_v2/`), after a build with it is out; `lang/*.po` for the five new switches. | #769 |
| `.fiz` Engine `EDInverterLoss=Proportional` (default `Off`) | With inverters out (`InvNo`), the electrodynamic brake goes on with the working ones, each with its share of the force and the power, and the air makes up the rest where it is blended. `Off`, as before: one inverter out takes the brake off the whole vehicle. | Vehicles with an inverter of its own for each motor or bogie. `dynamic/pkp/e6act_v2/e6acta.fiz.inc`, which the seven `.fiz` of that folder include, takes `docs/dragon/e6act.fiz` (keeping its own `Load:`, `ffList:` and `LightsList:`), after a build with the key is out; the `.mmd` need no change. The SVN has no E6MST: a vehicle made for it takes `docs/dragon/e6mst.fiz`, after a build with the key is out. | #1482 |
| `.fiz` `EDFList:` (km/h, kN) ... `END-EDF` | The most force of the electrodynamic brake of an induction motor drive by the speed, in straight lines between the rows and level past them. `Fh` and `Ph` still limit it. | Vehicles whose curve isn't a force and a power. The SVN has no E6MST: a vehicle made for it takes `docs/dragon/e6mst.fiz`, after a build with the key is out. | #1482 |
| `.fiz` Engine `EDLimitPN` (kN), Brake `UBB1`..`UBB3` with 64 | A universal brake button with 64 switches a limit of the electrodynamic brake of the whole vehicle over at each press; off at the start (assumed). A braking asking for more than the limit gets the limit, a lighter one is as without it, with inverters out too. The cylinders of a locomotive braked by its brake pipe stay empty with it; where the braking of the whole consist is blended (the EMUs, and the lever of the electrodynamic brake), the air makes up what is asked for over the limit. It works in the vehicle with the driver, a second locomotive in multiple keeps its own. Give 64 a button of its own: the AI presses the buttons with 2, 4 or 8 for the brake pipe, and would switch the limit over with each such press. | 102 kN in the E6MST. The SVN has no E6MST: a vehicle made for it takes `docs/dragon/e6mst.fiz`, after a build with the key is out. Its `.mmd` needs `universalbrake3_bt:` for the button. | #1482 |
| `.fiz` Engine `EDEmergencyOff` (bar of the brake pipe) | Under this pressure of the brake pipe the electrodynamic brake is off and the cylinders fill in full, for vehicles whose emergency braking goes by the air alone. It has to be under the pressure of a full service braking. | `dynamic/pkp/e6act_v2/e6acta.fiz.inc`, as for `EDInverterLoss`. The SVN has no E6MST: a vehicle made for it takes `docs/dragon/e6mst.fiz`, after a build with the key is out. | #1482 |
| `.fiz` `PvsU:` (V of the line, share of the power from 0 to 1) ... `END-PVU` | The most power of the traction (`Pmax`, `PmaxList:`) by the voltage of the line, in straight lines between the rows and level past them; `Imax` still limits it. The power follows the voltage in about a second, so that it stays steady on a weak supply. Nothing changes on the genset of a dual-mode vehicle or in electrodynamic braking. | Vehicles with the curve in their manual. The SVN has no E6MST: a vehicle made for it takes `docs/dragon/e6mst.fiz`, after a build with the key is out. | #1482 |
| `.fiz` Cntrl `OMPAuto` (bar), `BPFillRate` (bar/s) | Only with `BrakeHandle=MHZ_K5P`: the overcharge the handle lets in by itself when it is back at 4.9 bar after a braking, falling by `OPD`, or by 0.03 bar/s in the next braking (0.2 bar in up to 7 s); and how fast the pressure it sets rises in a release. The overcharge comes within that of the button or the filling stroke, not over it. | 0.2 bar and 0.28 bar/s in the E6MST. The SVN has no E6MST: a vehicle made for it takes `docs/dragon/e6mst.fiz`, after a build with the key is out. | #1482 |
| `.fiz` Brake `MinCP2` (bar) | Under this pressure of the main reservoir a second compressor, the same as the first, works with it until the governor stops both. | Vehicles with two compressors. The SVN has no E6MST: a vehicle made for it takes `docs/dragon/e6mst.fiz`, after a build with the key is out. | #1482 |
| `.fiz` `LocalBrakeTraxx=Yes` and `SplitEDPneumaticBrake=Yes` together | The AI brakes a light engine with the independent brake, by the air, as much as it asks for. Before, its independent brake did nothing where a vehicle had both keys. The driver's handle keeps its three positions, and a vehicle with one of the keys is as before. | `dynamic/pkp/e6act_v2/e6acta.fiz.inc`, as for `EDInverterLoss`: no vehicle of the SVN has both keys without it. | #1482 |
| `.fiz` Param `AutoSand=No` (default `Yes`) | Slipping wheels of an induction motor drive get no sand by themselves, only from the driver: by the button, or from the AI, whose sand stays on until it takes it off. Sanding by itself restored from a game saved before the key goes on until the driver presses the button and lets it go. Without the key the drive takes the sand off as soon as the wheels grip, as before. The vehicle needs `Circuit:` `ImaxHi` over 4/3 of its highest current, or the AI sands all the time under power. | Vehicles whose sanders don't work by themselves. The SVN has no E6MST: a vehicle made for it takes `docs/dragon/e6mst.fiz`, after a build with the key is out. | #1482 |
| model submodels `highbeam11_*`, `highbeam21_*` (`_on`, `_off`, `_xon`) | The upper high beam, front and rear. With a high beam position of the `DimmerList` it is lit when the upper headlamp is switched on, and `headlamp11` / `headlamp21` goes dark then, as the lower headlamps do; a vehicle without it keeps the upper headlamp lit. The model needs the upper headlamp too. | EMUs with an upper high beam (Impuls). | #1099 |
| model submodels `highbeamXX_xon` | The high beam dimmed (`yes yes no` in the `DimmerList`), shown instead of `highbeamXX_on`, which stays when there is no `_xon`. Before, a model with both showed `_xon` with the high beams at full light as well; no vehicle in the SVN has one. | Vehicles with dimmed high beams. | #1099 |
| `.fiz` Cntrl `UniCtrlEmergency` (`BrakePipe` or `Blending`), with `EIMCtrlType=3` | The first row of the `UCList` is an emergency brake position: all of the braking at once. `BrakePipe` vents the brake pipe. `Blending` (only driven from a vehicle with `EngineType=ElectricInductionMotor`, elsewhere taken as `BrakePipe`, with a line in the log if the vehicle has another engine) leaves it charged, and the blended brakes of the consist give the most friction braking at the load, over `MED_amax`, without the motors unless `abed` is set. With no position without power above it, or with another `EIMCtrlType`, the key is ignored, with a line in the log. The AI stays above it when it brakes with the controller (`IntegratedLocBrake=Yes`) and when it takes the power off, of a diesel or from a car without an engine; it doesn't drive an electric vehicle with `EIMCtrlType=3`, as before. Nothing changes without the key, `EIMCtrlMainEmergency` of the Elf's controller included. See `docs/ed74-physics.md`. | The ED74 (`docs/ed74_v1`), when there is a model of it. | #1479 |
| `.fiz` Engine `TrainPmax` (kW, default 0: no limit) | The most power the vehicles with induction motors coupled in multiple take from the line together, their auxiliaries among it, shared by the power of their working inverters. A vehicle on its genset is outside it. See `docs/ed74-physics.md`. | The ED74: `4000`. | #1479 |
| `.scn` `node ... road`: `busbay <side>:<at>:<start>:<length>:<end>:<depth>:<gap>:<shelter>[:nostop]` | A bay for the buses beside the road, can be repeated, see `world/RoadBusBay.h`. The editor writes it. | None. | |
| `.scn` `node ... road`: `bridge ...` | A bridge carrying the road, can be repeated, see `world/RoadBridge.h`. The editor writes it. | None. | |
| `.fiz` `Param.` `PublicTransport=Yes/No` | Whether the AI driver of a road vehicle stops in the bays for the buses. Without it: yes for one with room for 15 passengers or more. | The buses, where the number of passengers doesn't tell. | |
| `.fiz` Engine `PhRes` (kW), `RecupOff=Yes`, `RecupVMax` (V) | The power of the braking resistors of induction motors apart from `Ph`, no recuperation, and the voltage up to which the line takes the energy, see Physics and scenery. | BR 189, and other vehicles whose resistors are weaker than their recuperation. | #1481 |
| `.fiz` Engine `ResistorFansByCurrent=Yes`; Param `MredWeight=No` | The fans of the braking resistors by the current of the resistors over `Imaxrpc`; the rotating masses left out of the weight. | BR 189. | #1481 |
| `.fiz` `EimEDLevel:` `G`, `P`, `R` (kN) | The most force of the electrodynamic brake of induction motors by the setting of the delays; a setting without its key has `Fh`. | BR 189 (125, 125, 150). | #1481 |
| `.fiz` Engine `LineCurrentLimit`, `LineCurrentLimitMin`, `LineCurrentReserve` (A) | The highest and the lowest setting of the limit of the line current, and what of it the auxiliaries take over `I0`. | BR 189, E6ACT. | #1481 |
| `.fiz` `SupplySystem1:` .. `SupplySystem4:` `Volt`, `MinV`, `MaxVoltage` (needed), `TripVoltage`, `Pmax`, `Imax`, `I0`, `Uzmax`, `Uzh`, `Ph`, `PhRes`, `RecupOff`, `RecupVMax`, `LineCurrentReserve`, `Delta=Yes`; Power `TripVoltage` (V) | The supply systems of a vehicle with induction motors, each with what differs from `Power:` and `Engine:`; a key left out keeps their value, except `TripVoltage` and `RecupVMax`, which follow the `MaxVoltage` of the system. | BR 189, E6MST and other multi-system vehicles. | #1481 |
| `.fiz` Blending `EdFadeRate` (m/s3), `EdFadeDelay` (s) | The deceleration the ED brake hands over to the EP one in a second, under the `Vh1` of the unit, and how long before it the EP brake starts. Read from the vehicle driven from. Without `EdFadeRate` (0) the ED brake fades with the speed as before. Ignored, with a line in the log, with `SplitEDPneumaticBrake=Yes`. | Each EMU by its own documentation: 36WEa, ED74. | #1480 |
| `.fiz` Cntrl `LocBrakeFillSpeed`, `LocBrakeReleaseSpeed` | How fast an `FD1` valve fills and releases the cylinders, multipliers. Without them 3.5 both ways with `Type=ezt` and 1 for the other vehicles, as before. | The EN57ALc: with `Type=ezt` its cylinders fill and release far too fast, and the only way to slow them was `Type=dmu`, which changes how the alerter works. | #1723 |
| `.fiz` Blending `MED_EPVC_Time` (s) | How long the force of the EP brake stays corrected by the speed (`MED_EPVC=Yes`) once the ED brake is gone. 0: only while the ED brake works; negative: without an end. Without it 7 s, as before. Read from each vehicle. | The EN57ALc: 0. | #1723 |
| `.fiz` Blending `MED_DelayEachBraking` | `MED_FirstDelayED` before the ED brake at every braking. Without it, as before, the first braking after loading and one after coasting have no delay. Read from the vehicle with the driver. | The EN57ALc: `Yes`. | #1723 |
| `.fiz` Engine `ForceRiseTime`, `ForceFallTime` (s) | How long the traction of induction motors takes from none to all of it, and back. Without them about a second, as before. The electrodynamic brake keeps its rate, coming in and let go. | The EN57ALc: `ForceRiseTime=3`. | #1723 |
| `.fiz` Engine `EDLosses=Yes` (default `No`) | The losses of the gear, the motors and the converter taken off the energy the ED brake of induction motors gives back, `Fh` and `Ph` on the wheels. | 36WEa. | #1480 |
| `.fiz` Cntrl `HoldingSpeed` (km/h), `HoldingRelease` | The speed the holding brake of a unit with induction motors comes in under (0.5; it's off over twice of it), and how many times the pull of the grade its motors have to give before it lets go (0: it doesn't wait for them); the train is all the vehicles coupled, the hauled ones too. Read from the vehicle driven from. | Each EMU by its own documentation: 36WEa, ED74. | #1480 |
| `.fiz` Brake `HaulSupply`; `SuspVolume` (l), `SuspMinPress` (bar), `SuspArea` | The opening the brake pipe feeds the main pipe through while the vehicle is hauled dead, in the unit of the flows of the brake valves (the main reservoir's is 0.5067; some 0.01, at 0.1 a locomotive can't charge the brake pipe of an EMU empty of air); the reservoir of the air springs, the pressure of the main pipe it fills over (0: from the first air on, along with the brakes) and the opening of its valve (0.1). Without them neither is there. | Vehicles with air springs, or hauled with the brake pipe alone: 36WEa. | #1480 |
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
