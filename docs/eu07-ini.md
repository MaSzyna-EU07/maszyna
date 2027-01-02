# Settings: eu07.ini and the eu07_input files

As of 26.12.2026. Every key the simulator reads from `eu07.ini`, with its values and default, whether the starter writes it, and which
keys do nothing; then the five files of the controls. Taken from the code (`utilities/Globals.cpp`, `utilities/Globals.h`,
`physics/weatherphysics.h`, `input/`, `utilities/uart.cpp`), not from the comments of an `eu07.ini` found in a package, which are older.

"The starter" is StarterNG, its branch `staging` as of 23.12.2026, the one which goes with the `staging` of the simulator.

## Which file is read

`application/application.cpp`: `init_settings()`; `utilities/utilities.cpp`: `user_config_path()`

1. `eu07.ini` of the profile of the player, when there is one: `%APPDATA%\MaSzyna\` on Windows, `~/Library/Application Support/MaSzyna/` on
   macOS, `$XDG_CONFIG_HOME/MaSzyna/` or `~/.config/MaSzyna/` on Linux.
2. Otherwise `eu07.ini` of the folder of the game. **The two are not joined**: with a file in the profile the one of the game isn't read at
   all, and a change made there does nothing.
3. Then each file given with `-ini <file>`, over what was read before.
4. The options of the command line go over `eu07.ini`. `-s` and `-v` are taken in their order with `-ini`: a file given after them, with
   `sceneryfile` or `humanctrlvehicle` in it, goes over them.
5. A `config … endconfig` block of a scenery takes the same keys as it is read, over all of the above. The keys marked **(ini only)**
   are put back afterwards: `errors.txt` says `scenery config: "…" is read from eu07.ini only, ignored`. A scenery can still turn
   `python.enabled`, `luascreens.enabled`, `wasm.enabled` and `lua.fulllibraries` off, only not on.

A run with `--test` leaves the file of the profile out.

## How the file is read

`global_settings::ConfigParse()`

- **The file is a row of words**, not of lines. Spaces, tabs, ends of lines and `;` part them. `//` starts a comment to the end of
  the line, `/* */` holds one of any length. Text with spaces goes in quotation marks.
- A key takes as many words after it as it is made to, **wherever they stand**. A key with its value missing takes the next key for it,
  and that one is lost.
- **An unknown key is passed over without a word**, and then its value is looked at as if it were a key. A misspelt key is seen only by
  the setting not being there.
- The case of a key doesn't matter. The case of a value does for most keys: write `yes`, not `Yes`.
- `yes`, `true` and `1` are yes. **Everything else is no**, `on` and `tak` too.
- A number that isn't one is 0. Decimals take a dot. A number out of its range is moved to the nearer end of it.
- A key given again: the later one counts, but for those which add one more (`network.server`, `extraviewport`, `python.viewport`,
  `test.vehicle`).
- `endconfig` ends the file.

To see what the simulator took, look at the part `// settings` near the beginning of `log.txt`: it lists the settings in force.

## The keys

"Starter": `yes` for a key the starter writes. The others have to be written by hand; the starter leaves such lines as they are. "none" is an
empty value. A **level** is `no`, `low`, `medium` or `high`, or a number 0 to 3; `yes` is `medium`, and an unknown word is `no`.

### Program, window and start

| Key | Value | Default | Starter | What it does |
|---|---|---|---|---|
| `sceneryfile` | file | none | – | The scenery loaded when none is given with `-s`; empty: the start window **(ini only)** |
| `humanctrlvehicle` | name | `EU07-424` | – | The vehicle the player starts in, when none is given with `-v` |
| `prepend_scn` | text | none | – | A file of the `scenery` folder read before the scenery itself |
| `width` | pixels | 0 | yes | Width of the window. **Needed**, but with `fullscreenwindowed yes`: without it no window opens and the simulator ends with `failed to create glfw window` |
| `height` | pixels | 0 | yes | Height of the window, needed the same |
| `fullscreen` | yes/no | no | yes | Full screen in the resolution of `width` and `height` |
| `fullscreenwindowed` | yes/no | no | yes | A window without a frame over the whole monitor, whatever `width` and `height` say |
| `fullscreenmonitor` | name | none | yes | The monitor of the full screen, by its name; empty: the main one |
| `lang` | code | `pl` | yes | Language of the program: `pl`, `en`… |
| `inactivepause` | yes/no | no | yes | Pause while no window of the game has the focus; a pause made by the player stays. A player who joined a network game doesn't pause it |
| `pause` | yes/no | no | yes | The simulation is paused as it starts. A `no` doesn't take back a `yes` read before |
| `execonexit` | command | none | – | A program run when the simulator closes; `_` stands for a space **(ini only)** |
| `screenshotsdir` | folder | none | yes | Where the pictures go **(ini only)** |
| `autosave` | 0–1440 min | 5 | – | The game saves itself each that many minutes of play and when it is left; 0: never |
| `snapshotsdir` | folder | `snapshots` | – | Where the snapshots of the simulation go **(ini only)** |
| `captureonstart` | yes/no | yes | yes | The mouse turns the view from the start; `no`: it starts with the cursor |
| `hideconsole` | – | – | – | Nothing, see "Keys read to no effect" |
| `timespeed` | number | 1 | – | How fast the time goes from the start, 1: as on the clock |
| `randomseed` | number or word | drawn | – | The seed of the random numbers, for a run to be repeated; 0 is a seed too |
| `fpslimit` | frames/s | no limit | yes | At most this many frames a second; 0 changes nothing |
| `deltaoverride` | frames/s | off | – | Every frame passes 1/this of a second of the simulation, whatever it took |
| `vsync` | yes/no | no | yes | Frames wait for the monitor. Off with `vr.enabled` |
| `multiplayer` | 0, 1 | 0 | – | 1: messages about the events, the tracks and the vehicles go to another program and are taken from it (Windows) |
| `isolatedtrainnumber` | yes/no | no | – | With `multiplayer`: the number of the train goes with the occupation of an isolated section |
| `network.server` | backend address | none | – | Serves the simulation to others; the backend is `tcp`. Given again: one more server **(ini only)** |
| `network.client` | backend address | none | – | Joins the simulation of another machine **(ini only)** |
| `remotetimetable.port` | port | 7424 | – | The timetable for a phone or a tablet; a taken port is passed over for the next one **(ini only)** |
| `odometer.expiry` | days | 365 | – | Saved odometers of vehicles not run for this long are dropped; 0: never **(ini only)** |
| `file.loadcache` | yes/no | yes | – | What a load reads of the disk is kept until the load ends |
| `file.openahead` | yes/no | yes | – | The files of the last load of the scenario are opened ahead by threads |
| `models.asyncload` | yes/no | yes | yes | Text models are parsed ahead by threads |
| `performance.multithreading` | yes/no | yes | yes | Work is split over the cores of the machine |

### Interface

| Key | Value | Default | Starter | What it does |
|---|---|---|---|---|
| `ui.scale` | number | 1 | yes | Size of the whole interface |
| `ui.fontsize` | pixels | 13 | yes | Size of its print |
| `ui.bg.opacity` | 0–1 | 0.94 | yes | How opaque its windows are |
| `uitextcolor` | r g b, 0–255 | 225 225 225 | – | Colour of the diagnostic texts |
| `ui.timetable.dark` | yes/no | yes | – | The card of a timetable is light print on dark paper |
| `ui.viewports` | yes/no | yes | – | The panels can be dragged out of the window of the simulator |
| `gui.defaultwindows` | yes/no | yes | yes | The driving aid and the scenario are open at the start |
| `gui.showtranscripts` | yes/no | yes | yes | The panel with the transcripts of the announcements and the radio |
| `gui.trainingdefault` | yes/no | no | yes | The map, the card of the training and the list of the vehicles are open at the start |
| `map.manualswitchcontrol` | yes/no | no | yes | The map shows the switches one by one, to be thrown by hand |
| `map.highlightdistance` | metres | 3000 | yes | How far ahead of a train the map shows its route |
| `loadinglog` | yes/no | no | yes | The log is shown on the loading screen |
| `skyenabled` | – | – | – | Nothing, see "Keys read to no effect" |

### Mouse, gamepad and views

| Key | Value | Default | Starter | What it does |
|---|---|---|---|---|
| `mousescale` | x y | 1.5 0.2 | yes | Speed of the view turned with the mouse; a negative number turns it round |
| `mousecontrol` | yes/no | yes | yes | The controls of the cab can be moved with the mouse |
| `input.gamepad` | yes/no | yes | yes | The gamepad is read |
| `consistviews` | yes/no | yes | – | Shift+F4 goes on to the orbit, shunting, coupling and trackside views of the train |
| `freefly` | yes/no x y z | no | – | Starts outside the vehicle, with the camera at this place |
| `fieldofview` | 10–75 degrees | 45 | yes | Vertical angle of the view |
| `shakefactor` | 3 numbers | 1 1 1 | yes | How much the cab shakes: front to back, sideways, up and down |
| `brakestep` | number | 1 | yes | Step of the brake handles other than FV4a on their keys |
| `brakespeed` | number | 3 | yes | How fast the handle of the FV4a moves |
| `headtrack` | 14 values | none | – | The view goes with a joystick: its name, magic window yes/no, 3 axes of movement and their 3 scales, 3 axes of rotation and their 3 scales |
| `vr.enabled` | yes/no | no | – | A headset through OpenXR (for one run: `-vr`); turns `vsync` and `gfx.skippipeline` off |
| `vr.backend` | – | – | – | Nothing, see "Keys read to no effect" |

### Sound

| Key | Value | Default | Starter | What it does |
|---|---|---|---|---|
| `soundenabled` | yes/no | yes | yes | All the sound |
| `sound.volume` | 0–2 | 1 | yes | Volume of everything |
| `sound.volume.radio` | 0–1 | 0.75 | yes | Volume of the radio at the start |
| `sound.volume.vehicle` | 0–1 | 1 | yes | Volume of the vehicles |
| `sound.volume.positional` | 0–1 | 1 | yes | Volume of the sounds the events play in a place |
| `sound.volume.ambient` | 0–1 | 1 | yes | Volume of the sounds the events play everywhere |
| `sound.openal.renderer` | name | none | – | The device the sound goes to, by its name; empty: the default one of the system. The program writes it itself when it is chosen in the menu |
| `sound.maxsources` | number | 30 | yes | How many sounds play at once |
| `sound.asyncload` | yes/no | yes | yes | Sound files are decoded by threads |
| `sound.outputmode` | word | `auto` | – | `auto`, `mono`, `stereo`, `stereo-basic`, `uhj`, `headphones`, `quad`, `5.1`, `6.1`, `7.1` |
| `sound.hrtf` | word | `auto` | – | `auto`, `on`, `off`: direction of the sound in headphones |
| `sound.hrtf.profile` | name | none | – | The set of data of it; empty: chosen by the library |
| `sound.resampler` | name | none | – | The resampler; empty: the one of the library |
| `sound.limiter` | word | `auto` | – | `auto`, `on`, `off` |
| `sound.frequency` | 0–192000 Hz | 0 | – | Mixing rate; 0: the one of the device |
| `sound.doppler` | 0–10 | 0.25 | – | Strength of the Doppler effect |
| `sound.efx.lowpass` | yes/no | no | – | Soundproofing also muffles the high tones |
| `sound.efx.airabsorption` | 0–10 | 0 | – | High tones fade with the distance |
| `sound.railsinging` | yes/no | yes | – | The rail by the listener hisses with a train coming |
| `fmradio.enabled` | yes/no | yes | – | The receivers in the cabs play stations of the internet |
| `fmradio.cleansound` | yes/no | no | – | Without the sound of the speaker of the receiver |
| `fmradio.stations` | file | `fmradio.txt` | – | The list of the stations **(ini only)** |

### Simulation: catenary, brakes and the assistant

| Key | Value | Default | Starter | What it does |
|---|---|---|---|---|
| `fullphysics` | yes/no | yes | yes | Everything is worked out in each step of the physics |
| `friction` | number | 1 | yes | Multiplier of the adhesion |
| `enabletraction` | yes/no | yes | yes | A pantograph off the wire can break |
| `livetraction` | yes/no | yes | yes | `no`: an electric vehicle has power with any raised pantograph |
| `loadtraction` | yes/no | yes | yes | The catenary is loaded; `no` turns `enabletraction` and `livetraction` off too |
| `crashdamage` | yes/no | yes | yes | Collisions damage and couplers tear |
| `newaircouplers` | yes/no | yes | yes | The hoses of the couplers are drawn joined |
| `rollfix` | yes/no | yes | yes | The height of a canted track is corrected |
| `ai.trainman` | yes/no | yes | yes | An assistant couples, uncouples and does the other work outside for the player |
| `ai.signalscope` | yes/no | yes | – | The AI keeps the speed of a signal as far as the signal says it holds |
| `ai.powerlessahead` | yes/no | yes | – | The AI shuts off the current before a section run without power; `no`: once its pantographs are on it |
| `ai.brakesetting.cw1` | yes/no | yes | yes | The AI sets the brakes of the cars (G/P/R/Mg) by the instruction Cw-1 |
| `driverfigure.followsdirection` | yes/no | yes | – | In a vehicle with one desk the figure of the driver faces the chosen direction |
| `controlcoupling.enginecheck` | yes/no | yes | yes | No multiple control between an electric and a diesel vehicle |
| `joinduplicatedevents` | yes/no | no | – | Events of one name are joined, see `docs/scenery-events.md` |
| `hiddenevents` | 0, 1 | 1 | – | 1: an event named `<track>:event1` and the like belongs to the track without being written there |
| `latitude` | degrees | 52 | – | Only tilts the models animated as the sky; it moves neither the sun nor the scenery |
| `debugmode` | yes/no | no | yes | Help keys and no detection of failures |

### Physics models

| Key | Value | Default | Starter | What it does |
|---|---|---|---|---|
| `physics.fixedstep` | yes/no | yes | – | The physics goes in steps of 10 ms whatever the frame rate. Not in a network session |
| `physics.sleepheld` | yes/no | yes | yes | Vehicles standing on their brakes aren't worked out |
| `physics.lod` | metres | 5000 | – | AI trains farther than this from the player and the camera go without forces and brakes; 0: off |
| `physics.pipewake` | bar | 0 | – | A standing vehicle wakes when the pressure in its pipe changes by more; 0: at any flow |
| `physics.parallelupdate` | yes/no | yes | – | The vehicles are updated in stages, their movement by threads; also with `physics.lod` |
| `physics.parallelchecks` | yes/no | yes | – | The checks of the vehicles at switches, crossings and buffer stops are done by threads |
| `physics.roadlod` | yes/no | yes | yes | Cars far from the camera take one step in a frame |
| `physics.roadsimple` | yes/no | yes | – | Cars of the AI go by a light model without forces |
| `couplerphysics` | word | no | yes | `no`; `yes`: the train of the player and those it comes near; `all`: every train |
| `physics.derailment` | word | new | yes | `new`: by the forces; `old`: drawn as before; `monitor`: drawn, and the forces to the log; `off` or `no`: none from the speed. Any other word: `new` |
| `physics.derailment.trustlimits` | yes/no | yes | yes | With `new`: a train within the limit of a track doesn't derail for a fault of the scenery |
| `physics.derailment.runthrough` | yes/no | no | – | With `new`: a switch run through from the wrong side is damaged |
| `physics.collisions` | word | new | yes | `new`, `old`, or `monitor`: old, and the new one to the log. Any other word: `new` |
| `physics.collisions.flank` | yes/no | yes | – | With `new`: vehicles meet by their sides at a switch |
| `physics.collisions.road` | yes/no | yes | – | With `new`: trains and cars meet at the crossings |
| `physics.collisions.road.junctions` | yes/no | no | – | Cars meet one another at the junctions |
| `physics.collisions.road.yield` | yes/no | yes | – | Cars of the AI stop before a crossing with a train on it or coming |
| `physics.bufferstops` | word | marked | – | `marked`: at the ends marked in the scenery; `auto`: also where a model of a stop stands; `off` or `no`: none. Any other word: `marked` |
| `physics.trackbuckling` | word | scenery | yes | `scenery`: the buckles of the scenery and its events; `auto`: also by the heat; `off` or `no`: none. Any other word: `scenery` |
| `physics.trackcheck` | yes/no | no | yes | Suspicious shapes of the tracks go to the log |
| `physics.snow` | yes/no | no | – | Snow on the tracks holds the vehicles back |

### Weather in the physics

| Key | Value | Default | Starter | What it does |
|---|---|---|---|---|
| `physics.weather` | yes/no | no | – | Weather in the physics |
| `physics.weather.adhesion` | yes/no | yes | – | Heads of the rails |
| `physics.weather.brakes` | yes/no | yes | – | Wet and iced brakes |
| `physics.weather.wind` | yes/no | yes | – | Wind in the drag |
| `physics.weather.airdensity` | yes/no | yes | – | Density of the air in the drag |
| `physics.weather.pantographs` | yes/no | yes | – | Ice on the wires and the pantographs |
| `physics.weather.wirewind` | yes/no | yes | – | Wires blown aside by the wind, pantographs torn off |
| `physics.weather.wireshadows` | yes/no | yes | – | Shadows of the wires blown aside with them |
| `physics.weather.arcs` | yes/no | yes | – | Arcs at the breaks of the contact |
| `physics.weather.glaze` | yes/no | yes | – | Glaze on the wires (icing) |
| `physics.weather.rimehard` | yes/no | yes | – | Hard rime on the wires |
| `physics.weather.rimesoft` | yes/no | yes | – | Soft rime and hoarfrost on the wires |
| `physics.weather.wetsnow` | yes/no | yes | – | Wet snow on the wires |
| `physics.weather.wet` | 0.3–1 | 0.75 | – | Adhesion, wet rail |
| `physics.weather.emulsion` | 0.3–1 | 0.6 | – | Adhesion, first water on a dirty rail |
| `physics.weather.ice` | 0.1–1 | 0.3 | – | Adhesion, ice on the rail |
| `physics.weather.snow` | 0.1–1 | 0.5 | – | Adhesion, snow on the rail |
| `physics.weather.leavesdry` | 0.1–1 | 0.5 | – | Adhesion, leaves, dry |
| `physics.weather.leaveswet` | 0.05–1 | 0.25 | – | Adhesion, leaves, wet |
| `physics.weather.minimum` | 0.05–0.5 | 0.12 | – | Adhesion, the least |
| `physics.weather.leaves` | 0–2 | 1 | – | Leaves falling in the autumn |
| `physics.weather.passrecovery` | 30–7200 | 600 | – | Rail cleaned by the wheels, s |
| `physics.weather.sand` | 0–1 | 0.8 | – | Sand restores, share of the dry rail |
| `physics.weather.brakewetcastiron` | 0.3–1 | 0.7 | – | Brake friction wet, cast iron |
| `physics.weather.brakewetcomposite` | 0.3–1 | 0.85 | – | Brake friction wet, composite |
| `physics.weather.brakewetdisc` | 0.3–1 | 0.92 | – | Brake friction wet, disc |
| `physics.weather.brakeicecastiron` | 0.2–1 | 0.6 | – | Brake friction iced, cast iron |
| `physics.weather.brakeicecomposite` | 0.2–1 | 0.45 | – | Brake friction iced, composite |
| `physics.weather.brakeicedisc` | 0.2–1 | 0.5 | – | Brake friction iced, disc |
| `physics.weather.windyaw` | 0–4 | 1.5 | – | Drag growing with the wind across |
| `physics.weather.wireicebreaks` | 0–4 | 1 | – | Breaks of the contact by the ice |
| `physics.weather.breaktime` | 0.01–0.5 | 0.08 | – | Break of the contact at 1 mm of ice, s |
| `physics.weather.trailingshare` | 0–1 | 0.3 | – | Breaks of a pantograph behind another |
| `physics.weather.wiretension` | 3000–30000 | 10000 | – | Tension of a contact wire, N |
| `physics.weather.wirediameter` | 0.008–0.02 | 0.012 | – | Diameter of a contact wire, m |
| `physics.weather.breakglaze` | 0–2 | 1 | – | Breaks of the contact by the glaze |
| `physics.weather.breakrimehard` | 0–2 | 0.6 | – | Breaks of the contact by the hard rime |
| `physics.weather.breakrimesoft` | 0–2 | 0.25 | – | Breaks of the contact by the soft rime |
| `physics.weather.breakwetsnow` | 0–2 | 0.5 | – | Breaks of the contact by the wet snow |
| `physics.weather.arcbrightness` | 0–4 | 1 | – | Brightness of the arcs |

### Date, time and weather

| Key | Value | Default | Starter | What it does |
|---|---|---|---|---|
| `movelight` | day of the year | today | – | The day the simulation goes on, 1–365; 0: today |
| `scenario.date` | DD.MM | today | – | The same as a date; `today` or 0: today. A wrong one is logged |
| `seasons.wintertextures` | yes/no | yes | – | Winter looks in winter; `no`: autumn till the end of January, spring from February |
| `seasons.editorsummer` | yes/no | yes | – | The editor always shows the summer looks |
| `scenario.time.override` | hour or h:mm | the one of the scenery | – | The time the scenario starts at, 0–23.98; `8.5` is 8:30 |
| `scenario.time.offset` | hours | 0 | – | Moves the timetables |
| `scenario.time.current` | yes/no | no | – | The scenario is moved to the present hour |
| `scenario.weather.temperature` | −15 to 45 °C | 15 | – | Temperature of the air, unless the scenery gives one |
| `weather.mode` | word | scenery | – | `scenery`, `manual`, `auto`, `preset`, `live`. Any other word: `scenery` |
| `weather.preset` | name | `random` | – | With `preset`: its name, or `random` |
| `weather.manual` | words `endweather` | none | – | With `manual`: the body of a `weather` section of a scenery, up to `endweather` |
| `weather.scenerymodel` | yes/no | no | – | The weather of the scenery drawn by the rules of the other modes |
| `weather.live.locktime` | yes/no | yes | – | With `live` the time can't be changed nor go faster |
| `weather.live.interval` | 60–300 s | 300 | – | How often the live weather is fetched |

### Reading and writing of the data

| Key | Value | Default | Starter | What it does |
|---|---|---|---|---|
| `convertmodels` | sum of numbers | 0 | yes | Text models written as `.e3d`: 1 on, 2 with optimisation, 4 with an extra parent of the parts of a vehicle, 8 in the older layout, 16 without the flags of transparency, 128 as the starter adds it: nothing reads it. 0: not written |
| `convertindexrange` | number | 1000 | – | How far back a repeated vertex is looked for when a model is written |
| `priorityloadtext3d` | yes/no | no | – | `.t3d` is loaded before `.e3d` |
| `modelformat` | `ng3d`, `legacy` | legacy | – | `ng3d`: a model with an `.ng3d` file beside it is loaded from it |
| `modelstreaming` | yes/no | yes | – | The geometry of large `.ng3d` models is read when they are about to be drawn |
| `modelstreaming.minsize` | KiB | 256 | – | Smaller models are read whole |
| `modelstreaming.evictafter` | 1–3600 s | 30 | – | Not drawn this long, the geometry is let go of |
| `modelstreaming.budget` | MiB | 0 | – | Above this it is let go of sooner; 0: no limit |
| `file.binary.terrain` | yes/no | yes | yes | The terrain is kept in binary files |
| `file.binary.terrain.checksum` | word | simple | – | How such a file is checked against its text: `off`, `simple` (length), `full`. Any other word changes nothing |
| `world.binary` | yes/no | yes | – | The world format: the cache of the logic of a scenery (`docs/world-format-eu07.md`) |
| `world.binary.standalone` | yes/no | no | – | The cache is good without its source files |
| `world.terrain` | yes/no | no | – | The shapes of the scenery are kept in the cache too |
| `world.terrain.heights` | yes/no | no | – | With it the layer of heights is written |
| `world.terrain.prefabs` | yes/no | yes | – | Shapes repeated by a template are kept once |
| `world.streaming` | yes/no | no | – | With `world.terrain`: the shapes are read around the camera as it goes (`docs/world-streaming.md`) |
| `world.source` | yes/no | no | – | The maps are read from the packages of the source |
| `world.source.read` | yes/no | yes | – | The packages are read where a scenario includes a file which has one |
| `world.prefab.records` | yes/no | yes | – | Templates of a package are made of ready records |
| `world.load.records` | yes/no | yes | – | A scenario of version 8 is loaded straight from its records; `no`: each is made into text and read as such |
| `world.load.tiles` | yes/no | yes | – | With `world.load.records`: the tiles of the surroundings of such a scenario are loaded around the camera as it goes; `no`: all at the start |
| `world.regions` | yes/no | no | – | The logic loads by its regions as the vehicles or the camera come near |
| `world.regions.release` | yes/no | yes | – | With it, unused regions are let go of |
| `world.chunks` | yes/no | no | – | Nameless models are made only near the camera |
| `world.planet` | yes/no | no | – | The scenery is put onto the curved planet |
| `world.planet.radius` | metres | 0 | – | The planet is a sphere of this radius; under 1000: the ellipsoid |
| `world.planet.ecef` | yes/no | no | – | The coordinates of the scenery are those of the planet itself |
| `sky.cameraplace` | yes/no | yes | – | On the planet the sky goes by the place of the camera |

### Tracks and catenary

| Key | Value | Default | Starter | What it does |
|---|---|---|---|---|
| `splinefidelity` | 1–4 | 1 | yes | How finely the curves are cut |
| `createswitchtrackbeds` | yes/no | yes | – | Ballast under the switches |
| `frogs` | yes/no | yes | – | The rails of all the switches and tracks are cut into frogs where they cross. Farther than 150 m from the camera the rails are drawn without them |
| `sleeperdistance` | metres | 250 | yes | How far the models of the sleepers are drawn; 0: not at all |
| `sleepers3d` | model, `none` | none | – | Sleepers and switch timbers laid by the program |
| `sleepers3dbed` | yes/no | yes | – | Ballast under them |
| `sleepers3dplain` | model skin number | `quark/podklad1`, see below the table | – | Sleepers of a track running alone: the model or `none`, the skin or `none`, the height of the seat of the rail |
| `catenary.procedural` | yes/no | yes | – | Spans with a `type` are drawn by the kind of the catenary |
| `catenary.solidrange` | 0–2000 m | 150 | – | How far the wires are drawn as solids; 0: as lines |
| `catenary.arcing` | yes/no | no | – | Sparks of the pantographs |
| `catenary.arcing.scale` | 0–10 | 1 | – | How strong they are |
| `gfx.catenary.profiled_wire` | yes/no | no | – | The contact wire has its real profile near by |
| `gfx.catenary.pole_numbers` | yes/no | yes | – | Number plates on the poles |
| `gfx.catenary.far_supports` | yes/no | no | – | Poles are seen twice as far, to 2000 m |
| `gfx.catenary.snow` | yes/no | no | – | Snow on the poles in winter |
| `gfx.railjoints` | yes/no | yes | – | The gaps and fishplates of jointed track are drawn, and the wheels clatter at them |

### Animals and trees

| Key | Value | Default | Starter | What it does |
|---|---|---|---|---|
| `deer` | yes/no | yes | yes | Deer at the tracks |
| `deer.interval` | 0–100000 m | 5000 | – | The way of the train between them; 0: none |
| `deer.distance` | 100–10000 m | 2000 | – | How far ahead they stand |
| `deer.chance` | 0–1 | 0.3 | – | Chance of one at each interval |
| `deer.hornrange` | 0–5000 m | 600 | – | The horn sends them away within this |
| `deer.reactiontime` | 0–60 s | 3.5 | – | They run from a train this far off in time |
| `deer.reactiondistance` | 0–1000 m | 20 | – | And from a slow one this near |
| `deer.fleedistance` | – | – | – | Nothing, see "Keys read to no effect" |
| `fireworks` | yes/no | yes | – | Fireworks in the night of the New Year's Eve, from 23:45 to 00:07 |
| `ravens` | yes/no | yes | – | Ravens in the sky by day |
| `ravens.maxflocks` | 1–10 | 4 | – | Flocks at once at most |
| `ravens.flocksize` | 2–20 | 12 | – | Birds in a flock at most |
| `ravens.interval` | 5–600 s | 20 | – | Time between the flocks at most |
| `sparrows` | yes/no | yes | – | Sparrows at the tracks |
| `sparrows.flushchance` | 0–1 | 0.35 | – | Chance of a flock leaving the wires at the horn |
| `sparrows.crossinterval` | 0–100000 m | 3000 | – | The way between flocks crossing the track; 0: none |
| `sparrows.crosschance` | 0–1 | 0.3 | – | Chance of one at each interval |
| `moths` | yes/no | yes | – | Moths about the lit lamps |
| `moths.share` | 0–1 | 0.4 | – | Part of the lamps with them |
| `moths.range` | 0–500 m | 80 | – | How far they are drawn |
| `moths.temperature` | −50 to 50 °C | 8 | – | The lowest temperature they fly at |
| `insects` | yes/no | yes | – | Butterflies and flies over the grass |
| `insects.density` | 0–3 | 1 | – | How many, 1: as usual |
| `insects.range` | 10–100 m | 100 | – | How far they are drawn |
| `treegenx.generate` | yes/no | yes | – | The game makes the TreeGenX trees which aren't there |
| `treegenx.share` | number | 1 | – | Part of the leaves of a full tree they carry |
| `treegenx.season` | word | `auto` | – | `auto` (by the date), `spring`, `summer`, `autumn`, `winter` |
| `treegenx.wind` | yes/no | yes | yes | They sway in the wind |
| `treegenx.translucency` | yes/no | no | yes | The sun shines through their leaves |
| `treegenx.leaflight` | yes/no | no | – | The leaves let the light from behind them through on every side, so the shaded side of a crown isn't black; needs `treegenx.translucency` |
| `treegenx.classic` | yes/no | no | yes | The trees of `tree.inc` and the like are drawn as TreeGenX ones |
| `treegenx.classicmodels` | yes/no | no | – | So are the trees placed as models |
| `treegenx.shadowlod` | yes/no | no | yes | Shadows of near trees are made of a simpler model |
| `treegenx.lodfade` | yes/no | no | yes | The levels of detail change smoothly |
| `treegenx.detail` | yes/no | no | yes | More detail near by |

### Renderer and image

| Key | Value | Default | Starter | What it does |
|---|---|---|---|---|
| `gfxrenderer` | word | default | yes | `default` (also `full`, `opengl`, `gl46`): OpenGL 4.6; `vulkan` (`vulkan14`): Vulkan 1.4; `null`: draws nothing, for tests. Any other word: `default`, logged |
| `gfx.buffer.percent` | 0.25–2 | 1 | yes | Part of the window the scene is drawn at; a number over 4 is taken as percents |
| `gfx.antialiasing` | word | msaax4 | yes | `off`, `msaax2`, `msaax4`, `msaax8`, `msaax16`, `taa`; Vulkan also `dlss`, `dlaa`, `fsr`, `fsraa` (OpenGL takes `taa` for them and logs it); macOS `metalfx`. An unknown word is logged and changes nothing |
| `multisampling` | 0–4 | 2 | yes | The older key of the same: 0 off, 1 `msaax2`, 2 `msaax4`, 3 `msaax8`, 4 `msaax16`. Of the two the later one in the file counts |
| `anisotropicfiltering` | 1 and up | 8 | yes | Filtering of the textures; cards take up to 16 |
| `maxtexturesize` | 64–8192 | 4096 | yes | Larger textures are scaled down. Rounded to a power of two |
| `maxcabtexturesize` | 512–8192 | 4096 | yes | The same for the cab |
| `compresstex` | yes/no | yes | yes | TGA textures are compressed as they are loaded. One without a DDS file beside it gets one, made in the background in BC7, and the game uses it from then on as if it was put there by hand. After a TGA file is changed, delete its DDS one, so that it's made anew |
| `defaultext` | extension | `.dds` | – | Looked for first when a texture is given with none. With `tga` and `compresstex yes` a DDS file newer than the TGA one beside it is taken instead |
| `ddsupperorigin` | yes/no | no | – | DDS files have their first row at the top |
| `basedrawrange` | metres | 2500 | yes | How far the scenery is drawn |
| `heightbase` | number | 1 | yes | Multiplier of all the ranges at the start |
| `targetfps` | frames/s | 0 | yes | The ranges are made longer or shorter to keep this; 0: they stay |
| `fpsaverage` | frames/s | 0 | – | The older form of the same, used when `targetfps` is 0; 0: off |
| `fpsdeviation` | frames/s | 5 | – | How far from `fpsaverage` nothing is changed |
| `gfx.drawrange.factor.max` | number | 3 | yes | How long the ranges may get by either |
| `dynamiclights` | 0–7 | 7 | yes | How many headlights light the scene when `gfx.lights.clustered` is off |
| `scalespeculars` | yes/no | yes | yes | The gloss of old materials is scaled. OpenGL only |
| `rendercab` | yes/no | yes | yes | The inside of the cab is drawn |
| `wireframe` | yes/no | no | – | Everything drawn as lines |
| `gfx.skiprendering` | yes/no | no | yes | Only the interface is drawn |
| `gfx.skippipeline` | yes/no | no | yes | A simple way of drawing with no effects: no bloom, exposure, blur, ambient occlusion nor reflections of the screen |
| `gfx.extraeffects` | yes/no | yes | yes | The additional effects of the shaders |
| `gfx.shadergamma` | yes/no | no | yes | The gamma is applied by the shaders, not by the card |
| `gfx.retina` | yes/no | yes | yes | macOS: the window has all the pixels of the screen |
| `gfx.gldebug` | yes/no | no | – | Messages of the OpenGL driver go to the log |
| `gfx.shaders.binaries` | yes/no | yes | yes | Compiled shaders are used where they are up to date |
| `gfx.format.color` | word | rgb16f | – | `rgb8`, `rgb16f`, `rgb32f`, `r11f_g11f_b10f`: format of the image. OpenGL only |
| `gfx.format.depth` | word | z32f | – | `z16`, `z24`, `z32`, `z32f`: format of the depth. OpenGL only |
| `extraviewport` | 16 values | none | – | One more window: the monitor (`MAIN` for none of its own), width, height, range, and four points of the projection, x y z each. Given again: one more |

### Textures and memory

| Key | Value | Default | Starter | What it does |
|---|---|---|---|---|
| `gfx.resource.sweep` | yes/no | yes | yes | Unused textures and geometry are let go of |
| `gfx.resource.move` | yes/no | no | yes | Data is moved to the card and not copied |
| `gfx.textures.streaming` | yes/no | yes with Vulkan, no with OpenGL | yes | DDS textures are read by threads as the load goes on |
| `gfx.textures.releasedistance` | multiplier | 0 | yes | Textures farther than this many draw ranges are let go of; 0: never, at least 1 otherwise |
| `gfx.geometry.shared` | yes/no | yes | – | The geometry is kept in a few large buffers. OpenGL only |
| `gfx.geometry.compact` | yes/no | yes | – | The shapes of the scenery take less memory, and less time on cards which share it with the processor |
| `gfx.geometry.compact.cache` | yes/no | no | – | With `world.binary`: they are cached that way |
| `gfx.bufferstreaming` | yes/no | yes | – | Data of the draws goes through buffers always mapped. OpenGL only |

### Culling and the passes

| Key | Value | Default | Starter | What it does |
|---|---|---|---|---|
| `gfx.gpucull` | word | no | yes | Instances are culled by the card: `yes`; `compare`: by both, drawn by the processor; anything else: `no` |
| `gfx.gpucull.occlusion` | yes/no | yes | yes | With it: hidden instances are left out |
| `gfx.gpucull.occlusion.instances` | yes/no | yes | – | Instances hide one another too |
| `gfx.gpucull.multidraw` | yes/no | yes | – | Draws alike are made at once |
| `gfx.gpucull.shadows` | yes/no | yes | – | The same for the shadows of the sun |
| `gfx.gpucull.shadows.headlights` | yes/no | yes | – | For the shadows of the headlights |
| `gfx.gpucull.shadows.lamps` | yes/no | yes | – | For the shadows of the lamps |
| `gfx.gpucull.reflections` | – | – | – | Nothing, see "Keys read to no effect" |
| `gfx.gpucull.sleepers` | yes/no | yes | – | For the sleepers |
| `gfx.gpucull.models` | yes/no | yes | – | For the models drawn one by one |
| `gfx.gpucull.bucketrange` | yes/no | yes | – | Groups wholly out of their range are left out first |
| `gfx.gpucull.walkcache` | yes/no | yes | – | The work of unchanged models is kept from frame to frame |
| `gfx.depthprepass` | yes/no | yes | yes | With `gfx.gpucull yes`: the depth of the instances first |
| `gfx.depthprepass.scene` | yes/no | no | – | The depth of the whole scene first |
| `gfx.depthprepass.replay` | yes/no | yes | – | Both passes of it are drawn from one walk of the scene |
| `gfx.instancedlights` | yes/no | no | – | Models with numbered lights are drawn as instances |
| `gfx.skinning.gpu` | yes/no | yes | – | Skinned models are moved by the card |
| `gfx.terrain.far` | yes/no | no | – | With `world.terrain`: the ground beyond the drawn sections |

### Vulkan

| Key | Value | Default | Starter | What it does |
|---|---|---|---|---|
| `gfx.vulkan.device` | number or name | none | yes | The card: its number on the list in the log or a part of its name; empty: the best one |
| `gfx.vulkan.validation` | yes/no, 2 | no | – | Checks of the calls; 2: also on the card |
| `gfx.vulkan.framesinflight` | 2–3 | 2 | yes | Frames prepared ahead |
| `gfx.vulkan.renderthread` | yes/no | yes | yes | A thread of its own sends the frames |
| `gfx.threads` | 0–64 | 0 | yes | Threads recording the frame; 0: the cores less two, 1: one |
| `gfx.vulkan.asyncresources` | yes/no | yes | yes | Missing textures and pipelines are made in the background |
| `gfx.vulkan.releasetextures` | yes/no | yes | – | When the memory of the card runs short, the textures unused the longest are let go of and read again when they are drawn; `no`: they stay till the resource sweep |
| `gfx.vulkan.parallelpasses` | yes/no | yes | yes | The passes of the shadows by threads |
| `gfx.vulkan.parallelmodels` | yes/no | yes | yes | The models by threads |
| `gfx.vulkan.asynccompute` | yes/no | no | yes | The sky and the weather on the second queue of the card |
| `gfx.vulkan.checkpoints` | yes/no | yes | – | Marks for the report of a lost card |
| `gfx.dlss.preset` | word | default | yes | `default`, `j`, `k`, `l`, `m`; another word is logged |
| `gfx.dlss.autoexposure` | yes/no | no | – | DLSS works out the exposure itself |
| `gfx.dlss.lodbias` | −2 to 2 | 0 | – | Added to the choice of the size of the textures |
| `gfx.dlss.developer` | yes/no | no | – | The development library of DLSS |
| `gfx.upscaler.reactivemask` | yes/no | no | – | DLSS and FSR take less of the last frames where smoke, rain, glass, glow and water changed the picture: fewer trails, a little less smooth. Read at the start |
| `gfx.framegeneration` | word | off | yes | `off`, `x2`, `x3`, `x4`, with DLSS or DLAA; another word is logged |
| `gfx.reflex` | word | off | yes | `off`, `on`, `boost`; another word is logged |
| `gfx.raytracing` | yes/no | no | yes | Ray traced reflections, where the card can |
| `gfx.raytracing.range` | 10–5000 m | 500 | yes | What is held for them |

### Shadows

| Key | Value | Default | Starter | What it does |
|---|---|---|---|---|
| `gfx.shading` | word | `full` | – | `simple`: the light of the surfaces worked out in a shorter way, for weak cards; turns off what it can't draw (`gfx.ssr`, `gfx.raytracing`, `gfx.contactshadows`, `gfx.postfx.ao.lighting`, `gfx.cabprobe`, `gfx.lights.shadows`) |
| `gfx.shadowmap.enabled` | yes/no | yes | yes | Shadows of the sun |
| `shadowtune` | size – range – | 2048 – 250 – | yes | Size of the map, 512–8192, and the range in metres, at least 75 for a map up to 2048 and more for a larger one. The second and the fourth number are read and not used |
| `gfx.shadow.angle.min` | 0.2–1 | 0.2 | yes | The lowest the sun is taken for the shadows; the sign doesn't matter, 0 too gives 0.2 |
| `gfx.shadow.rank.cutoff` | 1–3 | 3 | yes | Materials with a `shadow_rank` over this cast no shadow |
| `gfx.shadow.sdsm` | yes/no | no | yes | The shadows are fitted to what is seen |
| `gfx.shadow.sdsm.split` | 0–1 | 0.9 | – | How that is divided: 0 evenly, 1 by ratios |
| `gfx.shadow.blend` | 0–0.5 | 0 | – | The last part of each cascade of the shadows, a share of its distance, which goes over into the next one; 0: they meet at an edge |
| `gfx.shadow.cascade.interval` | 1–8 frames | 2 | – | How often the shadows of the scenery are drawn far from the camera; those of the vehicles on the move are in every frame |
| `gfx.shadow.smallcasters` | 0–16 | 0 | – | Models smaller than this many points of the map cast none; 0: all do |
| `gfx.contactshadows` | level | no | yes | Short shadows at the contact of things |
| `gfx.contactshadows.length` | 0.05–5 m | 0.5 | – | How long |
| `gfx.contactshadows.range` | 1–1000 m | 50 | – | How far from the camera |
| `gfx.lights.shadows` | level | medium | yes | Shadows of the lamps |
| `gfx.lights.shadows.cab` | 0–16 | 8 | – | Lamps of the cab with them |
| `gfx.lights.shadows.lamps` | 0–32 | 8 | – | Lamps of the scenery with them |
| `gfx.lights.shadows.lamps.size` | 128–2048 | 512 | – | Size of a map of such a lamp |
| `gfx.lights.shadows.lamps.range` | 0–1000 m | 100 | – | How far from the camera |
| `gfx.lights.shadows.vehicles.range` | 0–1000 m | 50 | – | How far vehicles are drawn into them |
| `gfx.lights.shadows.headlights` | 0–4 | 2 | – | Sets of headlights with them |
| `gfx.lights.shadows.headlights.range` | 10–1000 m | 250 | – | How far |

### Lights

| Key | Value | Default | Starter | What it does |
|---|---|---|---|---|
| `gfx.lights.clustered` | yes/no | yes | – | No limit of the lit headlights |
| `gfx.lights.clusterheatmap` | yes/no | no | – | A picture of the groups of lights, for tests |
| `gfx.lights.scenery` | yes/no | yes | – | Lamps of the scenery light what is around |
| `gfx.lights.vehicles` | yes/no | yes | – | Lamps and compartments of the vehicles do |
| `gfx.lights.headlights` | yes/no | yes | – | The beams of the headlights |
| `gfx.lights.cab` | yes/no | yes | – | The lamp of the cab is a light in its place |
| `gfx.lights.range` | 0–2000 m | 300 | – | How far from the camera lights are gathered |
| `gfx.lights.lamps.range` | 0–10000 m | 0 | – | The same for the lamps of the scenery, when it is more; 0: as above |
| `gfx.lights.lamps.gain` | 0.1–10 | 1 | – | Brightness of the lamps shining down |
| `gfx.lights.freespot.intensity` | 0–1000 | 10 | – | Brightness of a point of light |
| `gfx.lights.freespot.far` | yes/no | yes | – | Models with lights are drawn however small they look |
| `gfx.lights.freespot.mincone` | 0–89 degrees | 0 | – | The least half angle of a lamp shining down |
| `gfx.lights.points.near` | yes/no | no | – | A lamp lights also nearer than its glare is seen from |
| `gfx.lights.stars` | names with `\|`, `no` | none | – | Glowing points of models which light what is around |
| `gfx.lights.hideglow` | names with `\|`, `no` | none | – | Textures of painted light not drawn while the lamps shine |
| `gfx.lights.glare.fade` | yes/no | yes | – | The glare comes and goes smoothly |
| `gfx.lights.compartment.intensity` | 0–100 | 1 | – | Brightness of the compartments |
| `gfx.lights.cab.intensity` | 0–100 | 1.5 | – | Brightness of the lamp of the cab |
| `gfx.lights.cab.bounce` | 0–1 | 0.3 | – | Its light bounced about the cab |
| `gfx.cabprobe` | level | medium | yes | Light and reflections worked out inside the cab |
| `gfx.cabprobe.interval` | 1–120 frames | 4 | – | How often |
| `gfx.cabprobe.bounce` | 0–4 | 1 | – | Strength of the bounced light |
| `gfx.cabprobe.sun` | 0–4 | 1 | – | Strength of the sun in it |
| `gfx.cabprobe.reflections` | yes/no | yes | – | Its reflections |
| `gfx.interior.bounce` | 0–1 | 0.1 | – | Light of the sun bounced inside the vehicles |
| `gfx.tunnelflags` | yes/no | no | – | Tracks marked as a tunnel or a canyon are darkened as before |

### Sky, exposure and effects

| Key | Value | Default | Starter | What it does |
|---|---|---|---|---|
| `gfx.atmosphere` | yes/no | yes | – | The colours of the sky are worked out |
| `gfx.atmosphere.sky` | 0–16 | 1 | – | Brightness of the sky |
| `gfx.atmosphere.ambient` | 0–16 | 1 | – | Of the light around |
| `gfx.atmosphere.sun` | 0–16 | 1 | – | Of the sun |
| `gfx.atmosphere.haze` | 0–32 | 1 | – | Haze of a clear day |
| `gfx.atmosphere.spectral` | yes/no | no | – | The finer model of the sky |
| `gfx.atmosphere.aerosol` | word | `auto` | – | With it: `auto`, `continental`, `rural`, `urban`, `maritime`, `desert`, `polar` |
| `gfx.atmosphere.altitude` | 0–9000 m | 200 | – | Height of the scenery over the sea |
| `gfx.ambient.sh` | yes/no | yes | – | The light around depends on the direction |
| `gfx.ambient.sh.strength` | 0–2 | 1 | – | How much |
| `gfx.ambient.groundalbedo` | 0–1 | 0.1 | – | How much light the ground gives back |
| `gfx.stars` | yes/no | yes | – | Stars of the catalogue |
| `gfx.stars.brightness` | 0–16 | 1 | – | Their brightness |
| `gfx.sun.disc` | 0–4 | 1 | – | Brightness of the disc of the sun |
| `gfx.moon.disc` | 0–16 | 1 | – | And of the moon |
| `gfx.moonlight` | 0–10 | 1 | – | How much the moon lights the night |
| `gfx.postfx.autoexposure` | yes/no | yes | – | The exposure follows the image |
| `gfx.postfx.autoexposure.key` | 0.001–100 | 0.3 | – | The mean brightness aimed at |
| `gfx.postfx.autoexposure.min` | −16 to 0 EV | −1 | – | The most it darkens |
| `gfx.postfx.autoexposure.max` | 0–16 EV | 0.5 | – | The most it brightens |
| `gfx.postfx.autoexposure.max.cab` | 0–16 EV | 2 | – | The same from the cab by day |
| `gfx.postfx.autoexposure.speed.dark` | 0.01–100 1/s | 1 | – | How fast to a darker image |
| `gfx.postfx.autoexposure.speed.bright` | 0.01–100 1/s | 3 | – | How fast to a brighter one |
| `gfx.postfx.autoexposure.compensation` | −16 to 16 EV | 0 | – | Always added |
| `gfx.postfx.bloom` | yes/no | yes | yes | Glow around bright places |
| `gfx.postfx.bloom.intensity` | 0–1 | 0.04 | – | How strong |
| `gfx.postfx.bloom.threshold` | 0–1000 | 0 | – | From what brightness; 0: from any |
| `gfx.postfx.whitebalance` | yes/no | yes | – | White balance |
| `gfx.postfx.whitebalance.temperature` | 4000–25000 K | 7500 | – | 6500 changes nothing, more is warmer |
| `gfx.postfx.whitebalance.tint` | −1 to 1 | 0 | – | From green to magenta |
| `gfx.postfx.ao` | word | gtao | yes | Darkening of corners: `yes` or `gtao`, `ssao`; anything else: off |
| `gfx.postfx.ao.radius` | 0.1–10 m | 1.5 | – | How far |
| `gfx.postfx.ao.strength` | 0–4 | 1 | – | How strong |
| `gfx.postfx.ao.bounce` | 0–1 | 0.3 | – | Light given back in the corners |
| `gfx.postfx.ao.cab` | 0–1 | 0.5 | – | How much of it in the cab |
| `gfx.postfx.ao.quality` | 1–8 1–16 | 3 4 | – | Directions and steps in each |
| `gfx.postfx.ao.lighting` | yes/no | yes | – | With `gtao`: only the light around is darkened |
| `gfx.postfx.motionblur.enabled` | yes/no | yes | yes | Blur of the movement |
| `gfx.postfx.motionblur.shutter` | seconds | 0.01 | yes | How long it is |
| `gfx.postfx.motionblur.format` | `rg16f`, `rg32f` | rg16f | – | Its format. OpenGL only |
| `gfx.postfx.chromaticaberration.enabled` | yes/no | yes | yes | Colours part at the edges of the image |

### Reflections and water

| Key | Value | Default | Starter | What it does |
|---|---|---|---|---|
| `gfx.envmap.enabled` | yes/no | yes | yes | Reflections of the surroundings |
| `gfx.envmap.ggx` | yes/no | yes | – | Rough surfaces reflect softly |
| `gfx.reflections.framerate` | times/s | 1/300 | yes | How often they are drawn anew; 0: once |
| `gfx.reflections.fidelity` | 0–2 | 2 | yes | What is in the ray traced ones: 0 the ground, 1 also models, 2 also vehicles |
| `gfx.reflections.range_instances` | metres | 750 | yes | How far the models are |
| `gfx.reflections.range_vehicles` | metres | 250 | yes | How far the vehicles are |
| `gfx.ssr` | level | medium | yes | Reflections of what is on the screen |
| `gfx.ssr.range` | 10–2000 m | 1000 | – | How far |
| `gfx.ssr.roughness` | 0–1 | 0.6 | – | On surfaces up to this rough |
| `gfx.water.realistic` | yes/no | no | yes | Waves and reflections of the water |
| `gfx.water.fog` | – | – | – | Nothing yet, see "Keys read to no effect" |

### Weather in the image

| Key | Value | Default | Starter | What it does |
|---|---|---|---|---|
| `gfx.fog` | word | volumetric | – | `analytic`, `old`, `no`, `false` or `0`: the simple fog; anything else: the volumetric one |
| `gfx.fog.quality` | word | medium | yes | `low`, `medium`, `high`, `ultra`; anything else: `medium` |
| `gfx.fog.range` | 100–10000 m | 1500 | – | How far it is worked out |
| `gfx.fog.lights` | 0–10 | 1 | – | Strength of the lamps in it |
| `gfx.fog.shadows` | yes/no | yes | – | Shafts of the sun |
| `gfx.fog.temporal` | yes/no | yes | – | Made of the last frames |
| `gfx.fog.temporal.share` | 0.02–1 | 0.2 | – | Part of a new frame in it |
| `gfx.clouds` | word | medium | yes | `no`, `low`, `medium`, `high`, `ultra`; an unknown word: `no` |
| `gfx.clouds.distance` | 5000–200000 m | 40000 | – | How far they are drawn |
| `gfx.clouds.interleave` | yes/no | yes | yes | A quarter of the points in a frame |
| `gfx.clouds.shadows` | yes/no | yes | – | Their shadows |
| `gfx.clouds.shadows.size` | 64–2048 | 512 | – | Size of the map |
| `gfx.clouds.shadows.range` | 1000–100000 m | 16000 | – | And its range |
| `gfx.weather.occlusion` | yes/no | yes | yes | What the scenery hid isn't worked out |
| `gfx.skyvisibility` | level | medium | – | Dark tunnels, bridges and cuttings by their shape |
| `gfx.skyvisibility.sun` | yes/no | yes | – | The sun in it too |
| `gfx.skyvisibility.fog` | yes/no | yes | – | The fog in it too |
| `gfx.skyvisibility.tunnels` | yes/no | yes | – | Only at the tracks marked as a tunnel |
| `gfx.snow` | word | no | – | `no`, `false` or `0`: none; `surfaces` or `1`: white surfaces; anything else: drifts too |
| `gfx.snow.wake` | word | medium | – | Snow thrown up by the trains: `no`, `max`; anything else: `medium`. Needs `gfx.snow` and `physics.snow` |
| `gfx.wetsurfaces` | yes/no | no | – | Wet and iced surfaces |
| `gfx.puddles` | yes/no | yes | – | Puddles on the bare fields in a downpour |
| `gfx.wind.gusts` | yes/no | no | yes | Trees and grass sway in the same gusts |
| `gfx.precipitation.gpu` | yes/no | yes | – | Rain and snow as particles |
| `gfx.precipitation.particles` | 0–1048576 | 65536 | yes | How many at most |
| `gfx.precipitation.flakes` | yes/no | no | – | Snow as flakes |
| `gfx.smoke` | yes/no | yes | yes | Smoke |
| `gfx.smoke.fidelity` | 1–4 | 1 | yes | How many clouds of it |
| `gfx.smoke.gpu` | yes/no | yes | yes | Worked out by the card |
| `gfx.smoke.lighting` | yes/no | yes | – | Lit by the sun and the lamps |
| `gfx.particles.soft` | 0–4 | 1 | – | How softly the particles meet what is behind them |

### Grass

| Key | Value | Default | Starter | What it does |
|---|---|---|---|---|
| `gfx.grass` | yes/no | yes | yes | Grass painted on the terrain |
| `gfx.grass.distance` | 5–500 m | 60 | yes | Dense up to here |
| `gfx.grass.fadedistance` | 5–600 m | 70 | yes | None from here on |
| `gfx.grass.density` | 0–4 | 1 | yes | How dense |
| `gfx.grass.crops` | 0–4 | 1 | – | Multiplier of the range of the crops; 0: none |
| `gfx.ballast.scatter` | yes/no | no | – | The stones of the trackbeds thin out over the ground at their foot, rather than ending in a line; read as the tracks are made |
| `gfx.grass.far` | yes/no | no | yes | The ground beyond has the colour of the grass |
| `gfx.grass.light` | yes/no | no | yes | Blades are lit as blades |
| `gfx.grass.shade` | yes/no | yes | – | Blades are darker lower down |
| `gfx.grass.winter` | yes/no | yes | – | Brown and muddy green in winter, a fifth of the blades lush |
| `gfx.grass.natural` | yes/no | no | – | Grass as a sward: thin blades in tufts, flowering stems, dead blades; brings `gfx.grass.light` and `gfx.grass.far` with it. Its cost goes with the number of blades, so mostly with `gfx.grass.density` and `gfx.grass.distance`; in a low view over an open meadow it took about a fifth longer than the grass without it, in most other views less |

### Screens of the vehicles

| Key | Value | Default | Starter | What it does |
|---|---|---|---|---|
| `python.enabled` | yes/no | yes | yes | The screens made with Python **(ini only)** |
| `python.updatetime` | milliseconds | 200 | yes | How often they are made anew |
| `python.threadedupload` | yes/no | yes | yes | Sent to the card by a thread |
| `python.uploadmain` | yes/no | yes | – | The screens are shown in the vehicles; `no`: only in their windows |
| `python.sharectx` | yes/no | yes | – | Windows with screens share the textures |
| `python.mipmaps` | yes/no | yes | yes | Smaller copies of the screens are made |
| `python.displaywindows` | yes/no | no | yes | The screens open in windows |
| `python.fpslimit` | frames/s | 100 | yes | Of these windows; 0 changes nothing |
| `python.vsync` | yes/no | yes | yes | They wait for the monitor |
| `python.viewport` | 8 values | none | – | A window with a screen: its name, the monitor, width, height, the shift x y and the scale x y. Given again: one more |
| `luascreens.enabled` | yes/no | yes | – | The screens made with Lua **(ini only)** |
| `wasm.enabled` | yes/no | yes | – | The screens made with WebAssembly **(ini only)** |
| `lua.fulllibraries` | yes/no | no | – | The Lua scripts of a scenery get all the libraries, with access to files and programs **(ini only)** |
| `screens.cabframes` | 1–1000 frames | 4 | yes | How often the Lua and WebAssembly screens of the cab are drawn; also `wasm.cabframes`, the older name |
| `screens.externalframes` | 1–1000 frames | 30 | yes | And those outside; also `wasm.externalframes` |
| `screens.gpupost` | yes/no | yes | yes | Their effects are worked out by the card |
| `screens.display` | yes/no | yes | – | A lit screen shows its very image, whatever the light |

### Log and diagnosis

| Key | Value | Default | Starter | What it does |
|---|---|---|---|---|
| `debuglog` | sum of numbers, yes, no | 3 | yes | 1: to the file, 2: to the console, 4: names of the tracks, 8: decisions of the AI; `yes` is 3, `no` is 0 |
| `multiplelogs` | yes/no | no | yes | A new file for each run, in the folder `logs` **(ini only)** |
| `logs.filter` | sum of numbers | 0 | – | Kinds left out of the log: 1 general, 2 files, 4 models, 8 textures, 16 Lua, 32 materials, 64 shaders, 128 network, 256 sound, 512 catenary, 1024 power |
| `logs.filecase` | yes/no | no | – | Files found only in another case are listed. Not on Windows |
| `showsystemconsole` | yes/no | no | yes | The console of the system is shown |
| `physicslog` | yes/no | no | yes | The physics of every vehicle with a driver goes to files |
| `physicslog.trains` | yes/no | no | yes | The same for the drivers of rail vehicles only |
| `blackbox` | yes/no | as the physics logs | yes | The black box (`docs/blackbox_doc.md`) |
| `crashdump.full` | yes/no | no | yes | The dump of a crash holds the whole memory |
| `crashdump.wer` | yes/no | yes | – | Windows reports the crashes the program can't |
| `gpu.policy` | yes/no | yes | – | Rules for cards and drivers known to crash |
| `debug.memorystats` | yes/no | no | – | Memory of the parts of the program; loading is slower |
| `debug.perflog` | seconds | 0 | yes | How often the times of the renderer go to `perf.txt`; 0: never |

### Tests

| Key | Value | Default | Starter | What it does |
|---|---|---|---|---|
| `test.timeout` | seconds | 3600 | – | The test fails after this much time of the simulation |
| `test.wall_timeout` | seconds | `test.timeout` and the loading | – | And after this much real time; 0: no limit |
| `test.step` | seconds | 0 | – | Time of a frame; 0: the usual |
| `test.vehicle` | name | every one | – | A vehicle whose train is tested. Given again: one more |
| `test.standstill` | seconds | 300 | – | Trains standing this long end the test; 0: never |
| `test.pass_on_standstill` | yes/no | no | – | And it passes |
| `test.fail_if_stop_overran` | yes/no | yes | – | A signal at stop passed fails the test |
| `test.no_movement_before_pass` | yes/no | yes | – | It passes only when the trains stand |
| `test.fail_on_derailment` | yes/no | no | – | A derailment fails it |
| `test.noassets` | yes/no | no | – | No models, textures nor sounds are loaded **(ini only)** |
| `test.roadtraffic` | yes/no | no | – | With it: cars all the same **(ini only)** |

### Desks and other devices

| Key | Value | Default | Starter | What it does |
|---|---|---|---|---|
| `feedbackmode` | 0–5 | 1 | yes | Lamps of a real desk: 0 none, 1 and 2 the lamps of the keyboard, 3 the LPT port, 4 PoKeys55, 5 COM **(ini only)** |
| `feedbackport` | number | 0 | yes | Address of the port for mode 3 **(ini only)** |
| `calibratein` | row 4 numbers | 0 | – | Mode 4, an input 0–5: the polynomial of its value, from the free term |
| `calibrate5din` | row 6 numbers | 0 | – | The same to the fifth power |
| `calibrateout` | row 4 numbers | 0 1 0 0 | – | Mode 4, an output 0–6 |
| `calibrate5dout` | row 6 numbers | 0 1 0 0 0 0 | – | The same to the fifth power |
| `calibrateoutmaxvalues` | 7 numbers | 0 | – | The value of each output taken as the whole; 0: none |
| `calibrateoutdebuginfo` | number | −1 | – | The output whose values go to the log; −1: none |
| `pwm` | output channel | each its own | – | Mode 4: the channel of an output, both 0–6; wrong ones are logged |
| `uart` | port baud seconds | none | yes | A desk on a serial port, and how often it is written to **(ini only)** |
| `uarttune` | 18 numbers | 0 65535 0 65535 10 65535 10 65535 10 65535 10 65535 100000 65535 10000 65535 150 65535 | yes | Its ranges: train brake from–to, local brake from–to, then the largest value and its number for the main reservoir, the brake pipe, the brake cylinder, the pantographs, the high voltage, the current and the low voltage **(ini only)** |
| `uartfeature` | names with `\|`, `none` | main, scnd, train, local | yes | What is read from it: `main`, `scnd`, `train`, `local`, `radiovolume`, `radiochannel`, `dynamicbrake`. The older form: four yes/no, for the first four **(ini only)** |
| `uarttachoscale` | number | 1 | – | Multiplier of the speed sent **(ini only)** |
| `uartmainpercentage` | yes/no | no | – | The main controller is sent as a percentage **(ini only)** |
| `uartdebug` | yes/no | no | yes | What goes through the port is logged **(ini only)** |
| `uart2` | port baud | none | – | A device of the hardware protocol v2 on a serial port. Each entry adds one; `uart` works beside it, on another port. This key and the next ones are there only in a build with the protocol, on by default **(ini only)** |
| `uart2framesize` | 64–4096 | 1024 | – | The largest frame, bytes **(ini only)** |
| `uart2heartbeat` | 50–10000 ms | 500 | – | How often the connection is confirmed **(ini only)** |
| `uart2timeout` | 2–100 | 5 | – | The connection is dropped after so many confirmations missed **(ini only)** |
| `uart2ratelimit` | 3 numbers | 500 262144 100 | – | The most taken from a device in a second: frames, bytes, commands; from 1, 1024 and 1 **(ini only)** |
| `uart2pollinterval` | 1–100 ms | 1 | – | How often the ports are read **(ini only)** |
| `uart2reconnect` | 0.1–60 s | 1 | – | The time between two attempts to connect again **(ini only)** |
| `uart2debug` | yes/no | no | – | The messages of the protocol are logged **(ini only)** |
| `uart2debugframes` | yes/no | no | – | Each frame too: a very long log **(ini only)** |
| `motiontelemetry` | 8 values | none | – | A motion platform: `tcp` or `udp`, address, port, seconds, gravity yes/no, forward from the position yes/no, sideways from the position yes/no, scale of the bumps **(ini only)** |
| `zmq.address` | address | none | – | Only in a build with ZMQ, off by default **(ini only)** |

The full default of `sleepers3dplain` is `quark/podklad1 quark/podklad_betonowy1 0.24`.

## Keys read to no effect

These are taken with their value, so they do no harm, and do nothing.

| Key | In the log | What to use |
|---|---|---|
| `usevbo` | no longer supported | – |
| `gfx.usegles`, `gfx.angleplatform` | no longer supported | – |
| `gfx.framebuffer.width`, `gfx.framebuffer.height` | no longer supported | `gfx.buffer.percent` |
| `shadows` | – | `gfx.shadowmap.enabled` |
| `gfx.shadows.cab.range` | – | `shadowtune` |
| `gfx.gpucull.reflections` | – | – |
| `skyenabled` | – | the `sky` statement of the scenery |
| `hideconsole` | – | `showsystemconsole` |
| `slowmotion`, `smoothtraction` | – | – |
| `vr.backend` | – | there is only OpenXR |
| `sound.railsinging.volume`, `.range`, `.full`, `.decay`, `.nearboost` | – | set in the code |
| `deer.fleedistance` | – | `deer.reactiontime`, `deer.reactiondistance` |
| `gfx.water.fog` | – | the fog isn't drawn yet; only the panel of the weather shows its map |
| `feedbackmode 5` | – | the starter offers it as a serial port; the simulator has `uart` for that |

The second and the fourth number of `shadowtune` do nothing either.

Not even taken, so passed over as unknown words:

| Key | Why |
|---|---|
| `async.trainThreads` | Compared with a capital letter, while the keys are read in small ones: left so on purpose. The starter writes it |
| `extcam.cmd`, `extcam.rec`, `extcam.res` | Compiled only with `USE_EXTCAM_CAMERA`, which no build sets |
| `zmq.address` | Compiled only with `WITH_ZMQ`, off by default |
| `uart`, `uarttune`, `uartfeature`, `uarttachoscale`, `uartmainpercentage`, `uartdebug` | Only in a build without `WITH_UART`; it is on by default |
| `glutfont`, `pyscreenrendererpriority`, `sound.volume.paused` | Of older versions; the `eu07.ini` of the package still has them |

The keys which begin with `starter.` are the starter's own. The simulator passes them over.

## Keys which turn others off

- `loadtraction no` turns `enabletraction` and `livetraction` off.
- `vr.enabled yes` turns `vsync` and `gfx.skippipeline` off.
- In a network session and in a test run the weather model is off: `physics.weather`, `physics.snow` and `weather.scenerymodel` are taken as `no`
  and `weather.mode` as `scenery`. The log says so.
- `multisampling` and `gfx.antialiasing` set the same thing. The later one in the file counts.
- `movelight` and `scenario.date` set the same day. The later one counts. A file given with `-ini` and without either leaves the day of `eu07.ini`.
- A build without Python, WebAssembly or Lua takes `python.enabled`, `wasm.enabled` or `luascreens.enabled` as `no`.
- An effect the renderer can't start is turned off by it, with a line in the log.
- `physicslog yes` writes what `physicslog.trains` does and more.

## What the starter does to the file

- It writes the file of the profile, not the one of the game folder.
- It leaves the lines it doesn't know, with their comments.
- It turns these keys into comments on a save: `usevbo`, `gfx.usegles`, `gfx.angleplatform`, `gfx.framebuffer.width`, `gfx.framebuffer.height`, `shadows`,
  `gfx.shadows.cab.range`, `smoothtraction`, `skyenabled`, `hideconsole`, `slowmotion`, `gfx.postfx.tonemapping`.
- The keys below have another value in a file saved by the starter than the default of the simulator, even when nobody chose it:

| Key | Simulator | Starter |
|---|---|---|
| `gfxrenderer` | `default` (OpenGL) | `vulkan` |
| `gfx.gpucull` | no | yes |
| `gfx.textures.streaming` | yes with Vulkan, no with OpenGL | yes |

- For a key which isn't in the file it shows a default of its own. For two of them it is another one than the simulator goes by:
  `physics.derailment` is shown as `monitor` and is `new`, `deer` is shown as off and is on.
- The starter of the released simulator (its branch `main`) still writes `usevbo`, `shadows`, `gfx.usegles`, `gfx.angleplatform`,
  `gfx.shadows.cab.range` and the two keys of the frame buffer. With a simulator of `staging` its scale of the image does nothing.

## The files of the controls

`eu07_input-keyboard.ini`, `eu07_input-mouse.ini`, `eu07_input-gamepad.ini`, `eu07_input-uart.ini` and `eu07_input-editor.ini`. Each is looked for in the profile
first and then in the folder of the game, as `eu07.ini` is. Here **one line is one entry**. The names of the commands are in
`input/commanddescriptions.cpp`. An unknown command is logged and its entry left out.

Only the file of the keyboard is written by the starter. The others are edited by hand.

### eu07_input-keyboard.ini

`input/keyboardinput.cpp`: `recall_bindings()`, `recall_entry()`

`<command> [shift] [ctrl] <key> [// description]`

- Keys: letters, digits, `- = [ ] \ ; ' , . /`, `space`, `enter`, `backspace`, `tab`, `esc`, `pause`, `insert`, `delete`, `home`, `end`, `page_up`, `page_down`,
  `left`, `right`, `up`, `down`, `f1`–`f12`, `num_0`–`num_9`, `num_+ num_- num_* num_/ num_. num_enter`.
- `none` leaves the command without a key. A command which isn't in the file keeps its default key, unless the file gives that key to
  another command; the log tells of it.
- The space before `//` is needed. A line which begins with `//` is no comment here: the log says that the command `//` is unknown.
- An unknown key is logged, and the command is left with what the line had before it: with none, it has no key.
- There is no `alt`.

### eu07_input-editor.ini

`input/editorkeyboardinput.cpp`

The same form, only for the camera of the editor: `moveleft`, `moveright`, `moveforward`, `moveback`, `moveup`, `movedown`. Other commands, and the keys the editor uses
itself (`f1`–`f12`, `esc`, `tab`, `backspace`, `delete`, `enter`), are left out and logged. `shift` and `ctrl` are taken off, as they change the speed. The defaults are
W S A D E Q, or the arrows and Page Up and Page Down with the older way of moving.

### eu07_input-mouse.ini

`input/drivermouseinput.cpp`: `recall_bindings()`

`wheel <command up> <command down>`

There is nothing else to set: a line with another first word is passed over **without a message**.

### eu07_input-gamepad.ini

`input/gamepadinput.cpp`

| Line | Meaning |
|---|---|
| `deadzone <0–0.9>` | Part of the way of an axis which does nothing, 0.15 without the line |
| `button<n> <any word> <command>` | A button; the word (`impulse` by custom) isn't looked at |
| `button<n> mode <m>` | While it is held, the axes work in the mode `m` |
| `axis<n> <sets>` | One or more sets, below |

A set: `[mode<m>] [sensitivity <above 0, to 100>] <type>`, with one of the types:

| Type | Meaning |
|---|---|
| `3state <command> <command>` | The first for the axis over zero, the second for under zero |
| `value <command> <x or y>` | The value of the axis is the first (`x`, `1`) or the second (`y`, `2`) parameter. Any other word is `x` |
| `value_invert <command> <x or y>` | The same with the sign turned |

`mode` and `sensitivity` hold for the sets after them; a new `mode` puts the sensitivity back to 1. A set before any `mode` works when no
button of a mode is held. A line of an axis or a button the gamepad doesn't have is passed over **without a message**, and so is one with
another first word. The gamepad has to be plugged in as the simulator starts.

### eu07_input-uart.ini

`utilities/uart.cpp`: `add_binding()`

`<number of the input> impulse|value <command>` or `<number of the input> toggle <command on> <command off>`

The inputs are numbered 0 to 127, the bits of the packet of 16 bytes. An unknown type, an unknown command and an input out of the range are logged. The port itself is set with `uart` in `eu07.ini`.

## Mistakes which leave nothing in the log

| Mistake | What happens |
|---|---|
| A misspelt key | Passed over, and its value looked at as a key |
| A key without its value | Takes the next key for the value; that one is lost |
| Too few numbers after `uarttune`, `shadowtune`, `shakefactor`, `mousescale`, `headtrack`… | The next keys go in their place |
| `Yes`, `YES`, `on`, `tak` | Taken as `no` by most keys |
| A decimal comma, `0,5` | Only the part before the comma is taken |
| `eu07.ini` of the game folder changed while the profile has one | Not read |
| An unknown word for `physics.derailment`, `physics.collisions` | `new`; `yes` and, for collisions, `no` and `off` too |
| An unknown word for `weather.mode` | `scenery` |
| An unknown word for a level | `no`: the effect is off |
| An unknown word for `gfx.snow`, `gfx.fog` | The fullest one is on |
| An unknown word for `gfx.format.color`, `gfx.format.depth`, `gfx.postfx.motionblur.format`, `file.binary.terrain.checksum` | The setting stays as it was |
| `pause no` after a `pause yes` | The simulation is still paused |
| `calibratein`, `calibrateout` with a row out of the range | It goes to the last row |
| An option of a graphics card or of Vulkan with OpenGL | Read and not used |
