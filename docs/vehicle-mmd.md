# Vehicle looks, cab and sounds: the .mmd file

As of 26.12.2026. The sections and the keys the simulator reads from a `.mmd`: the models and their animations, the sounds, the
controls, gauges and lamps of the cab. Taken from the parser (`vehicle/dynamic/mmd.cpp`, `vehicle/cab/setup.cpp`,
`vehicle/Gauge.cpp`, `vehicle/Button.cpp`, `audio/sound.cpp`), not from older descriptions of the format. The physics of a vehicle
is in its `.fiz`: `docs/vehicle-fiz.md`.

## How the file is read

`vehicle/dynamic/mmd.cpp`: `LoadMMediaFile()`; `vehicle/cab/setup.cpp`: `LoadMMediaFile()`, `InitializeCab()`

The file is `<type>.mmd` in the folder of the vehicle. Without it the error log says `Failed to load appearance data for vehicle
<name>`.

- The file is a row of words separated by spaces, tabs, semicolons and ends of lines. Where a line ends doesn't matter.
- The case of the keywords doesn't matter.
- An unknown word is skipped without a message, and so are the values behind it, one by one. **A typo in a key leaves no trace in
  the log.**
- `include <file> <parameters> end` puts another file in place, as in a scenery. The file itself is read with three parameters:
  `(p1)` the name of the vehicle, `(p2)` its type, `(p3)` its replaceable texture. The cab is read without them, see below.
- A key given twice: the last one counts, unless stated otherwise.

The same file is read three times, each time for other keys:

| Reader | When | What it takes |
| --- | --- | --- |
| the vehicle | the vehicle is loaded | `models:`, `sounds:`, `locations:`, `internaldata:`. Gives `(p1)`, `(p2)`, `(p3)` |
| the sounds of the cab | the player enters the vehicle | from `internaldata:` to the end of the file. No parameters |
| the cab | the player enters a cab | from `cab<N>definition:` on, see "The cab". No parameters |

### Sections

| Section | Ends with |
| --- | --- |
| `models:` | `endmodels` |
| `sounds:` | `endsounds` |
| `locations:` | `endlocations` |
| `internaldata:` | the end of the file, so it has to be the last one. The definitions of the cabs are inside it |

**`locations:` should come before `sounds:`.** The sounds of the doors, the mirrors, the traction motors and the running noise are
given to the places known by then. Without places a sound of the doors, of the mirrors or `departuresignal:` goes nowhere; the
motors, their blowers and `outernoise:` get one place, the middle of the vehicle.

### Random sets

`utilities/utilities.cpp`: `deserialize_random_set()`

Where the tables say "random set", the value may be one name or a list in square brackets, with spaces around the brackets: `[
first second third ]`. One of them is drawn. A set may contain another set. A backslash in the name is turned into a slash.

### Mistakes which leave no trace

All of them were found in the vehicles of the package in December 2026. The game says nothing about any of them: something is silent
or doesn't move.

| Mistake | What happens |
| --- | --- |
| A misspelled key: `gengwaydetach:` for `gangwaydetach:` | The key is unknown, so it is skipped with its values. The gangway is uncoupled without a sound |
| A misspelled key inside a block: `unbrake: { soudmain: … }` for `soundmain:` | The block is read, without its sample. The brake is released without a sound |
| Something glued to the closing bracket: `curve: { … }.wav 100` | `}.wav` is not `}`, so the block goes on. It takes all that follows as its own keys, up to the next `}` standing alone: the end of the section, the coupling and the hose sounds |
| No space behind the opening bracket or the colon: `{soundmain:`, `radiostop_sw:radiostop` | Both words become one, which is unknown |
| A key without its colon: `radiocall3_sw {` | The key is unknown |
| A number missing at the end of a control | The next word is taken for the number, so the next control is lost as well |

A bracket needs a space on each side. When all the sounds from some place on are silent, look for a wrong bracket above that place.

## models:

`vehicle/dynamic/mmd.cpp`: `loadModelsSection()`

The first word is the main model, relative to the folder of the vehicle. A `#` at its end says that the model takes several
replaceable textures. The keys follow.

| Key | Values | Meaning |
| --- | --- | --- |
| `animations:` | up to 10 numbers | How many animated parts of each kind there are, see below. Has to come first |
| `lowpolyinterior:` | model | The simple interior, seen from outside and through the windows |
| `attachments:` | `{ model model … }` | More models drawn with the main one. Each may be a random set |
| `loads:` | `{ load: model … }` | The model for a load, by its name. The model may be a random set. The first entry for a load counts |
| `coupleradapter:` | model x y | The model of the coupler adapter and its position [m] |
| `brakemode:` | submodel | The knob of the brake setting (G/P/R) on the vehicle |
| `loadmode:` | submodel | The knob of the empty/loaded setting on the vehicle |

The model of a load is looked for in `loads:`, then as `<type>_<load>`, then as `<load>` in the folder of the vehicle. This is
done only when the vehicle takes loads (`LoadAccepted` in the `.fiz`). An empty vehicle has the load `none`.

### animations:

The numbers go in this order. A negative number ends the list; the kinds left out have none. Only the first `animations:` counts.
Without the key the log says `Animations tag is missing from the .mmd file "…"`.

| No. | Kind | Keys that use it |
| --- | --- | --- |
| 1 | wheels | `animwheelprefix:` |
| 2 | doors | `animdoorprefix:`, `animdoor:` |
| 3 | levers | none in the `.mmd` |
| 4 | buffers | none in the `.mmd` |
| 5 | bogies | none in the `.mmd` |
| 6 | pantographs | `animpant…prefix:`, `pantfactors:` |
| 7 | steam engine parts | `animpendulumprefix:`, `animslottedlever:` |
| 8 | door steps | `animstepprefix:` |
| 9 | mirrors | `animmirrorprefix:` |
| 10 | wipers | `animwiperprefix:`, `animwipers:` |

A prefix stands for numbered submodels: with `animwheelprefix: wheel` they are `wheel1`, `wheel2` and so on, up to the number in
`animations:`.

### Wheels, doors, steps, mirrors, wipers

| Key | Values | Meaning |
| --- | --- | --- |
| `animwheelprefix:` | prefix | The axles. With `Dl` or `Dt` other than `D` in the `.fiz` each axle turns by its own diameter, picked by the `Axle` arrangement |
| `animdoorprefix:` | prefix | The door wings, moved as the `.fiz` says. Odd numbers are on the left side, even ones on the right. Drawn moving up to 300 m |
| `animdoor:` | number `{ … }` | One wing with a movement of its own, see below |
| `animstepprefix:` | prefix | The door steps, shifted or turned by `PlatformOpenMethod` of the `.fiz`. Up to 150 m |
| `animmirrorprefix:` | prefix | The mirrors. The position of the submodel says whether it is at the front or at the rear. Up to 150 m |
| `animwiperprefix:` | prefix | The wipers: `<prefix>N_p1` and `<prefix>N_p2` the arms, `<prefix>N_p3` the blade, `<prefix>N_guma` the rubber |
| `animwipers:` | `arm\|arm2\|blade` for each wiper | The parts of the wipers by their names instead of the prefix. The later parts may be left out |

`vehicle/doorwings.h`: the keys of `animdoor:`, all optional; what is left out stays as in the `.fiz`:

| Key | Meaning |
| --- | --- |
| `type:` | `Shift`, `Rotate`, `Fold` or `Plug` |
| `range:` | How far the wing goes, as `MaxShift` of the doors in the `.fiz` |
| `rangeout:` | How far a plug door comes out before it slides |

Wrong data in the block is reported as `Bad model: <file> - animdoor: …`.

### Pantographs

`vehicle/dynamic/mmd.cpp`: `loadModelsPantographLowerKeyword()`, `loadModelsPantographUpperKeyword()`,
`loadModelsPantographClipKeyword()`

| Key | Values | Meaning |
| --- | --- | --- |
| `animpantrd1prefix:`, `animpantrd2prefix:` | prefix | The two lower arms |
| `animpantrg1prefix:`, `animpantrg2prefix:` | prefix | The two upper arms |
| `animpantslprefix:` | prefix | The shoe. With it the pantograph moves, up to 300 m |
| `pantfactors:` | x1 x2 h1 h2 | Positions of the first and the second pantograph along the vehicle and the heights of their shoes [m] |
| `animpantclipprefix:` | prefix | A raising recorded in the model (`<prefix>N`), from `MinH` to `MaxH` of the `.fiz`, in place of the arms |
| `animpantprefix:` | none | Has no effect |

- The lengths and the angles of the arms are measured from the submodels. A missing one is reported as `Bad model: <file> - missed
  submodel <name>`. A shoe scaled by more than 0.1% is reported as well.
- The numbers of `pantfactors:` are used only for a pantograph whose shoe could not be measured. The key still matters: **without
  `pantfactors:` the sounds of the pantographs don't play**, as it makes their places. So does `pantfactors:` placed after
  `sounds:`.
- `animpantclipprefix:` needs the pantographs in `animations:`, a `CurrentCollector` in the `.fiz` and `MaxH` above `MinH`.

### Steam engines

| Key | Values | Meaning |
| --- | --- | --- |
| `pistonfactors:` | none | Makes the vehicle a steam engine. No numbers are read |
| `animpendulumprefix:` | prefix `pendulumamplitude:` degrees | Up to 4 swinging parts and how far they swing. The word behind the prefix is always taken, so the amplitude can't be left out |
| `animslottedlever:` | submodel axle radius y z angle | A slotted lever moved by a crank: the axle, the radius of the crank [m], the pin of the lever [m] and the angle of the crank [deg] |
| `animpistonprefix:`, `animconrodprefix:`, `animreturnprefix:`, `animexplinkprefix:` | prefix | Read, no effect |

## locations:

`vehicle/dynamic/mmd.cpp`: `loadLocationsSection()`

The places the sounds come from. Each list ends with the word `end`. Positions are along the vehicle in metres from its middle;
**ahead of the middle is negative**.

| Key | Values | Meaning |
| --- | --- | --- |
| `doors:` | pairs: position `left`, `right` or `both` | The doors, and the loudspeakers at them |
| `mirrors:` | positions | Each one is a pair of mirrors, left and right |
| `tractionmotors:` | positions | The traction motors and their blowers |
| `bogies:` | positions | Where the running noise (`outernoise:`) comes from |

```
locations:
  doors: -6.2 both 6.2 both end
  bogies: -5.0 5.0 end
endlocations
```

## How a sound is written

`audio/sound.cpp`: `deserialize()`, `deserialize_legacy()`, `deserialize_mapping()`; `audio/audio.cpp`: `create()`

Every sound key takes either form.

**The short form**: the samples, then the numbers the key takes. "Single" keys take one sample, "three part" keys take three: the
start, the middle (looped) and the end. The numbers always go in this order, and only those the key takes may be written:

| Numbers | Meaning |
| --- | --- |
| range | How far the sound is heard [m]. −1: everywhere. Another number below 0: equally loud up to that distance, then it fades |
| amplitude | Two numbers, a factor and an offset: volume = factor × value + offset |
| frequency | Two numbers, a factor and an offset: pitch = factor × value + offset |

**The block form**: `{ key: value … }`, the same for all the keys.

| Key | Values | Meaning |
| --- | --- | --- |
| `soundmain:` | random set | The main sample. One of the set is drawn for every playing; a loop, or a sound with `soundbegin:`, keeps the one drawn at the load |
| `soundbegin:`, `soundend:` | random set | Played before and after the main one. The same sample as the main one is left out |
| `soundset:` | three samples | Start, main and end in one key. Each may be a random set |
| `soundN:` | random set | A table of samples: this one from the value N on, for example `sound30:` |
| `pitchN:` | number | The pitch of the sample N against its neighbours in the table: between two samples the pitch passes from one to the other. Has to stand after its `soundN:`. Zero or less is taken as 1 |
| `crossfade:` | 0–100 | The part of the range of a table sample taken by the passage to the next one [%] |
| `pitchvariation:` | 0–1 | Random change of the pitch, half of it either way |
| `startoffset:` | 0–1 | Where in the sample the playing starts |
| `placement:` | word | `internal`, `engine`, `external`, `general` or `custom`: where the source is, which decides how it is muffled |
| `offset:` | `[ x y z ]` | The position of the source [m] |
| `range:` | number | As in the short form |
| `amplitudefactor:`, `amplitudeoffset:` | number | As in the short form |
| `frequencyfactor:`, `frequencyoffset:` | number | As in the short form |
| `soundproofing:` | `[ 6 numbers ]` | The volume that gets to each of the six listeners, 0–1; −1 leaves the default. The order is under "Soundproofing" |
| `inside:` | `{ … }` | Another definition, heard instead of this one inside of the vehicle. Has to be of the same kind: a single sample or a table |

- A sample is looked for in the folder of the vehicle, then, with a folder in the name, by that path, then in `sounds/`. The
  extension doesn't matter: `.ogg`, `.flac`, `.wav`, `.opus` and `.mp3` are tried in this order. A missing one is reported as `Bad
  file: failed to locate audio file "…"`.
- An `inside:` of the other kind is reported as `Bad sound: inside variant …` and ignored.
- A `soundN:` without a readable number is reported as `Bad data: …` and left out.
- The default range is 50 m, unless the tables below say otherwise.

```
compressor: { soundbegin: spr_start soundmain: spr soundend: spr_stop range: 60 placement: engine }
compressor: spr_start spr spr_stop 60
```

## sounds:

`vehicle/dynamic/mmd.cpp`: `loadSoundsSection()`

"Numbers" are those of the short form. In the block form the same corrections are applied to the factors, so the notes about
dividing apply to both.

### Engines and motors

| Key | Kind | Numbers | Meaning |
| --- | --- | --- | --- |
| `engine:` | single | range, amplitude, frequency | The engine. The amplitude factor is divided by `nmax`·60 + 3·`Power` of the `.fiz`, except for diesel engines. Only with power over 0 |
| `tractionmotor:` | single | range, amplitude, frequency | The traction motors. The amplitude factor is divided by `nmax`·60 + 3·`Power`. Only with power over 0 |
| `tractionacmotor:` | single | range, amplitude, frequency | The motors fed by inverters. Only with power over 0 |
| `motorblower:` | single | range, amplitude, frequency | The blowers of the motors. Both factors are divided, see below |
| `inverter:` | single | range, amplitude, frequency | The inverter |
| `ventilator:` | single | range, amplitude, frequency | The fan of the resistors. Both factors are divided by `RVentnmax` of the `.fiz` |
| `transmission:` | single | range | The gear. Amplitude 0.029 and 0.1, frequency 0.005 and 1 |
| `dieselinc:` | single | range | The diesel engine speeding up |
| `turbo:` | three part | range | The turbocharger |
| `fakeengine:` | single | none | Looped while the line breaker is closed. Its factors, given in a block, make it follow the share of the force of the induction motors, 0–1 |
| `genset:` | single | range, amplitude, frequency | The generating set of a dual-mode vehicle |
| `gensetinc:` | single | range | The generating set speeding up |
| `gensetignition:`, `gensetshutdown:` | single | none | The generating set started and stopped |
| `oilpump:`, `fuelpump:`, `waterpump:`, `waterheater:` | single | none | The pumps and the water heater |
| `radiatorfan1:`, `radiatorfan2:` | single | none | The fans of the main and of the auxiliary circuit |

- The three keys "only with power over 0" are not recognised for a vehicle without power, and their values are then read as words
  of the section.
- `motorblower:` with a positive speed of the blowers in the `.fiz` is divided by speed·`nmax`·60 + 3·`Power`. With a negative one
  it is divided by that speed without its sign, or by 1 when the sound has a start or an end.

### Brakes

| Key | Kind | Numbers | Meaning |
| --- | --- | --- | --- |
| `brakesound:` | single | amplitude, frequency | Braking. The frequency factor is divided by 1 + `Vmax`. Range 100 m |
| `brake:` | single | range, amplitude | The squeal. An amplitude factor over 10 (the old meaning of the number) is taken as 1 with the offset 0. Range 100 m |
| `unbrake:` | single | range | The brake released |
| `brakeacc:` | single | none | The accelerator of the distributor |
| `brakecylinderinc:`, `brakecylinderdec:` | single | none | The pressure in the cylinders rising and falling |
| `epbrakeinc:`, `epbrakedec:` | single | none | The same with the electropneumatic brake |
| `emergencybrake:` | single | none | The emergency brake |
| `releaser:` | three part | range | The releaser |
| `springbrake:`, `springbrakeoff:` | single | none | The spring brake applied and released |

### Running, horns and equipment

| Key | Kind | Numbers | Meaning |
| --- | --- | --- | --- |
| `wheel_clatter:` | see below | | The wheels on the rail joints |
| `outernoise:` | single | amplitude, frequency | The running noise, at each of `bogies:`. Both factors are divided by 1 + `Vmax`. The thresholds of a sample table are speeds. Range 200 m |
| `wheelflat:` | single | frequency | A flat wheel. Range 200 m |
| `curve:` | single | range | The squeal in a curve. Range 200 m |
| `derail:` | single | range | A derailment. Range 400 m |
| `horn1:`, `horn2:`, `horn3:` | three part | range | The low horn, the high horn and the whistle. Range 1000 m |
| `sand:` | three part | range | Sanding |
| `compressor:`, `compressoridle:` | three part | range | The compressor working and idling |
| `small-compressor:` | three part | range | The small compressor of the pantographs |
| `converter:` | three part | range | The converter |
| `brakingresistorventilator:` | three part | range | The fan of the braking resistors |
| `heater:`, `battery:` | single | none | The train heating and the battery |
| `pantographup:`, `pantographdown:` | single | none | The pantograph reaching the wire and lowered. Need `pantfactors:` |
| `pantographarc:` | single | none | The arc between the pantograph and the wire. Without the key a generated sound is played. Range 250 m |
| `unloading:`, `loading:` | single | none | The load exchange. Range minus half the length of the vehicle |

`wheel_clatter:` takes the range, then for each axle its position (negative = ahead of the middle) and its sound, and the word
`end`:

```
wheel_clatter: 100 -6.0 stuk1 -3.5 stuk2 3.5 stuk1 6.0 stuk2 end
```

There are no braces around the axles: a `{` there would be read as an axle at 0. The sound of one axle can be a block, for example
`-0.43 { soundmain: [ a.wav b.wav ] }`.

The snow drawn on the tracks (`gfx.snow`, `physics.snow`) is cleared up to the wheels by these positions too, where those of a bogie
are around its pivot (the middle between its first and its last axle within 0.3 m of half of `Bd`); otherwise by `Ad` of the `.fiz`.

### Doors, mirrors and announcements

They sound at the places in `locations:`.

| Key | Kind | Numbers | Meaning |
| --- | --- | --- | --- |
| `dooropen:`, `doorclose:` | single | none | The door opening and closing |
| `doorlock:`, `doorunlock:` | single | none | The door locked and unlocked |
| `doorstepopen:`, `doorstepclose:` | single | none | The door step |
| `doorpermit:` | single | none | The permit to open the door given |
| `mirroropen:`, `mirrorclose:` | single | none | The mirrors |
| `departuresignal:` | three part | range | The departure signal, from the loudspeakers at the doors. Range 25 m |
| `announcements:` | `{ … }` | | The passenger information, see below |

The keys of `announcements:`, each with one sound: `near_stop:` (coming to the stop), `stop:` (at the stop), `next_stop:` (the
next stop), `destination:` (the end of the journey), `chime:` (played before an announcement). `soundproofing: [ 6 numbers ]`
applies to all of them. An unknown key is skipped with one word behind it.

### Defaults

`vehicle/dynamic/mmd.cpp`: `assignDefaultMMediaSounds()`

Rail vehicles get these samples for the keys left out:

| Key | Sample |
| --- | --- |
| `wejscie_na_bezoporow:` (with power) | `wejscie_na_bezoporow` |
| `wejscie_na_drugi_uklad:` (with power) | `wescie_na_drugi_uklad` |
| `unbrake:` | `[1007]estluz` |
| `couplerattach:`, `couplerdetach:` | `couplerattach_default`, `couplerdetach_default` |
| `couplerstretch:`, `bufferclamp:` | `couplerstretch_default`, `bufferclamp_default` |
| `wheelflat:` | `lomotpodkucia`, frequency 0.23 and 0 |
| `curve:` | `curve` |

## internaldata: of the vehicle

`vehicle/dynamic/mmd.cpp`: `loadInternalDataSection()`

| Key | Values | Meaning |
| --- | --- | --- |
| `cab0model:`, `cab1model:`, `cab2model:` | model or `none` | The models of the cabs: 0 the machine room, 1 the front cab, 2 the rear cab |
| `jointcabs:` | yes/no | The cabs share one interior |
| `cablight:` | 9 numbers | The light of the cab. Only the 4th to 6th number are used, the red, green and blue, 0–255 |
| `driver1pos:`, `driver2pos:` | x y z | Where the figure of the driver stands, in the cab 1 and 2 [m] |
| `driver1sitpos:`, `driver2sitpos:` | x y z | Where the figure sits [m] |
| `mechspring:` | ks kd x y z limit roll pitch | The shaking of the driver: spring and damping, the jolts in the three directions, their limit, the tilts. Defaults of the last six: 0.2 0.2 0.1, 2, 0.05 0.1 |
| `enginespring:` | scale offset factor offset factor | The shaking by the diesel engine: strength, the engine speed [rev/min] at which it comes in and how quickly, the same for going out. Defaults 2, 90 0.3, 600 0.5 |
| `huntingspring:` | scale frequency begin end | Hunting: strength, frequency, the speeds at which it starts and is full [km/h]. Defaults 1 1 0 0. Works only with the first speed over 0 |
| `soundproofing:` | 30 numbers | See "Soundproofing" |
| `pydestinationsign:` | `{ … }` | The destination sign drawn by a Python script |
| `luadestinationsign:`, `wasmdestinationsign:` | `{ … }` | The same with a Lua or a WebAssembly script, see `docs/script_screens_doc.md` |
| `destinationsignbackground:` | texture | The blank sign. The older place of `background:` |
| `destinationsigntype:` | word | `electronic`: the sign is blank without power and on a carriage left without an engine. `printed`: it shows its destination all the time, also when it's lit from behind and the light is off. Without the key a sign is electronic if its submodel gives light. Any other word is reported as `Bad config: unknown destinationsigntype: "…"` |

`pydestinationsign:` starts with the script, relative to the folder of the vehicle when it has no path. Its keys are `instance:`,
`parameters:` and `background:`. A script of the other two kinds outside of the game's folder is reported as `Bad script sign: "…"
leads outside the game's folder`.

### Sounds of the vehicle in internaldata:

| Key | Kind | Numbers | Meaning |
| --- | --- | --- | --- |
| `ignition:`, `shutdown:` | single | none | The engine started and stopped |
| `linebreakerclose:`, `linebreakeropen:` | single | none | The line breaker |
| `relay:` | single | none | The relays of the controller |
| `shuntfield:` | single | none | The field shunts |
| `wejscie_na_bezoporow:` | single | none | The last resistor cut out |
| `wejscie_na_drugi_uklad:` | single | none | The change of the motor grouping |
| `directionrelay_d:`, `directionrelay_r:`, `directionrelay_n:` | single | none | The direction relay: forward, reverse, neutral |
| `pneumaticrelay:` | single | none | The pneumatic relay |
| `startjolt:` | single | none | The jolt of a start |
| `engageslippery:` | single | amplitude, frequency | The clutch slipping. The frequency factor is divided by 1 + `nmax` |
| `retarder:` | single | amplitude, frequency | The retarder |
| `slipperysound:` | single | amplitude | The wheel slip. The factor is divided by 1 + `Vmax`. Range 100 m |
| `wiperfrompark:`, `wipertopark:` | single | none | The wiper leaving the park position and coming back |
| `wiperair:` | single | none | Looped while the air moves a pneumatic wiper |
| `couplerattach:`, `couplerdetach:` | single | none | The coupler |
| `brakehoseattach:`, `brakehosedetach:` | single | none | The hose of the brake pipe |
| `mainhoseattach:`, `mainhosedetach:` | single | none | The hose of the main pipe |
| `controlattach:`, `controldetach:` | single | none | The control cable |
| `gangwayattach:`, `gangwaydetach:` | single | none | The gangway |
| `heatingattach:`, `heatingdetach:` | single | none | The heating cable |
| `couplerstretch:`, `couplerstretch_loud:` | single | none | The couplers pulled tight, gently and hard |
| `bufferclamp:`, `bufferclamp_loud:` | single | none | The buffers pushed together, gently and hard |
| `coupleradapterattach:`, `coupleradapterremove:` | single | none | The coupler adapter put on and taken off |

### Soundproofing

`vehicle/DynObj.h`: `m_soundproofing`

`soundproofing:` in `internaldata:` is five rows of six numbers: the part of the volume that gets to the listener, 0–1. −1 leaves
the default. The columns are the same as in the `soundproofing:` of a single sound, of a control and of `announcements:`.

| Source | Rear cab | Engine room | Front cab | Open window | Camera on the vehicle | Free camera |
| --- | --- | --- | --- | --- | --- | --- |
| `internal` | 1 | 0.20 | 1 | 0.65 | 0.20 | 0.20 |
| `engine` | 0.20 | 1 | 0.20 | 0.65 | 0.65 | 0.65 |
| `external` | 0.20 | 0.20 | 0.20 | 0.65 | 0.65 | 1 |
| ambient sounds from outside | 0.01 | 0.01 | 0.01 | 0.20 | 0.20 | 1 |
| `custom` | 1 | 1 | 1 | 1 | 1 | 1 |

## internaldata: sounds of the cab

`vehicle/cab/setup.cpp`: `LoadMMediaFile()`

They are read from `internaldata:` to the end of the file, so they may stand before or between the definitions of the cabs. All of
them are single, inside the vehicle. The range is 7.5 m; that of `brakesound:`, `runningnoise:`, `resonancenoise:`, `windsound:`,
`huntingnoise:` and `rainsound:` is −1, heard everywhere. A sound without an `offset:` of its own is placed at the control it
belongs to, and without one in the middle of the cab.

| Key | Numbers | Meaning |
| --- | --- | --- |
| `ctrl:`, `ctrlscnd:` | none | The master controller and the second controller |
| `reverserkey:` | none | The reverser |
| `switch:`, `pneumaticswitch:` | none | An electric and a pneumatic switch: played by the controls without sounds of their own |
| `buzzer:`, `buzzershp:` | none | The buzzer of the vigilance device and of the cab signalling (SHP) |
| `etcsinfo:`, `etcsoverspeed:`, `etcswarning:`, `etcsclick:` | none | The ETCS sounds: information, overspeed, warning, the click of a touch |
| `radiostop:` | none | The Radio-Stop signal |
| `slipalarm:` | none | The alarm of the wheel slip |
| `distancecounter:` | none | The distance counter reaching the length of the train |
| `tachoclock:` | none | The clockwork of the speed recorder. Placed at the tachometer |
| `fadesound:` | none | The background sound of the cab |
| `rainsound:` | none | The rain on the roof. Default `rainsound_default` |
| `airsound:`, `airsound2:`, `airsound3:`, `airsound4:`, `airsound5:` | amplitude | The air of the driver's brake valve: braking, releasing (filling the brake pipe), emergency braking, the outlet of the control wave, the outlet of the time reservoir. The last three are used only by the valves of the FV4a kind |
| `localbrakesound:`, `localbrakesound2:` | amplitude | The air of the local brake released and applied. Defaults: `airsound:` and `airsound2:` |
| `brakesound:` | amplitude, frequency | Braking heard in the cab |
| `runningnoise:` | amplitude, frequency | The running noise in the cab |
| `resonancenoise:` | amplitude, frequency | The resonance of the body |
| `windsound:` | amplitude, frequency | The wind |
| `huntingnoise:` | amplitude, frequency | Hunting |

The frequency factor of the last five is divided by the top speed.

## The cab

`vehicle/cab/setup.cpp`: `InitializeCab()`, `loadDriverPlace()`, `loadCabKeyword()`; `vehicle/cab/cab.cpp`: `Load()`

`cab0definition:` is the machine room, `cab1definition:` the front cab, `cab2definition:` the rear one. The start of a definition
has a fixed order:

| Order | What | Values |
| --- | --- | --- |
| 1 | `cablight:`, optional | 9 numbers, not used here. The vehicle reads the same entry, see above |
| 2 | the box of the cab | x1 y1 z1 x2 y2 z2 [m]: the space the driver can walk in. The first corner has the lower numbers, the second one the higher |
| 3 | `driver<N>angle:`, optional | Where the driver looks: to the side and up [deg] |
| 3 | `driver<N>pos:`, optional | Where the driver stands [m] |
| 3 | `driver<N>sitpos:`, optional | Where the driver sits [m]. Without it the same as standing |

The three entries of the driver go in any order. One with the number of another cab, or further in the definition, is left out without a
message.

A word in place of the first number of the box is reported and taken as 0. The rest of the definition may go in any order:

| Key | Values | Meaning |
| --- | --- | --- |
| `cab<N>model:` | model or `none` | The model of the cab. Has to come before the controls, as it clears them. With `none` in cab 1 the controls are looked for in the main model |
| controls, gauges, lamps | | See the tables below |
| `blind:` | `{ submodel axis length mode … }` | A roller blind, see "Blinds" |
| `pyscreen:` | `{ script target: … }` | A screen drawn by a Python script, see "Screens" |
| `luascreen:`, `wasmscreen:` | `{ script target: … }` | The same with a Lua or a WebAssembly script, see `docs/script_screens_doc.md` |
| `pyscreenupdatetime:` | ms | How often the Python screens without an `updatetime:` are refreshed |
| `fmradio:` | word | A broadcast receiver: `wooden`, any other word is a cheap one |
| `fmradiospeaker:` | submodel | Where the receiver is heard from. A missing one is reported as `Bad config: failed to locate fm radio speaker submodel "…"` |

**A definition does not end where the next cab begins.** It is read to `cab0definition:` or to the end of the file, so the
controls of `cab2definition:` standing behind `cab1definition:` are read for cab 1 as well: they replace the controls of the same
key and add those the first cab hasn't got. For this reason `cab0definition:` belongs at the end. A control the cab hasn't got,
but the next one has, shows up in the log as a missing submodel.

### Screens

`vehicle/cab/cab.cpp`: `deserialize_mapping()`; `vehicle/cab/screens.cpp`: `find_screen_surface()`

`pyscreen:` starts with the script, relative to the folder of the vehicle when it has no path.

| Key | Meaning |
| --- | --- |
| `target:` | The submodel whose texture is replaced by the screen, or `none` |
| `updatetime:` | [ms] Over 0: the refresh time, but not shorter than the setting of the user. 0: the longer one of the setting of the user and `pyscreenupdatetime:`. Under −1: exactly that many ms, without the sign |
| `parameters:` | `key=value` pairs joined with `&`, given to the script |

The older form without a block is `pyscreen: <submodel> <script>`. An unknown key in the block is taken for it: the key becomes
the target, the next word the script, and the reading of the block ends there. A submodel that is missing or has no texture of its
own is reported in the log as `… - Ignoring screen`.

## How a control or a gauge is written

`vehicle/Gauge.cpp`: `Load()`, `Load_mapping()`

```
hvoltage: volt rot 0.000198 0 0.1
battery_sw: { bateria mov 0.01 0 0.1 type: toggle soundinc: hebel_on sounddec: hebel_off }
```

The base part is `submodel animation scale offset friction`, in both forms. The value shown is value × scale + offset.

| Animation | Movement |
| --- | --- |
| `rot` | Turned; 1 is a full turn |
| `mov` | Shifted; 1 is a metre along the axis of the submodel |
| `wip` | Turned together with its child and grandchild |
| `dgt` | A counter: the children whose names start with a digit are the drums, `0` the lowest digit |
| `rotvar`, `movvar` | As `rot` and `mov`, with a scale changing along the way. Two more numbers follow the friction: the end value and the scale at it. The scale goes from the first one at 0 to the second one at the end value. In a pressure gauge the end value is in bar, unlike the scales |
| other | Does not move |

- Friction is the time in seconds the pointer needs to follow; 0 follows at once.
- The submodel is looked for in the model of the cab and then in `lowpolyinterior:`, by its name and with `_off` added. A missing
  one is reported as `Bad model: failed to locate sub-model "…" in 3d model(s) of "…"`.
- A submodel with `_on` added, when there is one, is shown in place of the other while the control is active. Only the controls
  marked "lit" in the tables have such a state.

The block form takes these keys behind the base part:

| Key | Values | Meaning |
| --- | --- | --- |
| `type:` | word | `toggle` stays where it is put (default); `push`, `impulse` and `return` spring back; `pushtoggle` is both; `delayed` is a push button, with which `dooralloff_sw:` and `doorstep_sw:` act when it is let go |
| `soundinc:`, `sounddec:` | sound | Moved to a higher and to a lower value |
| `soundN:` | sound | Moved to the value N, for example `sound0:`. Goes before the two above |
| `soundon:`, `soundoff:` | sound | The control becoming active and inactive |
| `soundproofing:` | `[ 6 numbers ]` | For the sounds of the control without one of their own |
| `amplitudefactor:` | number | The volume of all the sounds of the control, multiplied by their own one. 1 by default |
| `scaletable:` | `[ value shown, value shown, … ]` | An uneven scale, in place of the scale and the offset: at least two pairs, straight lines between them. In turns or metres |
| `drag:` | `up`, `down`, `left`, `right`, `yes`, `no` | The mouse drags the control in this direction to any position. `yes` is `up`. For `universal<N>:`, `wiper<N>drive:` and `wiper<N>reducer:` |
| `duplicate:` | yes/no | Another submodel of a control defined earlier in this cab, moving together with it. Its own sounds are left out |

- An unknown key is skipped without a message.
- A wrong table is reported as `Bad model: malformed scaletable of a gauge…`, an unknown direction as `Bad model: unknown drag
  direction "…"…`.
- The key of a control given again without `duplicate: yes` replaces the control. The gauges marked "many" below don't: each entry
  is one more gauge.

## Controls

`vehicle/cab/setup.cpp`: `initializeMappedGauge()`, `initializeStateGauge()`, `initializeBoolGauge()`, `initializeIntGauge()`

A control that the cab doesn't define can still be worked with the keyboard, unless the command itself needs it.

### Driving

| Key | Control |
| --- | --- |
| `mainctrl:` | The master controller |
| `scndctrl:` | The second controller |
| `jointctrl:` | One lever for the power and the brakes |
| `dirkey:` | The reverser |
| `dirforward_bt:`, `dirneutral_bt:`, `dirbackward_bt:` | The buttons of the direction. Lit with the direction set |
| `shuntmodepower:` | The power lever of the shunt mode. Many |
| `autorelay_sw:` | Automatic notching |
| `maxcurrent_sw:` | The threshold of the overload relay, low or high |
| `stlinoff_bt:` | Opens the line contactors |
| `fuse_bt:` | Resets the overload relay of the motors |
| `relayreset1_bt:`, `relayreset2_bt:`, `relayreset3_bt:` | Reset the relays given in the `.fiz` |
| `emergencymotors_sw:` | Running on part of the motors |
| `emergencyexcitation_sw:` | The emergency excitation of the generator |
| `tempomat_sw:`, `tempomatoff_sw:` | The cruise control on and off. Lit with it active |
| `speedinc_bt:`, `speeddec_bt:` | The speed of the cruise control up and down. Lit with it active |
| `speedctrlpowerinc_bt:`, `speedctrlpowerdec_bt:` | Its power up and down. Lit with it active |
| `speedbutton0:` … `speedbutton9:` | Its buttons with the speeds. Lit with it active |
| `inverterenable1_bt:` … `inverterenable12_bt:` | Switch an inverter on |
| `inverterdisable1_bt:` … `inverterdisable12_bt:` | Switch an inverter off |
| `invertertoggle1_bt:` … `invertertoggle12_bt:` | Switch an inverter over |

### Brakes and safety

| Key | Control |
| --- | --- |
| `brakectrl:` | The driver's brake valve |
| `localbrake:` | The local brake |
| `manualbrake:` | The hand brake. Many |
| `alarmchain:` | The emergency brake handle |
| `brakeprofile_sw:` | The brake setting on one knob |
| `brakeprofileg_sw:` | The brake setting G or P |
| `brakeprofiler_sw:` | The brake setting P or R |
| `brakeopmode_sw:` | The mode of the driver's brake valve: PS, PN, EP, MED |
| `releaser_bt:` | The releaser |
| `springbraketoggle_bt:` | The spring brake on one switch. Many |
| `springbrakeon_bt:`, `springbrakeoff_bt:` | The spring brake applied and released |
| `universalbrake1_bt:`, `universalbrake2_bt:`, `universalbrake3_bt:` | The buttons with the functions given in the `.fiz` |
| `epbrake_bt:` | The electropneumatic brake |
| `sand_bt:`, `autosandallow_sw:` | Sanding and the automatic sanding |
| `antislip_bt:` | The anti-slip brake |
| `signalling_sw:` | The signalling of the braking of a multiple unit |
| `security_reset_bt:` | The button of the vigilance device |
| `shp_reset_bt:` | The button of the cab signalling (SHP) of its own |

### Current, engine and auxiliaries

| Key | Control |
| --- | --- |
| `battery_sw:`, `batteryon_sw:`, `batteryoff_sw:` | The battery: one switch, or a button for each way |
| `cabactivation_sw:` | The activation of the cab |
| `main_sw:`, `main_on_bt:`, `main_off_bt:` | The line breaker or the start of the engine |
| `mainb_sw:`, `mainb_on_bt:`, `mainb_off_bt:` | The same in the second vehicle in multiple |
| `mainc_sw:`, `mainc_on_bt:`, `mainc_off_bt:` | The same in the third one |
| `ignitionkey:` | The ignition key, turned while the engine is started or runs. Moves on its own, not worked with the mouse |
| `pantfront_sw:`, `pantrear_sw:` | The front and the rear pantograph raised. Many |
| `pantfrontoff_sw:`, `pantrearoff_sw:` | The same lowered. Many |
| `pantalloff_sw:` | All of them lowered |
| `pantselect_sw:` | The choice of the pantographs. Many |
| `pantselected_sw:`, `pantselectedoff_sw:` | The chosen ones raised and lowered |
| `pantvalves_sw:`, `pantvalvesupdate_bt:`, `pantvalvesoff_bt:` | The valves of the chosen pantographs: one switch, or a button to set them and one to close them |
| `pantcompressor_sw:`, `pantcompressorvalve_sw:` | The small compressor and the valve which joins it to the pantographs |
| `compressor_sw:`, `compressorlocal_sw:`, `compressorlist_sw:` | The compressors: of the train, of this unit, with a choice of settings |
| `converter_sw:`, `converteroff_sw:`, `converterlocal_sw:` | The converter: on, off, of this unit |
| `converterfuse_bt:` | Resets the overload relay of the converter |
| `trainheating_sw:` | The train heating |
| `fuelpump_sw:`, `oilpump_sw:`, `oilfuelpump_sw:` | The fuel pump, the oil pump, both on one switch |
| `waterpump_sw:`, `waterpumpbreaker_sw:` | The water pump and its circuit breaker |
| `waterheater_sw:`, `waterheaterbreaker_sw:` | The water heater and its circuit breaker |
| `watercircuitslink_sw:` | Joins the two water circuits |
| `coolingauto_sw:`, `watershutters_sw:`, `oilshutters_sw:`, `radiatorfan_sw:` | The radiators: automatic, the shutters of the water and of the oil, the fan. For `CoolingModel=HeatBalance` in the `.fiz` |
| `coolingfans_sw:` | The fans of the resistors forced on. Many |
| `motorblowersfront_sw:`, `motorblowersrear_sw:`, `motorblowersalloff_sw:` | The blowers of the motors: front, rear, all off |
| `tractionmode_sw:` | A dual-mode vehicle: the wire or the generating set |
| `genset_sw:`, `genset_on_bt:`, `genset_off_bt:` | The generating set: one switch, or a button for each way |

### Lights

| Key | Control |
| --- | --- |
| `lights_sw:` | The switch of all the lights, with the sets of the `.fiz` |
| `upperlight_sw:`, `leftlight_sw:`, `rightlight_sw:` | The headlights at the front |
| `leftend_sw:`, `rightend_sw:` | The red lights at the front |
| `rearupperlight_sw:`, `rearleftlight_sw:`, `rearrightlight_sw:` | The headlights at the rear |
| `rearleftend_sw:`, `rearrightend_sw:` | The red lights at the rear |
| `dimheadlights_sw:`, `moderndimmer_sw:` | The dimming of the headlights, the older one and the one with several positions |
| `cablight_sw:`, `cablightdim_sw:` | The light of the cab and its dimming. The first one: many |
| `instrumentlight_sw:`, `dashboardlight_sw:`, `timetablelight_sw:` | The lights of the instruments, the desk and the timetable |
| `compartmentlights_sw:`, `compartmentlightson_sw:`, `compartmentlightsoff_sw:` | The lights of the compartments: one switch, or a button for each way |

### Doors

| Key | Control |
| --- | --- |
| `door_left_sw:`, `door_right_sw:` | The doors of a side, open and closed |
| `doorlefton_sw:`, `doorrighton_sw:` | The doors of a side open |
| `doorleftoff_sw:`, `doorrightoff_sw:` | The doors of a side closed |
| `doorallon_sw:`, `dooralloff_sw:` | All doors open; all doors closed. The second one is lit with a door open |
| `doorleftpermit_sw:`, `doorrightpermit_sw:` | The permit to open a side. Lit with it given |
| `doorpermitpreset_sw:` | The choice of the side |
| `doormode_sw:` | The doors worked by the driver alone. Many |
| `doorstep_sw:` | The door steps. Lit with them switched on |
| `door_signalling_sw:` | The lock of the doors |
| `departure_signal_bt:` | The departure signal |
| `mirrors_sw:` | The mirrors kept folded. Many |

### Radio, horns and the rest

| Key | Control |
| --- | --- |
| `radio_sw:`, `radioon_sw:`, `radiooff_sw:` | The radio: one switch (many), or a button for each way |
| `radiofuse_sw:`, `radiofuseon_sw:`, `radiofuseoff_sw:` | Its circuit breaker: one switch (many), or a button for each way |
| `radiochannel_sw:`, `radiochannelprev_sw:`, `radiochannelnext_sw:` | The channel |
| `radiovolume_sw:`, `radiovolumeprev_sw:`, `radiovolumenext_sw:` | The volume |
| `radiostop_sw:`, `radiotest_sw:` | Radio-Stop and its test |
| `radiocall1_sw:`, `radiocall3_sw:` | The calls 1 and 3 |
| `fmradio_sw:`, `fmradiovolume_sw:`, `fmradiotune_sw:` | The broadcast receiver: on, volume, tuning. Many |
| `horn_bt:`, `hornlow_bt:`, `hornhigh_bt:` | The horns: both on one lever, the low one, the high one |
| `whistle_bt:` | The whistle |
| `helper_bt:` | Shows whether the driver's helper is at work. Not worked with the mouse |
| `nextcurrent_sw:` | The ammeters show the second unit |
| `distancecounter_sw:` | The distance counter |
| `couplingdisconnect_sw:`, `couplingdisconnectback_sw:` | The uncoupling at the front and at the back. Many |
| `wipers_sw:` | The switch of all the wipers |
| `wiper1_sw:` … `wiper4_sw:` | The switch of one wiper (`Control=Single` in the `.fiz`) |
| `wiper1cutoff_sw:` … `wiper4cutoff_sw:` | Cuts one wiper off its drive |
| `wiper1drive:` … `wiper4drive:` | The handle on the drive, turning with the wiper |
| `wiper1reducer:` … `wiper4reducer:` | The reducing valve of a pneumatic wiper |
| `universal0:` … `universal29:` | Switches without a function. The first ten light `i-universal0:` … `i-universal9:` |

### Blinds

`vehicle/cab/blinds.cpp`: `loadBlind()`, `updateBlinds()`; `vehicle/cabblind.h`

```
blind: { roleta_lewa -z 0.85 manual state 1.0 }
blind: { roleta_prawa -z 0.85 cord sznurek_prawy grip kaseta_prawa }
```

A blind which the mouse pulls down to any position. Each entry is one more blind of the cab, in any number. Commas between the values
may be used as well.

| Place | Values | Meaning |
| --- | --- | --- |
| 1 | submodel | The blind all the way down, with its origin at the roller |
| 2 | `x`, `-x`, `y`, `-y`, `z`, `-z` | The way it is pulled down, along an axis of the submodel |
| 3 | length | How far it goes between rolled up and all the way down, in the units of the submodel: metres, unless the submodel is scaled |
| 4 | `manual` | Pulled down and up by hand |
| 4 | `cord` and a submodel | Pulled down by hand. It rolls up at 0.3 m/s as long as the submodel given is held with the mouse |

After the mode, each of them optional, at most once, in any order:

| Key | Value | Meaning |
| --- | --- | --- |
| `grip` | submodel | One which doesn't move, such as the case of the blind with its guides, by which the blind is taken with the mouse as well |
| `state` | 0–1, default 0 | The position in a cab the player comes to for the first time: 0 rolled up, 1 all the way down |

- The submodel is moved back along the axis by what is rolled up, the length × (1 − the position), and what went behind its origin
  isn't drawn, in the shadows as well. It is never scaled. So the sheet has to be flat and as wide all along the axis, or its edge
  doesn't stay at the roller; what is behind the origin all the way down is never seen.
- A sheet longer than the length leaves its end out when rolled up.
- The submodels hung on the blind, such as the bar at its lower edge, move with it and aren't cut. The roller is a submodel of its
  own, which the entry doesn't name. A blind hung on another submodel, such as a door, moves with it.
- The blind is taken with the mouse by any part of it seen, by what is hung on it and by the grip, and held till the button is let go,
  wherever the cursor goes. **Rolled up it needs something to be taken by**: a grip, a bar or a sheet longer than the length. Without
  them the log says `Bad model: blind "…" of the cab of "…" can't be taken with the mouse once rolled up…`.
- Each vehicle keeps the positions of its blinds while the player is in another cab or vehicle.
- The submodels are looked for only in the model of the cab. The blind is one mesh with one material.
- The cab needs a model of its own. With `cab1model: none`, which takes the cab from the main model of the vehicle, the entry is left
  out and the log says `Bad model: blind "…" of the cab of "…" left out…`: the vehicles of the type share that model.
- A wrong entry is left out and reported as `Bad model: wrong blind: of the cab of "…"…`. So is one whose submodel or cord isn't in
  the model, as `Bad model: failed to locate sub-model "…" of a blind…`; without its grip the blind works all the same.
- There are no keys for the blinds, and the hands of VR don't take them. A snapshot of the simulation keeps the positions of
  the vehicle the player is in, in the order of the entries.

## Gauges

`vehicle/cab/setup.cpp`: `initializeDedicatedGauge()`, `initializeTachometer()`, `initializeFloatGauge()`,
`initializePressureGauge()`, `initializeDoubleGauge()`, `initializeSpecialGauge()`

The scale is given for the unit in the table. **The pressures are multiplied by 0.1 first**, so the scale and the `scaletable:` of
a pressure gauge are written for MPa. All of them are "many", except those marked "one".

| Key | Shows |
| --- | --- |
| `tachometer:`, `tachometerb:` | The speed [km/h], with the jerks of a mechanical speed recorder |
| `tachometern:`, `tachometerd:` | The speed [km/h], smooth |
| `hvoltage:` | The high voltage [V]; for diesel-electric vehicles and those with induction motors the voltage of the motors or the inverter |
| `evoltage:` | The voltage of the motors [V]. One |
| `lvoltage:` | The low voltage [V]. One |
| `hvcurrent:`, `hvcurrentb:` | The total current [A] |
| `hvcurrent1:`, `hvcurrent2:`, `hvcurrent3:` | The current of the first, the second, the third circuit [A]. The same with `b` at the end: `hvcurrent1b:`, `hvcurrent2b:`, `hvcurrent3b:` |
| `hvbcurrent:`, `hvbcurrent1:`, `hvbcurrent2:`, `hvbcurrent3:` | The same in the second unit. One each |
| `heatingvoltage:`, `heatingcurrent:` | The train heating [V], [A]. The first one only with a generator as the source of the heating |
| `enrot1m:`, `enrot2m:`, `enrot3m:` | The speed of the engine [rev/s], of this, the second and the third vehicle in multiple. In a dual-mode vehicle the first one shows the generating set |
| `oilpress:`, `oilpressb:` | The oil pressure, in this and in the second unit. Not multiplied by 0.1. The second one: one |
| `oiltemp:` | The oil temperature [°C] |
| `water1temp:`, `water2temp:`, `water1tempb:` | The water temperature of the main circuit, of the auxiliary one, of the main one in the second unit [°C]. The last one: one |
| `engageratio:` | The pressure of the clutch |
| `maingearstatus:` | The pressure of the gearbox. One |
| `gensetfuellevel:` | The fuel of the generating set [l] |
| `mainctrlact:` | The position the controller has reached. For diesel vehicles it moves only with a `scaletable:`. One |
| `brakepress:`, `brakepressb:` | The brake cylinders [bar] |
| `pipepress:`, `pipepressb:` | The brake pipe [bar] |
| `scndpress:` | The main pipe [bar] |
| `limpipepress:` | The control reservoir of the driver's brake valve [bar] |
| `compressor:`, `compressorb:` | The main reservoir [bar] |
| `cntrlpress:`, `pantpress:` | The reservoir of the pantographs [bar] |
| `springbrakepress:` | The spring brake [bar] |
| `epctrlvalue:` | The setting of the electropneumatic brake, multiplied by 0.1 |
| `clock_seconds:` | The seconds of the clock. One. Moves only with `clock: analog` |
| `fmradioscale:` | The pointer of the broadcast receiver |

These have values of their own before the usual ones:

| Key | Values | Shows |
| --- | --- | --- |
| `brakes:` | vehicle kind, then a gauge | A pressure in a vehicle of the train, multiplied by 0.1: vehicle 1–20; 0 brake cylinders, 1 brake pipe, 2 main pipe, 3 control reservoir |
| `eimscreen:` | vehicle value, then a gauge | A value of the induction motor drive, see below |
| `clock:` | `analog` | The clock with hands: the submodels `ClockShand`, `ClockMhand` and `ClockHhand` in the model of the cab |
| `distcounter:` | a gauge | The odometer [km]. The offset is not added: it gives the state of the odometer of a vehicle which has none kept yet |

`eimscreen:` has to be given 0–8 for the vehicle and 0–9 for the value; other numbers are not checked.

| Value | Vehicle 0: the whole | Vehicle 1–8: one powered vehicle |
| --- | --- | --- |
| 0 | the force | the force |
| 1 | the force of the drive | the force of the drive |
| 2 | the force of the braking | the force of the braking |
| 3 | the setting of the driver, −1 to 1 | the used part of the full force, −1 to 1 |
| 4 | the setting, only the drive | the same, only the drive |
| 5 | the setting, only the braking | the same, only the braking |
| 6 | the current of all the vehicles | the field current of the motor |
| 7 | 0 | the voltage of the motor |
| 8 | 0 | the current taken |
| 9 | 0 | the supply voltage |

## Lamps

`vehicle/Button.cpp`: `Load()`; `vehicle/cab/setup.cpp`: `initialize_button()`; `vehicle/cab/update.cpp`

```
i-mainbreaker: ws
i-slippery: { poslizg soundinc: brzeczyk sounddec: cisza }
```

The value is the name of the lamp. `<name>_on` is shown with the lamp lit, `<name>_off` with it dark; one of them is enough. They
are looked for in the model of the cab, then in `lowpolyinterior:`, then in the main model. With neither found the log says `Bad
model: failed to locate sub-model "…" in 3d model(s) of "…"`. In the block `soundinc:` is played when the lamp lights and
`sounddec:` when it goes out.

A key is one lamp, and given twice the last one counts. The lamps marked "many" may be given several times. With neither the
battery nor the converter working the lamps are dark, except `i-compressorany:`, `i-edenabled`, `i-cabactived:` and
`i-trainheating:`.

### Main circuit

| Key | Lit when |
| --- | --- |
| `i-mainbreaker:`, `i-mainbreakeroff:` | The line breaker is closed or being closed; open |
| `i-mainbreakerready:` | The line breaker is open and ready to be closed |
| `i-mainbreakerblinking:` | The line breaker is closed; blinks when it is ready to be closed |
| `i-contactors:` | The line contactors are open |
| `i-resistors:`, `i-no_resistors:` | See the note below the table |
| `i-motor_ovld:` | The overload relay of the motors has tripped, in this or in the second unit |
| `i-diff_relay:` | The ground relay has tripped |
| `i-highcurrent:` | The overload relay is set to the high threshold |
| `i-vent_ovld:` | The fan of the resistors turns too slowly while they are in use |
| `i-coolingfans:` | The fan of the resistors turns |
| `i-motorblowers:` | The blowers of the motors work, front and rear |
| `i-louvresclosed:` | The louvres of the motor fans are still closed |
| `i-slippery:` | The wheels slip, in this or in the second unit |
| `i-scnd:`, `i-scnd1:`, `i-scnd2:`, `i-scnd3:`, `i-scnd4:` | The field is shunted at all; by the first, the second, the third, the fourth step |
| `i-maxft:`, `i-maxftt:` | The current of the motors is 350 A or more; 450 A or more |
| `i-train_controll:` | The control cable is connected at the end behind the driver |
| `i-forward:`, `i-neutral:`, `i-backward:` | The direction set. With `HideDirStatusWhenMoving` in the `.fiz` they go out while running |
| `i-tempomat:` | The cruise control is active |

`i-resistors:` is lit with the line contactors closed and the resistors flag of the controller set. `i-no_resistors:` is lit with
the same flag set, whatever the contactors do, or with the controller at 0.

### Auxiliaries and diesel engine

| Key | Lit when |
| --- | --- |
| `i-battery:` | The battery gives its voltage. Many |
| `i-converter:`, `i-converteroff:` | The voltage of the converter is there; is missing |
| `i-converteraoff:` | The converter of this unit doesn't work |
| `i-conv_ovld:` | The overload relay of a converter in the train has tripped |
| `i-compressor:`, `i-compressoroff:` | The compressor works; doesn't work |
| `i-compressorany:` | The compressor works in the powered vehicle or in the one with the cab |
| `i-trainheating:` | The train heating is on |
| `i-fuelpumpoff:` | The fuel pump doesn't work |
| `i-oilpump:` | The oil pump works |
| `i-malfunction:` | The engine is overheated or the generating set has a fault |
| `i-loadoff:` | The load is taken off the engine. In the ST44 it blinks with a slip |
| `i-oil_overheat:`, `i-water_overheat:`, `i-wateraux_overheat:`, `i-engine_overheat:` | The oil, the water of the main circuit, of the auxiliary circuit, the engine is too hot |
| `i-gear1:`, `i-gear2:` | The first, the second gear is engaged |
| `i-hydrolockup:` | The torque converter is locked up |
| `i-genset:`, `i-gensetstart:` | The generating set runs; is being started |
| `i-gensetfuel:` | The generating set is short of fuel: a tenth of the tank or less |
| `i-tractiongenset:`, `i-tractioncatenary:` | The motors are fed by the generating set; from the wire |

### Brakes and safety

| Key | Lit when |
| --- | --- |
| `i-braking:` | See the note below the table |
| `i-brakingoff:` | The brakes are released: under 0.1 bar and no dynamic braking. Not in multiple units and the ET41 |
| `i-braking-ezt:`, `i-braking-ezt2:` | The brakes of this, of the second unit are applied: on from 1.45 bar, off under 0.75 bar, with `signalling_sw:` on |
| `i-dynamicbrake:` | The dynamic brake works |
| `i-edenabled` | The electropneumatic brake is switched on. **Written without a colon**: with one the key is not recognised |
| `i-voltbrake:` | The direction is set and the electropneumatic brake is switched on |
| `i-brake_delay_r:` | The distributor holds or fills the cylinders (its status bit 1) |
| `i-brakeprofileg:`, `i-brakeprofilep:`, `i-brakeprofiler:` | The brake setting is G; P; R |
| `i-springbrakeactive:`, `i-springbrakeinactive:` | The spring brake is applied; released |
| `i-manual_brake:` | The hand brake is not fully released |
| `i-mainpipelock:` | The brake pipe is locked. Many |
| `i-security_aware:` | Blinks when the vigilance device waits for its button |
| `i-security_cabsignal:` | The cab signalling (SHP) waits for its button |
| `i-security_aware_cabsignal:` | One of the two above is lit |
| `i-cabactived:` | The cab is activated |
| `i-aklvents:` | The battery is on and the cab is activated |

`i-braking:` is lit with 0.1 bar or more in the cylinders or with the dynamic brake working. In a multiple unit it needs 0.2 bar
and `signalling_sw:` on. In the ET41 it is lit with the second unit **released**, under 0.4 bar.

### Doors, radio and the rest

| Key | Lit when |
| --- | --- |
| `i-doors:` | Any door of the train is open. Many |
| `i-door_left:`, `i-door_right:` | A door on this side of the train is open |
| `i-doorpermit_left:`, `i-doorpermit_right:`, `i-doorpermit_any:` | The permit is given: on the left, on the right, on any side. Many |
| `i-door_blocked:` | The doors are locked. With `DoorClosureSignal` in the `.fiz`: all the doors of the train are closed and locked, blinking when they are closed but not locked |
| `i-door_blockedoff:` | The lock of the doors is switched off |
| `i-doorstep:` | The door steps are switched on. Many |
| `i-departure_signal:` | The departure signal is given |
| `i-radio:` | The radio and its circuit breaker are on |
| `i-radiomessage:` | A message is played |
| `i-radiostop:` | Radio-Stop is received |
| `i-upperlight:`, `i-leftlight:`, `i-rightlight:` | The headlights at the front of the vehicle |
| `i-leftend:`, `i-rightend:` | The red lights at the front |
| `i-rearupperlight:`, `i-rearleftlight:`, `i-rearrightlight:` | The headlights at the rear |
| `i-rearleftend:`, `i-rearrightend:` | The red lights at the rear |
| `i-cablight:` | The light of the cab is on. Many |
| `i-compartmentlights:` | The lights of the compartments are on. Many |
| `i-dashboardlight:`, `i-timetablelight:` | The light of the desk, of the timetable is on |
| `i-distancecounter:` | The distance counter counts |
| `i-universal0:` … `i-universal9:` | The switch `universal0:` … `universal9:` is on |

The front and the rear of the lights are those of the vehicle, not of the cab the driver is in.

The light of the instruments has five keys for one lamp. They differ in where the current comes from:

| Key | Fed by | Switched by |
| --- | --- | --- |
| `i-instrumentlight:` | the battery or the converter | `instrumentlight_sw:` |
| `i-instrumentlight_m:` | the line breaker closed | `instrumentlight_sw:` |
| `i-instrumentlight_c:` | the converter | `instrumentlight_sw:` |
| `i-instrumentlight_a:` | the battery or the converter | on in the cab the train is driven from |
| `i-instrumentlight_l:` | the battery or the converter | on with any light of the vehicle |

### Second unit

Lit as the lamps above, for the second unit:

| Key | As |
| --- | --- |
| `i-mainbreakerb:`, `i-mainbreakerboff:` | The line breaker is closed; open |
| `i-converterb:`, `i-converterboff:` | The converter works; doesn't work |
| `i-conv_ovldb:` | The overload relay of the converter has tripped |
| `i-compressorb:`, `i-compressorboff:` | The compressor works; doesn't work |
| `i-contactorsb:` | `i-contactors:` |
| `i-resistorsb:` | The resistors flag is set |
| `i-no_resistors_b:` | `i-no_resistors:` |
| `i-hvoltageb:` | The undervoltage and the overvoltage relays hold: the high voltage is there |
| `i-malfunctionb:` | `i-malfunction:` |
| `i-gensetb:` | `i-genset:` |

### Lamps nothing lights

`i-comp_ovld:`, `i-diff_relay2:`, `i-vent_trim:` and `i-reserve:` are accepted, but nothing in the simulator lights them. They
always show `<name>_off`.
