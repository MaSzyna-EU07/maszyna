# Scenery files: everything but the events

As of 26.12.2026. The statements of a scenery (`.scn`, `.scm`, `.inc`) and the kinds of `node`, with their words, units and defaults, and
what the simulator does with wrong data. Taken from the loader (`simulation/simulationstateserializer.cpp`) and from the readers it
calls, not from older descriptions of the format. Described elsewhere:

- `docs/scenery-events.md`: `event`, what the events of tracks do, event launchers
- `docs/scenery-includes.md`: templates with parameters, the order of a scenery, the most common mistakes
- `docs/scenario-headers.md`: the lines `//$...` the starters read
- `docs/weather.md`: `weather`
- `docs/signalling.md`, "The record of a signal": `node ... signal`
- `docs/track_uneven_doc.md`: the attribute `uneven` of a track
- `docs/scenery-lua.md`: the scripts `lua` loads

Lengths are in metres, angles in degrees and speeds in km/h unless stated otherwise. The y axis points up.

## How a file is read

`utilities/parser.cpp`

- A file is a row of words. They are split at spaces, tabs, ends of lines **and semicolons**; where a line ends means nothing.
- `//` starts a comment up to the end of the line, `/*` and `*/` enclose one.
- Words in quotes are one word.
- Most words are turned into lower case. The case stays in the parameters of `include`, the skins of models, the texts of memory
  cells and the symbols of the catenary.
- Numbers take a dot. A word which isn't a number is read as 0 or leaves the value as it was, in most places without a message.
- Every statement ends with a word of its own (`endtrack`, `endorigin`). When it is missing, most statements swallow what follows, up
  to the next word of the same kind.

### `include`

```
include <file> [parameter ...] end
```

- The path starts in the folder of the sceneries. A missing file: `Bad include: can't open file`. A file outside the folder of the
  simulator isn't opened.
- In the included file `(p1)`, `(p2)` and so on stand for the parameters, also inside a word: `tr_(p1)_a`. **A parameter which wasn't
  given is `none`, without a message.** In a file included with no parameters at all `(p1)` is
  that of the file which includes it, and stays as it is where there is none.
- All words up to `end` are parameters. Without `end` the statements which follow are taken as parameters too.
- An `.inc` file makes a group in the editor.
- More, with templates and examples: `docs/scenery-includes.md`.
- With the catenary turned off in the settings, files with `tr/` or `tra/` in the path are left out.
- Too many files inside one another are reported and not read.

## The statements

`simulation/simulationstateserializer.cpp`, `deserialize_statement()`. A word which begins no statement gives
`Bad scenario: unexpected token "..." defined in file "..." (line ...)`. A long row of such messages usually means one missing or
unwanted word in front of it.

| Statement | Meaning |
| --- | --- |
| `node <max> <min> <name> <kind> ...` | A thing of the scenery, see "Nodes" |
| `event ... endevent` | `docs/scenery-events.md` |
| `trainset <name> <track> <offset> <velocity> ... endtrainset` | See "Vehicles" |
| `reversed` | In a trainset, see "Vehicles" |
| `assignment <language> "<text>" ... endassignment` | In a trainset: the task shown to the driver, by language. The first entry of a language counts |
| `origin <x> <y> <z> ... endorigin` | Moves everything up to `endorigin`. Origins inside one another add up |
| `scale <x> <y> <z> ... endscale` | Three factors, always three. Scales inside one another multiply. A factor of 0 or less: logged, 1 1 1 used |
| `rotate <x> <y> <z>` | Turns what follows. See "Moving and turning" |
| `group ... endgroup` | A group of nodes for the editor |
| `isolated <name> <track> ... endisolated` | An isolated section of tracks defined in front of it |
| `area <name> <isolated> ... endarea` | Isolated sections joined in one |
| `time <hh:mm> ... endtime` | The hour of the start. The rest (sunrise, sunset) is skipped |
| `atmo ... endatmo` | See "Sky and weather" |
| `weather ... endweather` | `docs/weather.md`. Wins over `atmo` |
| `sky <model> endsky` | The model of the sky |
| `camera <x> <y> <z> <ax> <ay> <az> <number> endcamera` | See "Cameras" |
| `config <key> <values> ... endconfig` | Keys of `eu07.ini` for this scenery, without those only `eu07.ini` may set (`utilities/inionlysettings.h`) |
| `lua <file>` | A script, its path from the folder of the sceneries. The case of the name stays |
| `terrain <file> ... endterrain` | See "Terrain" |
| `heightmap_terrain [name] endheightmap_terrain` | See "Terrain" |
| `catenary <file> endcatenary` | A file of the catenary made of suspensions, see "Catenary of suspensions" |
| `skin <texture>` | The default texture of the suspensions defined in the file |
| `firstinit` | See below |
| `editorterrain ... endeditorterrain` | Obsolete, ignored with an entry in the log |
| `description ... enddescription`, `light ... endlight`, `test ... endtest` | Legacy sections, skipped |

`firstinit` joins the tracks, the roads and the wires with each other, and ties the signals, events, launchers and memory cells
together. It belongs behind all of them and in front of the trainsets. It runs once.

### Moving and turning

`scene/scene.h`, `origin_transform()`; `scene/scene.cpp`, `basic_region::insert()`

`rotate` isn't closed and **doesn't add up**: it sets the three angles anew, and they stay until the next `rotate`. End the part with
`rotate 0 0 0`. `endorigin` and `endscale` without a beginning are logged.

What a `node` takes of the three:

| Node | `origin` | `rotate` | `scale` |
| --- | --- | --- | --- |
| `model` | yes | the place by the y angle alone, the model by all three | the place and the model |
| `memcell`, `eventlauncher`, `sound`, `tractionpowersource`, `signal` | yes | the y angle | the place |
| `triangles` and its kin, `lines` and its kin | yes | all three angles | **no** |
| `track`, `road`, `junction`, `crossing`, `spawn`, `despawn`, `crosswalk`, `trackpoint`, `traction`, `sweep`, catenary of suspensions | yes | **no** | **no** |
| `powerline`, `powerpole` | yes | no, logged | no, logged |

The place is turned first, then scaled, then moved.

### Cameras

A free camera for the keys with digits. The six numbers are the place and the angles, the seventh the number of the camera, 0 to 9.

- Camera 0 is where the free view starts.
- With no number, or with -1, the camera takes the number after the one of the camera read last. With the three numbers of the place alone
  it looks straight ahead.
- 10 and more is ignored without a message.
- `endcamera` has to be there: without it the rest of the scenery is lost. The log says so.

### Sky and weather

```
atmo <r> <g> <b> <fog from> <fog to> [<r> <g> <b> [overcast]] endatmo
```

| Value | Meaning |
| --- | --- |
| `<r> <g> <b>` | Colour of the sky and later of the fog; read and not used |
| `<fog from> <fog to>` | The visibility is drawn between the two, m, and kept within 10 to 25000 |
| `overcast` | 0 to 1 the clouds, over 1 to 2 rain or snow. Below 0: drawn between 0 and the value without the sign |

The colour of the fog is left out of the reading when the end of the fog set before is 0; the overcast then comes right after the fog.

### Terrain

- `terrain` takes files `.txtf` (text) and `.btf` (made of the text, read in its place), and `.sbt` with `file.binary.terrain` in
  `eu07.ini` (without it they are left out). A file with another extension is left out with an entry in the log. A missing file: `terrain file ... not found`. A file
  given again is ignored, with an entry in the log.
- `heightmap_terrain` takes the folder `terrain/<name>/`, by default of the name of the scenery file.

## Nodes

```
node <max> <min> <name> <kind> <content>
```

| Word | Meaning |
| --- | --- |
| `max` | The furthest distance the node is seen from. Below 0: no limit. For a sound: how far it's heard |
| `min` | The nearest one, 0 usually. **Below 0 with `model`: the model is terrain**, its triangles become a part of the ground |
| `name` | `none` for a node without a name. A name used twice for one kind of node is logged |

**A node of an unknown kind gives no message of its own.** Its words are then read as statements, each of them with
`unexpected token`.

| Kind | Section |
| --- | --- |
| `track` | "Tracks" |
| `road`, `junction`, `crossing`, `spawn`, `despawn`, `crosswalk` | "Roads" |
| `trackpoint` | "Points of the train protection" |
| `traction`, `tractionpowersource` | "Catenary of wires" |
| `suspension`, `chain`, `gantry`, `anchor`, `earthing`, `disconnector`, `substation` | "Catenary of suspensions" |
| `powerline`, `powerpole` | "Power lines" |
| `dynamic` | "Vehicles" |
| `model` | "Models" |
| `sweep` | "Models laid along a curve" |
| `triangles`, `triangle_strip`, `triangle_fan` | "Triangles and lines" |
| `lines`, `line_strip`, `line_loop` | "Triangles and lines" |
| `memcell` | "Memory cells" |
| `sound` | "Sounds" |
| `eventlauncher` | `docs/scenery-events.md`, "Event launchers" |
| `signal` | `docs/signalling.md` |

## Tracks

`world/TrackReading.cpp`, `world/Track.cpp`

```
node <max> <min> <name> track <kind> <length> <width> <friction> <sound> <quality> <damage> <environment> <vis|unvis>
    [<rail> <rail length> <ballast> <height> <width> <slope>]
    <x> <y> <z> <roll>   <cx> <cy> <cz>   <cx> <cy> <cz>   <x> <y> <z> <roll>   <radius>
    [attributes] endtrack
```

| Word | Default | Meaning |
| --- | --- | --- |
| `kind` | | See the next table |
| `length` | | Read and not used: the length comes from the path |
| `width` | 1.435 | The gauge of rails, the width of a road or a river |
| `friction` | 0.15 | Adhesion |
| `sound` | -1 | Distance between the joints of the rails. -1: no joints. For a switch 10 in place of the number, with `gfx.railjoints no` |
| `quality` | 20 | Quality of the track |
| `damage` | 0 | A sum of flags. 128: the vehicles derail here, and the speed limit is 0 |
| `environment` | | `flat`, `mountains` or `mountain`, `canyon`, `tunnel`, `bridge`, `bank`. Another word: `Unknown track environment` |
| `vis` | | **Any word other than `vis` makes the track invisible, and the six words of the look aren't read** |

The six words of the look: the texture of the rails or the road, the length of one image along the track (below 0.01: 4), the texture of
the ballast or the roadside, then the height, the width and the slope of the ballast. For a road, a height of 0 or more is a roadside
going down, below 0 a pavement going up.

| Kind | Paths | Meaning |
| --- | --- | --- |
| `normal` | 1 | Rails |
| `switch` | 2 | A switch. The first path is the straight one |
| `turn`, `table` | 1 | A turntable or a traverser |
| `road` | 1 | A road |
| `cross` | 2 | A crossroads of roads |
| `river` | 1 | Water |
| `tributary` | 2 | Logged. Works as a river of its first path |

Another kind: `track "..." of an unknown type ... left out`.

A path is a Bézier curve. The control vectors are given **from the end they belong to**, not from the zero of the scenery. Zeros in both
make a straight; a path which bulges by less than 2 cm is straightened as well. The roll is in degrees. The radius only says into how
many pieces the curve is split, its sign doesn't matter. The rails are 0.18 m above the points.

### Attributes

An unknown one: `Bad track: unknown property`.

| Attribute | For | Meaning |
| --- | --- | --- |
| `event0`, `event1`, `event2`, `eventall0`, `eventall1`, `eventall2` `<event>` | all | `docs/scenery-events.md`, "Tracks" |
| `velocity <v>` | all | Speed limit. -1: none. 0: stop. For a switch see below |
| `velocitystraight <v>` | switch | Limit of the straight path alone. On another track logged |
| `isolated <section>` | all | The isolated section the track belongs to. May be given again |
| `overhead <v>` | rails | 0: the section is run without current. Above 0: pantographs down, with this speed limit. -1, the default: nothing |
| `friction <cell>` | all | The friction is multiplied by the first number of the memory cell and the second one is added, within 0 to 1 |
| `trackbed <texture>` | switch | The texture of the ballast |
| `frogs` | switch | The blades are shaped with `frogs no` in `eu07.ini` too; the frog and the check rails need no key |
| `movablenose` | switch | A frog with a movable nose |
| `blades <heel> <throw>` | switch | Where the moving part of the blades ends and how far the tips move. 0: from the shape of the switch |
| `railprofile <name>` | rails | `models/tory/railprofile_<name>.txt` |
| `uneven <mm>[;<mm> ...]` | normal, switch | `docs/track_uneven_doc.md` |
| `buckle <mm>;<m>;<m>[;<side>]` | normal | A track buckled by heat: how far, up to 1000 mm, how long, 4 to 60 m, and where |
| `sunken <between>[;<left>;<right>[;<patches>[;<rough>]]]` | normal, switch | A track sunk into the ground: the ground comes up over the sleepers and along the rails, and the edge of the ballast breaks up into the ground under it. Between the rails and outside the left and the right one, 0: not at all, about 0.25: the sleepers just show, 0.75: the heads of the rails stick out, 1: level with them, a groove along each rail, up to 1.3: over them, until wheels go over. One value is for all three. `patches`: how much it changes along the track, `rough`: how uneven it is (1 without it), both 0 to 1. The blades of a switch push the ground aside as they move, into a ridge before them. Over 0.75 a switch is covered: its rails lie under the ground till the blades break it open and wheels go over, and then as sunk by 0.75, the room its wheels need whichever way they go; wheels going one way uncover both. Of two sunk tracks leaving a switch each keeps its ground off the rails of the other. A track crossing another one is sunk by 0.75 at the most. The sides of the bed go on level to where they meet the ground beside, up to 2 m past its edge, or slope down to it |
| `cwr <°C>;<grade>[;<worked>]` | normal | A welded rail: its neutral temperature, -20 to 60, and the grade 0 to 2 |
| `bufferstop1`, `bufferstop2` `<kind>[;<a>[;<b>[;<setback>]]]` | normal | A buffer stop at the first or the second end, see below. At an end joined with another track, or written wrong: logged |
| `timbermodel <model> <skin>` | rails | The model of the timbers of a switch |
| `sleepermodel <spacing> <model> <skin> <x> <y> <z> <ballast>` | rails | Sleepers as models, every so many metres. The shift is right, along, up; the last number moves the ballast up or down. A spacing of 0.01 or less is logged |
| `blendrails`, `blendballast`, `blend` `<end> <m>` | rails | How far from the end the texture turns into that of the next track. The end is 1, 2, or 3 for the diverging one |
| `pieces1`, `pieces2` `<count> <path> ...` | all | The parts the path is made of, written by the editor |
| `angle1`, `angle2`, `fouling1`, `fouling2`, `vradius` `<value>` | | Read and not used |

How a track sunk by `sunken` looks:

![Tracks sunk by 0.25, 0.5, 0.75 and 1, a covered switch after a train, and a covered track in snow](sunken-track.jpg)

- The values with semicolons are **one word**: with a space after a semicolon the rest is an unknown property.
- `frogs`, `movablenose`, `blades` and `trackbed` on a track which isn't a switch, and `railprofile`, `uneven`, `buckle`, `cwr` and `sunken` on a
  track they aren't for, are passed over without a message.
- `velocity` of a switch: above 0 it limits both paths, -2 and less only the diverging one, to the value without the sign. An event
  can't set more than that.

| Buffer stop | Values |
| --- | --- |
| `none` | |
| `rigid` | |
| `buffered` | a: the energy it takes, kJ |
| `hydraulic` | a: the energy, kJ; b: the stroke, m |
| `friction` | a: number of the friction elements; b: the way it may move, m |

## Roads

There are two ways to make a road, and the drivers use both.

### Roads made of tracks

`node ... track road` and `track cross`, as in "Tracks". The traffic of both directions uses the same path. On a road narrower
than 3.5 m a car is put in the middle. On a wider one a car which moves is put on the right side of the path, and one which stands at
the edge of the road, its shoulder included (`vehicle/dynamic/lifecycle.cpp`).

**`velocity` of a road is a speed limit in km/h like that of any other track** (`world/Track.cpp`, `VelocityGet()`). There is no value
which stands for the width or for the number of lanes: `velocity 1` makes the cars crawl at 1 km/h. The width is the word `width` alone.

### Roads made of lanes

`world/Road.cpp`, `road_node::import_from()`

```
node <max> <min> <name> road <path> [properties] endroad
```

The path is the axis of the road, written as in a track. The lanes `f1`, `f2` and so on go along the axis, `b1`, `b2` against it, counted from
the middle outwards. An unknown property and most of the wrong words are logged as `Bad road: ...`.

| Property | Default | Meaning |
| --- | --- | --- |
| `lanes <along> <against>` | 1 1 | Number of lanes, 0 to 8 each |
| `lanesto <along> <against>` | | Lanes at the end of the axis, where they are other than at its start |
| `width <m>` | 3.5 | Width of a lane, 1 or more |
| `velocity <v>` | -1 | Speed limit, below 0 none |
| `taper <start> <end>` | 1 1 | What the widths are multiplied by at the ends, 0.25 to 4 |
| `lane <lane> <width\|velocity> <value>` | | The same for one lane |
| `change <lane> <lane> <both\|none\|ab\|ba>` | | Whether the lane may be changed between two neighbours |
| `surface <texture>` | `asphaltdark1` | |
| `surfacetype <paved\|dirt>` | `paved` | |
| `texlength <m>` | 4 | Length of one image |
| `texangle <deg>` | | The image lies flat over the world, turned by this much, and not along the road |
| `rough <m> <m>` | 0 6 | Height of the bumps, up to 0.25, and their length, 0.5 or more. Seen only |
| `side <left\|right\|both> <none\|shoulder\|sidewalk> <width> <texture>` | `none` | |
| `kerb <m>` | 0.12 | Height of the kerb |
| `slope <width> <drop>` | 1 0.4 | The bank which closes a shoulder |
| `kerbs <left\|right\|both> <width> <texture>` | none, 0.15 | A kerb along the edge of the road, 0.05 to 2 wide |
| `bank <left\|right\|both> <width> <drop> <width> <drop>` | | A bank down to the ground, at the start and at the end |
| `bankmaterial <texture>` | `none` | |
| `barrier <side>:<kind>:<offset>:<from>:<to>:<start>:<length>:<end>:<length>:<texture>` | | A safety barrier, one word. Side `left`, `right`, `middle`; kind `wbeam`, `wbeam2`, `concrete`; its ends `ramp`, `flare`, `cap` |
| `markings <white\|orange\|none>` | `white` | |
| `median <gap\|painted\|island> <width> <width> <texture>` | `painted` 0 0 | What is between the directions |
| `medianround <start> <end>` | 0 0 | Length of the rounded ends of an island |
| `friction <value>` | 0.85 | |
| `environment <word>` | `flat` | As for a track |
| `weight <value>` | 100 | How willingly the drivers take the road at a junction, 0 to 10000 |
| `roundabout` | | The road is a part of a roundabout: its traffic goes first |

### Junctions

`world/Road.cpp`, `junction_node::import_from()`

```
node <max> <min> <name> junction <x> <y> <z> arm ... arm ... [properties] endjunction
```

A junction takes 2 to 4 arms, numbered from 1 in their order. Two arms make a piece of road which changes its lanes.

| Property | Default | Meaning |
| --- | --- | --- |
| `arm <x> <y> <z> <dx> <dz> <in> <out> <width>` | | The place, the direction in plan, the number of lanes leading in and out, the width of a lane |
| `stopline <arm>` | | A stop line |
| `priority <arm> <none\|main\|yield\|stop>` | `none` | Right of way |
| `crosswalk <arm> <m>` | 0 | A pedestrian crossing, up to 20 long |
| `cornerbank <arm> <width> <drop> <width> <drop>` | | The bank at the corner behind the arm |
| `armmedian <arm> <width>` | 0 | What is between the directions |
| `turns <arm> <lane> <letters>` | | Where the lane leads: `l`, `s`, `r` together, as `sr`. Lanes are counted from the middle |
| `velocity <v>` | 30 | Speed limit |
| `side <type> <width> <texture>` | `none` | As for a road, for all the corners |
| `kerbs <width> <texture>` | none, 0.15 | |
| `median <type> <texture>` | `painted` | For two arms |
| `surface`, `texlength`, `texangle`, `markings`, `kerb`, `slope`, `bankmaterial`, `friction`, `environment` | as for a road | As for a road |

As in a road, an unknown colour of `markings` and an unknown type of `median` are logged.

### Points on roads

`world/RoadPoint.cpp`

```
node <max> <min> <name> crossing|spawn|despawn|crosswalk <x> <y> <z> [properties] endcrossing|endspawn|enddespawn|endcrosswalk
```

| Kind | Property | Default | Meaning |
| --- | --- | --- | --- |
| `crossing`: a level crossing | `clearance <m>` | 6 | From the point to where the cars stop, 1 to 100 |
| | `warning <m>` | 800 | How far a train closes the crossing from, 50 to 5000 |
| | `stoplines <no>` | yes | Only `no` turns the lines off |
| | `memcell <cell>` | of the name of the crossing | The cell the scenery closes the crossing with |
| `spawn`: where cars appear | `interval <s>` | 20 | Time between cars, 1 to 3600 |
| | `variation <part>` | 0.5 | How much of the time is drawn, 0 to 1 |
| | `velocity <v>` | 50 | Speed of the cars, 5 to 200 |
| | `count <n>` | 6 | How many of its cars may be on the roads, 1 to 64 |
| | `copies <n>` | | An older way to give `count`: for each listed vehicle |
| | `node ... dynamic ... enddynamic` | | A vehicle to draw from, may be given again. Its place, driver and speed don't matter |
| `despawn`: where they vanish | `radius <m>` | 2 | 0.5 to 50 |
| `crosswalk`: zebra crossing | `length <m>` | 4 | 1 to 20 |

All four kinds take the properties of all the others, so a property of another kind gives no message and does nothing.

## Points of the train protection

`world/TrackPointDefinition.cpp`

```
node <max> <min> <name> trackpoint <x> <y> <z> [properties] endtrackpoint
```

| Property | Default | Meaning |
| --- | --- | --- |
| `track <name>` | the nearest one | The track the point lies on |
| `facing <both\|along\|against>` | `both` | Which trains read it, by the direction of the track |
| `system <shp\|etcs>` | `shp` | |
| `kind <word>` | | For a system with points of more kinds |
| `memcell <cell>` | | The text `off` turns the point off, `hide` hides its model as well |
| `signal <name>` | | The signal the point belongs to |
| `event`, `eventalong`, `eventagainst` `<event>` | | Launched by a train with a driven cab, in any direction or in one |
| `eventif <any\|read>` | `any` | `read`: only by a train whose equipment read the point |
| `data <key> <value>` | | What the point tells the train, may be given again |
| `model <file> <skin> [offset <x> <y> <z>] [rotation <x> <y> <z>] [scale <x> <y> <z>] endmodel` | | x to the right of the train, y up, z towards it |

An unknown word is logged.

## Catenary of wires

### `traction`

`world/TractionReading.h`, `world/TractionTail.h`

```
node <max> <min> <name> traction <power source> <V> <A> <ohm/km> <material> <thickness> <damage>
    <x> <y> <z>  <x> <y> <z>   <x> <y> <z>  <x> <y> <z>
    <min height> <hanger spacing> <wires> <wire offset> <vis|unvis> [more] endtraction
```

| Word | Meaning |
| --- | --- |
| `power source` | The name of a `tractionpowersource`, or `none` |
| `ohm/km` | 0.01 is taken as 0.075 |
| `material` | `none`, `al`, anything else is copper |
| points | The two ends of the contact wire, then the two ends of the messenger |
| `wires` | 1: a contact wire alone. 2, the default: with a messenger and hangers. 3: with a second contact wire. 4: with an auxiliary messenger as well |

| Word after `vis` | Meaning |
| --- | --- |
| `parallel <span>` | The span of another wire a pantograph touches together with this one |
| `type <symbol>` | The type of the catenary, as `YwsC120-2C`. The case matters |
| `rope2 <start\|end> <x> <y> <z>` | The ends of the second messenger |
| `tension <messenger> <contact>` | Tension, daN |
| `spread <start\|end> <m>` | Distance between the contact wires |
| `pull <from> <whole>` | A span between pull-offs: the part of the whole length |
| `noy <start\|end>` | No Y rope at this end |
| `gap <contact\|messenger> <from> <to>` | A section insulator |

Other words up to `endtraction` are skipped without a message.

### `tractionpowersource`

`world/TractionPower.cpp`

```
node <max> <min> <name> tractionpowersource <x> <y> <z> <V> <Hz> <ohm> <A> <fast s> <fast count> <slow s> [recuperation|section] end
```

The internal resistance is 0.2 by default, and a value below 0.1 is taken as 0.2. The fuses: the time the fast one stays off (1 s), after
how many times the slow one goes (3), and for how long (60 s). `recuperation` takes the current back, `section` is a section cabin with no
source of its own. The entry ends with **`end`**.

## Catenary of suspensions

`world/catenary_suspension.cpp`. Made by the editor. The nodes are in the scenery, or in a file of their own which `catenary <file>
endcatenary` loads; such a file takes nothing but these nodes and `skin <texture>`. An entry with anything wrong in it is left out
whole, with the reason in the log: `Bad catenary file "...", suspension "...": ...`. Names are those of the nodes, points lie at the
rail head.

| Node | Words |
| --- | --- |
| `suspension` ... `endsuspension` | A suspension on its pole |
| `chain` ... `endchain` | The wires over a row of suspensions |
| `anchor` ... `endanchor` | A tensioning device or a fixed anchor |
| `gantry` ... `endgantry` | A beam on two poles |
| `earthing` ... `endearthing` | The earthing rope of the poles, a feeder |
| `disconnector` ... `enddisconnector` | A disconnector between two points of the chains |
| `substation` ... `endsubstation` | A substation or a section cabin |

### `suspension`

| Word | Meaning |
| --- | --- |
| `at <x> <y> <z>` | The contact wires at the suspension |
| `pole <type> <x> <y> <z>` | The type of the pole and its axis. Or `attach <x> <y> <z>`: the place of the insulators, without a pole |
| `rope <x> <y> <z>` | The messenger. By default above the wires |
| `scheme <card> <variant>` | The card of the catalogue. Needed with `at` |
| `support <model>`, `messenger <span> [span]`, `contact <span> ...` | The older way: a model which stands there and the spans it holds |
| `skin <texture>`, `pole_skin <texture>`, `insulators <set>`, `override <role> <part>` | Other parts and textures |
| `umbrella <name>`, `shared_pole`, `spread <x> <y> <z>` | More cantilevers on one pole |
| `pull_from <name>` | A pull-off which goes on from the next track |
| `lean <deg>`, `pole_lift <m>` | The pole leans, up to 10, or stands higher, up to 3 |
| `foundation <variant> <texture>`, `foundation_lift <m>` | The cast foundation, 0 to 4 each, and its height, up to 3 |
| `guy <direction> <distance> <height> <22\|35> <0\|1> <point>` | A guy of the pole, up to 4 of them |
| `number <km> <number> [manual]` | The number plate, km 0 to 9999, number 1 to 999 |
| `sign <sign> [variant] [back] [above]`, `sign2 <sign> [variant] [above]` | `we1`, `we2a`, `we3a`, `we4a` to `we4c`, `we8a` to `we8c`, `we9a`, `we9b` |
| `arrester <m>`, `arrester_away`, `arrester_lead_at <m>`, `arrester_earth_at <m>` | A lightning arrester |
| `above_pole`, `no_y` | Mounts above the highest place on the pole; no Y rope |
| `stay_shift`, `strut_shift`, `stay_gap`, `stay_hole`, `arms_spread`, `cord_band`, `cord_shift`, `rope_shift`, `turn_by_hand` | Corrections of the cantilever |
| `dismantled <state>`, `dismantled_steady <hang\|off>`, `dismantled_insulators <strut\|stay\|both>`, `dismantled_turn <deg>`, `dismantled_tilt <deg>` | A catenary taken down: `intact`, `wires`, `looted`, `poles`, `construction`, `messenger_only`, `bare` |

### `chain`

| Word | Default | Meaning |
| --- | --- | --- |
| `power <source>` | | Required. A substation or a `tractionpowersource` |
| `suspensions <name> ...` | | Required, two or more, or one with an anchor. Up to the end of the entry, so it goes last |
| `voltage`, `current`, `resistivity` | 3000, 4500, 0.01 | As in `traction` |
| `material`, `thickness`, `state` | `cu`, 3, 0 | State: 0 new, 2 used, 1 tarnished |
| `type <symbol>` | | The type of the catenary |
| `hangers <m> <m> <n> <m>` | 0.4 4 3 0.04 | The shortest hanger, their spacing, the number of wires, their spacing |
| `parallel <span>` | | As in `traction` |
| `shared <suspension\|start> <on\|off>` | found by itself | Whether the wires of the span are touched together with those of another chain |
| `anchor_start`, `anchor_end`, `anchor_start_contact`, `anchor_end_contact` `<anchor>` | | The anchors, those of the contact wires apart |
| `middle <suspension>`, `middle_device <card>`, `middle_height <m> <m>`, `middle_skin`, `middle_ground` | card `0406` | The midpoint anchor |
| `messenger_from <listed> <holding>`, `second_net <listed>` | | The messenger held by another suspension, the second net of a cantilever |
| `insulator <suspension> <resin\|ceramic> <source\|-> [at <m>] [skin <texture>] [name <name>]` | in the middle | A section insulator. The spans behind it are fed by the given source |
| `isolated <start\|end> [at <m>] [hidden]` | | An insulated overlap |
| `connection <suspension> <0642\|0648\|0650\|0652> <chain> [at <m>]` | at 1.5 | An electric connection |
| `section_break <start\|end> <suspension> <chain>` | | A section break at that end: the first of its poles, the chain met there |
| `dismantled <state>`, `dismantled_hangers <on\|off>`, `middle_dismantled <state>` | `intact` | As in a suspension |

### The others

| Node | Words |
| --- | --- |
| `anchor` | Required: `pole <type> <x> <y> <z>`, `toward <x> <y> <z>`. Then `device <card>` (`0461`), `network <type>`, `on <suspension>`, `gantry <gantry> <1\|2>`, `file <file>`, `distance <m>` (700), `color`, `top_color`, `elongation <m>`, `missing <n>`, `ground <m>` (-0.5), `height <m>`, `rope_height <m>`, `shift <m>`, `insulators <new\|old\|messenger\|contact>`, `guide <new\|old>`, `safety <up\|down>`, `skin`, `pole_lift`, `foundation`, `foundation_lift`, `guy`, `number`, `dismantled <intact\|cut\|looted\|gone\|construction>`, `dismantled_weights <guide\|scattered\|scrapped>`, `dismantled_lift <m>` |
| `gantry` | Required: `beam <type>`, and `mast <type> <x> <y> <z>` twice, or once with `tip <x> <y> <z>`. Then `level <low\|high>`, `side <1\|-1>`, `reversed`, `skin`, `guy <1\|2> ...`, `number` |
| `earthing` | `from <suspension> to <suspension>` or `poles <suspension> ...`. Then `start` and `end` `<anchor\|plain\|split\|none>`, `line <type>`, `skin`, `wires <new\|worn\|black\|tarnished>`, and `holder <suspension>` with `arm`, `long`, `away`, `nojumper`, `bare`, `new`, `limiter <near\|far>`, `feeder_arm`, `lpn_model`, `holder_skin`, `jumper_shift`, `raise`, `shift` |
| `disconnector` | Required: a name, `from <chain> <suspension>`, `to <chain> <suspension>`. Then `number`, `state <closed\|open\|earthed>`, `card`, `on <suspension>`, `height <m>`, `other_side`, `from_at <m>`, `to_at <m>` (1.5), `drive <box>` (the usual one of the card) |
| `substation` | Required: a name, `at <x> <y> <z>`. Then `cabin`, `recuperation`, `voltage` (3300), `internal` (0.2 ohm), and `outlet <name>` with `disconnector <name>`, `partner <substation>.<outlet>`, `trip <A>` (3000, a cabin 2400), `reclose <s>` (1), `repeat <n>` (3), `lockout <s>` (60) |

Without a message pass: `level` other than `high` (low), `side` other than `-1` (1), `isolated` other than `end` (start).

## Power lines

`world/powerline_line.cpp`, `world/powerline_poleentry.cpp`. Made by the editor. An entry with anything wrong is left out, with the
reason in the log.

```
node <max> <min> <name> powerline conductor <code> diameter <mm> mass <kg/km> cores <n> section <mm2> modulus <MPa>
    expansion <1/K> stress <MPa> temperature <°C> [load <factor>] [colour <r> <g> <b>]
    point <x> <y> <z> [pole <name>] [anchor]
    point ... endpowerline
node <max> <min> <name> powerpole <x> <y> <z> <angle> code <code> [family <zn|spun|lighting|steel|lattice>] [depth <m>]
    [fitting <clamp|crossarm> <code>] [lamp <arm> <luminaire> <heading> [tilt <deg>] [roll <deg>] [turn <deg>]] ...
    [material <texture>] [lean <x> <z>] [lights <state>] endpowerpole
```

A line takes two points or more. The conductor has one stress between two points with `anchor`. The colour is 40 40 40 by default, the
parts are 0 to 255. `lights` is 3 by default: on when it's dark. `model <file>` in a pole is read and not used.

## Vehicles

`simulation/simulationstateserializer.cpp`, `vehicle_words_of()`; `vehicle/dynamic/lifecycle.cpp`, `TDynamicObject::Init()`

A vehicle on its own:

```
node <max> <min> <name> dynamic <folder> <skin> <type> <track> <offset> <crew> <velocity> <load> [<load type>]
    [destination <text>] enddynamic
```

A trainset:

```
trainset <name> <track> <offset> <velocity>
[reversed]
[assignment ... endassignment]
node <max> <min> <name> dynamic <folder> <skin> <type> <gap> <crew> <coupling> <load> [<load type>] [destination <text>] enddynamic
...
endtrainset
```

**The two forms have other words in the middle.** A vehicle in a trainset has no track and no speed but it has a coupling. A vehicle
moved from one form to the other gives the wrong words to the wrong things, mostly without a message.

| Word | Meaning |
| --- | --- |
| `folder` | In `dynamic/`, as `pkp/eu07_v1` |
| `skin` | The skin, `docs/vehicle-textures-txt.md` |
| `type` | The name of the `.mmd` and the `.fiz` without the extension |
| `offset` of a trainset | The front of the first vehicle, from the first point of the track. The next vehicles stand towards the first point |
| `offset`, `gap` of a vehicle | How far from the vehicle in front, 0 usually. **-1: the vehicle is turned round** |
| `crew` | `headdriver`: a driver in the front cab, `reardriver`: in the rear one, `p`: the observer, `nobody` and `passenger`: no one |
| `velocity` | Of the trainset, at the start. Over 0 the train is made ready to go |
| `load` | An amount, 0 for none. With an amount other than 0 the type has to follow, without it there's no load |
| `destination` | Any word but `enddynamic`; the word behind it is the destination |

The timetable is named after the trainset: `<name>.txt` in the folder of the scenery.

- A trainset which stands, with an offset of 0 to 8 on a track with `event0`, is moved to 8.
- `reversed`: the vehicles go the other way round, from the end of the list. It has to be in front of the first vehicle.
- A trainset inside another one is logged, and the first one is closed there. An empty one is logged.
- A vehicle on a track which doesn't exist: `vehicle "..." placed on nonexistent path "..."`.
- When the coupling of the last vehicle is 0, it gets the end signals.

### The coupling

The sum of what joins the vehicle with the next one (`physics/vehicletypes.h`), and its settings after dots: `3.BG.WF20`.

| Value | Joins | Value | Joins |
| --- | --- | --- | --- |
| 0 | nothing | 32 | main reservoir pipe |
| 1 | coupler | 64 | train heating |
| 2 | brake pipe | 128 | can't be parted in shunting |
| 4 | control cable | 256 | 24 V cable |
| 8 | high voltage | 512 | 110 V cable |
| 16 | gangway | 1024 | 3x400 V cable |

- A value below 0 is the same as with 128: `-3` is 3 which can't be parted.
- **With a gap of more than 0.5 m the coupling is 0**, without a message.
- A vehicle on its own has no settings.

| Setting | Letters after the first one |
| --- | --- |
| `B`: brakes | `G`, `P`, `R`, `M`: the position of the brake; `T`: empty, `H`: loaded I, `F`: loaded II; `0`: turned off; `1`: turned off with a chance of 10%; `X`: turned off with a chance of 20%, and a worn load changer; `E`: no air in the brake, `Q`: no air at all; `<>`: damaged, the air stays; `N`: nothing |
| `W`: wheels | `F<mm>`: a flat spot of this size; `R<mm>`: one drawn up to this size; `P<%>`: the chance of a flat spot, 100 by default; `H<%>`: the chance of hunting |
| `T`: temperature | `A`: the engine as cold as the air |
| `L`: load | `<number>`: the greatest load, in place of that of the `.fiz` |
| `H`: hauled | Prepared for being hauled dead. The driver it was given is left out, with an entry in the log |

Any other letter is skipped without a message. The case doesn't matter. A `W` setting needs three characters or more.

## Models

`model/modelwords.h`, `model/AnimModel.cpp`

```
node <max> <min> <name> model <x> <y> <z> <angle> <model> <skin> [options] endmodel
```

| Option | Meaning |
| --- | --- |
| `lights <state> ...` | The states of the lights of the model, in their order. As in an event `lights` |
| `lightcolors <RRGGBB> ...` | The colours of the lights, -1 leaves the one of the model |
| `angles <x> <y> <z>` | The angles of the model. **They replace the angle of the entry and that of `rotate`** |
| `scale <x> <y> <z>` | Multiplies the scale of the statement `scale` |
| `notransition` | The lights change at once |

The skin is `none` or a texture; up to four are joined with `|`. **Unknown words are skipped without a message**, and so are more
lights than the model has and a `scale` with a factor of 0 or less.

### Models laid along a curve

`world/Sweep.cpp`

```
node <max> <min> <name> sweep <model|template.inc> <skin> [properties] piece <path> [piece <path> ...] endsweep
```

| Property | Default | Meaning |
| --- | --- | --- |
| `mode <repeat\|bend>` | `bend` | Copies one behind another, or the model bent along the curve |
| `step <m>` | 0 | Distance between the copies, 0: the length of the model |
| `range <from> <to>` | 0 -1 | The part of the curve, -1: up to its end |
| `offset <m> <m>` | 0 0 | To the side and up |
| `axis <x\|z>` | `z` | The axis of the model which goes along the curve |
| `anchor <side> <height>` | `origin origin` | What of the model lies on the curve: `origin`, `near`, `far`, `centre`, `point`; `origin`, `bottom`, `top`, `edge`, `point` |
| `point <x> <y> <z>` | 0 0 0 | The point for `anchor` |
| `scale <x> <y> <z>` | 1 1 1 | |
| `parameters <n> <word> ...` | | The parameters of the template |
| `flip`, `mirror`, `tilt`, `noface` | | Turned round; mirrored; leaning with the cant; not turned to the curve |
| `widen`, `platform` | | Moved away by the widening of the gauge in curves; the same for the edge of a platform |

An unknown property is logged, and so is an unknown word of `anchor`, taken as `origin`. Any word of `mode` other than `repeat` is taken
as `bend` without a message.

## Triangles and lines

`scene/scenenode.cpp`

```
node <max> <min> <name> triangles [material [ambient: <r> <g> <b>] [diffuse: <r> <g> <b>] [specular: <r> <g> <b>] endmaterial] <texture>
    <x> <y> <z> <nx> <ny> <nz> <u> <v> end
    <x> <y> <z> <nx> <ny> <nz> <u> <v> end
    ... <x> <y> <z> <nx> <ny> <nz> <u> <v> endtri
```

- `triangles` takes three vertices for each triangle. `triangle_strip` and `triangle_fan` take one more vertex for each next one.
- After each vertex there is one word: `end`, or `endtri` after the last one.
- Normals of zeros are worked out from the triangle. A degenerate triangle is left out, with a message.
- **Vertices left over after the last whole triangle are dropped without a message.**
- With a binary terrain file in use the triangles of the text aren't read at all.

```
node <max> <min> <name> lines <r> <g> <b> <width> <x> <y> <z> <x> <y> <z> ... endline
```

`lines` takes two points for each line, an odd one is logged. `line_strip` joins all of them in a row, `line_loop` closes the row. The
width goes up to 30.

## Memory cells

`world/MemCell.cpp`

```
node <max> <min> <name> memcell <x> <y> <z> <text> <number> <number> <track|none> endmemcell
```

The case of the text stays. What the numbers and the track mean: `docs/scenery-events.md`. `endmemcell` which isn't there is logged.

## Sounds

```
node <max> <min> <name> sound <x> <y> <z> <file> endsound
node <max> <min> <name> sound <x> <y> <z> { soundmain: <file> ... } endsound
```

The sound is heard up to `max` metres. The keys of the block are those of the sounds of a vehicle: `docs/vehicle-mmd.md`.

## Mistakes which leave nothing in the log

| Entry | What happens |
| --- | --- |
| `include` with too few parameters | `none` in their places |
| `rotate` without `rotate 0 0 0` behind the part | Everything that follows is turned as well |
| `rotate` or `scale` around tracks, roads, wires, sweeps | They stay as they were, unlike the models among them |
| `scale` around triangles or lines | They stay as they were |
| `rotate` with an x or z angle around models | The models lean, but their places move by the y angle alone |
| `camera` with a number of 10 or more | No camera |
| `node` of an unknown kind | Only `unexpected token` for each of its words |
| `track` with a word other than `vis` | An invisible track. With the words of the look left in, they are read as the path |
| `frogs`, `movablenose`, `blades`, `trackbed`, `railprofile`, `uneven`, `buckle`, `cwr` on the wrong kind of track | Nothing |
| A path with control points in place of vectors | A curve which runs far away |
| `velocity 1` on a road as a sign of its width | The cars go at 1 km/h |
| `crossing` and its kin with a property of another kind | Nothing |
| `sweep` with an unknown `mode` | `bend` |
| `traction` with an unknown word after `vis` | The word is skipped, the next ones may be taken for others |
| `dynamic` with a gap of more than 0.5 | The vehicle isn't coupled |
| `dynamic` of a trainset with a track, or on its own with a coupling | The words shift by one |
| `dynamic` with an unknown crew | No one in the vehicle |
| `dynamic` with an unknown letter in the settings of the coupling | Nothing |
| `model` with an unknown option, too many lights, or a wrong `scale` | Nothing |
| `angles` in a model inside a turned part | The turn of the part is lost |
| `triangles` with a wrong number of vertices | The last triangle is missing |
