# Included files, the order of a scenery, common mistakes

As of 26.12.2026. How `include` works, how a template with `(p1)` is written, in what order the parts of a scenery have to stand, and
the mistakes found most often in sceneries. Taken from the code: `utilities/parser.cpp`, `simulation/simulationstateserializer.cpp`.
The statements themselves: `docs/scenery-nodes.md` and `docs/scenery-events.md`. The `//$` lines: `docs/scenario-headers.md`.

## `include`

```
include <file> [parameter ...] end
```

The words of the file are read in place of the statement. That is all it does, and the rest follows from it:

- **What is open in the file stays open behind it.** An `origin` or a `rotate` which a file doesn't take back moves and turns everything
  that follows, in the other files too.
- What is open around the include holds inside it: a template inside `origin ... endorigin` is moved as a whole.
- A statement without its closing word in one file swallows the beginning of the next one.
- An include may stand anywhere, also inside another statement, for example in a trainset.
- A file included twice is loaded twice.

### The file

- The path starts in `scenery/`, **also in a file which is itself in a folder**: `scenery/line100/tracks.scm` writes
  `include line100/turnout.inc end`, not `include turnout.inc end`.
- Slashes go either way. **In quotes write `/` only:** there `\` belongs to the character behind it and is lost, `"a\b.inc"` is `ab.inc`.
- The case of the letters doesn't matter.
- The extension means little to the simulator: `.scm`, `.ctr` and `.inc` are read alike. An `.inc` file makes a group, and is a
  template for the editor. By custom `.scm` holds the things of the scenery, `.ctr` the events and `.inc` the templates.
- A missing or an empty file: `Bad include: can't open file "..."`. The loading goes on.
- With the catenary turned off in the settings, includes with `tr/` or `tra/` in the path are left out. It goes by the text alone, so a
  folder named `centr/` is left out too.
- A file with `_ter.scm` in its name is the terrain. It is left out, with `SBT found, ignoring: ...` in the log, when the terrain comes
  from the `.sbt` file of the scenery. **Keep only terrain in such files:** tracks or events there would be gone as well.

### The parameters

Everything between the file and `end` is a parameter: a word, or a text in quotes.

- `end` is needed without parameters too. **Without it the statements which follow become parameters**, up to the next `end`. Only the
  last include of a file can do without.
- `end` in small letters. `End` is a parameter.
- An empty text, `""`, is no parameter at all: the ones behind it move forward. Write `none`.
- Numbers take a dot: `45.5`. `45,5` is read as 45.

## Templates

A template is an `.inc` file with `(p1)`, `(p2)` and so on in the places of the parameters. A lamp with a name, a place and an angle:

```
// lamp.inc
// (p1) name, (p2) (p3) (p4) place, (p5) angle
origin (p2) (p3) (p4)
rotate 0 (p5) 0
node 500 0 (p1)_pole model 0 0 0 0 lamps/pole.t3d none endmodel
node 200 0 (p1)_light model 0 4.5 0 0 lamps/light.t3d none endmodel
rotate 0 0 0
endorigin
```

```
include lamps/lamp.inc station_l1 1250.5 0.2 -300 45 end
```

- `(p1)` may stand inside a word and more than once in it: `(p1)_light`, `signs/(p2)(p3).t3d`.
- **A parameter which wasn't given is `none`**, without a message. As a number it is 0.
- **A template included without any parameters** from a scenery file keeps `(p1)` in the text as it is. Included so from another
  template, it gets the parameters of that one.
- With parameters given, every `(p...)` is replaced, `(parking)` as well: it becomes `none`. Don't use such names.
- Parameters go on to another template: `include lamps/bulb.inc (p1) (p5) end`.
- A text in quotes stays one word also when it has spaces.
- A parameter too many does nothing. One left out in the middle moves all behind it: an angle is read as a height, a texture as an angle.
- The parameters aren't checked. **Write at the top of the template what each of them is**, with an example.

### Names in templates

- Build all names from a parameter. A fixed name is repeated by every use of the template.
- Tell the user of the template to give each use another name. With `none` given, `(p1)_light` is `none_light` every time.
- An event with a name starting with `none_` is read and never run. That is of use: a template can have events which work only when it
  gets a name.

### Clean up behind yourself

- Close `origin` with `endorigin` and `scale` with `endscale`.
- **End with `rotate 0 0 0` if you turned anything.** `rotate` isn't closed by `endorigin`, see `docs/scenery-nodes.md`, "Moving and
  turning". The things behind such a template are loaded without an error, only kilometres away.
- `rotate 0 0 0` also takes off the turn set outside, so a template with a `rotate` of its own can't stand in a turned part.
- Tracks, roads and wires in a template follow `origin`, not `rotate`.

### The drive of a switch

The editor puts a drive beside a switch by the description at the top of its template, comments starting with `//$e`. `category: switch
drive`, the `switch:` line and the parameters with their roles make a template a drive; the rest of the file is as in any other.

```
//$e version: 1
//$e name: eea-5
//$e category: switch drive
//$e switch: {hand: left, drive: left, bay: 1.79, seat: 0.01}
//$e params:
//$e   - {id: 1, role: track, label: Switch}
//$e   - {id: 2, role: pos.x}
//$e   - {id: 3, role: pos.y}
//$e   - {id: 4, role: pos.z}
//$e   - {id: 5, role: rot.y}
//$e   - {id: 6, role: rot.x}
//$e   - {id: 7, role: rot.z}
```

| Key of `switch:` | What it says | Without it |
| --- | --- | --- |
| `hand` | The side of the diverging track, `left` or `right`, looking from the joint before the blades | Not a drive for the editor |
| `drive` | The side the drive stands on, looking the same way | Not a drive for the editor |
| `default` | `true`: put with new switches until another is picked | `false` |
| `bay` | Metres along the track, away from that joint, from the point the template is put at to the middle between the two timbers the rods run between: halfway between the arms the drive is screwed to the two timbers with. With arms to one timber only, 0.3 less than to their middle when it is the timber past the rods, 0.3 more when it is the one before them, as timbers go 60 cm apart | The template is put at the tips of the blades |
| `seat` | Metres from the height the template is put at to the undersides of the plates the drive is screwed to the timbers with: they lie on the tops of the timbers then, of wood or concrete, whatever the plates under the rails are | The drive goes by `height` |
| `across` | Metres from the middle of the track to the middles of those plates, where they lie on the timbers: which two timbers they come on counts there, as the timbers of a slip lie askew to its tracks | 1.15 |
| `height` | Metres the template is put over the points of the track, which lie at the foot of the rail, on the timbers | 0 |

The arms lie on the ends of those timbers: from about 0.9 to 1.3 m from the middle of the track, where a timber of 2.6 m ends, and within
its width of 26 cm.

The editor puts the drive so that the middle of its bay comes to the first bay between two timbers of the switch past the tips of its
blades, for a switch of any radius. Where the timbers lie askew to the track, as in a slip, the drive stays square to its track and the bay
is the one between the ends its arms lie on. It moves along when the switch or its timbers change. The timbers stay where they are. Where
the program lays none, the bay is 0.325 m past the tips. So a template needs no offset for one kind of switch: `bay` tells the one it has.

## The order

The files are read from the first word to the last. Most names are tied together only at `firstinit`, so in front of it the order is
free: an event may name a track from a file included later. A usual scenario:

```
//$n ...                                   // docs/scenario-headers.md
config movelight 172 endconfig              // the day of the year; a key works from here on
atmo ... endatmo
time 6:40 0 0 endtime
sky ... endsky
include line100/line100_ter.scm end        // terrain
include line100/tracks.scm end             // tracks and roads
include line100/catenary.scm end
include line100/signals.scm end
include line100/scenery.scm end
include line100/morning_events.ctr end     // the events of this scenario
camera ... endcamera
firstinit
trainset ... endtrainset                   // the trains
include line100/cars.scm end               // the vehicles on the roads
```

What does depend on the order:

| What | Where |
| --- | --- |
| `config` | In front of what it is to change: a key works from its place on |
| `isolated ... endisolated` | Behind its tracks. `Bad scenario: track "..." not found` otherwise |
| Tracks, roads, wires, signals, memory cells, events, launchers | In front of `firstinit` |
| `trainset`, `node ... dynamic` | Behind `firstinit`, and always behind their track |
| `time`, `atmo`, `weather`, `sky`, `camera` | Anywhere, at the top by custom |
| Two things of one name | A name leads to the one read last. For events see `docs/scenery-events.md`, "Two events of one name" |

### `firstinit`

It joins the tracks, the roads and the wires, gives the events to the tracks and to the launchers, and finds the targets of the
events. It works once; another one is ignored.

- **Behind `firstinit` there is no more joining.** A track there isn't joined to any other, an event isn't tied to its targets, and the
  tracks and launchers don't know it. The log shows it only from the other side, as `can't find event "..."`.
- **In front of `firstinit` the tracks aren't joined yet.** A train longer than its track ends up on a piece made up at the end of the
  track, which derails it, instead of on the next track.
- Without `firstinit` the joining is done at the end of the scenery, so all trains stand in front of it. StarterNG also needs the word
  to know the trains in included files.

## Common mistakes

From checks of the sceneries, roughly from the most frequent. "Log" says whether `errors.txt` tells about it.

| Mistake | What the player sees | Log |
| --- | --- | --- |
| The same models twice, after a part of a file was copied or exported again | Nothing, but everything is drawn twice and the game slows down | Only for models with names |
| Several vehicles of one name | Nothing, until an event or the start of the player names one: the last is found | Yes |
| An event which doesn't exist, called by another one or by a launcher: a misspelled name, a template not used in this scenario | A signal, a turnout or a crossing doesn't work | Yes |
| Too few parameters of a template | `none` or 0 in their places | No |
| Several tracks of one name | The events of the name run from every one of them. Trains and turnout events find the last | Yes |
| A power source which doesn't exist | The wires are live all the same: the game makes a source up. What should turn it off doesn't | Yes |
| Several events of one name | As a rule none of them runs | Yes, but not that they don't run |
| An event for a track, a memory cell or a model which doesn't exist | As a rule the whole event is off, for the targets which do exist too | Yes |
| Several power sources of one name, for example a section switch and its source | The last is found, the others are dead | Yes |
| One word too many in front of `enddynamic` | The next vehicle is missing | No |
| A vehicle without its `.fiz` | The train runs without it | Yes |
| A file which doesn't exist: a wrong folder, a model given as an include | Things missing | Yes |
| A trainset without vehicles | Nothing | Yes |
| A parameter left out or put in between | Things under the ground, turned, or without a texture | Rarely |
| No `end` behind an include | The statements which follow are missing | Rarely |
| No `endevent`, `endmodel` or another closing word | The next event or model is missing | Rarely |
| A number written wrong: `45,5`, `- 300` with a space, `15157.7.2` | The part up to the wrong character counts. With a space all values behind it move by one | No |
| `rotate` or `origin` not taken back at the end of a file | Things of other files are missing: they stand far away | No |
| A track name with a space in `trainset` | A train on a track which doesn't exist | Yes |
| A misspelled key in `config` | The setting stays as it was | No |

### What no check will tell you

- **A crossing which is closed and never opened.** Look for what launches the opening event, not only for whether it exists. Drive past
  with two trains: one mistake is a crossing which works for the first one only.
- **A condition put right.** An event `multiple` with a misspelled memory cell runs without its condition. After the name is corrected the
  condition starts to work, and may stop a train which always went. Drive the scenario again after such a change.
- **A turnout or a signal named almost right** in a list of targets. Copy names, don't type them.
- **A timetable missing for a train of the computer.** The train drives without one, `Missed timetable: ...` is all there is.

### How to look for them

1. Load the scenario and read `errors.txt` from the top. The first message of a series is the one to repair, the others often come
   from it.
2. A row of `unexpected token` means a missing or an unwanted word **in front of** the place named.
3. Something isn't there and the log is silent: look for a `rotate` or an `origin` left open in the files read before.
4. The same message with a template as the file: the mistake is in one of the places which include it.
5. Look the scenario up in StarterNG in the advanced mode: it lists the mistakes in the trainsets with their lines.
6. After a change drive the scenario from the start to the end. A scenery which loads without an error can still stop a train.
