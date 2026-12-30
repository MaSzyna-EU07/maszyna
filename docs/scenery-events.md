# Events in sceneries

As of 26.12.2026. What the simulator reads from the `event` statements of `.scn`, `.scm` and `.inc` files, what it does with them
and what it does with wrong data. Taken from the parser, not from older descriptions of the format: the source file is named at each
part. Lua, the other way to write the logic of a scenery, is in `docs/scenery-lua.md`.

## The statement

`world/Event.cpp`: `make_event()`, `basic_event::deserialize()`

```
event <name> <type> <delay> <targets> <parameters of the type> [randomdelay <s>] [departuredelay <s>] endevent
```

| Part | Meaning |
| --- | --- |
| `name` | The parser folds the ASCII letters of names to lower case. An event with a name starting with `none_` is read and never run |
| `type` | One of the types below. Another one: `Bad event: unrecognized type "..." specified for event "..."`, and the statement is skipped up to `endevent` |
| `delay` | Seconds between the launch and the run. The number counts without its sign; an event with a delay below zero is also launched once by itself when the scenery starts |
| `targets` | Names separated by `\|` or `,` without spaces, `none` for no target. What they name depends on the type |
| `randomdelay` | Adds a random time from 0 to the value, drawn at each launch. Counts above 0 only |
| `departuredelay` | Adds the time left to the departure in the timetable of the vehicle which launched the event, plus the value. Without such a vehicle it does nothing |

`randomdelay` and `departuredelay` come after the parameters of the type. A word there which is neither of them is skipped without a
message, so a misspelled `randomdelay` is not reported.

The files can define events, memory cells, tracks and models in any order: the names are bound when the whole scenery is read. The
one exception are the tracks of `isolated ... endisolated`, see "Tracks" below.

### Two events of one name

`world/eventnames.h`, `world/eventqueue.h`; `world/Event.cpp`: `event_manager::insert()`, `AddToQuery()`, `CheckQuery()`, `InitEvents()`

By default the second event of a name is reported as `Bad scenario: duplicate event name "..."`, and **as a rule none of the events of
the name runs then.** The first one is turned off and the others are chained behind it. A launch by the name always goes to the
first, the queue doesn't take an event which is turned off, and those behind it would start only as it leaves the queue. The log
says nothing more about it. The exceptions:

| Case | What runs |
| --- | --- |
| The first is a `multiple` | All of them. The first runs without its comparison of the memory cells, the others follow at the same time |
| The first is an `addvalues` with the delay 0 | All but the first. The second counts its own delay, those after it run at the time of the second |
| The name contains `onstart` | All but the first, once, at the start of the scenery, after the delay of the first |
| A later one has a delay below zero | It and those after it, once, at the start of the scenery, after its delay |

With `joinduplicatedevents yes` nothing is reported and all of them run, in the order of the files. The key works in `eu07.ini` and in
`config ... endconfig` of a scenery, there for the events read after it.

The others run at the time of the first one: their own delay, `randomdelay` and `departuredelay` don't count, with
`joinduplicatedevents yes` too. Only the second one behind an `addvalues` with the delay 0 keeps its own.

Names starting with `#`, and names ending with `lineinfo:`, `_warning` or `_shp`, are taken for repeated on purpose: the first event
stays and the others are dropped without a message.

### Targets which don't exist

One missing target turns the whole event off, the targets which do exist included:

`Bad event: "<name>" (type: <type>) can't find <memory cell | track | model instance | ...> "<target>"`

The exceptions are `multiple`, where a missing cell turns off the comparison only, and `disconnector`, whose targets are looked up
when the event runs.

## The queue

`event_manager::AddToQuery()`, `event_manager::CheckQuery()`

- A launched event waits in the queue for its delay, then runs. Events of the same time run in the order they were launched.
- An event already in the queue isn't added again, and the vehicle which launched it first stays its activator. When a vehicle of
  another train launched it in vain, `log.txt` says `EVENT ALREADY IN QUEUE, NOT ADDED`.
- `addvalues` with the delay 0 doesn't wait: it runs at once, inside the event or the track which launched it.
- An event with a name containing `onstart` is launched when the scenery is loaded.
- Signals and signs read by the AI (see `getvalues` and `putvalues`) are never queued. The driver reads them from the track ahead.
- The **activator** is the vehicle which launched the event. An event launched by a launcher, a key or the start of the scenery has
  none; events launched by `multiple` get the activator of the `multiple`.

## Conditions

`world/eventconditions.cpp`, `basic_event::event_conditions::test()`

`updatevalues`, `addvalues` and `multiple` take a condition. It comes last among the parameters:

```
condition [probability <0..1>] [trackoccupied | trackfree] [memcompare <text> <v1> <v2>] [memcompareex ...]
```

| Word | Passes when |
| --- | --- |
| `probability <p>` | a random number is not above `p`. `propability` is read too |
| `trackoccupied` | there is a vehicle on every track among the targets |
| `trackfree` | there is no vehicle on any track among the targets |
| `memcompare <text> <v1> <v2>` | every cell among the targets holds these values; `*` leaves a value out |
| `memcompareex <all\|any\|none> <op> <text> <op> <v1> <op> <v2>` | all, any or none of the three comparisons hold. The operators are `==`, `!=`, `<`, `>`, `<=`, `>=`; a single `*` in place of an operator and its value leaves it out |

- All the conditions given have to pass.
- **The tracks and cells tested are the targets of the event**, not names written after the word of the condition. To test a cell and
  a track in one event, the target must be the name of both.
- The text is compared with the case of its letters. A `*` inside the text compares only what is in front of it: `Set*` passes for
  every text starting with `Set`.
- An unknown operator is read as `==`, an unknown word in place of `all`, `any`, `none` as `all`.

| Wrong data | Result |
| --- | --- |
| an unknown word in the condition | `has an unknown word "..." in its condition, it's skipped`; the rest of the condition counts |
| `trackoccupied` or `trackfree` with no targets | `has no track to test with ..., so this test passes every time` |
| `trackoccupied` or `trackfree` with a target which isn't a track | `can't test "..." with ..., it isn't a track (an isolated section isn't one either), so this test passes every time` |

## Types

### Memory cells

A memory cell holds a text and two numbers. It is a node:

```
node -1 0 <name> memcell <x> <y> <z> <text> <v1> <v2> <track | none> endmemcell
```

A cell with a track passes its content on as a command to the drivers on that track whenever an `updatevalues` or `addvalues`
changes it. A track which doesn't exist gives a `Bad memcell` error.

| Type | Parameters | What it does |
| --- | --- | --- |
| `updatevalues` | `<text> <v1> <v2> [condition ...]` | Writes the values to the target cells. `*` leaves a value as it is |
| `addvalues` | `<text> <v1> <v2> [condition ...]` | Appends the text and adds the numbers. `*` leaves a value as it is |
| `copyvalues` | `<source cell> [mask]` | Copies the source into the targets. The mask is a sum: 1 the text, 2 the first number, 4 the second one; 7 when left out. A missing source turns the event off |
| `getvalues` | none | Sends the content of the first target cell as a command to the driver of the activator. See "Signals" below |
| `whois` | `[parameter]` | Writes data of the activator to the target cells, see the table below |
| `logvalues` | none | Writes the content of the target cells to `log.txt`; with the target `none`, of all the cells of the scenery |

An unknown word between the values of `updatevalues` or `addvalues` and `condition` is reported and skipped.

#### `whois`

`world/whoismode.h`

The parameter is a sum of the mask of the values to write, as in `copyvalues` (1, 2, 4), and the kind of data. Without a parameter it
is 7, all three values of the first kind.

| Kind | Text | First number | Second number |
| --- | --- | --- | --- |
| 0 | name of the train | stations left | whether it stops at the next station |
| 8 | destination | direction of the vehicle in the consist | power |
| 16 | type of the load | amount of the load | the most it can carry |
| 24 | type of the vehicle | brake level of the consist | distance to an obstacle |
| 32 | name of the vehicle | - | - |
| 40, 56 | the next station | - | whether it stops there |
| 48 | the station after the next one | - | whether it stops there |

Without an activator the event does nothing and says so in `log.txt`.

### `multiple`

```
event <name> multiple <delay> <targets> <event> ... [else <event> ...] [condition ...] endevent
```

Launches the listed events, each with its own delay counted from the run of the `multiple`. When the condition fails, it launches the
ones after `else`, or none if there is no `else`. The targets are the cells and tracks of the condition.

- Names starting with `none_` are left out, with a line in `log.txt`.
- An event which doesn't exist: `can't find event "..."`. The others are launched.
- A `memcompare` with a cell which doesn't exist: `compares a memory cell which doesn't exist, so its memcompare test is off`. The
  events in front of `else` then run every time, unless another part of the condition fails.
- A `multiple` which lists itself is launched again only with a delay of 5 s or more.

### Commands: `putvalues`

```
event <name> putvalues <delay> none <x> <y> <z> <command> <v1> <v2> endevent
```

Sends a command to the activator, from the given place. The place moves, turns and scales with the include the event is in; an
include which writes its own origin there once more, in place of `0 0 0`, gets it only moved, and the error log counts such events by
file. **The commands are case sensitive.** `none` as a number is the same as leaving it out.

Who gets the command, the first one there is: the driver of the activator, the driver in charge of its consist (not for `Load=` and
`UnLoad=`), the vehicle itself. A command its driver doesn't know goes on to the vehicle.

#### Commands read by the scan

The AI finds these ahead of the train, among the events `event1` or `event2` of the tracks, and obeys them there. They are not
launched when a vehicle runs over them. `vehicle/ai/speedpos.cpp`, `vehicle/ai/speedtable.cpp`

| Command | First number | Second number |
| --- | --- | --- |
| `SetVelocity` | the speed from here, km/h; -1 no limit; 0 stop | the speed at the next signal. `0` with a second number other than 0: stop, then go on at that speed (automatic block) |
| `ShuntVelocity` | the shunting speed | the next one |
| `RoadVelocity` | the speed of the line from here on | |
| `SectionVelocity` | the speed of a section | its length, m |
| `PointVelocity` | the speed at a point, -1 no limit | how far beyond this place the point is, m |
| `PassengerStopPoint:<station>` | below 0: how far before the place the front of the train stops, m; above 0: the same for its middle. An odd number: the driver waits for the signal ahead after the stop | above 0: the length of the platform, m; below 0: the stop is for trains shorter than this, m |
| `OutsideStation` | the end of a station | |
| `SignalAreaEnd` | ends the reduced speed of the signal passed last | |
| `CabSignal` | the magnet of the SHP | |

`PassengerStopPoint:<station>#<anything>` is the same stop: the part from `#` only makes the text unique.

#### Commands for the driver

`vehicle/ai/orders.cpp`

| Command | First number | Second number |
| --- | --- | --- |
| `Timetable:<file>` | the starting speed; its sign with the place of the event gives the direction | shift of the timetable in minutes. `Timetable:none` takes the timetable away. Works for a train driven by the user too |
| `SetVelocity` | speed; other than 0 also starts driving as a train | speed at the next signal |
| `ShuntVelocity` | speed; also starts shunting | |
| `Obey_train` | | |
| `Bank` | banking the train ahead | |
| `Shunt`, `Loose_shunt` | how many vehicles to take, -1 all | the coupling: 0 uncouple, 1 and more couple with these connections, below 0 couple and change direction |
| `Wait_for_orders` | the time to wait, s; 0 or less: until the next command | |
| `Prepare_engine` | 1 start the engine, 0 shut it down; clears the orders | |
| `Change_direction` | 0 the other way; other: towards the event (above 0) or away from it (below 0) | |
| `Jump_to_order` | number of the order, -1 the next one | |
| `Jump_to_first_order` | | |
| `Warning_signal` | how long to sound the horn, s | which horns, as flags. Both have to be above 0 |
| `Radio_channel` | the channel; below 0 no change. The user's own radio stays as it is | |
| `SetLights` | the lights at the front, as flags | at the rear. Holds only while driving as a train |
| `SetSignal` | the signal of the train: Pc6 or A1 | above 0.5 on, otherwise off |
| `Overhead` | the voltage in the wire, 0 no wire | -1 as usual, 0 without power, above 0 with the pantographs down and this speed limit |
| `Emergency_brake` | | |
| `CabSignal` | | |

`Shunt` and `Loose_shunt` in full:

| Numbers | What the driver does |
| --- | --- |
| `-1 0` | goes on shunting |
| `0 0` | uncouples the engine |
| `n 0` | uncouples the engine with the next `n` vehicles |
| `-1 y` | couples to the whole consist ahead with the coupling `y` and goes on |
| `-1 -y` | couples, then goes the other way |
| `-2 y`, `-2 -y` | couples and waits for a signal; with `-y` after changing the direction |
| `-3 -y` | couples, changes the direction and waits as a train (`Loose_shunt`: as a bank engine) |
| `n -y` | couples, then uncouples and takes `n` vehicles away |

#### Commands for the vehicle

`physics/vehiclecommand.cpp`

`Load=<name>` and `UnLoad=<name>` load and unload a standing vehicle. It has to stand within 10 m of the place of the event, or
within the second number when that is above 1. The command is repeated until the work is done.

`Crew:<vehicle> <cab> 0` puts an AI driver into a vehicle: 1 the front cab, -1 the rear cab, 0 takes the driver off. `Crew:` with no
name is for the activator, with a name it works without one. A vehicle with the user in it is left alone (`vehicle/crew.h`).

The vehicle also takes the names its own controls send through the multiple unit cable, `BatterySwitch`, `MainSwitch`,
`ConverterSwitch`, `DoorOpen` and others: the list is `commandNames` in `physics/vehiclecommand.cpp`.

### Signals: `getvalues`

A `getvalues` of a cell which holds `SetVelocity`, `ShuntVelocity`, `SetProximityVelocity` or `PointVelocity` when the scenery starts
is a signal: the AI reads the cell ahead of the train, each time anew, and the event is never launched. With another command in the
cell the event is launched by a vehicle as any other, and sends the command to its driver. Without a target it is never run.

### Things on the scene

| Type | Targets | Parameters | What it does |
| --- | --- | --- | --- |
| `lights` | models | up to 8 values | State of the lights of the model, in their order. `-1` and the values left out change nothing. More than 8: an error, the rest is dropped |
| `animation` | models | see below | Moves a part of the model |
| `texture` | models | `<1..4> <material> <cell \| none>` | Changes a replaceable texture. In the name of the material `(p1)`, `(p2)`, `(p3)` stand for the text and the two numbers of the cell, the numbers without their fraction |
| `visible` | models, tracks, wires | `<0 \| 1>` | Hides or shows. The name is looked for among the models, then the tracks, then the wires |
| `sound` | sounds | `<0 \| 1 \| -1> [radio channel]` | 0 stops, 1 plays once, -1 plays in a loop. The channel counts with 1 only: the sound is heard from radios set to it |
| `switch` | tracks | `<state> [blade speed] [delay of the second blade]` | A switch: 0 straight, 1 diverging. A turntable: 1 releases it to turn, 0 locks it. Another railway track: 1 damages it, 0 mends it |
| `trackvel` | tracks | `<km/h>` | The speed limit of the track, -1 for none. A limit written in the entry of a switch can't be raised this way |
| `trackbuckle` | tracks | `<amplitude mm> [length m] [centre m] [side]` | Buckles the track. The amplitude is held within 0-1000 mm, the length within 4-60 m; the side is -1 left, 1 right, 0 out of the curve |
| `voltage` | power sources | `<V>` | The nominal voltage of the source |
| `disconnector` | disconnectors | `closed \| open \| earthed` | Another word is an error and means `closed` |
| `friction` | none | `<multiplier>` | The friction of all the tracks, 1 as usual |
| `message` | none | words | Writes the words to `log.txt`; nothing is shown on the screen |

A switch run through by a vehicle refuses to be thrown when the derailment rules with run-through switches are on.

Values of `lights` (`model/AnimModel.h`):

| Value | Light |
| --- | --- |
| `0` | off |
| `1` | on |
| `2` | blinks with the times of the model |
| `3` | on when it's dark |
| `4` | as `3`, off late at night |
| `5` | off: the mode has a name in the code (`ls_winter`) and nothing behind it |

A fraction from 0.01 makes the light blink: `0.x` with the period of `0.x` s, `1.x` lit for `0.x` of the period, `2.x` with the
frequency of `0.x` Hz. A value below 0 other than `-1` blinks half a second out of step.

#### `animation`

| Parameters | What it does |
| --- | --- |
| `rotate <submodel> <x> <y> <z> <speed>` | turns the submodel to these angles, degrees and degrees per second. With a speed below 0 the angles aren't brought back under 360 |
| `translate <submodel> <x> <y> <z> <speed>` | moves it to this place, m and m/s |
| `clip <name> <pace>` | plays a clip of an EU07M model; pace 1 is its own, 0 stops it. Without a pace: an error, and 1 |
| `channel <name> <value>` | sets a channel of an EU07M model. Without a value: an error, and 0 |
| `digital ...` | not supported: an error, and nothing moves |
| `<file>.vmd <submodel> ...` | read, but nothing moves |

The names of clips and channels are case sensitive. A submodel the model doesn't have turns the event off; a clip or a channel it
doesn't have is reported each time the event runs. Another word in place of `rotate` and the rest is not reported, and nothing
moves. When a `rotate` or `translate` ends, the event `<model>.<submodel>:done` is launched, if there is one.

## What launches events

### Tracks

`world/Track.cpp`, `world/TrkFoll.cpp`

A track launches events named in its entry with the words below, or events named after it, `<track>:event1` and so on. The second way
can be turned off with `hiddenevents 0` in `eu07.ini`.

| Word | When | By |
| --- | --- | --- |
| `event0`, `eventall0` | a vehicle stands on the track | |
| `event1`, `eventall1` | a vehicle goes along the track towards its first point | the leading axle |
| `event2`, `eventall2` | a vehicle goes along the track towards its second point | the leading axle |

- The events without `all` are launched only by the vehicle with the driver in charge of the consist, those with `all` by every
  vehicle.
- `event1` and `event2` are launched once after the vehicle gets onto the track. In a consist with a driver the direction the driver
  has chosen counts as well: a consist which rolls the other way launches nothing.
- `event1` and `event2` with a delay of -1 or less are launched again and again while a vehicle is on the track, whichever way it
  goes: each time after the event has run.
- An event which doesn't exist: `Bad track: "..." can't find assigned event "..."`.

| Name of the event | When |
| --- | --- |
| `<switch>:forced+`, `<switch>:forced-` | a vehicle runs through the switch from the straight or the diverging track |
| `<turntable>:done`, `<turntable>:joined` | the turntable stopped, a track was joined to it |
| `<section>:busy`, `<section>:free` | the first axle got onto an isolated section, the last one left it |
| `<section>:inc`, `<section>:dec` | each axle which got onto the section, each which left it |

An isolated section is made by the word `isolated <section>` in the entries of its tracks, or by a statement:

```
isolated <section> <track> ... endisolated
```

The tracks of the statement have to be defined in front of it, otherwise `Bad scenario: track "..." not found`.

### Event launchers

`world/launcherwords.h`, `world/EvLaunch.cpp`

```
node -1 0 <name> eventlauncher <x> <y> <z> <radius> <key> <time> <event1> [event2]
    [condition <cell> <text> <v1> <v2>] [traintriggered] end
```

| Part | Meaning |
| --- | --- |
| `radius` | How near the camera has to be, m. Below 0: no limit, but only the launchers of the part of the scenery around the camera are checked. With an hour and a radius below 0 the launcher works in the whole scenery |
| `key` | A letter or a digit, the code of a key as a number of two digits or more, `none`, or `radio_call1`, `radio_call3`: the call sent by the player's radio within the radius |
| `time` | Below 0: every so many seconds; the time counts only while the launcher is within the radius. Above 0: the hour, as `HHMM`. 0: none. -10000: once |
| `event2` | Launched in place of `event1` while Shift is held |
| `condition` | The launcher works only while the cell holds these values, `*` leaves one out |
| `traintriggered` | The front of the player's train has to be within the radius, not the camera |

- The launchers of the whole scenery and those of the radio launch `event1` only.
- The text of `condition` is read in lower case and compared with the case of its letters, so a cell with a capital letter in its
  text, such as `SetVelocity`, never passes. Leave the text out with `*` and check the values, or keep that text in lower case.
- The hour moves with the time offset of the scenario (`scenario.time.offset`).
- A cell or an event which doesn't exist: `Bad scenario: event launcher "..." can't find memcell "..."`, `... can't find event "..."`.

### Others

| Name of the event | When | Source |
| --- | --- | --- |
| `keyctrl00` ... `keyctrl09` | the user presses the event key of the number, Shift with a digit by default | `input/eventkeys.h` |
| `<cell>:sent` | the content of the cell was sent as a command | `world/MemCell.cpp` |
| `<model>.<submodel>:done` | an animation ended | `world/Event.cpp` |
| `__simulation.derailment`, `<vehicle>:derailed` | a vehicle derailed | `simulation/simulation.cpp` |
| `__simulation.bufferstop`, `<track>:bufferstop` | a vehicle ran into a buffer stop | `simulation/simulation.cpp` |
| `__simulation.runthrough` | a vehicle ran through a switch | `simulation/simulation.cpp` |

The last three also write to a memory cell of the same name as the event, if the scenery has one, before the event is launched:

| Cell | Text | First number | Second number |
| --- | --- | --- | --- |
| derailment | the vehicle, the cause, the track | speed, km/h | code of the cause |
| buffer stop | the vehicle, the result, the track | speed | code of the result |
| run-through switch | the switch, the vehicle | speed, km/h | the way the switch is set |
