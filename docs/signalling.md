# Signals by what they mean

A signal in MaSzyna is today a memory cell holding `SetVelocity <speed here> <speed at the next signal>` or `ShuntVelocity`,
and events that light its lamps. The AI, the ETCS track side and the map read the two numbers; only the editor knows the
aspect (S10a, Ms2), from the `//$e signal` headers of the templates. This document describes the model that replaces the two
numbers: a signal tells a train an **indication**, in words that belong to no country, and the **signalling system** of a
country knows the aspects, the lamps and the names. Its first part is `signalling/` with the system of the PKP PLK
(instruction Ie-1 in force from 17 January 2026, with the rules of driving of Ir-1 in force from 29 May 2025).

The record of a signal in the world format, the migration of the signals of the game data, and the AI, cab, map, Lua and
editor reading the indication come in later steps (see "Steps" below). Until then nothing in the game uses `signalling/`.

## The core: `signalling/indication.h`

### Indication

What one signal tells a train going one way.

| Field | Values | In Ie-1 and Ir-1 |
| --- | --- | --- |
| `train` | `none`, `stop`, `proceed`, `onSight`, `stopThenOnSight` | `none`: a shunting disc (Ie-1 § 8 ust. 2). `onSight`: Sz (§ 4 ust. 13 pkt 18). `stopThenOnSight`: an automatic block signal at S1 (§ 4 ust. 16, Ir-1 § 32: on sight at 40 km/h at most) |
| `speed` | none, a speed in km/h, or the line speed | none: the signal changes no speed (a warning disc, a repeater) |
| `scope` | `untilNextSignal`, `untilSwitchesCleared`, `wholeRoute`, `untilSignalPassedAtProceed` | § 4 ust. 8: a reduced speed holds to the end of the switches the signal protects; Sr3 at an entry signal over the whole route (§ 4 ust. 5); Sz on a line of the automatic block and S1 of the automatic block until the head passes a signal at proceed |
| `ahead` | `unknown`, `stop`, `speed`, `lineSpeed`, and the blocks reported free | the second half of an aspect ("and at the next signal ..."); S3 on the automatic block: two blocks free (§ 4 ust. 13 pkt 3 lit. b) |
| `shunting` | `notApplicable`, `forbidden`, `permitted` | a channel of its own: S1 forbids trains and shunting (§ 4 ust. 17), a proceed aspect forbids shunting on the route (§ 4 ust. 19), Ms2 on a main signal with the "m" plate lets the shunting go while trains stop. In Germany Hp0 with Sh1 does the same |
| `leftTrack` | | W24 |
| `freightMayPassAtStop` | | W22: a heavy freight train may pass an automatic block signal at stop without stopping, at 20 km/h (Ir-1 § 32 ust. 2). Whether it applies depends on the train, so the reader decides |

`ExpectationOf(next)` turns the indication of the next signal into what the signal in its rear is to announce: a stop,
the substitute signal and the stop of the automatic block are all a stop there.

### Intent

The one who sets a signal (an event, Lua, the signal box, the dispatcher on the map) asks for an intent, not an aspect:
`stop`, `proceed` with the speed of the route set and whether it leads onto the track of the other direction,
`substitute`, `shunting`. The system makes the aspect of it. Where the signal refers to another one (`refersTo`, below), S10,
S11, S12 or S13 follows from what that one shows, and the warning discs and the repeaters follow the signal they name.

### Head

What the signal is and what it can show: its kind (main, block, distant, repeater, shunting, crossing, blocking, hump), its lamps from the
top in the letters of the system (Ie-1: `z` green, `c` red, `p` orange, `b` white, `n` blue, `x` a chamber without a lamp,
as the `lamps` key of `//$e signal`), its light stripes (none, one or both), its arms or the positions of a shaped warning
disc, the "m" plate, the speeds its W21 can show or its W21 plate, W24, W22, W18, W19, W20, W31, whether it is an entry, an
exit or an exit onto a line of the automatic block, and whether it is interlocked with the next signal. A shaped disc (M, Z, Rt) has no lamps in the model: its night lamps
or its rows of lights belong to its model. What the head can
show follows from its lamps: S12 and S13 need two orange lamps, S10a the orange stripe, Ms2 the plate and a white lamp, Sz
a white lamp (with the red one lit too where the head has it, else a stand-alone substitute signal).

### Speed restrictions

`SpeedRestriction` is a restriction along the route of a train: its speed, where it starts and ends, where it is announced
(W8, D6), its kind (`lineSpeed` W27a, `permanentWarning` W8 with W9, `temporaryWarning` D6 with W14 or the written order
"O", `crossing` for a level crossing at Osp1 or dark) and whether the end of the train or its head ends it (W9 and W14 with
the letter C). `InForce()` gives the speed in force: the lowest of the track, the restrictions holding, the signal passed
last and the timetable. In the world format the signs (W8, W9, W14, W27a, D6) are drawn from the restriction, not the other
way round, and the speed of the track stays the limit of its geometry.

## The system: `signalling/signallingsystem.h`

`SignallingSystem` is one class for each country and edition, found by its name (`Find("pl.ie1")`):

- `Interpret(aspect, head)`: what an aspect means. An aspect the head can't show is a doubtful one, read as the system
  reads a dark signal.
- `Compose(intent, next, head)`: the aspect for the intent. None where the head can't show it at all, as shunting asked of a
  main signal without the shunting signals: the signal then keeps what it showed and the caller is told. A head that can't
  show the aspect wanted shows the first more restrictive one it can (a lower column of annex 1 first, then a lower speed,
  at last stop), never the substitute signal. The Lua dispatcher today falls to Sz there.
- `Repeat(indication, head)`: the aspect of a warning disc or a repeater for the signal it belongs to.
- `Dark(head)`: a dark signal. Ie-1 § 3: stop on a main signal, the stop of the automatic block on a block signal, the more
  restrictive reading on the others.
- `LampsOf(aspect, head)`: the lamps lit, in the order and with the values of the `lights` events of the templates
  (0 off, 1 on, 2 blinking), and the stripes.

An aspect is its name with the indicators lit with it: the speed indicator (W21, in Germany Zs3), the one announcing the
speed at the next signal (W21a, Zs3v) and the track of the other direction (W24).

### Editions

The instructions change: Ie-1, Ir-1 and Ir-9 are amended often, and a scenery may show the railway of another time. Each
edition is a system of its own under the name of its family (`pl.ie1`), with `ValidFrom()`, the first day it is in force,
and `ValidTo()`, the last one, none while it still is. `Find("pl.ie1", day)` gives the edition in force on the day of the
scenery: the newest one begun by then and not ended before it. With none in force (a gap, every edition ended) it is the
nearest one: the newest one begun, or the oldest one known for a day before them all. `Find("pl.ie1")` gives the newest. The day belongs to the scenery (in the record of step 2), not to each
signal: an old signal still standing is a matter of its head, of the aspects it can show, not of the edition. The one
edition written down so far is Ie-1 in force from 17 January 2026, so every day gets it until an older one is added.

### Ie-1: `signalling/systems/plie1.h`

| Aspect | Lamps (top down) | Speed | Ahead |
| --- | --- | --- | --- |
| S1 | red | stop | |
| S2 | green | line | line |
| S3 | green blinking | line | 100, or two blocks free on the automatic block |
| S4 | orange blinking | line | 40 or 60 |
| S5 | orange | line | stop |
| S6 / S7 / S8 / S9 | as S10 to S13, with the green stripe | 100 | line / 100 / 40 or 60 / stop |
| S10 / S11 / S12 / S13 | green, green blinking, orange blinking or orange over the lower orange | 40 | line / 100 / 40 or 60 / stop |
| S10a to S13a | as S10 to S13, with the orange stripe | 60 | as S10 to S13 |
| Sz | red and white blinking, or white blinking alone | on sight, 40 | |
| Sr1 / Sr2 / Sr3 | arms | stop / line / 40 | |
| Os1 to Os4, Sp1 to Sp4 | the disc or the repeater | | stop / line / 100 / 40 or 60 |
| Od1 / Od2, Ot1 / Ot2 / Ot3, On | shaped discs of two and three positions, the fixed disc | | stop / 40 (Sr2 or Sr3 not told, Ir-1 § 64 ust. 7); stop / line / 40; stop |
| Osp1 / Osp2 | two orange / two white | 20 km/h over the crossing until the head passes / nothing | |
| Ms1 / Ms2 | blue / white | | shunting forbidden / permitted |
| M1 / M2 | the shaped shunting disc (`arms` 1; fixed at M1 with 0) | | shunting forbidden / permitted |
| Z1 / Z2 | the blocking disc (`arms` 1; fixed at Z1 before a buffer stop with 0) | trains and shunting stop / | Z2: shunting permitted; a train goes by the signal at proceed shown with it (§ 10 ust. 4) |
| Rt1 to Rt5 | the hump disc; Rt4 and Rt5 only with lights | | no pushing / pushing at 3 / at 5 / drawing back / closing up at 15 km/h (`Indication::hump`, `shuntingSpeed`) |

"40 or 60" is announced as 40, the lower. A route slower than 40 km/h still gets the aspect of 40 (S10 to S13), as Ie-1
has none lower, and the indication says 40: the lower speed comes from W8 or the timetable, so a reader of the indication
alone doesn't know it. A head depending on the next signal whose next signal isn't known (not loaded, the end of the data)
announces the stop; one not depending on it shows the aspect of the line column, and its warning disc tells of the next
one. The warning disc of a level crossing shows Osp2 for a route over a crossing whose devices work, else Osp1. The single orange lamp of S4 and S5 is the upper orange chamber, the lower orange
of S10 to S13 the lowest one; on a head with one orange lamp they are the same lamp, and S12 and S13 can't be shown. W21
lets the route go faster than the class of the aspect: the lit one shows the highest speed it has within the speed of the
route, the plate (`speedPlate`, § 17 pkt 23 lit. d) raises every aspect of a lower speed. The signals in the rear announce
the aspect, not the indicator (`Indication::announced`): S10 with W21 "10" gets S4 and Os4 before it.
S1a (§ 18), the flashing second red lamp of a block signal before a tunnel, is a stop with no passing on sight; it is
composed from a stop asked as `absolute`, and a head with one red lamp shows S1. The old aspects § 19 allows until
revoked are read and lit, never composed, as their meaning has an aspect of today: `S-odw1` (two green lamps, reduced
speed, the next signal not told), `S-odw2` (green under orange, the next one at reduced speed), `Os-odw` (orange and
green on a warning disc) and `Sp-odw` (orange, white and green on a repeater). § 19 gives no number for their reduced
speed: 40 km/h is an assumption, as Sr3 gives (§ 4 ust. 5 pkt 3).

A green lit alone is the lowest green lamp: a head of two (`zcz`) lights the upper one only with the old two greens. The
substitute signal holds to the next signal from an entry or a route signal, to the end of the switches from an exit onto a
line without the automatic block, and until a signal at proceed onto the automatic block (§ 4 ust. 13 pkt 18, Ir-1 § 63);
W24 lights with it. S2, S6, S10 and S10a tell the next signal at the line speed only where the signal is interlocked with
it; else nothing, and the warning disc tells. A dark last signal of the automatic block (W18) bids on sight to the entry
signal without a stop at it; a signal with W31 doesn't apply. The signal in the rear of one that tells nothing of its speed
announces the stop. Ie-1 has no light aspect under 40 km/h: a route slower than that shows the aspect of 40 km/h, and the
lower speed comes from its restriction (W8, W9, D6), as `InForce()` takes the lowest. A route at the highest speed of its
line is `SpeedLimit::Line()`, so annex 1, which applies above 100 km/h, isn't used below it.

What the system doesn't know, as it belongs to the record of a signal in step 2: the track a signal applies to (W3, W15),
the direction and the group of tracks lit with it (W2, W26a, W26b), restrictions of the diverging route only (W35, W36),
the weighing speed (W30, W21wg), the end for the electric traction (We4), the ETCS marker that turns a dark signal into SE
for a train under ETCS L2 (W ETCS 10, 11). A train stopped at S1a needs the dispatcher's permission even when S1a goes
out (§ 18 ust. 1 pkt 1 lit. b): what the train remembers, for the AI. The templates of pctga light some of the lamps
otherwise than the rule above (the single orange of `pcpzb` and of the discs of two orange lamps, `zcppbp`, `zxxpx`):
the record of a migrated signal keeps the lamps of its template for each aspect.

### A second system: the German Ks signals

`tests/unit/test_signalling_core.cpp` carries a sketch of the Ks signalling of the DB (DS 301) as a second system: Ks1 with
Zs3 at any speed in tens, Ks1 flashing with Zs3v announcing a speed, Ks2, Hp0 with Sh1, Zs1. It shows what the core has
to be for that: a speed is any number of km/h, not a class of 40, 60 or 100; the trains and the shunting are two channels;
the distance to the next signal comes from the track, not from the aspect, as a distant signal stands at the braking
distance; the speed indicators are a part of the aspect. The same test puts a Polish signal before a German one: the
indication of the next signal is enough, whatever system made it. A full German system (its models, its data) comes later.
The sketch has the hand signals of the shunting Ra1 to Ra5 too: they give the same orders as Rm1 to Rm6 of Ie-1, and the DB
has none to slow down, so that order goes by radio there.

## Shunting: `signalling/shunting.h`

Ie-1 gives the shunting signals, Ir-1 (§ 11 to § 13) the frame and Ir-9 (the instruction on shunting, in force from 19 July
2026) how it is done. The core keeps apart what they keep apart:

- **The permission** (`ShuntPermission`) comes from the signalman who set the route: a shunting signal at proceed (Ms2, M2,
  Z2), past a signal that can't show it a hand signal of an authorised worker, or the radio (Ie-1 § 8 ust. 5, Ir-9 § 10
  ust. 15). It is given for one route and ends at its limit (`ShuntLimit`): the next signal valid for the movement, else the
  clearance marker W17 or the joint before the points, in the next signalling area its derailer (Ir-9 § 10 ust. 13, 14);
  towards the line the shunting limit board W5, else the last points. Past them onto the line the permission names the track,
  the furthest kilometre (at most the next block post or automatic block signal), the time of return and the signal to return
  at (`LinePermission`, Ir-9 § 15 ust. 4, 8); for the sorting where the points aren't locked in the route the shunting leader
  and the points worker may agree on a permission for more than one route (§ 10 ust. 17).
- **The order** (`ShuntOrder`) comes from the shunting leader: towards them, away from them, slow down, stop, fling, press up
  (Ie-1 Rm1 to Rm6, by hand, whistle or radio). `MayMove()`: a movement starts only with both (Ir-9 § 10 ust. 1, 20). The
  exception is a movement without a shunting crew, where the permission of the signalman is the order too (§ 6 ust. 2,
  § 10 ust. 28). Today an AI driver goes on any Ms2 in front of it; with the model it waits for the order.
- **The hump disc** (`Hump`, Ie-1 Rt1 to Rt5) bids the pushing of a train up the hump: forbidden, slowly (3 km/h), moderately
  (5 km/h), draw back, close up while another train is pushed over the hump (15 km/h, with Ms2 at the track where there are
  several). Where the disc can't show it, Rm1 pushes and Rm2 draws back after the crew is told by word, or the order goes by
  loudspeaker or radio (Ie-1 § 8 ust. 12, 13). The blocking disc gives Ms2 before the hump disc gives its aspect (Ir-9 § 10
  ust. 9).
- **The break** (`ShuntingBreak`): the shunting is broken off for a train only when the vehicles are off its route, stopped
  where they don't endanger it, the signals forbid the shunting and the shunting leader reported it (Ir-1 § 12 ust. 2).
- **The cut list** (`Cut`): each cut uncoupled to roll off the hump or to be flung, with its wagons, the gross mass, the
  sorting track, the hand brakes to man, two skids, not to be released, out before the crest, a long wagon.

### The rules: `signalling/shuntingrules.h`

The rules of an infrastructure manager, one class for each edition as the signalling systems, found by
`FindShuntingRules("pl.ir9")` and by the day of the scenery with the same choice of the edition (`signalling/edition.h`).
`PlIr9` (`signalling/systems/plir9.h`), in force from 19 July 2026:

| Rule | Ir-9 |
| --- | --- |
| `Speed()` | 25 km/h; 40 for a light engine or a pulled train on a free track off the points, the driver told; 20 over a crossing without barriers (§ 16) and behind a train sent onto the line (Ir-1 § 12 ust. 6); 15 pushing; 10 with passengers, on a main track falling over 2.5 ‰ with the traction not at its lower end, closing up to the hump at Rt5; 5 pushing over the hump at Rt3, pushed with a worker walking ahead, by a road vehicle; 3 at Rt2, coming up to standing vehicles, by a winch or a traverser (§ 10 ust. 27, § 18); and what the station sets lower |
| `CutArrival()` | a cut comes up to standing vehicles at 3.6 km/h (1 m/s), 5.4 (1.5 m/s) at an automated hump braking the cuts to their place |
| `MayRelease()` | not flung nor rolled off: a coach with passengers or of a passenger train, a special vehicle, an inactive engine, a wagon over 120 t, out of gauge, with a piece over 60 t or large containers, a heating van, a damaged one, a long load over two wagons, the mark RID 15 (§ 11 ust. 8); the mark RID 13 only braked (ust. 9); not towards an unprotected train route, onto a track where people work, falling over 2.5 ‰ or rising over 3.5 ‰ (a siding 3.5 ‰ either way), a short sand drag, a repair or loading track, a turntable or a building, a crossing without barriers (ust. 1, § 19 ust. 2) |
| `UnbrakedCut()` | three wagons without a brake manned (§ 11 ust. 12) |
| `BrakesNeeded()` | 20 wagons without a brake manned on the level, 15 to 2.5 ‰, 12 to 5 ‰, 10 to 8 ‰, 5 to 10 ‰, 3 beyond, and a brake more for as many begun again (§ 12 ust. 2) |
| `OntoLine()` | the right track of a double track line worked one way: the oral permission of the dispatcher; any other: a written order (Ir-1 § 12 ust. 4, 5) |
| `ReadCut()` | the cut list of annex 1: `/` a loaded two axle wagon, `0` an empty one, a number the wagons of more than three (`05` five empty ones), `N X M T` loaded wagons of 3, 4, 6, 8 axles, `Y V P G` empty ones, then `h` (with a number) the hand brakes to man, `u` two skids, `z` not to be released, `zp` out before the crest, `dł` a long wagon; then the gross mass and the sorting track |

### The work of a driver: `ShuntStep`

Today a scenery or the Lua dispatcher gives a driver `Shunt v1 v2` (or `Loose_shunt`), whose two numbers pack the couplings,
the vehicles to keep, a change of direction, waiting and turning into a train (`TController::putCommandShunt`), and
`ShuntVelocity 20 0` to pass a switch area without a signal, `ShuntVelocity 0 0` to make it stand, a timetable starting at
0.01 km/h to start it in shunting. The AI then goes on any Ms2 in front of it, a shunting AI turns into a train at any main
signal at proceed and a train into a shunting movement at any Ms2, and nothing tells the script that a movement ended or a
coupling was made: the dispatcher holds a route back while another driver waits behind its signal, and reads a coupling made
from the length of the train.

`ShuntStep` names the steps instead: `couple` (with the couplings), `uncouple` (keeping so many vehicles at the engine),
`reverse`, `move` (by a `ShuntPermission` given to this driver, up to its limit, pulling or pushing), `wait` (for a
permission), `release` (the cuts of a list, flung or over the hump) and `becomeTrain`. `LegacyShunt()` reads the old command
into them, so the old sceneries and scripts mean the same in the new words:

| `Shunt v1 v2` | Steps |
| --- | --- |
| `-1 0` | none: shunting as it is |
| `x 0` | uncouple, keeping x (0: the engine alone; with nothing coupled, stand where it is) |
| `-1 y` / `-1 -y` | couple with y / couple with y, reverse |
| `-2 y` / `-2 -y` | couple with y, wait / couple with y, reverse, wait |
| `-3 -y` | couple with y, reverse, wait, become a train (`Loose_shunt`: a banking engine) |
| `x -y` | couple with y, reverse, uncouple keeping x |
| `x y` with `Loose_shunt` | couple with y, reverse, uncouple keeping x, reverse: push on |

The steps go to the driver in step 5 (see "Steps" below), with the reports back to the script that the dispatcher misses
today: a movement done at its limit, a coupling made, an uncoupling made, the cuts released.

Ie-1 lets the closing up to the hump at Rt5 go at 15 km/h, Ir-9 at 10: `Indication::shuntingSpeed` keeps what the signal
says, `Speed()` gives the lower of the rules. Ir-9 leaves many numbers to the rules of the station (the cut a hump with track
brakes takes, the lower speeds): they come with the station in the world format.

## The signals of a scenery: `signalling/signalnetwork.h`

The logic of step 2 that doesn't depend on how a signal is stored. Nothing of the game uses it yet either.

- **`SignalDefinition`** is what the record of a signal is to hold: the name, the head, the signal it refers to, the distance
  from a warning disc to what it warns of, and what its template writes or lights in its own way (`AspectOverrides`).
- **`SignalState`** is what changes: what is asked, when the substitute signal goes out (after 90 s, as the `_wyg_sz` of the
  templates), and the aspect shown.
- **`SignalNetwork`** holds the signals. A request works out the aspect and passes the change on to the signals which refer to
  this one. `TakeChanged()` names the signals whose lamps and cell are to be written again.

**The reference to another signal** (`refersTo`) is optional and there for compatibility: it is the parameter of a template
which names another signal, no more. A main or a block signal names the next one, a warning disc or a repeater the one it
tells of. With it, `_s2` shows S2 to S5 by what the other signal shows, as the templates `ssd*` do; without it, or where the
scenery has no signal of the name, the signal shows the aspect its event asks for. The game doesn't look for a next signal on
its own. A head with the trait `independent` shows what its event asks for whatever it refers to; a main head without an orange lamp
needs the trait where it refers to another signal, as it can't show S5 and would fall from S2 to S1 with that one at stop.

**No interlocking in the simulator.** The routes, the locking of the switches, the occupancy, the stop behind a train and the
automatic block belong to Lua and, in the sceneries of today, to their events. They ask a signal for something, and the simulator
shows it.

`signalling/signalcell.h` keeps the old ways of a signal for the time of the change:

- **`CellOf()`** gives what the memory cell holds for an indication: `SetVelocity`, `ShuntVelocity`, `SetProximityVelocity` of a
  warning disc, `PointVelocity` of the disc of a level crossing. What isn't told is `-1`, the stop of the automatic block `0 20`,
  two blocks free `-1 100`.
- **`ReadAlias()`** reads the event of a template (`s10`, `sz1`, `m40`, `uszk`) as what it asks, with the condition the templates
  of the automatic block have (`s2` only from S5), so that one coming late changes nothing. `w24` and `w24off` change only the
  indicator of the track of the other direction, which stays lit until the stop.

### The record of a signal: `world/worldsourcesignal.h`

A signal is a statement of the scenery, kept in the packages of the world format as a record of the type `SGNL`
(`docs/world-format-eu07.md`, "Records"):

```
node <max range> <min range> <name> signal <x> <y> <z> <heading> kind <kind> [system <name>] [place <entry|exit>] [lamps <letters>]
  [stripes <letters>] [arms <count>] [traits <trait>...] [speeds <km/h>...] [speedplate <km/h>] [distance <m>]
  [refersto <signal>] [tells <signal>]... [model <part> <model instance>]... [aspect <name|dark> [cell <command> <value> <value>] [lights <value>...]]... endsignal
```

- `kind` is `main`, `block`, `distant`, `repeater`, `shunting`, `crossing`, `blocking` or `hump`; `system` is `pl.ie1` where it
  isn't given.
- `place` tells whether a main signal is an entry signal (`entry`, a route signal too) or an exit one (`exit`). How far the substitute
  signal and Sr3 hold depends on it. The same template stands at both, so a template takes it from a parameter, and one left out reads
  as `none`: not told. What an exit onto a line of one block or another
  shows is asked for by the event which sets the signal.
- `traits` are the properties of the head which are there or not: `lastautomatic`, `fouraspects`, `shunting`,
  `freightmaypass`, `lefttrack`, `independent` (doesn't tell what the next signal shows), `cancelled`,
  `shortblock`, `shortblockafternext`.
- `refersto` is the optional reference to another signal (above), written only where the template has it.
- `tells` names a warning disc or a repeater the signal passes on what it shows to, written only where the template has it. The
  signal launches the event of the disc the templates launch: `_os1` for the stop and for what lets no train go on, `_os2` for the
  line speed, `_os3` for 100 km/h, `_os4` for a lower speed; `_sp1` to `_sp4` of a repeater which has no `_os*`. So it works with
  a disc which is still a template too. A signal may tell more than one. A repeater asked by `sp1` to `sp4` lights only its own
  lamps, as in the templates, and tells no other.
- `model` names a model instance the signal lights, and what of the signal it shows: `lamps`, `stripes` (the light stripes) or
  `lefttrack` (W24). A signal lights no model it doesn't name. The names of the templates differ too much to go by: of the 527
  older templates with a cell 273 light one model named as the signal, 109 have W24 as a model of its own, and others light
  `<name>_sk1` or `<name>_sygsz`.
- `aspect` is what the signal writes or lights in its own way for an aspect (`AspectOverrides`); `dark` is the signal with its
  lamps out.

The properties may come in any order, each but `tells`, `model` and `aspect` once; a record writes them in the order above, and a statement in another
order stays text in the packages. `ReadSignal()` reads the statement for the loader and for the check of the records alike, and
refuses it with a reason where a property is unknown or without its value. The numbers have no hard range, so that they may be
parameters of a prefab; `kind` and `traits` may not.

### A signal in the game: `simulation/signals.h`

The loader makes of the statement what the scenery knows a signal of a template by, so the tracks, the AI, the scenarios and the
Lua scripts use it as before:

| | Name | |
| --- | --- | --- |
| memory cell | `<name>_sem_mem`, of a warning disc `<name>_sem_distmem` | holds what the indication gives (`CellOf()`); a repeater has none |
| event reading the cell | `<name>_sem_info`, of a warning disc `<name>_sem_distinfo` | for `event1` or `event2` of a track |
| events of the aspects | `<name>_s1`, `_s10`, `_sz1`, `_ms2`, `_uszk`, ... | those the head can show (`AliasesOf()`); each asks the signal for its aspect |
| lamps, light stripes, W24 | the model instances the statement names (`model`) | the lights in the order of the lamps; the log tells of an instance which isn't there, unless regions of the logic are left to load |

A signal starts at stop, one of the automatic block at green, as the templates do. The substitute signal goes out by itself after
90 s. A snapshot keeps what is asked of each signal, and the export of a scenery writes their statements. The signals belong to no
region of the logic, so they are all there with `world.regions` too. A model whose region wasn't there when its signal last changed is lit as the region
comes; the cells, and the lamps of the other models, stay as the scenery has them then. The cell and the events belong to the group
of the statement, by which the map of the driver finds the signal, as it does the one of a template. The log tells of an `aspect` the
head can't show, as one with its name written wrong (`sz` for `Sz`).

Not there yet: the arms of the shaped signals, which their templates move with animations (the log tells of such a signal; its cell
works), the sounds and the SHP commands some templates have, and the signalling system of a day (`signalling::Find()` gives the
newest edition).

### The driver reads the signal: `vehicle/signalscope.h`

The AI reads the memory cell of a signal as before, and asks `SignalTable::ToldBy()` what the signal of the cell tells, while the
cell holds what the signal wrote. It takes from it how far the speed holds, which the two numbers don't tell:

- **a reduced speed** (S6 to S13, S10a to S13a) ends once the whole train has left the switches between the signal and the next
  one. Of any other signal it holds as long as there is a signal, a switch or a stop point in the scan of the route, or to the end
  of the interlocking area where the scenery marks it (`SignalAreaEnd`);
- **the substitute signal** holds to the next signal from an entry signal, past W5 too, and to the end of the switches from an exit
  signal. Where the signal doesn't tell whether it's an entry or an exit one, it holds as that of any other signal.

`ai.signalscope no` in `eu07.ini` (default yes) has the AI read these signals as any other. Ms2 of a main signal still turns a train
into a shunting movement: that waits for the permissions of the shunting (step 5).

### The templates against the model

`tests/unit/test_signalling_templates.cpp` compares both with the signal templates of the game data, each event of each template,
those alike once. The rows are in `tests/unit/data/signalling/`, each with what is expected to differ:

| Templates | Placed | Rows | The same cell and lamps |
| --- | --- | --- | --- |
| the older ones: `scenery/*.inc` and those in the folders of Bałtyk, linia053, Drawinowo and linia61 (`old_templates.txt`) | 304 templates, 11 894 times in the files; 5235 signals in the 124 scenarios | 785 | 626; 97 % of the events weighed by the placements |
| `scenery/pkp/semafory`, those the editor places (`templates.txt`) | not yet in any scenery of the game data | 440 | 395 |

The older templates `ssd*` and most of `sso*` already work out S2 to S5 and S10 to S13 from what the next signal shows: `ssd*`
read the cell of the next signal, given to them as a parameter, and those of linia053 and Drawinowo are told of it by the next
signal, which launches their `_os1` to `_os4`. The 153 rows of these variants are compared with the next signal at that speed. For
the migration the parameter gives the reference of the record, `_s2` is then the intent "proceed", which `Compose()`
completes, and the `_os*` between main signals aren't needed.

What differs, with the placements of the older templates:

- **Kept as overrides of the record**, so that the AI drives as before: Sz at 20 km/h (about 840), S3 at 160 km/h and the
  aspects of the `*sbl4` templates (about 440), Sz of the semaphores with arms telling the line speed ahead (about 65), Od2
  telling the line speed (120), the shunting at 40 km/h under `ms2` (55), the dark signals of the automatic block (about 160,
  and `0 19` with S3 telling the line speed in the block signals of Bałtyk, 48), the lamps lit by another chamber or not
  blinking (about 190).
- **The older warning disc of a level crossing** (43, `tsosp`, `top`): it writes `SetProximityVelocity 500 20`, and its `on` chooses
  the aspect from the devices of the crossing. It needs the crossing in its record.
- **Faults of the templates**: S4 and S5 of `ss3zcp*` (23) and `ss3pcb*` (2), S11 of `ss4zcpbi-p_to` (1), S2 to S5 of
  `ssd4pczbiw20` (1), and of the editor's ones S5 of `ss4zcpbyn` and S4 and S5 of `ss3pcb*` and `ss3zcp*`, tell the line
  speed at the next signal. The model tells it right.
- **Not carried over**: `ms2` and `m40` of the semaphores with arms (`ms40` of `sk12+tms`), which write `ShuntVelocity` to the
  cell with no aspect shown for it. The game data of December 2026 launches them 238 times (144 `ms2`, 94 `m40`) at 38 signals in
  21 scenarios: 18 of Całkowo (31 signals), `braniewo_szeroki`, `linia_107_poludnie` and `stary_jawor_zdawka`. The shunting there
  needs another permission once these are migrated.
- **A fault of the signal**: `sz2` of `ss5zpcpby` (432) lights every lamp, `1 1 1 2 2`. The red and the blinking white are among
  them, so it is the substitute signal with lamps of its own, and the AI passes it at 40 km/h on sight as before
  (`SignalRequest::lights`). `zwierzyniec_towos.scn` launches it, once.
- **To settle**: `w19` and `w20` lit by an event (15), as the head has them fixed; `s1` of `mk1` and `z2poc` of `tzm`.

### The links between the signals

The parameters of a template from the seventh on name other signals, and what the template does with the name tells what it is:

| In the template | In the record |
| --- | --- |
| reads `(p7)_sem_mem` in a condition | the next signal |
| launches `(p7)_os*` | the warning disc or the repeater of this signal, or a main signal or the last one of the automatic block, whose next signal this one is |
| launches `(p7)_s*`, `(p7)_sbls*` of a block signal | the signal in the rear, whose next signal this one is |
| launches `(p7)_sp*` | a repeater of the signal, or of the signal the warning disc belongs to |
| reads `(p7)_sem_distmem` of a crossing disc | the crossing |

`tools/signalling/signal_templates.py <data root> --links` follows them through each scenario: 1132 lead to a signal of the
scenario and 11 to a name no signal has (six of them are the helper cells `*_pomoc` of Bałtyk). A signal without such a
parameter gets no reference in its record either, and shows the aspect its event asks for. The same tool with `--rows` writes
the data of the tests anew after a change of the game data.

### The signs against the model

The sign templates (`scenery/pkp/wskazniki`, and the older ones the sceneries use, most of them in `ip/pkp`) give a train one of
these commands; the other signs (W8, W11, W13, W17, We and the like) are only seen. "Launched" counts the events of the signs in
the 124 scenarios which a track or anything else launches (`signal_templates.py <data root> --signs`):

| Signs | Command | In the scenarios | Launched | In the record |
| --- | --- | --- | --- | --- |
| W4, W32 | `PassengerStopPoint` | 1657 | 1531 | a stop point |
| W6, W6a, W6b, W7 | `Warning_signal` | 1690 | 552 | a driver action |
| SHP magnets | `CabSignal` | 1307 | 1208 | a magnet of the track |
| W5 | `OutsideStation` | 509 | 358 | a shunting limit |
| W9, W14 (start and end) | `SectionVelocity` | 351 | 0 | `SpeedRestriction` |
| W27, W27a | `RoadVelocity` | 240 | 67 | `SpeedRestriction` of the kind `lineSpeed` |
| W28 | `Radio_channel` | 69 | 64 | a driver action |
| W9 of `pkp/w9*.inc` | `SetVelocity` | 33 | 12 | `SpeedRestriction`, not a signal |
| W14, the warning | `SetProximityVelocity 800` | 28 | 0 | `SpeedRestriction::announce` |

- **The rules agree**: the AI takes a lower speed from the head and a higher one from the end of the train, for W9 and for W27a, as
  `SpeedRestriction` with `Release::tail` and `InForce()` do. W9 with a negative length, "until the next one", ends where the
  next one starts.
- **No W9 nor W14 with `SectionVelocity` is launched**: the trains slow down by the speed of the tracks, and the sign is a
  decoration. They don't give the length either, which reads as 0, a restriction at one point. So the migration makes a
  restriction of the speed of the tracks and places the signs by it, and doesn't switch the events of the signs on. A sign whose
  speed isn't that of its track goes into the report.
- **The speed of the signs against that of the tracks** (December 2026; each sign once, matched with the track on its side, then
  up to 300 m along the joined tracks):

  | Sign | Signs | The same | Track faster | Track slower | Track with no speed | No speed given, no track near |
  | --- | --- | --- | --- | --- | --- | --- |
  | W9 | 259 | 167 | 31 | 11 | 4 | 46 |
  | W14 | 31 | 14 | 6 | 0 | 0 | 11 |
  | W27a | 124 | 80 | 3 | 12 | 29 | 0 |
  | W27 | 198 | 130 | 7 | 17 | 41 | 3 |

  Where a W9 or a W14 gives less than its track, it is often the parameter that is wrong: `w9_mac_70a` of Całkowo has 40 on a
  track of 70, and the board shows no number, so nobody sees it. So the speed of the track goes into the record, and the sign goes
  into the report. A launched W27 on a track with no speed (25, Drawinowo and Zwierzyniec) is the one whose speed has to come
  from the sign, as it is the only one there.
- **The We indicators** tell nothing by themselves; the AI goes by the attribute `overhead` of the tracks: 0 for no current, above 0
  with the pantographs down. It shuts off before the section, from the head of the train on (`vehicle/powerlesssection.h`), and takes the
  current again once its pantographs are past it, which is where We9a, We9b and We9c stand for the trains they're for. In the game data
  of December 2026 58 of the 66 We8 have a We9 ahead of them, 59 to 490 m on, but only a few tracks of Bałtyk and Drawinowo have the
  attribute. `tools/signalling/powerless_sections.py <data root> [<folder>]` finds the tracks between them and writes it into copies of
  their files. There are no templates yet for We1b/c, We2b/c, We3c, We9c nor We10.
- **The other signs with nothing launching them** stay decorations: the record keeps them with no command, as today.

### The signals the editor places

The editor places the templates of `scenery/pkp/semafory`. Rewritten by `tools/signalling/migrate_templates.py`, 127 of the 162
are statements of a signal, under the same names and with the same parameters; those not rewritten yet (the shaped signals, the
block signals `sbl*`, the discs of level crossings and a few single ones) are placed as before. Parameter 9 of a main signal is its
`place`: the signalling of a station writes `entry` or `exit`, and the panel of the signals asks for it of a signal placed by hand.
The speeds a template can show, which the fitting of the heads goes by, are read from the aspects of its description where it
writes no `SetVelocity`.

## Steps

1. Done (#971): the core, the Ie-1 system and the tests, with nothing of the game using them.
2. Begun: the signals as objects, the old cell and the old events (`signalnetwork.h`, `signalcell.h`, above). The rest comes
   after the migration of the scenery to the binary world format (`docs/world-format-eu07.md`): a `signal` record in the logic
   layer (system, kind, place on the track with its direction, head, fixed indicators, the optional reference to another
   signal where its template has one), its state (what is asked) in the small state record of its region, the instance of the
   model in the tile reading its lamps from the logic. For the time of the change the record keeps the memory cell
   `<name>_sem_mem` with `SetVelocity` worked out of the indication, and answers the old names of the aspect events
   (`<name>_s10`, `_sz1`, `_uszk`) as aliases of an intent, so the AI, the ETCS track side, the map, `memcompare` of the
   scenarios and the Lua dispatcher go on unchanged. Restrictions, stop points (W4, W32), shunting limits (W5) and driver
   actions (W6, W28, We) are records of the logic too. The scenery names the day whose edition of the signalling holds (see
   "Editions"); without it, the newest one does.
3. Begun: the templates compared with the model (above). The migration of the signals and signs of the game data, by the
   `//$e` headers of `scenery/pkp/semafory` and `scenery/pkp/wskazniki`, with a table of the old templates of
   `scenery/*.inc`, a check of each signal (the old memory cell and lamps against the new ones) and a report of what stays as
   it was (the MÁV library, signals written into a scenery without a template).
4. Begun: the AI takes from the signal how far its speed holds (above). The readers: the AI (on sight, the scope of a reduced speed, S3, Ms2 of a main signal, restrictions announced and released
   by the head or the end), the ETCS track side, the cab, the map, the editor.
5. Lua and shunting: an intent from Lua (`signal_set`, `signal_indication`), the interlocking and the automatic block staying
   in the scripts, the `ShuntPermission` given to one driver with its limit (today an AI driver goes on any Ms2 in front of
   it), the `ShuntStep`s instead of `Shunt v1 v2` and the timetable tricks (the old command read by `LegacyShunt()`), the
   speed from the `ShuntingRules` of the station, and the reports of a movement done, a coupling and an uncoupling made, the
   cuts released. Then the hump: the cuts rolling off by the cut list, the hump disc set by the signal box, the track brakes
   of the station.

Later, not planned as a step yet: faults of the lamps of any signal (a burnt out lamp, a lamp lit when it shouldn't be), with
the signal then read by what its lamps still show, and as doubtful where that is no aspect. Today only `sz2` is such a case.
