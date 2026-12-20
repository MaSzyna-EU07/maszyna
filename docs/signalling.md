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
`substitute`, `shunting`. The system makes the aspect of it from the next signal on the route, so S10, S11, S12 or S13
follows from what the next signal shows, and the warning discs, the repeaters and W21 follow on their own. The hand
written chains of the templates (`(p7)_os1`, `_sbls2`) aren't needed any more.

### Head

What the signal is and what it can show: its kind (main, block, distant, repeater, shunting, crossing), its lamps from the
top in the letters of the system (Ie-1: `z` green, `c` red, `p` orange, `b` white, `n` blue, `x` a chamber without a lamp,
as the `lamps` key of `//$e signal`), its light stripes (none, one or both), its arms or the positions of a shaped warning
disc, the "m" plate, the speeds its W21 can show or its W21 plate, W24, W22, W18, W19, W20, W31, whether it is an entry, an
exit or an exit onto a line of the automatic block, and whether it is interlocked with the next signal. What the head can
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
scenery: the newest one begun by then, as an edition holds until the next one comes, and the oldest one known for a day
before them all. `Find("pl.ie1")` gives the newest. The day belongs to the scenery (in the record of step 2), not to each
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

"40 or 60" is announced as 40, the lower. The single orange lamp of S4 and S5 is the upper orange chamber, the lower orange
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

## Steps

1. This one: the core, the Ie-1 system and the tests, with nothing of the game using them.
2. After the migration of the scenery to the binary world format (`docs/world-format-eu07.md`): a `signal` record in the
   logic layer (system, kind, place on the track with its direction, head, fixed indicators, the disc it belongs to), its
   state (intent, occupancy of the block) in the small state record of its region, the instance of the model in the tile
   reading its lamps from the logic. For the time of the change the record keeps the memory cell `<name>_sem_mem` with
   `SetVelocity` worked out of the indication, and answers the old names of the aspect events (`<name>_s10`, `_sz1`,
   `_uszk`) as aliases of an intent, so the AI, the ETCS track side, the map, `memcompare` of the scenarios and the Lua
   dispatcher go on unchanged. Restrictions, stop points (W4, W32), shunting limits (W5) and driver actions (W6, W28, We)
   are records of the logic too. The key `signalling.compose` in `eu07.ini` turns off the aspect worked out of the next
   signal: off, a signal shows the aspect its alias asked for, as today. The scenery names the day whose edition of the
   signalling holds (see "Editions"); without it, the newest one does.
3. The migration of the signals and signs of the game data, by the `//$e` headers of `scenery/pkp/semafory` and
   `scenery/pkp/wskazniki`, with a table of the old templates of `scenery/*.inc`, a check of each signal (the old memory cell
   and lamps against the new ones) and a report of what stays as it was (the MÁV library, signals written into a scenery
   without a template).
4. The readers: the AI (on sight, the scope of a reduced speed, S3, Ms2 of a main signal, restrictions announced and released
   by the head or the end), the ETCS track side, the cab, the map, the editor, the automatic block worked out of occupancy.
5. Lua and shunting: an intent from Lua (`signal_set`, `signal_indication`), shunting authority given to one movement
   with its end and speed (today an AI driver goes on any Ms2 in front of it), orders to enter and leave shunting, couple
   and uncouple instead of the timetable tricks, and events of a movement done and a coupling made.
