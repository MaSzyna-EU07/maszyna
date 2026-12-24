# SM42 (Fablok 6D): the generator's balance with the motor's own curve, the driver's shunting button and the passive vigilance device

The SM31's branch (#711) gave a diesel-electric the characteristic of its generator for each position (`DEGenUI:`), the
engine with its Woodward PGEV governor and load regulator, running on part of the motors and the adhesion of each wheelset.
The SM42 has the same governor on the same kind of engine (a8C22), the same family of generator with its exciter and the
same kind of traction motor, so it is driven by those parts. What the SM42 has that the SM31 hasn't comes in this branch:

- **the traction motor by its magnetisation curve** in the generator's balance (`DEMotor:`), in place of a row of
  `MotorParamTable`: the curve of the LSa-430 doesn't fit the shape of a row of the table better than to 8 to 13 % of its
  current, which put the force at 30 to 40 km/h 12 % off;
- **the generator's own characteristic with the field shunted** (`DEGenUIShunt:`): the contact SB4 of the shunting
  contactors shorts a part of the resistor of the generator's own winding and raises its voltage at no load from 765 to
  835 V;
- **the driver's button of the shunting** (`ShuntButtonFirst`, `ShuntButtonLast`), which works on positions 6 and 7 only,
  with the current relay PB taking the field back to full;
- **the passive vigilance device** (`AwareSystem=Passive`), held pressed, which brakes 6.5 s after it is let go;
- **the engine idling while the security system brakes** (`SecurityEngineIdle`).

Every part is switched on by new, optional keys and sections of the `.fiz`. Without them a vehicle is read and runs exactly as
before: the whole unit-test suite, the golden traces of every vehicle included, passes unchanged.

The data for the game's own SM42 (`dynamic/pkp/sm42_v1` in the SVN) is [`docs/sm42_v1/sm42.fiz`](sm42_v1/sm42.fiz). The unit
test `tests/unit/test_sm42.cpp` reads that very file through the parser of the game.

## The sources

- **K**: S. Bolewski, E. Kowalczyk, *Lokomotywy spalinowe serii SM42*, WKiŁ: the data of the machines, the characteristics of
  the generator (fig. 1-6) and the motor, the tests of the locomotive (p. 320-321: the short circuit of the generator,
  1900 A; the power at the terminals at 1000 A with and without the fan and the compressor), the governor (ch. 2), the
  relays and their settings (p. 39-40, 128, 238).
- **S**: *Schematy obwodów elektrycznych lokomotywy spalinowej serii SM/SP42* (the locomotives from nr 853): the program of
  the master controller NTE-6D, the circuits of the shunting contactors (2.8), of the vigilance device (2.2, 35-36), of the
  motor disconnector OS (31-34).
- **L**: *Lokomotywa SM42* (a description, § 50-75).
- **DSU**: *Dokumentacja systemu utrzymania SM42 z przekładnią elektryczną*, part 1, PKP Intercity / IPS „Tabor” 2011: the
  tractive effort of the continuous and hourly ratings (114.6 kN at 12.5 km/h, 133.0 kN at 10.2 km/h), the limits of the
  wheelsets, the reservoirs.
- **IUE**: *Instrukcja utrzymania i eksploatacji lokomotywy 6D (Ls800) SM42 na bocznicy*, Węglozbyt: the engine (224 g/kWh,
  Napier HP210 turbocharger), the machines.
- **M**: the physics model of the SM42 built from them (Python, with a register of the books' contradictions R-01 to R-22,
  the assumptions Z-01 to Z-24 and the gaps), from which every number of the `.fiz` is written, each line with its source
  and its code: A from a source, I identified from a characteristic, O computed, Z assumed. It is the author's own, outside
  this repository. **No physics file of the game was used as a source.**

## The new sections and keys

All optional. Without them the code does what it did before.

- `DEMotor:` with the keys of `TractionMotor:` (`FluxSat`, `FluxKnee`, `FluxSlope`, `FroelichSlope`, `FroelichBend`,
  `ArmatureReaction`, `Resistance`, `ResistanceTemp`, `FieldResShare`, `BrushDrop`, `IdleLoss`, `IronLossShare`, `LoadLoss`,
  `RatedSpeed`, `RatedCurrent`) and `FieldShare1` to `FieldShare4`, the share of the current the field keeps at each stage of
  shunting. With `DEGenUI:` the generator's balance takes the electromotive force, the drop on the circuit and the brushes
  and the moment of each motor from this curve (`physics/components/seriesmotor.h`, the ST43's motor), not from
  `MotorParamTable` and `MotorCircuitRes`/`WindingRes`. The resistance is that at `ResistanceTemp`: the windings don't heat
  in this balance. The reader of the keys is the one of `TractionMotor:` (`physics::fiz::ReadSeriesMotor()`), so the two
  read alike. Without a curve or a `Resistance` the log says so and the balance keeps `MotorParamTable`; without `DEGenUI:`
  the log says the motor isn't read for anything; with fewer shares than `SCPN` stages, the further stages keep the last.
  A share of 0 or less, or over 1, is named in the log and ends the stages.
- `DEGenUIShunt:` ... `END-DGUS`: rows as those of `DEGenUI:`, the characteristic of the generator with the field of the
  motors shunted (`ScndCtrlPos` over 0). A position without rows keeps its own table; running on part of the motors the
  table of `DEGenUIEmergency:` goes first (there is no shunting then anyway). The field of the generator goes from one table
  to the other through its own lag, as from one position to another. Without `DEGenUI:` the log says the table isn't read.
- `Engine:` `ShuntButtonFirst`, `ShuntButtonLast`: the positions of the master controller on which the driver's button of the
  shunting (`AutoRelay=No`, the second controller) closes the shunting contactors, and only while the current relay of
  `ShuntCurrentBlock`/`ShuntCurrentRelease` is released, and not running on part of the motors. Closed, the contactors hold
  on any position. With `ShuntCurrentBlock`, the relay picks up at that current of a motor and takes the field back to full;
  it drops out at `ShuntCurrentRelease`. A last position under the first, a position of 0, the keys with `AutoRelay` other
  than `No` or with `CoupledCtrl=Yes`: the log says so and the vehicle has no button, it shunts as without the keys. A
  vehicle without `SCPN`: the log says the button closes nothing.
- `Security:` `AwareSystem=Passive`: a device held pressed. Let go with the reverser out of neutral, it counts whatever the
  speed, and over `AwareDelay` it alarms; `SoundSignalDelay` and `EmergencyBrakeDelay` follow as for the active one (the
  SM42's: 0 and 0, it brakes at once). In neutral it resets, an alarm included, as the SM42's is fed past the button
  there. Pressed again it acknowledges an alarm. `MaxHoldTime` doesn't apply: it is meant to be held. In the cab the press
  is taken with the reverser in neutral as well (an active device takes it only with a direction set), so a driver who
  holds the button and then sets the reverser isn't braked.
- `Engine:` `SecurityEngineIdle=Yes`: while the security system brakes, the engine is held at the revolutions of position 0
  (`dieselEngineHeldIdle()`), as the relay PBC of the SM42 cuts the solenoids of its governor. `SecurityExcitationOff=Yes`
  of #711 takes the excitation as before.

## What else changes in the code

- `ShuntCurrentRelay::UpdateCurrent()`: the current relay alone; `Update()` calls it, so `RelayType=3` works as before.
- The snapshot: the record `generator` gets an eighth number, whether its table was one of `DEGenUIShunt:`, only for a
  generator which has such tables; seven numbers are read as before. The current relay is kept in `shuntrelay` as with
  `RelayType=3` (it is written for any vehicle with `ShuntCurrentBlock`).
- The AI:
  - with `AwareSystem=Passive` it holds the vigilance device pressed all the time it drives
    (`TController::control_security_system`), and `SecuritySystemReset()` doesn't let it go. Only the AI: with a person
    driving the controller gives its hints but doesn't touch the device, and when a person takes the vehicle over the AI's
    hold is let go (`handover::release_ai_controls()`), so he has `AwareDelay` to press it;
  - with the button of the shunting, once on the last position at the speed of `Iup` of the first row of
    `MotorParamTable` (the SM42: the book's 33 km/h) with the current relay released, it takes the controller back to the
    button's last position, waits there until the engine is down to the revolutions of that position (within 20 rpm; the
    SM42's takes about 4 s from 1000 to 712 rpm), presses the button and notches up again
    (`Vehicle::FieldShuntButtonStep()`). Pressed at once, with the engine still at the revolutions of the last position,
    the generator gives 40 % over the voltage of position 7 and the motors take about 300 A: the relay PB (272 A) would put
    the full field back. On a position of the button at that speed anyway, it presses the button before notching on.
    Having taken the controller back, it goes on with the button down to 0.9 of that speed
    (`FieldShuntButton::speedKept`): up a gradient the train slows down while the engine runs down, and held to the full
    speed the AI notched up again, came back to 33 km/h and took the controller back once more, every 27 s for the whole
    climb (the SM42 with three loaded coal wagons up 10 per mille, see the tests).
    Once the relay has taken back the field the AI shunted (the AI left it shunted and finds it full with the line
    contactors still closed), it begins again only from 1.1 of that speed (`FieldShuntButton::speedAgain`; the SM42:
    36.3 km/h, and with the controller back down to 32.7 km/h), until a press of its closes the contactors again or the
    line contactors open. On 11 a shunted motor of the SM42 takes the 272 A of PB at about 31 km/h and, the full field
    back, about 163 A, under the 180 A PB drops out at: a train which a steep gradient slows down to that speed with the
    field shunted would otherwise come back to 33 km/h on the full field, shunt and trip PB again for the whole climb.
    Nothing else reads that column with `AutoRelay=No`.

## The SM42 against its model and its sources

The unit-test rig: the parser of the game, `physics::Vehicle`, steps of 0.01 s, the speed held as on a roller rig, all the
auxiliaries of the engine driven (as in the book's test of p. 321). "Present" is `dynamic/pkp/sm42_v1/6d1.fiz` of the game
data (`tests/unit/data/fiz/sm42_v1/6d1.json`) driven the same way, with its full field: the button of its shunting isn't
pressed.

| | present `.fiz` | this PR | the model | the sources |
|---|---|---|---|---|
| tractive effort on 11 at 10.2 km/h (hourly) [kN] | 123.8 | 131.3 | 132.8 | 130.4 (K), 133.0 (DSU) |
| at 12.5 km/h (continuous) [kN] | 108.0 | 111.4 | 112.7 | 112.4 (K), 114.6 (DSU, IUE) |
| at 5 / 20 / 30 km/h [kN] | 176.2 / 76.2 / 54.8 | 208.6 / 73.4 / 49.2 | 210.7 / 74.5 / 50.4 | |
| at 40 / 50 / 60 / 70 / 80 km/h, shunted from 33 km/h [kN] | 42.7 / 35.0 / 29.7 (full field) | 34.6 / 27.9 / 23.2 / 19.8 / 17.2 | 36.0 / 28.9 / 23.9 / 20.2 / 17.3 | |
| current of the generator on 11 at 10.2 / 12.5 / 20 / 30 km/h [A] | 1135 / 1022 / 797 / 645 | 1231 / 1094 / 831 / 654 | 1248 / 1109 / 842 / 665 | |
| standing on 11 [A] | 1837 | 1859 | 1878 | 1900 (K p. 320, the short circuit) |
| power at the terminals on 11 [kW] | | 463 to 469 | 478 | 480 with the fan and the compressor (K p. 321) |
| on 40 km/h on 11, full field / shunted [kN] | | 27.8 / 34.6, 240 A a motor | 27.9 / 36.0, 243 A | |
| two motors on 11 at 20 km/h | | 410 A, 36.0 kN | 410 A, 36.0 kN | |

The force on 11 is within 2.5 % of the model from 5 to 80 km/h with the full field and within 4 % shunted, and within
1 % of the book's continuous and hourly points. The load regulator holds the power at the terminals within its dead band
(2 %) under the set one, which is most of the difference; the rest is the shape of the losses of the motor (below).

## How the driving changes

- **The shunting is the driver's.** At about 33 km/h on 11 (the book, p. 19; L 67) the controller goes back to 6 or 7, the
  button (the second controller, `scndctrl:` of the cab, `zbijacz04`) is pressed and the controller goes back to 11; the
  lamp LS2 (`i-scnd1:`) lights. On 8 to 11 the button does nothing. The present file has the same button (`AutoRelay=No`,
  `SCPN=1`) and no relays: there the driver shunts on any position, with no relay PB to take the field back. Pressed right
  after the controller comes back from 11, with the engine still running down, the button trips PB (about 300 A a motor
  at 33 km/h, at steps of 0.01 s); from half a second later it doesn't (260 A).
- **Shunted too early, the relay PB takes the field back.** On 7 at 10 km/h the motors take 208 A; shunted they would take
  310 A, and PB picks up at 272 A and puts the full field back within a step. Until the current falls under 180 A the
  button can't shunt again.
- **Up to 12.5 km/h it pulls more than the present file** (18 % at 5 km/h, 6 % at 10.2, 3 % at 12.5), the standing current
  about the same (1859 against 1837 A); from 20 km/h less (4 % at 20 km/h, 10 % at 30), and shunted 19 to 22 % less than
  the present full field at 40 to 60 km/h: the present file has more power at speed than the engine of the book gives
  (588 kW, 478 kW at the terminals of the generator with its own needs).
- **It brakes harder.** The force on the blocks at the full cylinder pressure is about 589 kN, against about 373 kN of the
  present `6d.fiz` and `6d1.fiz` (58 % more) and about 578 kN of `6da.fiz` and the files including it, whose `MaxBP` is
  6.2 bar (about the same): eight 9" cylinders at 3.92 bar with the rigging of 5.23 and the efficiency 0.965 (`BCN`, `BCR`,
  `MaxBP`, `BCM`, `BRE`, less the springs `BCS`), where the present files have four at 4.0 or 6.2 bar with 6.68 and 0.85.
  The stopping distances and the AI's braking with it aren't measured yet (see the tests).
- **The vigilance device is held, not acknowledged.** Let go with the reverser in P or T, after 6.5 s the brake pipe is
  vented at once, the engine goes to idling and the excitation off; pressed again it lets the brake be released. In neutral,
  and in the shunt mode (`AwareOffInShuntMode`, #275), it isn't needed. On the keyboard this is the vigilance key held down
  (`security_reset_bt:` of the cab, `czuw_shp`); the AI holds it itself. The file names the line of the locomotives with the
  active device fitted later (CA), for those.
- **The engine runs down to idling by itself on a security braking** and back up when it is released.
- **Two motors** (`emergencymotorstoggle`, the disconnector OS is in the electric cabinet, not in the cab): the generator's
  excitation lowered by the resistor of OS 21-22, no shunting, and the overcurrent relays of the two: standing on high
  positions they trip, as in the model.

## Where the file departs from the model, and why

- **The losses of the motor.** `seriesmotor.h` takes the mechanical losses as a constant moment and those of the iron with
  the speed to the power of 0.3 and the square of the flux; the model takes the iron losses as a moment with the square of
  the flux and the friction as a moment rising with the speed (both Z-11). `IdleLoss=3406` W with `IronLossShare=0` is what
  fits the model best from 5 to 90 km/h (4.8 % rms on the force of all the positions, within 2.5 % on 11 up to 70 km/h).
- **The governor.** `GovernorGain=3 GovernorTi=1.2 RackTime=0.12` are the SM31's (#711): the same Woodward PGEV on the same
  a8C22. The model's PI governor, with its slow integral (an assumption), left the engine 15 rpm under 1000 rpm, where the
  overload pilot of the load regulator took the excitation down to half.
- **The fan of the radiators** is counted as always driven (`AuxiliaryCubicPower`), as the load regulator's set power of
  each position is that of the book's test with the fan and the compressor on. The SM42's fan has a clutch the thermostat
  TC works (80/70 °C); with it disengaged the PGEV gives the generator up to 24 kW more, which here goes unused.
- **The turbocharger** has no dynamics in the model (no data, Z-24): `DieselFullLoad:` has the same moment with and without
  boost, `TurboTime=0`.
- **Two motors**: the resistor of OS 21-22 isn't given by any source; the excitation is taken as 0.75 of the full (Z-15).
- **The shunting contactors** go out here when the line contactors open (the controller at 0, the reverser to neutral);
  on the locomotive from nr 853 they hold as long as the relay PPR is fed. A driver notching up from 0 again finds the
  field full; on the locomotive he would find it shunted.
- **In multiple** the relay PB of each locomotive sets only its own stage of shunting. When that of one picks up, the
  other stays shunted until a controller is moved next: the stage of the leading one then goes to both, so a field PB took
  back in the leading one goes to full in the other too, and a locomotive whose own PB picked up gets the shunting of the
  leading one back at that notch, on any position, where on the locomotive its contactors would stay open until the button
  on 6 or 7. The stage goes between the vehicles as it did before this branch; the button and PB aren't in that path.
- **`MotorParamTable`** stays for a build without `DEMotor:` and for the shunt mode (`ShuntMode`, the PJM range), whose force
  is the older way of the vehicle, as with the SM31 and the ST43.

## What stays with the parts MaSzyna already has

- The shunt mode (PJM, the potentiometer RRM), by `ShuntMode=1` and the columns of `WWList`, as the present file.
- The start of the engine: the cranking of the governor (`CrankingRpm=127`, the generator turning the engine from the
  battery at 535 A in the steady state, firing at 3.5 s).
- The cooling, the oil and the water heater: the thermal model of MaSzyna with the thresholds of the book.
- The overcurrent relays PN 550 A a motor (`ImaxLo=2200`), latched until the controller is at 0 and the fuse button.
- The brake: LSt1 with FV4a and FD1, the cylinders, rigging and reservoirs of the book.

## The `.fiz` and the `.mmd` for the SVN

`dynamic/pkp/sm42_v1` takes `docs/sm42_v1/sm42.fiz` for `6d.fiz`, `6d1.fiz`, `6da.fiz` and the other files of the SM42 which
include or copy it, **once a build with this branch is out, not before**. An older build reads the file without errors,
ignores the new keys and sections and drives it by `WWList`, `Ftmax`, `Vhyp`, `Vadd`, `Cr` and `MotorParamTable`, but it
doesn't know `AwareSystem=Passive`: the SM42 has no vigilance device there. (It would also count the button held over
`MaxHoldTime`, 1.5 s by default, and with the file's delays of 0 vent the brake pipe at once; the file has
`MaxHoldTime=100000` for that build only, the passive device doesn't read it.) From the present files keep:

- the line `BuffCoupl.` with its stiffnesses and forces (`kB`, `DmaxB`, `FmaxB`, `kC`, `DmaxC`, `FmaxC`, `beta`): no source of
  this work gives them, and the new file has only `CType=Screw AllowedFlag=35`. The file can't go in without them: in a
  run with the line as it is here the coupler carried no more than about 59 kN, and the locomotive stood on 10 per mille
  with ten loaded coal wagons, at 227 kN on its wheels;
- the mass of the files which give another: `6d.fiz.inc` takes `M` as its first parameter, 72000 kg in `6da.fiz` and the
  five files including it, where the new file has the 74000 kg of the book for all;
- the lists of the lights, the `TurboPos:` of the sound and any line the new file doesn't have.

Don't keep the second parameter of `6d.fiz.inc`, `MaxBP` (6.2 bar in `6da.fiz`): with the eight cylinders of the new file
it would give about 967 kN on the blocks. The 3.92 bar of the new file is for all.

`OilStart=Mixed WaterStart=Battery` of the present files are in the new one as they were (they aren't from the sources):
without them both pumps would be manual, the cab has no switch of the water pump, and the water heater switched on with
that pump off is damaged for good.

The `.mmd` files (`6d.mmd`, `6d1.mmd`, `6da.mmd`, `6da2.mmd.inc` and the ones including them) need **no change** to work:

- `scndctrl: zbijacz04` is the button of the shunting, `i-scnd1: bocznikowanie` its lamp LS2;
- `security_reset_bt: czuw_shp` is the vigilance button, to be held; `i-security_aware: czuwak` lights with the alarm,
  which on the SM42 is the braking itself;
- `hvcurrent1: miernik4` shows the current of the generator, as before (up to 1900 A standing);
- the disconnector OS is in the electric cabinet, so there is no cab item for it: the command `emergencymotorstoggle` has
  no default key and can be bound in `eu07_input-keyboard.ini`.

Optional: a lamp of PB, and a sound for the shunting contactors, have no entries yet.

## Tests

`tests/unit/test_sm42.cpp`, 16 cases on `docs/sm42_v1/sm42.fiz` read by the parser of the game: the file and every part of
it; the force and the current on 11 at 10.2, 12.5, 20 and 30 km/h against the model and the books; the short circuit
standing; the button on 6 and 7 only and the field shunted up to 11; the relay PB taking the field back and holding the
button off; from 11 at 33 km/h the button pressed at once tripping PB and pressed by the driver's steps not (steps of
0.01, 0.05 and 0.2 s; up to 262 A a motor back on 11); those steps by the position and the speed; the AI's hold of the
passive device let go at a handover; the passive device braking 6.5 s after it is let go with the engine idling and the
excitation off, and needing no hand in neutral; two motors; the steps of 0.05 and 0.1 s against 0.01 s; a snapshot with
the generator on its shunted table; what the new keys need told in the log; the button and the tables of the generator by
themselves. The controller of the AI and the commands of the cab aren't in the unit tests: that the AI alone holds the
device, and that the cab takes the press in neutral, is read in the code, not run.

The AI driving, in the test mode of the simulator (`tests/scenarios/run.py --no-assets`, on a game folder; the cases
aren't in the repository, as the file isn't in the game's data):

- the file of this folder, with the `BuffCoupl.` line of the game's `6d.fiz.inc`, as `6d.fiz`: light on the timetable of
  td.scn, with three coaches, from cold, to a signal at stop, shunting to a signal at stop, with 20 loaded coal wagons on
  poor rails, with 35 coil wagons down 12 per mille, and up 10 per mille for 5.3 km with 3 to 10 coal wagons carrying 40 t and with 5 and 7
  carrying 20 t.
  Light, the AI takes the controller back at 33 km/h, presses the button 3.5 s later and is on 11 again 2 s after
  that, each time it gets there; the relay PB never picked up. Up the gradient the trains of 3 and 4 wagons with 40 t and of 5 with 20 t get
  to 33 km/h: the button is pressed once, at 32.3 to 32.5 km/h, 4 s after the controller went back, and the field stays
  shunted for the rest of the climb, at up to 268 A a motor (42 km/h with three wagons).
  The heavier ones stay under 33 km/h on the full field (31.4 km/h with five wagons of 40 t, 21.8 with ten). Before the
  `speedKept` of the button's steps the train of three wagons went back to 11 without the press and repeated that every
  27 s, some fifty times in the climb;
- the AI up 20, 22 and 24 per mille (the line of `td_upgrade_long.scn` with its rise scaled, coal wagons of 0 to 40 t): in
  eight of the trains (2 to 4 wagons) PB picked up once, at about 28 to 29 km/h, after a press at about 31.5 km/h, and the
  AI did not shunt again in that climb; in the lighter ones the field stayed shunted, the heavier never got to the speed of
  the press. No train repeated the shunting, and every one got up the gradient.
- stopping at a signal and at a platform it does as with the game's file, within 3 m (140 against 139 m to the signal
  from 11 km/h, 1401 m both to the platform of td.scn); the two checks of those cases it fails, the game's file fails too;
- the data as it is, this branch against its base (staging f0097f684): the 8 cases of the repository with an SM42 or an
  ST43, the same nine runs with the game's SM42 and with the SM31, ST43 and ST44 in their present and their new files (71
  cases), and the missions `l053_poranek_tme222158_debica` and `baltyk_skm1_roj55324_shunting_signal` with their
  shunters. The physicslogs are byte for byte the same, and so are the logs from `test: started` on, without the times
  of the real clock.
The first commit built with GCC 13 on Linux, the whole suite 3536/3536 before its last rename; with the changes of the
review, the game and the whole suite with MSVC 19.52 on Windows, 3607/3607 after the merge of staging.
