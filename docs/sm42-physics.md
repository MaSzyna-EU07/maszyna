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
before: the whole unit-test suite, the golden traces of every vehicle included, passes unchanged (3536/3536).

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
- `DEGenUIShunt:` ... `END-DGUS`: rows as those of `DEGenUI:`, the characteristic of the generator with the field of the
  motors shunted (`ScndCtrlPos` over 0). A position without rows keeps its own table; running on part of the motors the
  table of `DEGenUIEmergency:` goes first (there is no shunting then anyway). The field of the generator goes from one table
  to the other through its own lag, as from one position to another. Without `DEGenUI:` the log says the table isn't read.
- `Engine:` `ShuntButtonFirst`, `ShuntButtonLast`: the positions of the master controller on which the driver's button of the
  shunting (`AutoRelay=No`, the second controller) closes the shunting contactors, and only while the current relay of
  `ShuntCurrentBlock`/`ShuntCurrentRelease` is released, and not running on part of the motors. Closed, the contactors hold
  on any position. With `ShuntCurrentBlock`, the relay picks up at that current of a motor and takes the field back to full;
  it drops out at `ShuntCurrentRelease`. A last position under the first, a position of 0, the keys with `AutoRelay` other
  than `No`, or a vehicle without `SCPN`: the log says so (the malformed pair leaves no button).
- `Security:` `AwareSystem=Passive`: a device held pressed. Let go with the reverser out of neutral, it counts whatever the
  speed, and over `AwareDelay` it alarms; `SoundSignalDelay` and `EmergencyBrakeDelay` follow as for the active one (the
  SM42's: 0 and 0, it brakes at once). In neutral it resets, an alarm included, as the SM42's is fed past the button
  there. Pressed again it acknowledges an alarm. `MaxHoldTime` doesn't apply: it is meant to be held.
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
    (`TController::control_security_system`), and `SecuritySystemReset()` doesn't let it go;
  - with the button of the shunting, once on the last position at the speed of `Iup` of the first row of
    `MotorParamTable` (the SM42: the book's 33 km/h) with the current relay released, it takes the controller back to the
    button's last position, presses it and notches up again (`Vehicle::FieldShuntButtonWanted()`). Nothing else reads that
    column with `AutoRelay=No`.

## The SM42 against its model and its sources

The unit-test rig: the parser of the game, `physics::Vehicle`, steps of 0.01 s, the speed held as on a roller rig, all the
auxiliaries of the engine driven (as in the book's test of p. 321). "Present" is `dynamic/pkp/sm42_v1/6d1.fiz` of the game
data (`tests/unit/data/fiz/sm42_v1/6d1.json`) driven the same way; it doesn't shunt (its relays stay at the full field).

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
  lamp LS2 (`i-scnd1:`) lights. On 8 to 11 the button does nothing. The present file shunts by itself, or rather doesn't:
  its relays never leave the full field, so it pulls more than this one at 40 km/h with the full field (42.7 kN against
  27.8), and less than the book's characteristic with the shunting there was meant to give.
- **Shunted too early, the relay PB takes the field back.** On 7 at 10 km/h the motors take 208 A; shunted they would take
  310 A, and PB picks up at 272 A and puts the full field back within a step. Until the current falls under 180 A the
  button can't shunt again.
- **Up to 30 km/h it pulls 3 to 18 % more than the present file**, the standing current about the same (1859 against
  1837 A); over 30 km/h with the full field less, and shunted 20 to 25 % less than the present full field: the present file
  has more power at speed than the engine of the book gives (588 kW, 478 kW at the terminals of the generator with its own
  needs).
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
include or copy it, once a build with this branch is out; an older build reads it without errors but ignores the new keys
and sections and drives it by `WWList`, `Ftmax`, `Vhyp`, `Vadd`, `Cr` and `MotorParamTable`. From the present files keep:

- the line `BuffCoupl.` with its stiffnesses and forces (`kB`, `DmaxB`, `FmaxB`, `kC`, `DmaxC`, `FmaxC`, `beta`): no source of
  this work gives them, and the new file has only `CType=Screw AllowedFlag=35`;
- the lists of the lights, the `TurboPos:` of the sound and any line the new file doesn't have.

The `.mmd` files (`6d.mmd`, `6d1.mmd`, `6da.mmd`, `6da2.mmd.inc` and the ones including them) need **no change** to work:

- `scndctrl: zbijacz04` is the button of the shunting, `i-scnd1: bocznikowanie` its lamp LS2;
- `security_reset_bt: czuw_shp` is the vigilance button, to be held; `i-security_aware: czuwak` lights with the alarm,
  which on the SM42 is the braking itself;
- `hvcurrent1: miernik4` shows the current of the generator, as before (up to 1900 A standing);
- the disconnector OS is in the electric cabinet, so there is no cab item for it: the command `emergencymotorstoggle` has
  no default key and can be bound in `eu07_input-keyboard.ini`.

Optional: a lamp of PB, and a sound for the shunting contactors, have no entries yet.

## Tests

`tests/unit/test_sm42.cpp`, 13 cases on `docs/sm42_v1/sm42.fiz` read by the parser of the game: the file and every part of
it; the force and the current on 11 at 10.2, 12.5, 20 and 30 km/h against the model and the books; the short circuit
standing; the button on 6 and 7 only and the field shunted up to 11; the relay PB taking the field back and holding the
button off; the passive device braking 6.5 s after it is let go with the engine idling and the excitation off, and needing
no hand in neutral; two motors; the steps of 0.05 and 0.1 s against 0.01 s; a snapshot with the generator on its shunted
table; what the new keys need told in the log; the button and the tables of the generator by themselves.
Built with GCC 13 on Linux, the whole suite 3536/3536.
