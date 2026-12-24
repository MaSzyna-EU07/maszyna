# SP32 (FAUR LDE 1300): the main circuit on an alternator with a rectifier

The ST43's branch (`feat/st43-de-physics`, PR #768) gave a diesel-electric a main circuit put together of its own parts
(`docs/st43-physics.md`). The SP32 has the same traction motor and the same kind of engine governor turning a field
regulator, but a synchronous alternator with a rectifier in place of the generator, two groups of two motors, stages of
field shunting switched by the voltage, and a train heating alternator on the same engine. Its circuit is a model of its own
in `physics/components/sp32/` (`sp32::MainCircuit` behind `DieselElectricMainCircuit`, `dieselelectricmaincircuit.h`):
`Alternator:` makes a vehicle's circuit the SP32's, as `MainGenerator:` makes it the ST43's. What the two have alike is
shared, once, in `physics/components/groupedmotors/`: the traction motor, the groups of motors on a source of voltage (the
ST43's generator or the SP32's alternator, behind `VoltageSource`), the emergency contactor, `LoadSchedule:`, the readers
of these sections and the part of the record of a snapshot both write. The generator, the field regulator and the relays
of the field shunting are each model's own.

The source of the numbers is the maker's manual *Obsługa i utrzymanie lokomotywy spalinowej serii SP32* (vol. 1A, 1B, 2) and
the physics model built from it in Python (`D:\dev\sp32\fizyka`, with its register of the manual's errors R-01 to R-20, its
assumptions Z-01 to Z-22 and gaps B-01 to B-10). `docs/sp32_v1/sp32.fiz` is written from them, each line with its source;
`tests/unit/test_sp32.cpp` reads that very file through the parser of the game and drives it against the model and the manual.

## The parts

| section | part | file in `physics/components/sp32/` |
|---|---|---|
| `Alternator:`, `AlternatorLimit:` | the alternator with its rectifier by its limiting characteristic: the rectified voltage at the full excitation and the rated revolutions for each current, scaled by the revolutions and by the share of the excitation, never over `MaxVoltage`; no current back through the rectifier | `rectifiedalternator.h` |
| `FieldRegulator:` with `Plates` | the regulator of plates without resistances: its position is the share of the excitation. It holds the fuel rack at the fill of the position as the ST43's does, and also sees the revolutions of the engine fall under those set (`SpeedBand`) and the current of the alternator near its limit (`CurrentLimit`) | `fieldregulator.h/.cpp` |
| `FieldWeakening:` with `OnVoltage` | the stages of field shunting by the voltage of the alternator: one in at `OnVoltage`, the next no sooner than `StageDelay` later, one out after `OffDelay` under `OffVoltage` | `fieldvoltagerelays.h` |
| `MotorGroups:` | as the ST43's, the groups on the rectifier of the alternator | `groupedmotors/seriesmotorgroups.h/.cpp`, the same code as the ST43's |
| all of them | the circuit, and its sections, step and record of a snapshot as the vehicle takes them | `dieselcircuit.h/.cpp`, `maincircuit.h/.cpp` |

A section of the ST43's circuit in a file with `Alternator:` (`MainGenerator:`, `FieldRheostat:`) is left out with a line
in the log, and so is the other way round.

## The new sections and keys

- `Alternator:` `RatedSpeed` [rpm], `GearRatio`, `MaxVoltage` [V], `Efficiency` (of the alternator and the rectifier; what
  the shaft carries is the rectified power divided by it).
- `AlternatorLimit:` ... `END-ALT`: rows of the rectified current [A] and voltage [V], the currents rising from 0. Two rows
  at least. Between the rows the voltage is linear; past the last one it stays.
- `FieldRegulator:` `Plates` (its contacts), `SpeedBand` (the shortfall of the revolutions, of
  the greatest ones, at which the servomotor runs at its full speed towards the least excitation; 0: it doesn't see the
  revolutions), `CurrentLimit` [A] (0: none), `BoostProtection` (Yes/No; No: the boost protection of the engine only
  holds its fuel back and doesn't run the regulator down, as it does on the ST43).
- `FieldWeakening:` `OnVoltage`, `OffVoltage` [V], `StageDelay`, `OffDelay` [s]. They are the relays of a circuit on an
  alternator: the ST43's circuit doesn't read them, and an alternator with stages in `MotorGroups:` and no `OnVoltage` gets a
  line in the log and no shunting. An `OffVoltage`
  over `OnVoltage` is left out too; a stage then goes out only with the excitation.

The circuit on an alternator needs what the ST43's needs (`DieselTorqueModel=Yes`, `LoadSchedule:`, `TractionMotor:`,
`MotorGroups:` with as many motors as powered axles); what is missing is told in the log and the vehicle runs without it.
A snapshot keeps the circuit in its record `dieselcircuit`, the stage and the two timers of the relays with it.

## Two changes to what was there

- With the train heating raising the revolutions of the engine (`HeatingRPM`), the SP32's regulator holds the load of the
  first position which has those revolutions, not of the lower position the controller is on. The ST43's doesn't.
- The train heating fed by a generator of the engine (`Heating=Generator`, `HGeneratorMaxVoltage`) loads the engine with
  `HeatingP` times the square of the generator's voltage to its greatest: under `HGeneratorMinRPM` the heaters take less.
  At the whole 250 kW from the first moment, the SP32's engine, idling without boost, stalled.

Both are in `docs/behaviour-changes.md`; no vehicle of the SVN has the keys they need.

## Against the model and the manual

The numbers of `tests/unit/test_sp32.cpp`, on `docs/sp32_v1/sp32.fiz`, the motors at 135 °C:

| | this branch | the model (Python) | the manual |
|---|---|---|---|
| the circuit alone, 8 points (current of a motor, voltage) | within 0.2 % of the model | | |
| tractive effort on position 16 at 5 / 10 / 20 / 30 / 40 km/h [kN] | 198.7 / 198.5 / 114.7 / 85.9 / 68.3 | 199.9 / 199.6 / 114.8 / 85.5 / 67.6 | 200.7 / 200.7 / 114.8 / 85.5 / 67.6 (fig. 2, curve 1) |
| the same at 50 / 60 / 70 / 80 / 90 / 99 km/h | 53.9 / 45.9 / 39.4 / 33.6 / 30.2 / 27.6 | 52.8 / 44.5 / 37.9 / 31.8 / 28.3 / 25.5 | 54.6 / 44.5 / 37.7 / 32.5 / 29.1 / 27.1 |
| with 250 kW of heating at 20 / 30 / 40 / 60 / 80 km/h | 95.2 / 66.0 / 50.2 / 33.5 / 25.2 | 90.2 / 61.8 / 46.5 / 30.6 / 22.0 | 90.6 / 66.5 / 50.2 / 32.3 / 24.2 (fig. 2, curve 2) |
| stages of shunting come in at [km/h] | 48.6 / 70.8 | 48.9 / 71.2 | at 870 V |
| current standing on position 16 [A] | 2351 (2444 for a moment while notching up) | 2351 | 20.47 tf standing |
| engine on positions 1 / 3 / 6 / 9 / 12 / 14 [kW] at 30 km/h | 120 / 174 / 284 / 431 / 623 / 778, on `LoadSchedule:` | | about 294 / 630 / 794 kW at 1000 / 1300 / 1400 rpm (the published curve of the M820SR), 957 kW at 1500 rpm |
| tractive effort on those positions at 30 km/h [kN] | 9.6 / 15.1 / 26.2 / 41.4 / 61.0 / 76.8 | | |
| engine on position 16 at 30 km/h [kW] | 882 (the alternator at its limit) | 861 | 957 |
| rheostatic brake at 30 / 50 / 100 km/h, full effort [kN] | 94.3 / 122.0 / 62.7, the resistors at 560 / 820 / 820 A | 94.9 / 122.3 / 63.8, 560 / 820 / 820 A | 820 A at the most (p. 101) |
| rheostatic brake at 30 / 80 km/h, half the lever [kN] | 50.3 / 77.5 | 50.9 / 78.3 | |
| brake cylinders on R under 50 / over 60 km/h [bar] | 4.2 / 6.0 at the full service braking (`LoPP=3.5`, see the `.fiz`) | | 4.2 / 6.0 +- 0.2 (p. 63) |
| idling | 750 rpm, 9.2 kg/h | | 750 rpm |
| heating on at idling | the revolutions sag to 726 rpm, then 850 rpm | 850 rpm | 850 rpm (vol. 2 p. 18) |

Alone from rest, a position a second: 60 km/h in 28 s, 98 km/h in 66 s, each stage of shunting coming in once.

## Where this differs from the model, and why

- **The losses of the traction motor** are those of `seriesmotor.h`, as on the ST43 (the same motor): a constant friction
  moment, iron losses with the square of the flux, load losses with the cube of the current. The model takes losses growing
  with the speed to the power of 1.5 whatever the field. With a shunted field that is 3 to 7 % of the moment: over
  60 km/h this branch pulls 4 to 8 % more than the model, and lies within 5 % of fig. 2 as the model does, on the other side.
- **The auxiliaries.** `AuxiliaryPower=45` is what the power balance of the manual leaves (957 kW at the engine, 871 kW
  rectified at an efficiency of 0.955). The model adds its consumers up to 66 to 81 kW. It shows only with the engine at
  its full power, that is with the heating on: there this branch follows curve 2 of fig. 2 (within 5 %), the model is 7 to
  19 % under it over 25 km/h.
- **The governor** is the PI governor of `DieselTorqueModel=Yes`. The model's governor is proportional and is told the
  load of the engine in advance, so it can't hunt. With the model's gain 6.0 and rack time 0.4 s the governor and the
  regulator hunted here on the positions 9 to 14 (the revolutions by ±65 rpm); `GovernorGain=12 RackTime=0.2` hold every
  position steady. All four numbers are assumptions (Z-07).
- **The boost protection.** The model's boost follows the fuel asked for; here it follows the fuel burnt, which the air
  itself limits. The engine comes to its full power a few seconds later, and a step of load at idling weighs more.
- **The regulator** runs towards the least excitation no faster than towards the most (`TravelTime`), except with a
  wheel-slip relay picked up (`SlipSpeed`); the model lets it run down six times faster.
- **The fuel** is `FuelSFC` at every load; the model's consumption line gives up to 5 % more at part load.

## What the audit of the model and of its export found

- `07_sp32.fiz` had `MaxBP=6.0 RM=0.70`. `MaxBP` is the pressure of the first stage and `RM` divides it for the second: the
  locomotive braked with 6 bar at any speed and 8.6 bar over 60 km/h. Here `MaxBP=4.2`.
- Its `Light:` and `Clima:` lines had no `LGenerator...`/`HGenerator...` voltages and revolutions: the generators gave 0 V
  and the train heating never came on.
- Its `EDBrakePmax=1559` is the power of the resistors; MaSzyna limits the force at the rims by it. Here 1730 kW, the model's
  power at the rims.
- With the defaults of MaSzyna the pressure switch keeps the line contactors open while the brake cylinders are over 2 bar.
  Whether the SP32 has such an interlock wasn't found in the manual; the default is left as it is.
- **The limiting characteristic of the alternator** (I-1 of the model) is read off curve 1 of fig. 2, so it is the curve of
  the locomotive with its regulator working, not the limit of the alternator. From 970 to 2168 A it gives 720 to 843 kW,
  under the 871 kW the manual's own hyperbola has; p. 101 says the true characteristic crosses that hyperbola twice and
  the regulator works in between, and the ratings of p. 104 (948 V at 966 A, 520 V at 1770 A: about 918 kW) lie above
  it. So on position 16 the regulator here stands at its full excitation from 11 km/h on and the engine gives 820 to
  920 kW, not 957. Fig. 2 is met; what the engine would do with more load (a heavier excitation, another wheel diameter)
  isn't.
- Under position 16 the characteristic is scaled by the revolutions (Z-03), which no page of the manual supports or
  denies; the regulator holds `LoadSchedule:` there: 957 kW times the cube of the revolutions over 1500 rpm. That is the
  power curve of a published characteristic of the M820SR, read off its figure as about 150 / 294 / 483 / 630 / 794 /
  954 kW at 800 / 1000 / 1200 / 1300 / 1400 / 1500 rpm (the cube gives 145 / 284 / 490 / 623 / 778 / 957). The scale of
  that figure has its 588 kW printed at the line of 735 kW; the lines are 147 kW apart, which puts 1500 rpm at 954 kW.
  Assumed: that the curve is the load of the positions rather than another characteristic of the engine (its text
  wasn't at hand), and position 1 at 750 rpm, under where the curve begins. Before, the table had the square of the
  revolutions (I-4), an assumption with no source, which gave 425 kW rather than 284 at 1000 rpm.
- Past the last row (2168 A) the voltage stays at 332 V up to the 2351 A limit, as in the model; a characteristic that
  goes on falling would put the knee of the force a little lower than 10 km/h.

## The rheostatic brake

`RheostaticBrake:` (`sp32/rheostaticbrake.h`) is the brake of the manual (vol. 1A p. 101, 139): the armatures of each
group of motors on a resistor of its own, the fields of the four motors in series on the alternator, the engine idling.

- `Resistance` [ohm], of the resistor of a group. `FieldCurrent` [A], of the fields with the lever at its end; the lever
  sets a share of it. `CurrentLimit` [A]: the feedback takes the fields down until no resistor carries more.
  `SwitchDelay` [s]: the brake comes on that long after it was asked for, and the line contactors stay open that long
  after it went off. `FanVoltage` [V], of a resistor, at which its fans run at their rated speed.
- The current of a group is the electromotive force of its two motors (the flux of `TractionMotor:` at the current of the
  fields, times their speed) on the resistor and the armatures at their temperature, less the drop of the brushes. The
  moment of a motor is that of its current in the field and its losses, against the turning either way, so the force
  falls to nothing with the speed by itself.
- The alternator gives the current of the fields at the voltage of their four resistances; that is the load of the engine
  while braking (a few tens of kW at most), and what `hvcurrent:` shows. `hvcurrent1:` and `hvcurrent2:` show the
  currents of the two resistors.
- The vehicle's dynamic brake (`Engine:` `EDBrake=Lever`) still decides when the brake may work (the line breaker closed,
  the reverser set, the controller at 0, no fuse blown, no wheel slip) and gives the effort; with `RheostaticBrake:` it
  no longer makes the force of `EDBrakeFmax` and `EDBrakePmax`. Those keys stay in the file for a build without the
  section, and for the SP32 run with shunting or without its main circuit.
- It needs both groups of motors in (the switch b22 on I + II), the engine running and the excitation not cut.
  Without `EDBrake=` nothing sets its effort and the vehicle has no dynamic brake, which one line of the log says.
- The force and the lamp of the brake are reported with the reverser set either way against the travel.

Assumed, as no source gives them: `Resistance=1.159` (2 x 475 V at 820 A; Z-10 of the model), `FieldCurrent=820` (Z-11),
`SwitchDelay=2` (Z-21, the time relays d18 and d19), `FanVoltage=950`. The article on the modernised 312D (TTS 11/2011)
has none of them: it says only that a controlled rectifier was fitted there to get rid of the surges of current the
residual magnetism of the alternator made at the change to braking, which is what the delay is for on the original.

Not modelled: the relays e6 (the current of the fields), e16 (the voltage of the motors) and b49 (the air of the
resistors), the reverser against the direction of travel and the 0.35 MPa of control air (b19) the manual wants for
this brake (p. 139; neither is checked, the brake works with the reverser either way), the heat of the resistors and of the motors while they brake, and the
limit of the alternator at idling (the fields take under a tenth of what it can give there). The speed of the fans
(`RheostaticBrake::FanSpeed()`) has no sound or animation yet.

## What stays with the parts MaSzyna already has

- The lever of the rheostatic brake is that of `EDBrake=Lever`: its 8 positions and how fast the effort follows them
  (`EDBrakeRate`). The force is the circuit's, see "The rheostatic brake" above.
- The cooling is the thermal model of MaSzyna; the model's rule "no more than position 6 under 60 °C" is the driver's duty
  in the manual and isn't enforced.
- The compressor, the auxiliary alternator and the battery are MaSzyna's; their load on the engine is inside
  `AuxiliaryPower`.
- The overvoltage and overcurrent relays of the manual (e18 over 950 V, e0 at 2650 A) have no part: the alternator never
  goes over `MaxVoltage` and the regulator holds 2351 A. No `EmergencyContactor:`: the manual doesn't give its thresholds.
- The disconnector of a group and the driver's switch of the shunting stages have no cab controls of their own, as on the
  ST43.

## For the SVN

`dynamic/pkp/sp32_v1` takes `docs/sp32_v1/sp32.fiz` together with a build that has this branch: an older build doesn't read
the new sections and the file has no `MotorParamTable:`. The file is for the locomotives from nr 006 on (8 brake cylinders
of 9"); 001 to 005 have 4 of 10" (the comment of `Brake:` gives the keys). The cab's `.mmd` wasn't looked at
here.
